import math
from typing import Any

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.volkswagen import mqbcan_ac
from opendbc.car.volkswagen.values import VolkswagenFlags
from opendbc.sunnypilot.car.volkswagen.icbm import IntelligentCruiseButtonManagementInterface

VisualAlert = structs.CarControl.HUDControl.VisualAlert
AudibleAlert = structs.CarControl.HUDControl.AudibleAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState
ButtonType = structs.CarState.ButtonEvent.Type

# EPS HCA states in which the MQB/MLB rack accepts a torque request (LH_EPS_03.EPS_HCA_Status 3 and 5).
EPS_STEERABLE_STATES = ("READY", "ACTIVE")


def steer_inhibited(standstill: bool, engine_running: bool, engine_stop_requested: bool, hca_status: str | None) -> bool:
  """Whether HCA torque output must be held off (MQB stop-start aware).

  Logged stop-start events on MQB: Motor_14.MO_StartStopp_Motorstopp rises ~0.5 s before the EPS drops to
  INITIALIZING, Motor_14.MO_Motor_laeuft clears only 0.2-0.45 s after the dropout, and an aborted stop drops
  the EPS for ~1 s without the engine ever stopping. So steering is held off on the predictive stop request,
  on the engine actually being stopped, and reactively whenever the EPS does not report READY/ACTIVE.
  """
  return standstill or not engine_running or engine_stop_requested or hca_status not in EPS_STEERABLE_STATES


class AcspilotCarController(IntelligentCruiseButtonManagementInterface):
  """MQB controller that forwards the stock messages with modified fields, instead of packing them from scratch.

  Mixed into CarController, which dispatches here for MQB only. PQ, MLB and MEB keep upstream's controller.
  """

  # provided by CarController
  CP: structs.CarParamsT
  CC_AC: structs.CarControlACT
  CCP: Any
  CAN: Any
  packer_pt: CANPacker
  frame: int
  apply_torque_last: int

  def init_acspilot(self):
    self.forwarded_counters = {}
    self.eps_timer_soft_disable_alert = False
    self.hca_frame_timer_running = 0
    self.hca_frame_same_torque = 0
    self.stock_acc_button = None
    self.stock_acc_button_pressed_frame = None
    self.last_lead_distance_value = 0.0

  def update_acspilot(self, CC, CC_SP, CS):
    CC_AC = self.CC_AC
    actuators = CC.actuators
    hud_control = CC.hudControl
    can_sends = []

    if CS.out.carFaultedNonCritical:
      # Simply forward messages if the car is faulted (e.g. Emergency Assist is active)

      # TODO(accek): adjust panda safety to allow this
      self.forward_message(CS, mqbcan_ac.MSG_STEERING, self.CAN.pt, can_sends)
      if self.CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT:
        self.forward_message(CS, mqbcan_ac.MSG_EPS, self.CAN.cam, can_sends)
      if self.CP.openpilotLongitudinalControl:
        self.forward_message(CS, mqbcan_ac.MSG_ACC_1, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_2, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_TSK, self.CAN.cam, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_1, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_2, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_3, self.CAN.pt, can_sends)
      self.forward_message(CS, mqbcan_ac.MSG_LKA_HUD, self.CAN.pt, can_sends)
      self.forward_message(CS, mqbcan_ac.MSG_ACC_BUTTONS, self.CAN.cam, can_sends)

      new_actuators = actuators.as_builder()
      new_actuators.torque = 0
      new_actuators.torqueOutputCan = 0

      return new_actuators, can_sends

    # **** Steering Controls ************************************************ #

    if self.frame % self.CCP.STEER_STEP == 0:
      # Logic to avoid HCA state 4 "refused":
      #   * Don't steer unless HCA is in state 3 "ready" or 5 "active"
      #   * Don't steer at standstill
      #   * Don't send > 3.00 Newton-meters torque
      #   * Don't send the same torque for > 6 seconds
      #   * Don't send uninterrupted steering for > 360 seconds
      # MQB racks reset the uninterrupted steering timer after a single frame
      # of HCA disabled; this is done whenever output happens to be zero.

      # Don't command the EPS while stationary, while the stop-start system is stopping or has stopped the engine
      # (including while coasting), or whenever the EPS itself does not report READY/ACTIVE. Commanding torque
      # into an EPS that has dropped out provokes a steering fault that disengages lateral until re-enabled.
      inhibited = steer_inhibited(CS.out.standstill, CS.engine_running, CS.engine_stop_requested, CS.hca_status)

      if CC.latActive and CS.eps_init_complete and not inhibited:
        new_torque = int(round(actuators.torque * self.CCP.STEER_MAX))
        apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.CCP)
        self.hca_frame_timer_running += self.CCP.STEER_STEP
        if self.apply_torque_last == apply_torque:
          self.hca_frame_same_torque += self.CCP.STEER_STEP
          if self.hca_frame_same_torque > self.CCP.STEER_TIME_STUCK_TORQUE / DT_CTRL:
            apply_torque -= (1, -1)[apply_torque < 0]
            self.hca_frame_same_torque = 0
        else:
          self.hca_frame_same_torque = 0
        hca_enabled = abs(apply_torque) > 0
      else:
        hca_enabled = False
        apply_torque = 0

      if not hca_enabled:
        self.hca_frame_timer_running = 0

      self.eps_timer_soft_disable_alert = self.hca_frame_timer_running > self.CCP.STEER_TIME_ALERT / DT_CTRL
      self.apply_torque_last = apply_torque
      self.forward_message(CS, mqbcan_ac.MSG_STEERING, self.CAN.pt, can_sends, mqbcan_ac.create_steering_control,
                           apply_torque, hca_enabled, ignore_counter=True, require_stock_values=False)

    if self.CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT and self.can_forward_message(CS, mqbcan_ac.MSG_EPS):
      # Pacify VW Emergency Assist driver inactivity detection by changing its view of driver steering input torque
      # to include small simulated inputs. See commaai/openpilot#23274 for background.
      sim_segment_frames = int(self.CCP.STEER_DRIVER_EA_SIMULATED)   # 1Nm/s
      sim_frame = self.frame % (2 * sim_segment_frames)
      sign = 1 if CS.out.steeringTorque >= 0 else -1
      sim_torque = sim_frame if sim_frame < sim_segment_frames else 2 * sim_segment_frames - sim_frame
      sim_torque = min(sim_torque, abs(2 * self.apply_torque_last))
      if CC_AC.stockDriverMonitoring:
        sim_torque = 0
      ea_simulated_torque = np.clip(CS.out.steeringTorque - sign * sim_torque, -self.CCP.STEER_MAX, self.CCP.STEER_MAX)
      self.forward_message(CS, mqbcan_ac.MSG_EPS, self.CAN.cam, can_sends, mqbcan_ac.create_eps_update, ea_simulated_torque)

    # **** Acceleration Controls ******************************************** #

    accel = 0
    acc_active = False
    acc_override = False
    if self.CP.openpilotLongitudinalControl:
      cancel_pressed = any(be.type == ButtonType.cancel for be in CS.out.buttonEvents)
      # Additional conditions in acc_active and acc_override are to ensure that no messages are filtered out by panda safety,
      # otherwise ACC will fault after it detects a predefined number of missing messages.
      acc_active = CC.longActive and not CS.out.brakePressed and not cancel_pressed
      acc_override = (CC.cruiseControl.override or (acc_active and CS.out.gasPressed)) and not CS.out.brakePressed and not cancel_pressed
      acc_control = mqbcan_ac.acc_control_value(CS.out.cruiseState.available, acc_override,
                                               CS.out.accFaulted, acc_active)
      accel = np.clip(actuators.accel, self.CCP.ACCEL_MIN, self.CCP.ACCEL_MAX) if acc_active and not acc_override else 0
      stopping = actuators.longControlState == LongCtrlState.stopping
      near_stop = stopping and CS.out.vEgo < self.CCP.V_EGO_STOPPING
      starting = actuators.longControlState == LongCtrlState.pid and (CS.esp_hold_confirmation or CS.out.vEgo < self.CCP.V_EGO_STOPPING)
      lead_accel = CC_AC.hudControl.leadAccel if not np.isnan(CC_AC.hudControl.leadAccel) else None
      stopping_distance = max(0.0, CC_AC.hudControl.leadDistance - self.CCP.STOP_DISTANCE) if CC_AC.hudControl.leadDistance >= 0.0 else None
      self.forward_message(CS, mqbcan_ac.MSG_ACC_1, self.CAN.pt, can_sends, mqbcan_ac.create_acc_accel_control_1, CS.acc_type, accel,
                           acc_control, near_stop, starting, CS.esp_hold_confirmation, lead_accel,
                           stopping_distance, CS.out.vEgo, CS.out.aEgo)
      self.forward_message(CS, mqbcan_ac.MSG_ACC_2, self.CAN.pt, can_sends, mqbcan_ac.create_acc_accel_control_2, CS.acc_type, accel,
                           acc_control, near_stop, starting, CS.esp_hold_confirmation, lead_accel,
                           stopping_distance, CS.out.vEgo, CS.out.aEgo)
      self.forward_message(CS, mqbcan_ac.MSG_TSK, self.CAN.cam, can_sends, mqbcan_ac.create_tsk_update, CS.stock_values)

      #if self.aeb_available:
      #  if self.frame % self.CCP.AEB_CONTROL_STEP == 0:
      #    can_sends.append(mqbcan_ac.create_aeb_control(self.packer_pt, False, False, 0.0))
      #  if self.frame % self.CCP.AEB_HUD_STEP == 0:
      #    can_sends.append(mqbcan_ac.create_aeb_hud(self.packer_pt, False, False))

    # **** HUD Controls ***************************************************** #

    if self.frame % self.CCP.LDW_STEP == 0 and self.can_forward_message(CS, mqbcan_ac.MSG_LKA_HUD):
      hud_alert = 0
      if hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw):
        if hud_control.audibleAlert in (AudibleAlert.none, AudibleAlert.prompt, AudibleAlert.promptRepeat, AudibleAlert.promptDistracted):
          hud_alert = self.CCP.LDW_MESSAGES["laneAssistTakeOver"]
        elif hud_control.audibleAlert == AudibleAlert.warningImmediate:
          hud_alert = self.CCP.LDW_MESSAGES["laneAssistTakeOverUrgent"]
        else:
          hud_alert = self.CCP.LDW_MESSAGES["laneAssistTakeOverChime"]
      self.forward_message(CS, mqbcan_ac.MSG_LKA_HUD, self.CAN.pt, can_sends, mqbcan_ac.create_lka_hud_control,
                           hud_alert, hud_control, CC_SP.mads)

    if self.CP.openpilotLongitudinalControl:
      if CC_AC.stockAccOverrideArmed or CS.out_ac.stockAccOverride:
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_1, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_2, self.CAN.pt, can_sends)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_3, self.CAN.pt, can_sends)
      elif self.can_forward_message(CS, mqbcan_ac.MSG_ACC_HUD_1) or \
          self.can_forward_message(CS, mqbcan_ac.MSG_ACC_HUD_2) or \
          self.can_forward_message(CS, mqbcan_ac.MSG_ACC_HUD_3):
        lead_distance = self.calculate_lead_distance(CS.out.vEgo, hud_control, CS.upscale_lead_car_signal, CC_AC.hudControl.leadDistance)
        acc_hud_status = mqbcan_ac.acc_hud_status_value(CS.out.cruiseState.available, acc_override, CS.out.accFaulted, acc_active)
        # FIXME: PQ may need to use the on-the-wire mph/kmh toggle to fix rounding errors
        # FIXME: Detect clusters with vEgoCluster offsets and apply an identical vCruiseCluster offset
        set_speed = hud_control.setSpeed * CV.MS_TO_KPH
        current_speed = CS.out.vEgo * CV.MS_TO_KPH
        set_speed_reached = abs(set_speed - current_speed) <= 3
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_1, self.CAN.pt, can_sends, mqbcan_ac.create_acc_hud_control_1,
                             acc_hud_status, set_speed, set_speed_reached, lead_distance, hud_control.leadDistanceBars)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_2, self.CAN.pt, can_sends, mqbcan_ac.create_acc_hud_control_2,
                             acc_hud_status, set_speed, set_speed_reached, lead_distance, hud_control.leadDistanceBars)
        self.forward_message(CS, mqbcan_ac.MSG_ACC_HUD_3, self.CAN.pt, can_sends, mqbcan_ac.create_acc_hud_control_3,
                             acc_hud_status, set_speed, set_speed_reached, lead_distance, hud_control.leadDistanceBars)

    # **** Stock ACC Button Controls **************************************** #

    if self.CP.pcmCruise and (CC.cruiseControl.cancel or CC.cruiseControl.resume):
      self.forward_message(CS, mqbcan_ac.MSG_ACC_BUTTONS, self.CAN.ext, can_sends, mqbcan_ac.create_acc_buttons_control,
                           cancel=CC.cruiseControl.cancel, resume=CC.cruiseControl.resume)
    elif self.CP.openpilotLongitudinalControl:
      set_speed_ms = hud_control.setSpeed
      if set_speed_ms > 250 * CV.KPH_TO_MS:
        set_speed_ms = None
      can_switch_acc = not CS.out.brakePressed and not cancel_pressed
      stock_acc_requested = CC_AC.stockAccOverrideActive and can_switch_acc
      starting = actuators.longControlState == LongCtrlState.pid and CS.esp_hold_confirmation
      stock_acc_button = self.calculate_stock_acc_button(CS, set_speed_ms, stock_acc_requested, starting)
      self.forward_message(CS, mqbcan_ac.MSG_ACC_BUTTONS, self.CAN.cam, can_sends, mqbcan_ac.create_acc_buttons_control,
                           frame='auto', buttons=stock_acc_button,
                           cancel=(CS.out_ac.stockAccOverride and not CC_AC.stockAccOverrideActive),
                           stock_gap_control=(CC_AC.stockAccOverrideArmed or CS.out_ac.stockAccOverride))

    # sunnypilot's ICBM nudges the stock ACC set speed on cars without openpilot longitudinal
    gra_send_ready = self.CP.pcmCruise and CS.gra_stock_values["COUNTER"] != self.gra_acc_counter_last
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC, CC_SP, self.packer_pt, self.CAN.ext, self.frame, gra_send_ready))
    self.gra_acc_counter_last = CS.gra_stock_values["COUNTER"]

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.CCP.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = float(accel)

    self.frame += 1
    return new_actuators, can_sends

  def calculate_lead_distance(self, v_ego, hud_control, upscale, distance):
    v_ego = max(2.5, v_ego)
    min_value = 64 if upscale else 1
    max_value = 1023 if upscale else 15
    max_relative_time = 3.1667
    min_relative_time = 0.8333

    if distance > 0:
      t_lead = distance / v_ego
      scale_fraction = (t_lead - min_relative_time) / (max_relative_time - min_relative_time)
      lead_distance_value = np.clip(scale_fraction, 0.0, 1.0) * (max_value - min_value) + min_value
      # apply some hysteresis to avoid oscillation
      if abs(lead_distance_value - self.last_lead_distance_value) > 0.5:
        self.last_lead_distance_value = lead_distance_value
      else:
        lead_distance_value = self.last_lead_distance_value
      return round(lead_distance_value)
    else:
      return max_value if hud_control.leadVisible else 0

  # Longest backlog of stock frames re-sent in one step. Panda safety accepts a counter up to 8 ahead of the
  # last one on the car bus and treats 9..15 as stale, so a copy of a stock frame the panda already forwarded
  # is rejected only while it is at most 7 behind; 4 keeps a margin for the radar frames forwarded while the
  # copies are in flight. A stall longer than this is beyond what the counter can disambiguate anyway.
  MAX_FORWARD_BACKLOG = 4

  def can_forward_message(self, CS, msg_name):
    stock_values = CS.stock_values.get(msg_name)
    if stock_values is None:
      return False
    counter = stock_values.get("COUNTER")
    if counter is None:
      return True
    prev_counter = self.forwarded_counters.get(msg_name)
    return counter != prev_counter

  def forward_message(self, CS, msg_name, to_bus, can_sends, hook=None, *args, ignore_counter=False, require_stock_values=True, **kwargs):
    stock_values = CS.stock_values.get(msg_name)
    if stock_values is None:
      if require_stock_values:
        return False
      else:
        stock_values = {}
    if ignore_counter:
      # frame-driven message (e.g. HCA_01): one copy per step, counter owned by the packer
      frames = [stock_values]
    else:
      # Forward every stock frame received this step, not just the latest, so a card hiccup never skips a
      # counter on the car bus. Frames already forwarded (same COUNTER as the last one sent) are dropped.
      # The backlog is capped: while the stock ACC is engaged the panda forwards the radar's frames itself and
      # our copies are late duplicates it rejects by counter, but the 4-bit counter cannot tell a frame 8 or
      # more behind from one ahead, so replaying a long backlog would put stale frames back on the car bus.
      frames = (CS.stock_frames.get(msg_name) or [stock_values])[-self.MAX_FORWARD_BACKLOG:]
    sent = False
    for values in frames:
      counter = values.get("COUNTER")
      prev_counter = self.forwarded_counters.get(msg_name)
      if counter is not None and counter == prev_counter and not ignore_counter:
        continue
      self.forwarded_counters[msg_name] = counter
      new_values = values.copy()
      new_values.pop("CHECKSUM", None)
      if ignore_counter:
        new_values.pop("COUNTER", None)
      if hook is not None:
        new_values = hook(new_values, *args, **kwargs)
        if new_values is None:
          continue
      can_sends.append(self.packer_pt.make_can_msg(msg_name, to_bus, new_values))
      sent = True
    return sent

  def calculate_stock_acc_button(self, CS, target_set_speed, stock_acc_requested, starting):
    if not CS.out.cruiseState.available:
      return 0
    stock_set_speed = CS.stock_acc_set_speed
    step_up_speed = min(
      math.ceil((stock_set_speed + 0.1) / self.CCP.STOCK_ACC_SET_SPEED_STEP) * self.CCP.STOCK_ACC_SET_SPEED_STEP
        if stock_set_speed is not None else self.CCP.STOCK_ACC_MIN_SET_SPEED,
      self.CCP.STOCK_ACC_MAX_SET_SPEED,
    )
    step_down_speed = max(
      math.floor((stock_set_speed - 0.1) / self.CCP.STOCK_ACC_SET_SPEED_STEP) * self.CCP.STOCK_ACC_SET_SPEED_STEP
        if stock_set_speed is not None else self.CCP.STOCK_ACC_MIN_SET_SPEED,
      self.CCP.STOCK_ACC_MIN_SET_SPEED,
    )
    if self.stock_acc_button:
      # Require a few frames of non-pressing before allowing a new press to mitigate a race condition between button logic
      # and state update
      if self.frame > self.stock_acc_button_pressed_frame + 4 * self.CCP.BTN_STEP:
        self.stock_acc_button = None
      if self.frame > self.stock_acc_button_pressed_frame + self.CCP.BTN_STEP:
        return 0
      else:
        return self.stock_acc_button
    elif any(be.type == ButtonType.setCruise for be in CS.out.buttonEvents) and stock_acc_requested:
      # Forward SET directly, so that nonexact speeds are not rounded to the nearest step
      self.stock_acc_button = 4
      self.stock_acc_button_pressed_frame = self.frame
      return 4
    elif target_set_speed is None:
      return 0
    elif stock_set_speed is None or abs(step_up_speed - target_set_speed) < abs(stock_set_speed - target_set_speed):
      self.stock_acc_button = 1
      self.stock_acc_button_pressed_frame = self.frame
      return 1
    elif abs(step_down_speed - target_set_speed) < abs(stock_set_speed - target_set_speed):
      self.stock_acc_button = 2
      self.stock_acc_button_pressed_frame = self.frame
      return 2
    elif (not CS.out_ac.stockAccOverride and stock_acc_requested) or (CS.out_ac.stockAccOverride and starting):
      self.stock_acc_button = 3
      self.stock_acc_button_pressed_frame = self.frame
      return 3
    else:
      return 0
