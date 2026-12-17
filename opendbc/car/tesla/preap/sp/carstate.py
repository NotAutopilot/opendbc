import math
import os
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.preap.carstate import get_preap_can_parsers, update_preap
from opendbc.car.tesla.preap.constants import get_hands_on_disengage_level
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.nap_conf import nap_conf
from opendbc.car.tesla.preap.pedal_feedback import PedalFeedback
from opendbc.car.tesla.preap.sp.platform import preap_cooperative_steering
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from opendbc.car.tesla.values import CANBUS, DBC, CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

# Match panda PREAP_HANDS_ON_RESUME_US. Host pull admission stays closed
# for this hold after hands clear; a held MAIN is not an edge on expiry.
PREAP_HANDS_ON_RESUME_MS = 1000
_MAP_MAX_AGE_S = 10.0  # UI_gpsVehicleSpeed ~1 Hz; 10 missed frames is stale.
_MAP_TYPE_UNKNOWN = 0
_MAP_TYPE_UNLIMITED = 30
_MAP_TYPE_SNA = 31
_COOP_MAX_AGE_NS = 100_000_000
_COOP_MAIN_RATE_LIMIT = 40.0  # deg/s


class _SteeringSensor:
  """A repeat invalidates the sample; a skipped counter does not."""

  def __init__(self):
    self.counter = -1.0
    self.timestamp = 0

  def observe(self, timestamp: int, counter: float, valid: bool) -> None:
    self.timestamp = timestamp if valid and counter != self.counter else 0
    self.counter = counter

  def fresh(self, now: int) -> bool:
    return self.timestamp > 0 and 0 <= now - self.timestamp <= _COOP_MAX_AGE_NS


def _tesla_map_speed_ms(cp_chassis) -> float:
  now = cp_chassis._last_update_nanos
  mpp_ts = cp_chassis.ts_nanos.get("UI_gpsVehicleSpeed", {}).get("UI_mppSpeedLimit", 0)
  mpp_age_s = (now - mpp_ts) * 1e-9
  if mpp_ts == 0 or not (0 <= mpp_age_s <= _MAP_MAX_AGE_S):
    return 0.0
  type_ts = cp_chassis.ts_nanos.get("UI_driverAssistMapData", {}).get("UI_mapSpeedLimit", 0)
  if type_ts != 0:
    type_age_s = (now - type_ts) * 1e-9
    if type_age_s < 0:
      return 0.0
    if type_age_s <= _MAP_MAX_AGE_S:
      map_type = int(cp_chassis.vl["UI_driverAssistMapData"]["UI_mapSpeedLimit"])
      if map_type in (_MAP_TYPE_UNKNOWN, _MAP_TYPE_UNLIMITED, _MAP_TYPE_SNA):
        return 0.0
  gps = cp_chassis.vl["UI_gpsVehicleSpeed"]
  mpp = float(gps["UI_mppSpeedLimit"])
  if mpp <= 0:
    return 0.0
  units_kph = int(gps["UI_mapSpeedLimitUnits"]) == 1
  return mpp * (CV.KPH_TO_MS if units_kph else CV.MPH_TO_MS)


# NAP update_preap writes ret.brake = 0. Sunnypilot grouped brake @5 under
# CarState.deprecated (comma #3338); Honda already writes ret.deprecated.brake.
# Forward that one name. Anything else must raise.
_DEPRECATED_CARSTATE_FIELDS = frozenset({"brake"})
_REAL_CAR_STATE = structs.CarState


class _DeprecatedCarStateForwarder:
  GearShifter = _REAL_CAR_STATE.GearShifter
  ButtonEvent = _REAL_CAR_STATE.ButtonEvent
  CruiseState = _REAL_CAR_STATE.CruiseState
  WheelSpeeds = _REAL_CAR_STATE.WheelSpeeds

  def __init__(self):
    object.__setattr__(self, "_inner", _REAL_CAR_STATE())

  def __getattr__(self, name):
    inner = object.__getattribute__(self, "_inner")
    if name in _DEPRECATED_CARSTATE_FIELDS:
      return getattr(inner.deprecated, name)
    return getattr(inner, name)

  def __setattr__(self, name, value):
    inner = object.__getattribute__(self, "_inner")
    if name in _DEPRECATED_CARSTATE_FIELDS:
      setattr(inner.deprecated, name, value)
      return
    setattr(inner, name, value)

  def unwrap(self):
    return object.__getattribute__(self, "_inner")


class PreAPCarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    CANBUS.powertrain = CANBUS.party
    CANBUS.autopilot_powertrain = CANBUS.autopilot_party

    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.can_define_party = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.can_define_pt = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.can_define_chassis = CANDefine(DBC[CP.carFingerprint][Bus.chassis])
    self.can_defines = {
      **self.can_define_party.dv,
      **self.can_define_pt.dv,
      **self.can_define_chassis.dv,
    }
    self.shifter_values = self.can_defines["DI_torque2"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False
    self.real_brake_pressed = True  # Inhibit pedal output until the first CAN update.
    self.hands_on_level = 0
    self.das_control = None
    self.cruise_buttons = 0
    self.prev_cruise_buttons = 0
    self.msg_stw_actn_req = None
    self.speed_units = "MPH"

    self.engagement = PreAPEngagement(
      double_pull_enabled=nap_conf.double_pull_enabled,
      double_pull_window_ms=nap_conf.double_pull_window_ms,
    )
    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pedal_speed_kph = 0.0
    self.longCtrlEvent = None
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_cc_abort_needed = False

    self.pedal_gesture_blocked = False
    self._pedal_update_ns = 0
    self._pedal_sample_ns: dict[str, int] = {}
    self._coalesced_main = False
    self._batch_hands_on = False
    self.pedal = PedalFeedback()
    self.pedal_interceptor_value = 0.0
    self.pedal_timeout = True
    self.pccEvent = None
    self.pedal_authority_requested = False
    self.pedal_authority_active = False
    self.pedal_authority_state = 0
    self.pedal_authority_action = 0
    self.pedal_command_counter = 0
    self.pedal_first_enabled_mono_time = 0
    self.vdas_limited_accel = 0.0
    self.pedal_command_di = 0.0

    self._prev_cruise_enabled = False
    self._prev_enable_long = False
    self._intent_sequence = 0
    self._intent_epoch = int.from_bytes(os.urandom(8), "little") or 1
    self._latched_lateral = structs.CarStateSP.PreapLateralIntent.none
    self._latched_longitudinal = structs.CarStateSP.PreapLongitudinalIntent.none
    self._orig_handle_steering_disengage = self.engagement.handle_steering_disengage
    self.engagement.handle_steering_disengage = self._handle_steering_disengage
    self._orig_process_buttons = self.engagement.process_buttons
    self.engagement.process_buttons = self._process_buttons
    self._epas_hands = 0
    self._epas_rejecting = False
    self._epas_fault = False
    self._coop = preap_cooperative_steering(CP)
    self.coop_steering_valid = False
    self._coop_pull_blocked = self._coop
    if self._coop:
      self._coop_last_batch_ns = 0
      self._coop_hands_limit = min(2, self._hands_on_disengage_level())
      self._coop_epas = _SteeringSensor()
      self._coop_wheel = _SteeringSensor()
    self._pull_inhibit = False
    self._pull_inhibit_clear_ns: int | None = None

  def update_button_enable(self, buttonEvents):
    return False

  def _pause_effective(self) -> bool:
    return not self._coop and bool(int(getattr(self.CP_SP, "flags", 0) or 0) & int(TeslaFlagsSP.PREAP_HANDS_ON_PAUSE))

  def _update_coop_guard(self, cp: CANParser) -> None:
    # An empty CAN update leaves the parser clock frozen. Do not authorize
    # steering from that snapshot or from a clock regression.
    now = cp._last_update_nanos
    valid = now > self._coop_last_batch_ns
    if self.coop_steering_valid:
      # A late CAN batch cannot retroactively bridge a feedback outage.
      valid &= self._coop_epas.fresh(now) and self._coop_wheel.fresh(now)
    self._coop_last_batch_ns = max(now, self._coop_last_batch_ns)

    # Consume every sample, including same-timestamp frames. A later healthy
    # frame may restore sensor health, but cannot undo a takeover this tick.
    epas = cp.vl_all["EPAS_sysStatus"]
    for stamp, counter, torque, hands, status, error, fault, angle in zip(
      cp.ts_nanos_all["EPAS_sysStatus"]["EPAS_sysStatusCounter"], epas["EPAS_sysStatusCounter"],
      epas["EPAS_torsionBarTorque"], epas["EPAS_handsOnLevel"], epas["EPAS_eacStatus"], epas["EPAS_eacErrorCode"],
      epas["EPAS_steeringFault"], epas["EPAS_internalSAS"], strict=True,
    ):
      # Raw torque 0, 4094 and 4095 all lie outside the open ±3 Nm interval.
      safe = (-3.0 < torque < 3.0 and hands < self._coop_hands_limit and not fault and -819.200012 <= angle <= 819
              and status in (0, 1, 2) and not (status == 0 and error in (3, 6, 7, 8, 9, 11)))
      self._coop_epas.observe(stamp, counter, safe)
      valid &= self._coop_epas.fresh(now)

    wheel = cp.vl_all["STW_ANGLHP_STAT"]
    rapid = abs(cp.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]) >= _COOP_MAIN_RATE_LIMIT
    for stamp, counter, rate, angle, status in zip(
      cp.ts_nanos_all["STW_ANGLHP_STAT"]["MC_STW_ANGLHP_STAT"], wheel["MC_STW_ANGLHP_STAT"],
      wheel["StW_AnglHP_Spd"], wheel["StW_AnglHP"], wheel["StW_AnglHP_Sens_Stat"], strict=True,
    ):
      # Raw 0x3fff is SNA for both high-precision signals.
      safe = status == 0 and -4096 <= rate < 4095.5 and -819.2 <= angle <= 819
      self._coop_wheel.observe(stamp, counter, safe)
      valid &= self._coop_wheel.fresh(now)
      rapid |= abs(rate) >= _COOP_MAIN_RATE_LIMIT

    self.coop_steering_valid = valid and self._coop_epas.fresh(now) and self._coop_wheel.fresh(now)
    # Rapid steering blocks new pulls only; it is not itself a takeover.
    self._coop_pull_blocked = not self.coop_steering_valid or rapid

  def _hands_on_disengage_level(self) -> int:
    safety_param = 0
    configs = getattr(self.CP, "safetyConfigs", None)
    if configs:
      safety_param = int(configs[0].safetyParam)
    return get_hands_on_disengage_level(safety_param)

  def _hands_on_pause_gate(self) -> bool:
    return (
      self._pause_effective()
      and self._epas_hands >= self._hands_on_disengage_level()
      and not self._epas_rejecting
      and not self._epas_fault
    )

  def _reset_pull_inhibit(self) -> None:
    self._pull_inhibit = False
    self._pull_inhibit_clear_ns = None

  def _update_pull_inhibit(self, curr_time_ms: int, stalk_sample_ns: int | None) -> None:
    if not self._pause_effective() or self._epas_rejecting or self._epas_fault:
      self._reset_pull_inhibit()
      return

    hands_on = self._epas_hands >= self._hands_on_disengage_level()
    if hands_on or (stalk_sample_ns is not None and self._batch_hands_on):
      self._pull_inhibit = True
      self._pull_inhibit_clear_ns = None

    if hands_on or not self._pull_inhibit:
      return

    # Start at the update that observed clear, even if it also contained
    # hands-on. A lever sampled before expiry stays blocked on late delivery.
    if self._pull_inhibit_clear_ns is None:
      self._pull_inhibit_clear_ns = curr_time_ms * 1_000_000 if stalk_sample_ns is None else self._pedal_update_ns
      return

    sample_ns = curr_time_ms * 1_000_000 if stalk_sample_ns is None else stalk_sample_ns
    if sample_ns - self._pull_inhibit_clear_ns >= PREAP_HANDS_ON_RESUME_MS * 1_000_000:
      self._reset_pull_inhibit()

  def _process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                       v_ego, speed_units, use_pedal, pedal_long_allowed,
                       long_control_allowed, real_brake_pressed, di_cruise_state="OFF", *,
                       pedal_input_valid=True, stalk_sample_ns=None):
    self._update_pull_inhibit(curr_time_ms, stalk_sample_ns)
    if use_pedal and self.pedal_gesture_blocked:
      # Keep the lateral edge for the host's no-entry alert, never a pending
      # pedal gesture that can complete after the lockout ends.
      long_control_allowed = False
    rising_main = (
      cruise_buttons == CruiseButtons.MAIN
      and prev_cruise_buttons != CruiseButtons.MAIN
    )
    # Panda rejects lever==2 while inhibited, including the 1s resume hold.
    # Swallow the host edge, drop stale pending/double-pull state, and leave
    # an already-active pedal target alone. Held MAIN must not become an
    # edge when the hold expires.
    if self._coop_pull_blocked or self._pull_inhibit or self._hands_on_pause_gate():
      if rising_main:
        # Suppressing MAIN on the host does not stop the DI seeing the pull.
        if self._coop and not self.CP.openpilotLongitudinalControl and not self.engagement.enableLongControl:
          self.preap_cc_abort_needed = True
        cruise_buttons = prev_cruise_buttons
      self.engagement.cancel_pending_pull()
      pedal_input_valid = False
    elif use_pedal and self._coalesced_main:
      self.engagement.drop_pedal_longitudinal()
    return self._orig_process_buttons(
      cruise_buttons, prev_cruise_buttons, curr_time_ms, v_ego, speed_units, use_pedal, pedal_long_allowed,
      long_control_allowed, real_brake_pressed, di_cruise_state, pedal_input_valid=pedal_input_valid, stalk_sample_ns=stalk_sample_ns)

  def _handle_steering_disengage(self, steering_disengage):
    if self._epas_rejecting or self._epas_fault:
      self._reset_pull_inhibit()
      if steering_disengage:
        self.engagement.prev_steering_disengage = False
      self._orig_handle_steering_disengage(steering_disengage)
      return

    if self._hands_on_pause_gate():
      if steering_disengage and not self.engagement.prev_steering_disengage:
        # Pause lateral only. Keep already-active healthy pedal cruise.
        self.engagement.cancel_pending_pull()
      self.engagement.prev_steering_disengage = steering_disengage
      return
    if not self._pause_effective():
      self._reset_pull_inhibit()
    self._orig_handle_steering_disengage(steering_disengage)

  def _revoke_unadmitted_held_hands(self, ret: structs.CarState) -> None:
    self.engagement.cruiseEnabled = False
    self.engagement.enableLongControl = False
    self.engagement.enableJustCC = False
    self.engagement.preap_cc_cancel_needed = False
    self.engagement.preap_cc_engage_needed = False
    self.engagement.cancel_pending_pull()
    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    ret.cruiseState.enabled = False
    ret.enableLongControl = False

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_chassis = can_parsers[Bus.chassis]
    epas = cp_chassis.vl["EPAS_sysStatus"]
    if self._coop:
      self._update_coop_guard(cp_chassis)
    self._epas_hands = int(epas["EPAS_handsOnLevel"])
    eac_status = self.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas["EPAS_eacStatus"]), None)
    eac_error = self.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas["EPAS_eacErrorCode"]), None)
    self._epas_fault = eac_status == "EAC_FAULT"
    self._epas_rejecting = eac_status == "EAC_INHIBITED" and eac_error in (
      "EAC_ERROR_HIGH_ANGLE_REQ", "EAC_ERROR_HIGH_ANGLE_RATE_REQ",
      "EAC_ERROR_HIGH_ANGLE_SAFETY", "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY",
    )
    cruise_before = bool(self.engagement.cruiseEnabled)
    structs.CarState = _DeprecatedCarStateForwarder
    try:
      ret = update_preap(self, can_parsers, coop_disengage=self._coop and not self.coop_steering_valid)
    finally:
      structs.CarState = _REAL_CAR_STATE
    if isinstance(ret, _DeprecatedCarStateForwarder):
      ret = ret.unwrap()
    # Latch until apply: process_buttons clears its one-frame intents and
    # controls may not run on the same tick as the takeover.
    if self._coop and not self.CP.openpilotLongitudinalControl and cruise_before and ret.steeringDisengage:
      self.preap_cc_abort_needed = True
    unadmitted_held = (not cruise_before) and self._hands_on_pause_gate()
    if unadmitted_held:
      self._revoke_unadmitted_held_hands(ret)
    if self._hands_on_pause_gate():
      # Match panda: hands-only pause is not a host steeringDisengage.
      ret.steeringDisengage = False
    ret.brakePressed = bool(self.real_brake_pressed)
    ret.handsOnLevel = int(self.hands_on_level)
    ret_sp = structs.CarStateSP()
    ret_sp.speedLimit = _tesla_map_speed_ms(can_parsers[Bus.chassis])
    self._publish_mads_intent(ret_sp, ret)
    return ret, ret_sp

  def _fresh_driver_set_cruise(self, ret: "structs.CarState | None") -> bool:
    if ret is None:
      return False
    for be in getattr(ret, "buttonEvents", None) or []:
      if bool(getattr(be, "pressed", False)) and be.type == ButtonType.setCruise:
        return True
    return False

  def _publish_mads_intent(self, ret_sp: structs.CarStateSP, ret: "structs.CarState | None" = None) -> None:
    Lateral = structs.CarStateSP.PreapLateralIntent
    Longitudinal = structs.CarStateSP.PreapLongitudinalIntent

    cruise = bool(self.engagement.cruiseEnabled)
    enable_long = bool(self.engagement.enableLongControl)
    level = self._hands_on_disengage_level()
    healthy = (
      self._epas_hands < level
      and not self._epas_rejecting
      and not self._epas_fault
    )
    fresh_set_cruise = self._fresh_driver_set_cruise(ret)

    if cruise and not self._prev_cruise_enabled:
      if self._pause_effective() and self._epas_hands >= level:
        lateral = None
      else:
        lateral = Lateral.mainCruiseRequest
    elif not cruise and self._prev_cruise_enabled:
      lateral = Lateral.forceDisable
    elif cruise and fresh_set_cruise and healthy:
      lateral = Lateral.mainCruiseRequest
    else:
      lateral = None

    if enable_long and not self._prev_enable_long:
      longitudinal = Longitudinal.enable
    elif not enable_long and self._prev_enable_long:
      longitudinal = Longitudinal.disable
    else:
      longitudinal = None

    if lateral is not None or longitudinal is not None:
      # New sequence identity per emission. Long-only does not keep a stale
      # mainCruiseRequest that would re-enable MADS after host disable.
      self._intent_sequence = (self._intent_sequence + 1) & 0xFFFFFFFF
      self._latched_lateral = lateral if lateral is not None else Lateral.none
      self._latched_longitudinal = longitudinal if longitudinal is not None else Longitudinal.none

    ret_sp.preapLateralIntent = self._latched_lateral
    ret_sp.preapLongitudinalIntent = self._latched_longitudinal
    ret_sp.preapIntentSequence = self._intent_sequence
    ret_sp.preapIntentEpoch = self._intent_epoch

    self._prev_cruise_enabled = cruise
    self._prev_enable_long = enable_long

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return get_preap_can_parsers(CP, extra_chassis_messages=(
      ("UI_gpsVehicleSpeed", math.nan),
      ("UI_driverAssistMapData", math.nan),
    ))
