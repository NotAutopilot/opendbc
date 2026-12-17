import math

from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


DEADZONE_NM = 0.5
FULL_YIELD_NM = 2.0
MAX_YIELD_DEG = 2.0
MAX_VM_FRACTION = 0.10


class CooperativeSteering:
  """Yield toward the measured wheel at 50 Hz. The caller owns takeover and final angle limits."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._offset = 0.0
    self._nudge = 0

  def update(self, baseline: float, measured: float, torque: float, speed: float, lane: int, VM: VehicleModel) -> float:
    """Angles in degrees and torque in Nm are left-positive; lane is +1 left, -1 right or 0 inactive."""
    if (not math.isfinite(baseline) or not math.isfinite(measured) or not math.isfinite(torque)
        or not math.isfinite(speed) or speed < 1.0 or lane not in (-1, 0, 1)):
      self.reset()
      return baseline if math.isfinite(baseline) else measured

    # A held nudge is not a new correction when the automated lane change finishes.
    nudge = lane or self._nudge
    self._nudge = nudge if nudge * torque > DEADZONE_NM else 0

    gap = measured - baseline
    direction = math.copysign(1.0, gap)
    opposition = direction * torque
    previous = max(0.0, direction * self._offset)
    if (self._nudge or lane * gap > 0.0 or gap == 0.0 or opposition < -DEADZONE_NM
        or (opposition <= DEADZONE_NM and previous == 0.0)):
      self._offset = 0.0
      return baseline

    vm_limit = get_max_angle_vm(speed, VM, CarControllerParams)
    if not math.isfinite(vm_limit) or vm_limit <= 0.0:
      self.reset()
      return baseline

    # Limit stored displacement too: a shrinking gap or speed envelope must not leave windup.
    cap = min(MAX_YIELD_DEG, MAX_VM_FRACTION * vm_limit, abs(gap))
    fraction = min(1.0, max(0.0, opposition - DEADZONE_NM) / (FULL_YIELD_NM - DEADZONE_NM))
    target = cap * fraction
    # Full travel takes 200 ms to yield and 400 ms to return, unless the envelope closes sooner.
    amount = min(cap, previous + cap / 10, max(target, previous - cap / 20))
    self._offset = direction * amount
    return measured if amount == abs(gap) else baseline + self._offset
