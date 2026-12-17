import math

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.tesla.preap.coop_steering import CooperativeSteering
from opendbc.car.tesla.values import CAR, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


@pytest.fixture(scope="module")
def vm() -> VehicleModel:
  return VehicleModel(interfaces[CAR.TESLA_MODEL_S_PREAP].get_non_essential_params(CAR.TESLA_MODEL_S_PREAP))


def test_yield_is_symmetric_and_returns_monotonically_after_a_long_hold(vm):
  left, right = CooperativeSteering(), CooperativeSteering()
  previous = 0.0
  for torque in [2.5] * 150 + [0.0] * 25:
    angle = left.update(0.0, 5.0, torque, 10.0, 0, vm)
    assert right.update(0.0, -5.0, -torque, 10.0, 0, vm) == -angle
    if torque:
      assert previous <= angle <= 2.0
      assert angle - previous <= 0.21
    else:
      assert 0.0 <= angle <= previous
      assert previous - angle <= 0.11
    previous = angle
    if torque == 0.0 and angle == 0.0:
      break
  assert previous == 0.0


def test_deadzone_and_progressive_yield_use_relative_correction_not_absolute_angle(vm):
  coop = CooperativeSteering()
  # Both angles are left of center, but the commanded correction is to the right.
  for torque in (-2.0, -0.5, 0.0, 0.5):
    assert coop.update(3.0, 8.0, torque, 10.0, 0, vm) == 3.0
  assert 3.0 < coop.update(3.0, 8.0, 0.501, 10.0, 0, vm) < 3.01
  angles = []
  for torque in (0.75, 1.25, 2.0, 2.99):
    for _ in range(15):
      angle = coop.update(3.0, 8.0, torque, 10.0, 0, vm)
    angles.append(angle)
  assert 3.0 < angles[0] < angles[1] < angles[2] == angles[3] == 5.0


def test_speed_and_wheel_caps_apply_immediately_without_windup(vm):
  coop = CooperativeSteering()
  for _ in range(20):
    angle = coop.update(0.0, 5.0, 2.5, 10.0, 0, vm)
  assert angle == 2.0
  highway_cap = 0.1 * get_max_angle_vm(35.0, vm, CarControllerParams)
  assert 0.0 < highway_cap < angle
  assert coop.update(0.0, 5.0, 2.5, 35.0, 0, vm) == pytest.approx(highway_cap)
  assert coop.update(-1.0, -0.9, 2.5, 35.0, 0, vm) == -0.9
  assert 0.0 <= coop.update(0.0, 5.0, 0.0, 10.0, 0, vm) < 0.11


def test_reversal_and_zero_gap_drop_the_old_offset(vm):
  coop = CooperativeSteering()
  first = coop.update(0.0, 5.0, 2.0, 10.0, 0, vm)
  assert coop.update(0.0, 5.0, 2.0, 10.0, 0, vm) > first > 0.0
  assert coop.update(0.0, -5.0, -2.0, 10.0, 0, vm) == -first
  assert coop.update(0.0, -5.0, 1.0, 10.0, 0, vm) == 0.0
  assert coop.update(0.0, -5.0, 0.0, 10.0, 0, vm) == 0.0
  assert coop.update(0.0, 5.0, 2.0, 10.0, 0, vm) == first
  assert coop.update(1.0, 1.0, 2.0, 10.0, 0, vm) == 1.0
  assert coop.update(0.0, 5.0, 0.0, 10.0, 0, vm) == 0.0


@pytest.mark.parametrize("lane", [-1, 1])
def test_lane_change_suppresses_held_nudge_but_preserves_countersteering(vm, lane):
  coop = CooperativeSteering()
  for _ in range(10):
    assert lane * coop.update(0.0, 5.0 * lane, lane, 10.0, 0, vm) > 0.0
  assert coop.update(0.0, 5.0 * lane, lane, 10.0, lane, vm) == 0.0
  assert coop.update(0.0, 5.0 * lane, lane, 10.0, 0, vm) == 0.0
  assert coop.update(0.0, 5.0 * lane, 0.0, 10.0, 0, vm) == 0.0
  assert lane * coop.update(0.0, 5.0 * lane, lane, 10.0, 0, vm) > 0.0
  assert coop.update(0.0, 5.0 * lane, 0.0, 10.0, lane, vm) == 0.0
  assert 0.0 < lane * coop.update(3.0 * lane, 0.0, -lane, 10.0, lane, vm) < 3.0


@pytest.mark.parametrize("sample", [
  (0.0, 5.0, 2.0, 0.0, 0), (0.0, 5.0, 2.0, -1.0, 0), (0.0, 5.0, 2.0, math.inf, 0),
  (0.0, 5.0, math.nan, 10.0, 0), (0.0, math.inf, 2.0, 10.0, 0), (math.nan, 0.0, 2.0, 10.0, 0),
  (0.0, 5.0, 2.0, 10.0, 2),
])
def test_stop_or_invalid_sample_clears_yield(vm, sample):
  coop = CooperativeSteering()
  for _ in range(5):
    assert coop.update(0.0, 5.0, 2.0, 10.0, 0, vm) > 0.0
  assert coop.update(*sample, vm) == 0.0
  assert coop.update(0.0, 5.0, 0.0, 10.0, 0, vm) == 0.0


def test_reset_clears_both_yield_and_lane_suppression(vm):
  coop = CooperativeSteering()
  assert coop.update(0.0, 5.0, 2.0, 10.0, 0, vm) > 0.0
  coop.reset()
  assert coop.update(0.0, 5.0, 0.0, 10.0, 0, vm) == 0.0
  assert coop.update(0.0, 5.0, 2.0, 10.0, 1, vm) == 0.0
  coop.reset()
  assert coop.update(0.0, 5.0, 2.0, 10.0, 0, vm) > 0.0
