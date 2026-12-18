import math

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.preap.coop_steering import CooperativeSteering
from opendbc.car.tesla.values import CAR, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel


@pytest.fixture(scope="module")
def vm() -> VehicleModel:
  return VehicleModel(interfaces[CAR.TESLA_MODEL_S_PREAP].get_non_essential_params(CAR.TESLA_MODEL_S_PREAP))


class Driver:
  def __init__(self, vm, speed=10.0, wheel=0.0):
    self.vm = vm
    self.coop = CooperativeSteering()
    self.state = structs.CarState(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=wheel)
    self.angle = 0.0

  def tick(self, torque, request=0.0, lane=0):
    self.state.steeringTorque = torque
    self.angle = self.coop.update(request, self.angle, self.state, lane, self.vm)
    return self.angle


def test_entry_ramps_upstream_before_blending_opposing_torque(vm):
  assisted, neutral = Driver(vm, 4.0, -100), Driver(vm, 4.0, -100)
  # The upstream request is far outside the first allowed step. Subtracting
  # the offset before ramping would produce identical packets for both inputs.
  assert assisted.tick(-1.5, 30) == pytest.approx(-100.12)
  assert neutral.tick(0, 30) == pytest.approx(-99.88)
  for _ in range(15):
    assert assisted.tick(-1.5, 30) < neutral.tick(0, 30)
    assert assisted.angle - assisted.coop.applied_offset == pytest.approx(neutral.angle)


@pytest.mark.parametrize('speed', [0.0, 5.0, 12.0, 30.0])
def test_torque_moves_past_wheel_and_respects_speed_limits(vm, speed):
  left, right = Driver(vm, speed), Driver(vm, speed)
  max_step = min(5.0, get_max_angle_delta_vm(max(speed, 1.0), vm, CarControllerParams))
  max_angle = min(360.0, get_max_angle_vm(max(speed, 1.0), vm, CarControllerParams))
  for _ in range(100):
    prev = left.angle
    angle = left.tick(2.5)
    assert right.tick(-2.5) == pytest.approx(-angle)
    assert 0 <= angle - prev <= max_step + 1e-6
    assert angle <= min(max_angle, 20.0)
  expected = math.degrees(vm.get_steer_from_curvature(2 / max(1, speed)**2, speed, 0))
  assert angle == pytest.approx(min(expected, 20.0), abs=0.005)
  assert angle > 2.0
  assert left.tick(0.0) < angle
  for _ in range(550):
    prev = left.angle
    assert 0.0 <= left.tick(0.0) <= prev
  assert left.angle < 0.02


def test_torque_target_stops_growing_at_full_effort_and_reverses(vm):
  driver = Driver(vm, 20)
  for torque in (-0.5, 0, 0.5):
    assert driver.tick(torque) == 0.0
  assert 0 < driver.tick(0.501) < 0.01
  gain = math.degrees(vm.get_steer_from_curvature(2 / 20**2, 20, 0)) / 2
  for torque in (1.5, 2.5, 2.99, -2.5):
    for _ in range(160):
      driver.tick(torque)
    assert driver.angle == pytest.approx(gain * math.copysign(min(abs(torque) - 0.5, 2), torque), abs=0.001)


def test_same_direction_model_motion_is_not_added_twice(vm):
  driver = Driver(vm, 5)
  for _ in range(50):
    driver.tick(0)
  assert driver.tick(1.5, 2) == pytest.approx(2.5)
  assert driver.coop.applied_offset == pytest.approx(0.5)


@pytest.mark.parametrize('sign', [-1, 1])
def test_opposing_input_is_not_hidden_behind_the_measured_wheel_clip(vm, sign):
  driver = Driver(vm, 3)
  for _ in range(70):
    driver.tick(0, 120 * sign)
  assert driver.angle * sign == 20.0
  assert driver.tick(-1.5 * sign, 120 * sign) * sign == pytest.approx(17.5)
  # As the wheel catches up to the model, the earlier correction must not
  # grow out of a previously unreachable part of the model request.
  for _ in range(20):
    driver.state.steeringAngleDeg += 3 * sign
    driver.tick(0, 120 * sign)
    assert abs(driver.coop.applied_offset) <= 2.5 + 1e-5


def test_measured_wheel_clip_does_not_store_unreachable_assistance(vm):
  driver = Driver(vm, 3)
  for _ in range(150):
    driver.tick(2.5)
  assert driver.angle == 20.0
  driver.state.steeringAngleDeg = 20.0
  assert 0 < driver.tick(0.0) < 20.0
  driver.coop.reset()
  driver.state.steeringAngleDeg = -10.0
  assert driver.tick(0.0, -10.0) == -10.0
  assert driver.coop.applied_offset == 0.0


@pytest.mark.parametrize('lane', [-1, 1])
def test_lane_change_suppresses_held_nudge_but_preserves_countersteering(vm, lane):
  driver = Driver(vm)
  for _ in range(20):
    assert driver.tick(lane, lane=lane) == 0.0
  assert driver.tick(lane) == 0.0
  assert driver.tick(0.0) == 0.0
  assert lane * driver.tick(lane) > 0.0
  for _ in range(20):
    driver.tick(lane, lane=lane)
  assert driver.angle == 0.0
  assert lane * driver.tick(-lane, lane=lane) < 0.0
  driver.coop.reset()
  assert driver.tick(lane) * lane > 0.0
