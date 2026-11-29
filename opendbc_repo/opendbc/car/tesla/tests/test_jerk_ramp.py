"""Jerk ramp after the accelerator (lukasloetkolben, commaai/opendbc#3249).

Both jerk limits are 0 while the pedal is down or the Tesla reports OVERRIDE, then come back to full over
JERK_RAMP_TIME. Nothing changes before the first press.
"""
import pytest

from opendbc.car import DT_CTRL
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams

STEP = DT_CTRL * 4  # the long command goes out every 4th control frame


class Capture:
  def make_can_msg(self, name, bus, values):
    return dict(values)


def command(codec, *, gas=False, override=False, accel=0.5):
  return codec.create_longitudinal_command(4, accel, 0, 20., True, gas_pressed=gas, cruise_override=override)


def test_full_jerk_until_the_first_press():
  codec = TeslaCAN(None, Capture())
  for _ in range(50):
    values = command(codec)
    assert values['DAS_jerkMax'] == CarControllerParams.JERK_LIMIT_MAX
    assert values['DAS_jerkMin'] == -CarControllerParams.JERK_LIMIT_MAX


@pytest.mark.parametrize('held', [dict(gas=True), dict(override=True), dict(gas=True, override=True)])
def test_both_limits_held_at_zero_then_back_over_a_second(held):
  codec = TeslaCAN(None, Capture())
  for _ in range(10):
    values = command(codec, **held)
    assert values['DAS_jerkMax'] == 0. and values['DAS_jerkMin'] == 0.
  seen = [command(codec) for _ in range(round(2 / STEP))]
  assert seen[0]['DAS_jerkMax'] == pytest.approx(CarControllerParams.JERK_LIMIT_MAX * STEP / CarControllerParams.JERK_RAMP_TIME)
  assert all(v['DAS_jerkMin'] == -v['DAS_jerkMax'] for v in seen), 'braking and acceleration ramp together'
  maxes = [v['DAS_jerkMax'] for v in seen]
  assert all(b >= a for a, b in zip(maxes, maxes[1:], strict=False))
  assert maxes[round(CarControllerParams.JERK_RAMP_TIME / STEP) - 1] == pytest.approx(CarControllerParams.JERK_LIMIT_MAX)
  assert maxes[-1] == CarControllerParams.JERK_LIMIT_MAX


def test_a_new_press_starts_the_ramp_again():
  codec = TeslaCAN(None, Capture())
  command(codec, gas=True)
  for _ in range(10):
    command(codec)
  assert 0. < codec.since_release < CarControllerParams.JERK_RAMP_TIME
  assert command(codec, gas=True)['DAS_jerkMax'] == 0.


def test_the_rest_of_the_command_is_unchanged():
  codec = TeslaCAN(None, Capture())
  plain = command(codec, accel=-0.4)
  ramped = command(codec, gas=True, accel=-0.4)
  keep = lambda v: {k: x for k, x in v.items() if k not in ('DAS_jerkMax', 'DAS_jerkMin')}  # noqa: E731
  assert keep(plain) == keep(ramped)
