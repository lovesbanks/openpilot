"""K9(12-24) 빠를 때만 미리 넣는 핸들 힘 줄이기(K9LatAccelHigh). 실제 LatControlTorque로 확인."""
from types import SimpleNamespace as N

import openpilot.selfdrive.controls.lib.latcontrol_torque as lt


def test_factor_blends_with_speed():
  f = lt.k9_ff_factor
  assert f(5.0, 1.9, 2.5) == 1.9 and f(25.0, 1.9, 2.5) == 2.5 and abs(f(12.5, 1.9, 2.5) - 2.2) < 1e-6
  assert f(25.0, 1.9, 0.0) == 1.9 and f(25.0, 1.9, 1.5) == 1.9 and f(25.0, 1.9, 9.0) == 1.9


def _run(high, v, curv, roll=0.0, custom=1):
  vals = {"LateralTorqueCustom": custom, "LateralTorqueAccelFactor": 1900, "LateralTorqueFriction": 50, "LateralTorqueKpV": 140,
          "LateralTorqueKiV": 20, "LateralTorqueKf": 85, "LateralTorqueKd": 0, "K9LatAccelHigh": high}

  class P:
    def get_int(self, k):
      return int(vals.get(k, 0))

    def get_float(self, k):
      return float(vals.get(k, 0))

    def get(self, k):
      return None
  old, lt.Params = lt.Params, P
  try:
    tq = N(kp=1.0, ki=0.1, kf=1.0, friction=0.1, latAccelFactor=2.3, latAccelOffset=0.0, useSteeringAngle=True, steeringAngleDeadzoneDeg=0.0)
    tq.as_builder = lambda: tq
    CP = N(lateralTuning=N(torque=tq), steerLimitTimer=0.4, minSteerSpeed=0.0)
    CI = N(torque_from_lateral_accel=lambda: (lambda i, p, err, dz, friction_compensation, gravity_adjusted:
                                              i[0] / p.latAccelFactor + (max(-1, min(1, err / .3)) * p.friction if friction_compensation else 0.0)),
           use_nnff=False, use_nnff_lite=False)
    c = lt.LatControlTorque(CP, CI)
    # 차가 목표대로 돌고 있는 상태: 보정 0, 미리 넣는 힘만 남음
    VM = N(get_steer_from_curvature=lambda k, v, r: 0.0, calc_curvature=lambda a, v, r: -curv if a else 0.0)
    CS = N(steeringAngleDeg=10.0, steeringRateDeg=0.0, vEgo=v, aEgo=0.0, steeringPressed=False)
    for _ in range(20):
      out, _, log = c.update(True, CS, VM, N(roll=roll, angleOffsetDeg=0.0), False, curv, N(angularVelocity=[], orientationNED=[]), False)
    return log
  finally:
    lt.Params = old


def test_only_feedforward_changes_and_only_when_fast():
  a, b = _run(0, 25.0, 0.0016), _run(2500, 25.0, 0.0016)          # 시속 90, 옆힘 1.0
  assert abs(a.f - .85 / 1.9) < 1e-3 and abs(b.f - .85 / 2.5) < 1e-3
  assert abs(a.p - b.p) < 1e-9
  assert abs(_run(2500, 7.0, 0.02).f - _run(0, 7.0, 0.02).f) < 1e-9  # 느릴 때는 그대로
  assert abs(_run(2500, 25.0, -0.0016).f + b.f) < 1e-6            # 좌우 같음
  assert abs(_run(2500, 25.0, 0.0016, custom=0).f - _run(0, 25.0, 0.0016, custom=0).f) < 1e-9   # 직접 값을 안 쓰면 그대로
