import math
import numpy as np
from openpilot.cereal import log
from opendbc.car.vehicle_model import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.volkswagen.values import VolkswagenFlags


def is_volkswagen_meb(CP) -> bool:
  # VW MEB(ID.4/ID.5) 판별 단일 소스. 플랫폼 플래그 기반이라 향후 다른 VW angle 제어
  # 차종이 추가되어도 MEB 전용 경로(곡률 폐루프, 리드선택, FCW 게이트)가 오활성되지 않음.
  return CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB)
import numpy as np

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MAX_VEL_ERR = 5.0  # m/s

# EU guidelines
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2
MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED = 4.5  # m/s^2

def apply_deadzone(error, deadzone):
  if error > deadzone:
    error -= deadzone
  elif error < - deadzone:
    error += deadzone
  else:
    error = 0.
  return error

def get_lag_adjusted_curvature(CP, v_ego, psis, curvatures, steer_actuator_delay, distances):
  if len(psis) != CONTROL_N:
    psis = [0.0]*CONTROL_N
    curvatures = [0.0]*CONTROL_N
    distances = [0.0] * CONTROL_N
  v_ego = max(MIN_SPEED, v_ego)

  # TODO this needs more thought, use .2s extra for now to estimate other delays
  delay = max(0.01, steer_actuator_delay)

  # MPC can plan to turn the wheel and turn back before t_delay. This means
  # in high delay cases some corrections never even get commanded. So just use
  # psi to calculate a simple linearization of desired curvature
  current_curvature_desired = curvatures[0]
  delayed_curvature_desired = np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], curvatures)
  future_curvature_desired = np.interp(1.2, ModelConstants.T_IDXS[:CONTROL_N], curvatures)

  psi = np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], psis)

  distance = max(np.interp(delay, ModelConstants.T_IDXS[:CONTROL_N], distances), 0.001)
  #average_curvature_desired = psi / (v_ego * delay)

  # curve -> straight or reverse curve
  if v_ego > 5 and abs(current_curvature_desired) > 0.002 and \
     (abs(future_curvature_desired) < 0.001 or np.sign(current_curvature_desired) != np.sign(future_curvature_desired)):
    psis_damping = 0.2
  else:
    psis_damping = 1.0
  #psi *= psis_damping


  average_curvature_desired = psi / distance
  desired_curvature = 2 * average_curvature_desired - current_curvature_desired

  # This is the "desired rate of the setpoint" not an actual desired rate
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego**2) # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  safe_desired_curvature = np.clip(desired_curvature,
                                current_curvature_desired - max_curvature_rate * DT_MDL,
                                current_curvature_desired + max_curvature_rate * DT_MDL)
  return safe_desired_curvature

def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val


# Laneless curvature smoothing: keep the baseline 0.10 s above 30 km/h and during real turns,
# while adding gentle low-speed damping on straight/mild-curvature driving below 30 km/h where
# 1/v^2 amplifies Jetson/big-model action noise into visible left-right steering wobble.
LANELESS_CURVATURE_SMOOTH_TAU = 0.10
LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU = 0.16
LANELESS_LOW_SPEED_SMOOTH_BP_MS = (3.0, 30.0 / 3.6)  # ~11..30 km/h
LANELESS_LOW_SPEED_CURV_BP = (0.006, 0.015)          # 1/m (R ~ 167..67 m): full damping straight, 0 on turns


def laneless_curvature_smooth_tau(v_ego: float, target_curvature: float, prev_curvature: float) -> float:
  speed_weight = float(np.interp(v_ego, LANELESS_LOW_SPEED_SMOOTH_BP_MS, [1.0, 0.0]))
  if speed_weight <= 0.0:
    return LANELESS_CURVATURE_SMOOTH_TAU
  curv_mag = max(abs(float(target_curvature)), abs(float(prev_curvature)))
  straight_weight = float(np.interp(curv_mag, LANELESS_LOW_SPEED_CURV_BP, [1.0, 0.0]))
  return LANELESS_CURVATURE_SMOOTH_TAU + LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU * speed_weight * straight_weight

def clip_curvature(v_ego, prev_curvature, new_curvature, roll,
                   max_lat_accel_low=MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED,
                   max_lat_accel_high=MAX_LATERAL_ACCEL_NO_ROLL,
                   max_lat_jerk=MAX_LATERAL_JERK):
  # This function respects ISO lateral jerk and acceleration limits + a max curvature
  v_ego = max(v_ego, MIN_SPEED)
  max_curvature_rate = max_lat_jerk / (v_ego ** 2)  # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  new_curvature = np.clip(new_curvature,
                          prev_curvature - max_curvature_rate * DT_CTRL,
                          prev_curvature + max_curvature_rate * DT_CTRL)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  # Avoid an abrupt authority drop at 100 km/h. Gradually transition from
  # the low-speed allowance to the high-speed EU-guideline limit.
  max_lateral_accel_no_roll = float(np.interp(
    v_ego,
    [80 / 3.6, 120 / 3.6],
    [max_lat_accel_low, max_lat_accel_high],
  ))
  max_lat_accel = max_lateral_accel_no_roll + roll_compensation
  min_lat_accel = -max_lateral_accel_no_roll + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL, vEgoStopping=0.05):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
    v_target_1sec = np.interp(action_t + 1.0, t_idxs, speeds)
    v_max = np.max(speeds)
  else:
    v_now = 0.0
    a_now = 0.0
    v_target = 0.0
    v_target_1sec = 0.0
    a_target = 0.0
    v_max = 0.0
  should_stop = (v_target < vEgoStopping and
                 v_target_1sec < vEgoStopping)
  return a_target, should_stop, v_now, v_max #v_target #v_now

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)


# ---- K9(12-22): ssikssik/openpilot carrot-ssikssik(MIT)에서 가져온 조향 도우미. 기본값이면 원래 동작과 같음 ----
K9_LAT_LIMIT_RANGE = ((0.5, 6.0), (0.5, 4.0), (0.5, 10.0))   # 저속 옆가속, 고속 옆가속, 저크의 허용 범위(m/s², m/s³)


def read_lat_accel_limits(params):
  """clip_curvature에 쓸 한도(저속 옆가속, 고속 옆가속, 저크). 설정 단위는 0.1. 읽지 못하거나 이상한 값이면 원래 상수."""
  base = (MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED, MAX_LATERAL_ACCEL_NO_ROLL, MAX_LATERAL_JERK)
  out = []
  for key, default, (lo, hi) in zip(("LatAccelMaxLow", "LatAccelMaxHigh", "LatJerkMax"), base, K9_LAT_LIMIT_RANGE):
    try:
      value = float(params.get_int(key)) * 0.1
    except Exception:
      value = default
    if not math.isfinite(value) or value <= 0.0:
      value = default
    out.append(float(min(max(value, lo), hi)))
  return tuple(out)


ENTRY_LEAD_RATE_TAU = 0.15       # 초, 곡률 변화율을 고르게 하는 시간
ENTRY_LEAD_MAX_FRACTION = 0.35   # 더하는 양의 한도: 현재 목표 곡률의 35%
ENTRY_LEAD_MAX_CURVATURE = 0.01  # 1/m, 절대 한도
ENTRY_LEAD_SPEED_BP = (8.0, 12.0)  # m/s, 이 사이에서 0 → 100%
ENTRY_LEAD_MAX_SECONDS = 0.5
ENTRY_LEAD_PARAM_PERIOD = 50


class EntryLeadCorrector:
  """커브에 들어갈 때(목표 곡률이 커지는 동안)만 조금 미리 꺾는 양(곡률)을 돌려준다. LatEntryLead: 0.01초 단위, 0이면 끔(기본).
  일정한 커브·빠져나오는 구간은 0. 조향 제어기에 넘기는 값에만 더하고 목표 곡률 자체(기록·한도)는 바꾸지 않는다."""

  def __init__(self, params, dt=DT_CTRL):
    self.params = params
    self.dt = dt
    self.lead_time = 0.0
    self._frame = 0
    self.reset()

  def reset(self):
    self._prev = None
    self._rate = 0.0
    self.last_lead = 0.0

  def _read_lead_time(self):
    try:
      value = float(self.params.get_int("LatEntryLead")) * 0.01
    except Exception:
      value = 0.0
    if not math.isfinite(value):
      value = 0.0
    return float(min(max(value, 0.0), ENTRY_LEAD_MAX_SECONDS))

  def update(self, desired_curvature, v_ego, active, suppress=False):
    if self._frame % ENTRY_LEAD_PARAM_PERIOD == 0:
      self.lead_time = self._read_lead_time()
    self._frame += 1
    k = float(desired_curvature)
    if not active or not math.isfinite(k) or not math.isfinite(v_ego):
      self.reset()
      return 0.0
    if self._prev is None:
      self._prev = k
    raw_rate = (k - self._prev) / self.dt
    self._prev = k
    alpha = self.dt / (ENTRY_LEAD_RATE_TAU + self.dt)
    self._rate += alpha * (raw_rate - self._rate)
    if suppress or self.lead_time <= 0.0 or self._rate * k <= 0.0 or raw_rate * k <= 0.0:
      self.last_lead = 0.0
      return 0.0
    strength = float(np.interp(v_ego, ENTRY_LEAD_SPEED_BP, [0.0, 1.0]))
    limit = min(ENTRY_LEAD_MAX_FRACTION * abs(k), ENTRY_LEAD_MAX_CURVATURE)
    self.last_lead = float(np.clip(self.lead_time * self._rate * strength, -limit, limit))
    return self.last_lead
