"""MetaDrive 가상 주행: 정지 차량 앞 정지 + 갓길·차선 걸친 정지 차량 비켜가기.  python3 sim_k9.py"""
import sys, math, json
sys.path.insert(0, '/home/claude/g4src/openpilot/selfdrive/controls/lib/desire_lib'); sys.path.insert(0, '/home/claude/g4src/openpilot/selfdrive/carrot')
from edge_avoid import EdgeAvoider, EdgeConfig, EdgeInput
from k9_stop_obstacle import StopJudge
from metadrive import MetaDriveEnv
from metadrive.component.vehicle.vehicle_type import DefaultVehicle

LANE_Y = 0.0; HALF = 1.75
def run(v_kph, obj_y_op, obj_x=400.0, edge_mode=2, stop_on=True, radar_range=120.0, vision_range=70.0):
  env = MetaDriveEnv(dict(use_render=False, map_config=dict(type='block_sequence', config='SSSSSSSSSS', lane_num=3, lane_width=3.5),
                          traffic_density=0.0, log_level=50, num_scenarios=1, start_seed=0, horizon=100000, crash_vehicle_done=False,
                          out_of_road_done=False, crash_object_done=False, decision_repeat=1, physics_world_step_size=0.02,
                          agent_configs={'default_agent': dict(spawn_lane_index=('>', '>>', 2), max_speed_km_h=160)}))
  env.reset(); a = env.agent; dt = 0.02
  obs = env.engine.spawn_object(DefaultVehicle, vehicle_config=dict(), position=(obj_x, LANE_Y), heading=0.0); obs.set_position((obj_x, LANE_Y - obj_y_op)); obs.set_static(True)
  edge = EdgeAvoider(EdgeConfig(mode=edge_mode)); stop = StopJudge()
  v_set = v_kph / 3.6; integ = 0.0; res = dict(v=v_kph, y=obj_y_op, min_gap=1e9, peak_decel=0.0, max_off=0.0, side_clear=None, hit=False, states=set(), stop_gap=None, first_brake_d=None)
  prev_v = 0.0; phase = 'accel'; t = 0.0; u = 0.0
  while t < 120:
    x, y = a.position; v = a.speed; acc = (v - prev_v) / dt; prev_v = v
    dx = obs.position[0] - x; y_ego_op = -(y - LANE_Y); oy = obj_y_op - y_ego_op
    if phase == 'accel' and (v >= v_set - 0.2 or dx < 200): phase = 'run'
    # 센서 만들기(실제 값 + 거리 한계)
    gap = dx - 4.5                                       # 내 앞범퍼 ~ 물체 뒷범퍼
    radar = [(gap, oy, 0.0)] if 0 < gap < radar_range else []
    leads = [(0.9, gap, oy, 0.0)] if 0 < gap < vision_range else []
    xs = [0.0, 100.0]; left = (xs, [-HALF - y_ego_op] * 2); right = (xs, [HALF - y_ego_op] * 2)
    dk = edge.update(EdgeInput(dt=dt, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False, leads=leads, radar=radar,
                               left_line=left, right_line=right, lane_probs=(0.9, 0.9)))
    blocked_x = gap if edge.state == 'blocked' and radar else None
    lane_objs = [(g, obj_y_op, vg) for g, _, vg in radar]   # 정지 판단은 차로 중앙 기준 옆 위치를 쓴다(내 차가 비켜도 값이 안 변하게)
    both = lane_objs if leads else []                    # 정지 판단은 레이더와 카메라가 함께 본 것만
    a_stop = stop.update(dt, v, both, blocked_x) if stop_on else None
    res['states'].add(f'E:{edge.state}'); res['states'].add(f'S:{stop.state}')
    # 종방향
    a_des = max(-1.0, min(1.2, 0.5 * (v_set - v))) if phase != 'accel' else 2.0
    if a_stop is not None:
      a_des = min(a_des, a_stop)
      if res['first_brake_d'] is None: res['first_brake_d'] = round(gap, 1)
    integ = max(-1, min(1, integ + 0.4 * (a_des - acc) * dt)); u = max(-1, min(1, 0.25 * a_des + integ))
    # 횡방향: 차로 중앙 + 비켜가기 폭(오른쪽 +)
    tgt = edge.offset_cmd if edge_mode >= 2 else 0.0
    err = tgt - y_ego_op                                  # 오른쪽으로 더 가야 할 거리
    hd = a.heading_theta
    steer = max(-0.3, min(0.3, -0.12 * err - 1.2 * hd * (-1)))
    steer = -0.12 * err + (-1.5) * (-hd) if False else max(-0.3, min(0.3, -(0.10 * err) - 1.5 * hd))
    env.step([steer, u]); t += dt
    if phase != 'accel':
      res['peak_decel'] = min(res['peak_decel'], acc); res['max_off'] = max(res['max_off'], abs(y_ego_op), key=abs)
      if gap > -4.5 - 4.5: res['min_gap'] = min(res['min_gap'], gap) if gap > 0 else res['min_gap']
      if -9 < gap < 0:                                    # 옆을 지나는 중
        c = abs(oy) - 1.9
        res['side_clear'] = c if res['side_clear'] is None else min(res['side_clear'], c)
      if a.crash_vehicle: res['hit'] = True
      if v < 0.2 and gap > 0 and stop.active: res['stop_gap'] = round(gap, 1); break
      if gap < -40: break
  env.close()
  res['min_gap'] = round(res['min_gap'], 1); res['peak_decel'] = round(res['peak_decel'], 2); res['max_off'] = round(res['max_off'], 2)
  res['side_clear'] = None if res['side_clear'] is None else round(res['side_clear'], 2); res['states'] = sorted(res['states']); res['t'] = round(t, 1)
  return res

if __name__ == '__main__':
  for name, y in (('차로 가운데', 0.0), ('차선에 걸침(절반 침범)', 1.75), ('차선 살짝 침범 0.3m', 2.4), ('갓길(차선 밖 0.2m)', 2.9)):
    for v in (50, 80, 100):
      r = run(v, y); print(name, json.dumps(r, ensure_ascii=False)); sys.stdout.flush()
