"""MetaDrive 가상 주행: 오른쪽 정지 차량 + 마주 오는 차.  중앙선 넘어 비켜가기(edge_avoid center) + 정지(StopJudge) 함께."""
import sys, json, math, importlib
sys.path.insert(0, '/home/claude/g4src/openpilot/selfdrive/controls/lib/desire_lib'); sys.path.insert(0, '/home/claude/g4src/openpilot/selfdrive/carrot')
import edge_avoid; importlib.reload(edge_avoid)
from edge_avoid import EdgeAvoider, EdgeConfig, EdgeInput
from k9_stop_obstacle import StopJudge, speed_cap_kph
from metadrive import MetaDriveEnv
from metadrive.component.vehicle.vehicle_type import DefaultVehicle

HALF = 1.75
def run(v_kph=40, obj_y=1.75, onc_start=None, onc_kph=60, obj_x=300.0, center=True, radar_onc_range=160.0, cam_range=70.0):
  env = MetaDriveEnv(dict(use_render=False, map_config=dict(type='block_sequence', config='SSSSSS', lane_num=3, lane_width=3.5),
                          traffic_density=0.0, log_level=50, num_scenarios=1, start_seed=0, horizon=100000, crash_vehicle_done=False,
                          out_of_road_done=False, crash_object_done=False, decision_repeat=1, physics_world_step_size=0.02,
                          agent_configs={'default_agent': dict(spawn_lane_index=('>', '>>', 2), max_speed_km_h=160)}))
  env.reset(); a = env.agent; dt = 0.02
  LANE_Y = a.position[1]
  obs = env.engine.spawn_object(DefaultVehicle, vehicle_config=dict(), position=(obj_x, LANE_Y), heading=0.0)
  obs.set_position((obj_x, LANE_Y - obj_y)); obs.set_static(True)
  onc = None; onc_x = None
  if onc_start is not None:
    onc = env.engine.spawn_object(DefaultVehicle, vehicle_config=dict(), position=(obj_x + 50, LANE_Y), heading=math.pi)
    onc_x = None
  edge = EdgeAvoider(EdgeConfig(mode=2, center_mode=center)); stop = StopJudge()
  res = dict(v=v_kph, obj_y=obj_y, onc=onc_start, hit_obj=False, hit_onc=False, cross_max=0.0, side_clear=None, onc_min_gap=None,
             waited_s=0.0, passed=False, states=[], t_end=None)
  v_set = v_kph / 3.6; t = 0.0; prev_v = 0.0; integ = 0.0; last_state = None; started = False
  while t < 150:
    x, y = a.position; v = a.speed; acc = (v - prev_v) / dt; prev_v = v
    y_op = -(y - LANE_Y)                         # 내 차로 중앙 기준 내 위치(오른쪽 +)
    gap = obs.position[0] - x - 4.5
    oy = obj_y - y_op
    if onc is not None:
      if onc_x is None and gap < onc_start:      # 정지 차량까지 onc_start(m) 남았을 때 마주 오는 차가 정지 차량 50m 앞에 나타남
        onc_x = obs.position[0] + 50.0
      if onc_x is not None:
        onc_x -= onc_kph / 3.6 * dt
        onc.set_position((onc_x, LANE_Y + 3.5)); onc.set_heading_theta(math.pi)
    radar = [(gap, oy, 0.0)] if 0 < gap < 150 else []
    leads = [(0.9, gap, oy, 0.0)] if 0 < gap < cam_range else []
    oncoming = []
    if onc_x is not None:
      d = onc_x - x - 4.5
      if 0 < d < radar_onc_range: oncoming.append((d, -3.5 - y_op, -onc_kph / 3.6))
    xs = [0.0, 100.0]
    ei = EdgeInput(dt=dt, v_ego=v, lat_active=True, lane_change_active=False, driver_steering=False, leads=leads, radar=radar,
                   left_line=(xs, [-HALF - y_op] * 2), right_line=(xs, [HALF - y_op] * 2), lane_probs=(0.9, 0.9),
                   center_road_ok=True, oncoming=tuple(oncoming))
    edge.update(ei)
    blocked_x = gap if edge.state in ('blocked', 'centerwait') and radar else None
    objs = [(g, obj_y, vg) for g, _, vg in radar] if leads else []
    a_stop = stop.update(dt, v, objs, blocked_x)
    cap = speed_cap_kph(stop, a_stop)
    if edge.state == 'center' and cap is not None: cap = 12.0
    if edge.state == 'centermove' and cap is not None: cap = 5.0
    if edge.state != last_state: res['states'].append(f"{round(t,1)}s:{edge.state}@{round(gap)}m v{round(v*3.6)}"); last_state = edge.state
    tgt_v = v_set if cap is None else min(v_set, cap / 3.6)
    a_des = max(-3.5, min(1.5, 0.8 * (tgt_v - v)))
    if a_stop is not None and edge.state not in ('center', 'centermove'): a_des = min(a_des, a_stop)   # 실제 차는 기존 감속 경로가 목표 속도를 따라감(가정: 판단 감속도 그대로)
    if cap == 0.0: a_des = -2.0 if v > 0.1 else -1.0
    integ = max(-1, min(1, integ + 0.4 * (a_des - acc) * dt)); u = max(-1, min(1, 0.25 * a_des + integ))
    if v < 0.05 and a_des <= 0: u = -1.0
    err = edge.offset_cmd - y_op
    integ_y = globals().setdefault('_iy', [0.0]); integ_y[0] = max(-0.3, min(0.3, integ_y[0] + 0.05 * err * dt)) if abs(err) < 0.5 else integ_y[0]
    steer = max(-0.5, min(0.5, -(0.2 * err) - integ_y[0] - 1.5 * a.heading_theta))
    env.step([steer, u]); t += dt
    if v < 0.3 and gap > 0: res['waited_s'] += dt
    res['cross_max'] = max(res['cross_max'], -HALF - (y_op - 0.95))
    if -9 < gap < 0:
      c = abs(oy) - 1.9; res['side_clear'] = c if res['side_clear'] is None else min(res['side_clear'], c)
    if onc_x is not None:
      dx = abs(onc_x - x); dy = abs((LANE_Y + 3.5) - y) if False else abs(-3.5 - y_op)
      if dx < 6: res['onc_min_gap'] = round(dy - 1.9, 2) if res['onc_min_gap'] is None else min(res['onc_min_gap'], round(dy - 1.9, 2))
    if a.crash_vehicle:
      if abs(x - obs.position[0]) < 6: res['hit_obj'] = True
      else: res['hit_onc'] = True
    if gap < -20: res['passed'] = True; break
  res['t_end'] = round(t, 1); res['cross_max'] = round(max(0.0, res['cross_max']), 2)
  res['side_clear'] = None if res['side_clear'] is None else round(res['side_clear'], 2); res['waited_s'] = round(res['waited_s'], 1)
  env.close(); return res

if __name__ == '__main__':
  cases = [
           ('2/3 걸침(1.27m 침범), 마주 오는 차 없음', dict(obj_y=1.33)),
           ('2/3 걸침, 마주 오는 차가 멀리(정지차 120m 전)', dict(obj_y=1.33, onc_start=120)),
           ('2/3 걸침, 마주 오는 차가 가까이(정지차 30m 전)', dict(obj_y=1.33, onc_start=30)),
           ('2/3 걸침, 마주 오는 차를 레이더가 못 봄', dict(obj_y=1.33, onc_start=30, radar_onc_range=0.0)),
           ('2/3 걸침, 중앙선 넘기 끔', dict(obj_y=1.33, center=False)),
           ('2/3 걸침, 마주 오는 차 80km/h 가까이', dict(obj_y=1.33, onc_start=30, onc_kph=80)),
           ('차로 거의 다 막음(2.2m 침범)', dict(obj_y=0.4)),
           ('절반 걸침', dict(obj_y=1.75)), ('갓길', dict(obj_y=2.9))]
  for name, kw in cases:
    for v in (40,):
      r = run(v, **kw)
      print(name, v, json.dumps({k: r[k] for k in ('passed', 'hit_obj', 'hit_onc', 'cross_max', 'side_clear', 'onc_min_gap', 'waited_s', 't_end')}, ensure_ascii=False))
      print('   ', r['states'][:9]); sys.stdout.flush()
