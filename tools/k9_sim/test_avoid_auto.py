import os, sys
from types import SimpleNamespace as NS
ROOT='/home/claude/g4src'; os.environ['OP_ROOT']=ROOT; sys.path.insert(0, ROOT); sys.path.insert(0,'/home/claude/vinstall/stub')
import params_stub
import openpilot.selfdrive.controls.lib.desire_helper as dh
D=dh.DesireHelper(fingerprint='KIA_K9'); D.k9LeadAvoidMode=3
cnt=NS(counter=40)
def side(**k):
  d=dict(lane_line_info_raw=0, lane_exist_count=cnt, lane_available=True, lane_change_available=True, bsd_hold_counter=0, side_object_detected=False); d.update(k); return NS(**d)
errs=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
RS=NS(radarErrors=errs, leadsLeft=[], leadLeft=NS(status=False), leadsRight=[], leadRight=NS(status=False))
def cs(**k):
  d=dict(leftBlindspot=False, rightBlindspot=False, steeringPressed=False, leftBlinker=False, rightBlinker=False, cruiseCancelState=False); d.update(k); return NS(**d)
def run(n, cm=NS(nRoadLimitSpeed=100), c=None, left=None, mode=3, prompt='stopped:laneLeft'):
  D.k9LeadAvoidMode=mode; D._k9_avoid_wait=0; D.left=left or side(); D.right=side(); r=None
  for _ in range(n):
    D.k9Prompt=prompt; D._k9_prompt_frames=50; r=D._k9_avoid_auto(c or cs(), cm, RS, True) or r
  return r
assert run(19) is None and run(21)=='laneLeft'                       # 1초 뒤 시작
assert run(30, cm=NS(nRoadLimitSpeed=80)) is None                    # 일반도로: 알림만
assert run(30, mode=2) is None                                       # 모드 2: 알림만
assert run(30, prompt='slow:laneLeft') is None                       # 느린 앞차 추월은 자동 아님
assert run(30, c=cs(leftBlindspot=True)) is None                     # 후측방 경고
assert run(30, c=cs(steeringPressed=True)) is None
assert run(30, left=side(lane_line_info_raw=1)) is None              # 실선
assert run(30, left=side(side_object_detected=True)) is None
assert run(30, left=side(lane_exist_count=NS(counter=3))) is None    # 옆 차로 안 보임
assert run(30, prompt='stopped:laneRight')=='laneRight'
print('AVOID AUTO OK')
