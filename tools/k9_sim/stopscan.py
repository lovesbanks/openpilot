"""전체 로그에 '카메라+레이더 둘 다' 정지 판단을 돌려 언제 발동하는지 센다(헛발동 조사)."""
import sys, json; sys.path.insert(0,'/home/claude/yeosu'); sys.path.insert(0,'/home/claude/g4src/openpilot/selfdrive/carrot')
from seg_report import events
from k9_stop_obstacle import StopJudge, fused_objects, speed_cap_kph
for f in sys.argv[1:]:
  try: evs=list(events(f))
  except Exception: continue
  J=StopJudge(); cs=cc=rs=None; n=0; ep=None; eps=[]
  for e in evs:
    w=e.which()
    if w=='carState': cs=e.carState
    elif w=='carControl': cc=e.carControl
    elif w=='radarState': rs=e.radarState
    elif w=='modelV2' and cs is not None and rs is not None and cc is not None:
      m=e.modelV2; n+=1
      leads=[(float(l.prob),float(l.x[0]),float(l.y[0]),float(l.v[0])) for l in m.leadsV3 if len(l.x)]
      radar=[]
      for nm in ('leadsCenter','leadsLeft','leadsRight','leadsLeft2','leadsRight2'):
        for o in getattr(rs,nm,[]): radar.append((float(o.dRel),-float(o.yRel),float(o.vLead)))
      L=m.laneLines
      objs=fused_objects(leads,radar,(list(L[1].x),list(L[1].y)),(list(L[2].x),list(L[2].y)),(float(m.laneLineProbs[1]),float(m.laneLineProbs[2])))
      a=J.update(0.05,float(cs.vEgo),objs)
      if a is not None and J.state in ('brake','late'):
        l1=rs.leadOne
        if ep is None:
          ep=dict(f=f.split('/')[-1][:28],t=round(n*0.05),v=round(cs.vEgo*3.6),d=round(J.dist),need=round(J.need,1),state=J.state,lead_d=round(l1.dRel) if l1.status else None,lead_v=round(l1.vLead*3.6) if l1.status else None,long=bool(cc.longActive),frames=0,aego_min=0.0,brk=0)
        ep['frames']+=1; ep['aego_min']=min(ep['aego_min'],round(cs.aEgo,1)); ep['brk']+=cs.brakePressed
      elif ep is not None:
        eps.append(ep); ep=None
  if ep: eps.append(ep)
  for x in eps: print(json.dumps(x,ensure_ascii=False))
