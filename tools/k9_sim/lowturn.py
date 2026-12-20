import sys, glob, numpy as np
sys.path.insert(0,'/home/claude/yeosu')
from seg_report import events
T=np.array([0.,0.009765625,0.0390625,0.087890625,0.15625,0.244140625,0.3515625,0.478515625,0.625,0.791015625,0.9765625,1.181640625,1.40625,1.650390625,1.9140625,2.197265625,2.5,2.822265625,3.1640625,3.525390625,3.90625,4.306640625,4.7265625,5.166015625,5.625,6.103515625,6.6015625,7.119140625,7.65625,8.212890625,8.7890625,9.384765625,10.])
def run(route):
  files=sorted(glob.glob(route+'/*rlog.zst'), key=lambda p:int(p.split('--')[2])); rows=[]
  for f in files:
    seg=int(f.split('--')[2]); cs=cc=co=lp=None
    for e in events(f):
      w=e.which(); t=e.logMonoTime*1e-9
      if w=='carState': cs=e.carState
      elif w=='carControl': cc=e.carControl
      elif w=='carOutput': co=e.carOutput
      elif w=='livePose': lp=e.livePose
      elif w=='modelV2' and cs is not None and cc is not None and co is not None:
        m=e.modelV2; v=cs.vEgo
        try:
          yaw=np.array(m.orientation.z); yr=np.array(m.orientationRate.z)
          at=0.43
          psi=np.interp(at,T,yaw); vv=max(v,1.0)
          plan_c=psi/(vv*at)*2 - yr[0]/vv   # curv_from_psis 근사: 2*psi/(v*t) - psi_rate/v
        except Exception: plan_c=np.nan
        rows.append((seg,t,v,cs.steeringAngleDeg,cc.latActive,cc.actuators.torque,co.actuatorsOutput.torque,cs.steeringTorque,cs.steeringPressed,
                     m.action.desiredCurvature,(lp.angularVelocityDevice.z if lp else 0)/max(v,0.5),plan_c,cc.enabled,cs.gasPressed,cs.brakePressed))
  a=np.array(rows,float); np.save(route+'/low.npy',a); return a
for r in sys.argv[1:]:
  a=run(r); print(r,len(a))
