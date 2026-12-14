"""Summarize 0.55 m/s records. Source stamps for temporal alignment; bag arrival is diagnostic only."""
import json,csv,math
import numpy as np
from pathlib import Path
from collections import Counter
from glob import glob
root=Path(__file__).parent
def numeric(d,k):return np.loadtxt(d/(k+'.csv'),delimiter=',')
def records(d,k):return list(csv.reader((d/(k+'.csv')).open()))
def quant(a):return np.round(np.percentile(a,[5,50,95,100]),4).tolist()if len(a)else []
def report(d):
 meta=json.loads((d/'meta.json').read_text())
 m=numeric(d,'mcu_feedback');t,v,w,u,r=m[:,0],m[:,2],m[:,3],m[:,4],m[:,5]
 scan=numeric(d,'scan');base=records(d,'base_status');cmd=numeric(d,'body_velocity');lio=numeric(d,'lio_odom')
 assert all(np.diff(t)>0)and all(np.diff(cmd[:,0])>0)
 # During 0.5 s of near-straight, steady high demand.
 high=np.flatnonzero((u>=.52)&(abs(r)<=.06))
 idx=np.array([i for i in high if i>=10 and np.min(u[i-10:i+1])>=.52 and np.max(abs(r[i-10:i+1]))<=.06 and t[i]-t[i-10]<.60],int)
 # MCU 20 Hz sampled status. Estimate lag of recently changed command via matching pair.
 targets=[]; k=0
 for i in range(1,len(cmd)):
  if max(abs(cmd[i,2:]-cmd[i-1,2:]))<.01: continue
  k=np.searchsorted(t,cmd[i,0])
  if k>0 and max(abs(m[k-1,4:6]-cmd[i,2:]))<.0015:continue
  if np.any(np.max(np.abs(cmd[max(0,i-6):i,2:]-cmd[i,2:]),axis=1)<.0015):continue
  for j in range(k,min(k+4,len(t))):
   if max(abs(m[j,4:6]-cmd[i,2:]))<.0015:
    targets.append(t[j]-cmd[i,0]);break
 stops=[]
 for i in np.flatnonzero((abs(u[1:])<.005)&(u[:-1]>.05)&(v[:-1]>.15))+1:
  if i+15>=len(u)or max(abs(u[i:i+15]))>=.005 or max(abs(r[i:i+15]))>.01:continue
  j=np.searchsorted(cmd[:,0],t[i],side='right')-1
  if j<1 or max(abs(cmd[j,2:]))>.005:continue
  while j>0 and max(abs(cmd[j-1,2:]))<=.005:j-=1
  a=cmd[j,0]
  if t[i]-a>.16 or a<.2:continue
  stop=next((k for k in range(i,min(len(t)-2,i+60)) if max(abs(v[k:k+3]))<=.01 and max(abs(w[k:k+3]))<=.05),None)
  if stop is None or np.max(np.abs(m[i:stop+3,4:6]))>.01 or max(np.diff(t[i-2:stop+3]))>.1:continue
  inds=np.arange(np.searchsorted(t,a),stop+1)
  ss=np.r_[a,t[inds]]
  dist=np.trapz(np.interp(ss,t,abs(v)),ss)
  good=lio[(lio[:,0]>=a-.2)&(lio[:,0]<=ss[-1]+.2)]
  net=None
  if len(good)>1 and min(good[:,0])<=a and max(good[:,0])>=ss[-1] and np.all((np.diff(good[:,0])>0)&(np.diff(good[:,0])<.17)):
   net=math.hypot(*[np.diff(np.interp([a,ss[-1]],good[:,0],good[:,col]))[0]for col in (2,3)])
  stops.append(dict(at=round(a,3),initial_v=v[i-1],initial_w=w[i-1],echo_s=t[i]-a,stop_s=t[stop]-a,wheel_integral_m=dist,lio_net_m=net))
 gaps=np.diff(scan[:,0])
 summary=dict(rev=meta['rev'][:8],active_s=round(sum(np.diff(t)*(abs(v[:-1])>.02)),1),high_n=len(idx),target=quant(u[idx]),vx=quant(v[idx]),vx_max=np.max(v),mcu_echo=quant(targets),matched_changes=len(targets),mux_spacing=quant(np.diff(cmd[:,0])),scan_spacing=quant(gaps),scan_receipt_age=quant(scan[:,1]-scan[:,0]),scan_over_half=int(sum(gaps>.5)),hard_stops=Counter(k[9].split(' d_free')[0] for k in base if k[9].startswith('HARD_STOP')),results=Counter(k[3]for k in records(d,'result')),stops=stops)
 return summary
if __name__=='__main__':
 result={f.name:report(f) for f in sorted((root/'observed').iterdir()) if (f/'meta.json').exists()}
 (root/'physical.json').write_text(json.dumps(result,indent=2))
 for f,s in result.items():
  print(f[:15],s['high_n'],s['vx'],'echo',s['mcu_echo'],'gaps',s['scan_spacing'],'brakes',len(s['stops']))
  for stop in s['stops']:print('  ',[round(x,3)if x is not None else '-' for x in stop.values()])
