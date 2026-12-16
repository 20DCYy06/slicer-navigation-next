import numpy as np,sys,math
from mux_replay import load_variant,ref,yaml,sample,Path,json
alt=load_variant(sys.argv[1])
settings=yaml.safe_load(Path('preview/track.yaml').read_text())
rng=np.random.default_rng(120316)
comps=[(m,m.MotionGuard(m.MotionLimits(settings)))for m in (ref,alt)]
out={}
for i in range(660):
 r=[.02,.025,.04,.05][i%4]
 a=np.zeros((78,80),dtype='i1')
 if i%7!=0:a.ravel()[rng.integers(0,a.size,size=i%21)]=rng.choice([-1,1,99,100],size=i%21)
 g=dict(origin=(-40*r,-39*r,.1 if i%6==1 else 0.),width=80,height=78,data=memoryview(a.ravel()),unsigned=a.view('u1'),resolution=r)
 x,y=rng.uniform(-.95,.95,2)*(r*39 if i%5==0 else .6)
 theta=rng.uniform(-math.pi, math.pi)
 args=(tuple(rng.uniform(-.6,.6,2)),tuple(rng.uniform(-.5,.5,2)),rng.uniform(.01,.15),(x,y,theta),tuple(rng.uniform([-.51,-.09,-1.],[.51,.09,1.])),g,1.)
 before,after=[sample(m,c,args)[1]for m,c in comps]
 assert before==after,(i,before,after)
 why=before[2][-1][5]or'clear'
 out[why]=out.get(why,0)+1
print(json.dumps(out))
