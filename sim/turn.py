"""Search one waddle that also turns: left/right strides and phases differ by a steer term."""
import numpy as np, mujoco, cma, multiprocessing as mp, sys
from waddle import xml
def run(p,steer,T=8,**k):
    m=mujoco.MjModel.from_xml_string(xml(**k)); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    f=0.8+2.2/(1+np.exp(-p[0])); A=lambda x,mx:mx*np.tanh(x)
    roll=A(p[1],.45);off=A(p[2],.15);stride=A(p[3],.6);ph=np.pi*np.tanh(p[4]);lean=A(p[5],.25);ank=A(p[6],.4);aph=np.pi*np.tanh(p[7]);trim=A(p[8],.25)
    dl=A(p[9],.5)*steer; ds=A(p[10],.3)*steer; dr=A(p[11],.2)*steer; da=A(p[12],.3)*steer
    z=0;yaw=0;last=0;ok=True;tq=[]
    for i in range(int(T/m.opt.timestep)):
        if i%10==0:
            w=2*np.pi*f*d.time;r=min(1,d.time);s=np.sin(w);h=np.sin(w+ph);a=r*ank*np.sin(w+aph)
            hL=r*(stride+dl)*h; hR=-r*(stride-dl)*h
            d.ctrl[:]=[r*(roll*s+dr)+off,-hL+lean+r*ds,hL+a+trim-lean-r*ds+r*da, r*(roll*s+dr)-off,-hR+lean-r*ds,hR-a+trim-lean+r*ds-r*da]
        mujoco.mj_step(m,d)
        q=d.qpos[3:7];y=np.arctan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
        yaw+=(y-last+np.pi)%(2*np.pi)-np.pi;last=y
        if i%5==0:tq.append(d.actuator_force.copy())
        if 1-2*(q[1]**2+q[2]**2)<.6 or d.qpos[2]<.03: ok=False;break
    return d.time,np.hypot(*d.qpos[:2]),yaw,ok,d.qpos[0],np.array(tq)
def cost(p,ms=(.36,.40)):
    c=0
    for m in ms:
        t,_,y,ok,x,q=run(p,0,mass=m); c+=-t/8-3*x+.5*abs(y)+(not ok)
        for s in(1,-1):
            t,_,y,ok,x,q=run(p,s,mass=m); c+=-t/8-1.0*min(1.6,s*y)+(not ok)+.02*np.mean((q/.0686)**2)
    return c/len(ms)
if __name__=="__main__":
    b=np.load("gait.npy");best=None
    with mp.Pool(4) as pool:
        for seed in(1,2,3):
            es=cma.CMAEvolutionStrategy(np.r_[b,0,0,0,0],.35,dict(maxiter=70,popsize=16,seed=seed,verbose=-9))
            while not es.stop():
                X=es.ask();es.tell(X,pool.map(cost,X))
            r=es.result;print(seed,round(r.fbest,3),flush=True)
            if best is None or r.fbest<best[0]:best=(r.fbest,r.xbest)
    np.save("turn.npy",best[1])
    for ms in(.34,.36,.38,.40,.42):
        for s in(0,1,-1):
            t,_,y,ok,x,q=run(best[1],s,T=15,mass=ms);a=np.abs(q)/.0981
            print(ms,s,ok,round(t,1),'x',round(x,2),'yaw deg',round(np.degrees(y)),'rms',np.sqrt((a**2).mean(0)).round(2))
