"""Open-loop waddle check for the penguin legs. Run it to search for a gait (writes gait.npy)."""
"""Open-loop waddle check for the penguin legs. Run it to search for a gait (writes gait.npy)."""
import mujoco, numpy as np
G=9.81
def xml(mass=0.42,rock=0.045,hw=0.022,leg=0.045,stall=0.226,mu=0.8):
    # trunk mass = total - legs(2*(hip carrier 14g + shank 18g + foot 16g))
    mt=mass-2*0.048-.050; r=rock
    legx=""
    for s,y in(("L",hw),("R",-hw)):
        legx+=f'''<body name="{s}h" pos="0 {y} 0"><joint name="{s}roll" axis="1 0 0" range="-35 35"/>
 <geom type="box" size=".012 .008 .008" mass=".014" contype="0" conaffinity="0"/>
 <body name="{s}l"><joint name="{s}pit" axis="0 1 0" range="-45 45"/>
 <geom type="capsule" fromto="0 0 0 0 0 {-leg}" size=".008" mass=".018" contype="0" conaffinity="0"/>
 <body name="{s}f" pos="0 0 {-leg}"><joint name="{s}ank" axis="0 1 0" range="-45 45"/>
 <geom name="{s}s" class="foot" type="ellipsoid" pos=".006 0 -.008" size=".036 .021 .010" mass=".016"/>
 </body></body></body>'''
    acts="".join(f'<position name="{s}{j}" joint="{s}{j}" kp="KP" forcerange="{-stall} {stall}"/>' for s in "LR" for j in("roll","pit","ank")).replace("KP","4")
    return f'''<mujoco><option timestep=".002" integrator="implicitfast"/>
<default><joint damping="{0.226/10.5:.4f}" armature="2e-4" frictionloss=".006"/><geom friction="{mu} .005 .0001"/><default class="foot"><geom condim="4" solref=".008 1"/></default></default>
<worldbody><light pos="0 -1 2"/><geom name="floor" type="plane" size="5 5 .1" rgba=".85 .92 .96 1"/>
<body name="t" pos="0 0 {leg+.0185}"><freejoint/>
<geom name="body" type="ellipsoid" pos="0 0 .052" size=".045 .050 .062" mass="{mt}" rgba=".2 .25 .33 1"/>
<geom type="box" size=".012 .012 .006" pos="0 0 .098" mass=".018" contype="0" conaffinity="0"/><geom type="box" size=".012 .006 .02" pos="0 .050 .070" mass=".016" contype="0" conaffinity="0"/><geom type="box" size=".012 .006 .02" pos="0 -.050 .070" mass=".016" contype="0" conaffinity="0"/><geom name="head" type="sphere" pos="0.005 0 .110" size=".034" mass="1e-4" rgba=".2 .25 .33 1" />{legx}</body></worldbody><actuator>{acts}</actuator></mujoco>'''
def run(p,T=8,**k):
    m=mujoco.MjModel.from_xml_string(xml(**k)); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
    f=0.8+2.2/(1+np.exp(-p[0])); A=lambda x,mx:mx*np.tanh(x)
    roll=A(p[1],.45);off=A(p[2],.15);stride=A(p[3],.6);ph=np.pi*np.tanh(p[4]);lean=A(p[5],.25);ank=A(p[6],.4);aph=np.pi*np.tanh(p[7]);trim=A(p[8],.25)
    tq=[];N=int(T/m.opt.timestep);z=1;ok=True;ct=[]
    for i in range(N):
        if i%10==0:
            t=d.time;w=2*np.pi*f*t;ramp=min(1,t/1.0);s=np.sin(w)
            hr=ramp*roll*s
            hl=ramp*stride*np.sin(w+ph);an=ramp*ank*np.sin(w+aph)
            d.ctrl[:]=[hr+off,-hl+lean,hl+an+trim-lean, hr-off,hl+lean,-hl-an+trim-lean]
            # antisymmetric legs
        mujoco.mj_step(m,d)
        if i%5==0: tq.append(d.actuator_force-0*d.qvel[6:])
        up=1-2*(d.qpos[4]**2+d.qpos[5]**2)
        if up<.6 or d.qpos[2]<.03: ok=False;break
    return d.time,d.qpos[0],d.qpos[1],np.array(tq),ok,f,m,d
def cost(p,mass=(.42,.44,.46)):
    c=0
    for ms in mass:
        t,x,y,tq,ok,f,*_=run(p,mass=ms)
        c+= -(x*4)*(t/8)-t/8+abs(y)*1+ (0.4*np.mean((tq/.0686)**2))*.3+ (0 if ok else 1)
    return c/len(mass)
if __name__=="__main__":
    import cma,multiprocessing as mp
    best=None
    with mp.Pool(4) as pool:
        for seed in range(6):
            es=cma.CMAEvolutionStrategy((np.load("gait.npy") if seed<4 else [0]*9),(.25+.15*seed),dict(maxiter=110,popsize=16,seed=seed+1,verbose=-9))
            while not es.stop():
                X=es.ask();es.tell(X,pool.map(cost,X))
            r=es.result
            t,x,y,tq,ok,f,*_=run(r.xbest);print(seed,round(r.fbest,3),"t",round(t,1),"x",round(x,3),"y",round(y,3),ok,"f",round(f,2),"rms",np.round(np.sqrt((tq**2).mean(0))/.0981,2),"pk",np.round(np.abs(tq).max(0)/.0981,2),flush=True)
            if best is None or r.fbest<best[0]:best=(r.fbest,r.xbest)
    np.save("gait_head_flippers.npy",best[1])
