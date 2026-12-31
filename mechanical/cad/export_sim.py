"""Writes the moving parts for the simulation: shapes, masses, balance points and inertia. Usage: python export_sim.py VOXEL OUTDIR SIMDIR
Format: training/rl/docs/body-file.md. Frame: x forward, y left, z up, origin midway between the hip roll axes."""
import sys,json,os
simdir=sys.argv[3]; os.makedirs(simdir,exist_ok=True)
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'penguin_fit.py')).read())
from scipy.spatial import ConvexHull
D=np.pi/180
def to_sim(q): q=np.asarray(q,float); return np.stack([-q[...,1],q[...,0],q[...,2]-HZ],-1)/1000
# ---- masses. basis says where each one comes from
SRC={'servo':'datasheet','leg servo':'datasheet, 21 to 22.5 g','battery':'shop listing','main board':'estimate','speaker':'estimate','camera':'estimate','head board':'estimate','USB-C charger':'estimate'}
def lump(m,c,size):               # an even box, in body coordinates
    z=np.array(size,float); return m,np.array(c,float),np.diag([m*(z[1]**2+z[2]**2)/12,m*(z[0]**2+z[2]**2)/12,m*(z[0]**2+z[1]**2)/12])
def printed(k):                   # real shape; parts thicker than 2 mm are filled only partly
    d=P1[k][0]; w_=np.argwhere(d<vox); lo=np.maximum(w_.min(0)-1,0); hi=w_.max(0)+2; sl=tuple(slice(a,b) for a,b in zip(lo,hi)); e=d[sl]
    core=edt(np.pad(e<0,1))[1:-1,1:-1,1:-1]*vox-vox/2>1.0; rho=np.clip(.5-e/vox,0,1)*np.where(core,P['fill'],1)*vox**3/1000*P['plastic']
    xs=[ax[i][sl[i]].astype(float) for i in range(3)]; m=float(rho.sum()); mar=lambda i:rho.sum(tuple(j for j in range(3) if j!=i)); c=np.array([float((mar(i)*xs[i]).sum()/m) for i in range(3)])
    s2=[float((mar(i)*(xs[i]-c[i])**2).sum()) for i in range(3)]; I=np.diag([s2[1]+s2[2],s2[0]+s2[2],s2[0]+s2[1]])
    for i,j in((0,1),(0,2),(1,2)):
        k_=3-i-j; v=rho.sum(k_); I[i,j]=I[j,i]=-float((v*np.multiply.outer(xs[i]-c[i],xs[j]-c[j])).sum())
    return m,c,I
def bought(k): m=P['hd_g'] if k in HD else mass['servo'] if 'servo' in k else mass[k]; return lump(m,*parts[k])
def join(L):
    M=sum(l[0] for l in L); c=sum(l[0]*l[1] for l in L)/M; I=np.zeros((3,3))
    for m,ci,Ii in L: r_=ci-c; I=I+Ii+m*((r_@r_)*np.eye(3)-np.outer(r_,r_))
    R=np.array([[0,-1,0],[1,0,0],[0,0,1.]]); return M/1000,to_sim(c),R@I@R.T*1e-9
# ---- collision shapes
def fib(n): i=np.arange(n)+.5; ph=np.arccos(1-2*i/n); th=np.pi*(1+5**.5)*i; return np.stack([np.cos(th)*np.sin(ph),np.sin(th)*np.sin(ph),np.cos(ph)],1)
def hull(q,n=70,extra=None):      # smallest shape without dents round the points, kept under 200 faces
    q=np.asarray(q); k=np.unique((fib(n)@q.T).argmax(1)); v=q[k]; v=v if extra is None else np.vstack([v,extra]); h=ConvexHull(v); m=trimesh.Trimesh(to_sim(v),h.simplices); m=m.convex_hull; return m
def boxpts(k,g_=0): c,z=parts[k]; return np.array([[c[0]+a*(z[0]/2+g_),c[1]+b*(z[1]/2+g_),c[2]+e*(z[2]/2+g_)] for a in(-1,1) for b in(-1,1) for e in(-1,1)])
sp=lambda *ks:np.vstack([surfpts(P1[k][0]) for k in ks])
def zone(q,lo,hi): return q[(q[:,2]>=lo)&(q[:,2]<=hi)]
pieces=[]
def piece(name,ks,wires,meshes,parent=None,joint=None):
    L=[printed(k) if k in P1 else bought(k) for k in ks]; L+=[lump(m,c,z) for m,c,z in wires]; m,c,I=join(L); fs=[]
    for i,h in enumerate(meshes): f=f"{name}{'' if i==0 else '_'+str(i)}.stl"; h.export(os.path.join(simdir,f)); fs.append(f); assert len(h.faces)<=200,(f,len(h.faces))
    e=dict(name=name,mass=round(m,6),centre=[round(float(v),6) for v in c],inertia=[float(f'{v:.5g}') for v in(I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2])],meshes=fs)
    if parent: e['parent']=parent; e['joint']=joint
    pr=sum(l[0] for l,k in zip(L,ks) if k in P1); wg=sum(w_[0] for w_ in wires); e['mass_basis']={'printed, from the 3D model, not weighed':round(pr,1),'wires, screws and rubber soles, guess':wg}
    for k in ks:
        if k not in P1: n_='leg servo' if k in HD else 'servo' if 'servo' in k else k; t=f'{n_}: {SRC[n_]}'; e['mass_basis'][t]=round(e['mass_basis'].get(t,0)+(P['hd_g'] if k in HD else mass['servo'] if 'servo' in k else mass[k]),1)
    pieces.append(e)
J=lambda n,p_,a,lo,hi:dict(name=n,position=[round(float(v),6) for v in to_sim(p_)],axis=a,range=[round(lo*D,4),round(hi*D,4)])
# torso: the shell's lower band is a ring of small pieces, so the legs can move inside it
sh_=sp('body','belly hatch'); FRONT=sh_[:,1]<-14; zt=74; zp=96; ring_=[]; low=sh_[(~FRONT)&(sh_[:,2]<=zt+1)]; low=low[ins(body,low)>-3.5]; an=np.arctan2(low[:,0],low[:,1]); NS=14
for i in range(NS):
    a0=-np.pi+2*np.pi*i/NS; q=low[(an>=a0-.02)&(an<=a0+2*np.pi/NS+.02)]
    if len(q)>30: ring_.append(hull(q,60))
# the belly and its toe pockets: small patches, so that the simulation stops where the real part stops
fp_=sh_[FRONT&(sh_[:,2]<=zp+1)]; fp_=fp_[(ins(inner,fp_)>-14)]; xs_=np.linspace(-60,60,11); zs_=np.arange(42,zp+1,9)
for a,b in zip(xs_[:-1],xs_[1:]):
    for c_,e_ in zip(zs_[:-1],zs_[1:]):
        q=fp_[(fp_[:,0]>=a-.4)&(fp_[:,0]<=b+.4)&(fp_[:,2]>=c_-.4)&(fp_[:,2]<=e_+.4)]
        q=q[q[:,1]<-14-0] if len(q) else q
        if len(q)>25 and np.ptp(q,0).min()>.4: ring_.append(hull(q,30))
T_=[hull(sh_[sh_[:,2]>=zp],90),hull(sh_[(~FRONT)&(sh_[:,2]>zt)&(sh_[:,2]<=zp+1)],80)]+ring_+[hull(boxpts(k),30) for k in('battery','hip roll servo L','hip roll servo R')]
piece('torso',['body','belly hatch','inner frame','neck bridge','switch slider','battery','main board','USB-C charger','hip roll servo L','hip roll servo R','flipper servo L','flipper servo R'],[(9,(0,5,95),(80,60,40))],T_)
hk=['head','face plate','beak','eye R','eye L','tuft','head frame','head turn servo','speaker','camera','head board']
piece('head',hk,[(3,(0,0,140),(40,40,30))],[hull(sp('head','face plate'),90),hull(sp('beak'),50),hull(sp('tuft'),50)],'torso',J('head_yaw',(0,0,P['neck_z']),[0,0,1],-P['yaw_max'],P['yaw_max']))
for n,s,side in(('L',1,'left'),('R',-1,'right')):
    piece(side+'_flipper',['flipper '+n,'flipper cap '+n],[(.5,(s*56,0,P['shoulder_z']),(6,10,10))],[hull(sp('flipper '+n,'flipper cap '+n),80)],'torso',J(side+'_flipper',(s*P['shoulder_x'],0,P['shoulder_z']),[0,-1,0],*P['flip_range']))
for n,s,side in(('L',1,'left'),('R',-1,'right')):
    H=(s*HX,0,HZ); A=(s*HX,0,AZ); Q=sp('shin '+n); relz=Q[:,2]-AZ; fo=sp('foot '+n)
    piece(side+'_hip',['hip bracket '+n,'hip pitch servo '+n],[(2,(s*HX,0,HZ+8),(28,20,30))],[hull(np.vstack([sp('hip bracket '+n),boxpts('hip pitch servo '+n)]),40)],'torso',J(side+'_hip_roll',H,[1,0,0],-P['lim_roll'],P['lim_roll']))
    piece(side+'_shank',['shin '+n,'ankle servo '+n],[(2,(s*HX,0,AZ+15),(28,20,30))],[hull(np.vstack([Q[relz<29],boxpts('ankle servo '+n)]),50)]+[hull(Q[(relz>24)&(t*(Q[:,0]-s*HX)>13)],40) for t in(-1,1)],side+'_hip',J(side+'_hip_pitch',H,[0,1,0],*P['lim_pitch']))
    # sole: points on the true curve, plus the outline above it
    lowf=fo[fo[:,2]<FZ+14]; gx,gy=np.meshgrid(np.linspace(1,43,8),np.linspace(-42,30,10)); gx=s*gx.ravel(); gy=gy.ravel(); gz=FZ+(gx-s*HX)**2/88+(gy+6)**2/258; F_=np.stack([gx,gy,gz],1); on=ins(P1['foot '+n][0],F_+[0,0,.3+P['pad']])<.9; F_=F_[on]
    piece(side+'_foot',['foot '+n],[(1,(s*HX,0,AZ),(34,10,10)),(round(rep['pad_cm3 '+n]*1.2,1),(s*HX,-6,FZ+2.5),(34,60,1))],[hull(lowf,50,F_)]+[hull(fo[(fo[:,2]>FZ+13)&(t*(fo[:,0]-s*HX)>13)&(np.abs(fo[:,1])<12)],40) for t in(-1,1)],side+'_shank',J(side+'_ankle',A,[0,1,0],-P['lim_ankle'],P['lim_ankle']))
tot_=sum(p_['mass'] for p_ in pieces); json.dump({'about':'Made by mechanical/cad/export_sim.py. Nothing has been weighed: every mass is a datasheet value, an estimate or comes from the 3D model.','pieces':pieces},open(os.path.join(simdir,'body.json'),'w'),indent=1)
print('SIM total g',round(tot_*1000,1),[(p_['name'],round(p_['mass']*1000,1),p_['centre'],len(p_['meshes'])) for p_ in pieces])
