"""Buildable penguin: thin shell around boxes for the real parts. All sizes in mm, x=side, -y=front, z=up.
Change P and rerun: python penguin_fit.py VOXEL OUTDIR"""
import numpy as np, sys, json, itertools
from skimage.measure import marching_cubes
P=dict(height=210, wall=1.0, wall_head=0.9, wall_leg=1.2, hip_half=22, ankle_z=18.5, leg=45,      # sizes from docs/concept-design.md
  foot_len=72, foot_w=42, roll_max=20, pitch_max=30, clear=2.0, neck_z=119, yaw_max=45, flip_out=28, hub=4.0, shoulder_z=112.1, flip_len=55, shoulder_x=52.5, bottom_z=33, gap=0.25,
  servo=(12.1,23.2,25.25), servo_shaft=6.0,      # Feetech SCS0009; shaft offset is a guess
  battery=(60,17,25), pcb=(84,58,17.6), xiao=(21,15,17.8), cam=(8.5,6,8.5), speaker=(28,6,28), ear=32.5, pla=1.24)   # ear: servo length across its mounting ears, typical for this size
vox=float(sys.argv[1]); out=sys.argv[2]
S=P['height']/2.784; HX=P['hip_half']; HZ=P['ankle_z']+P['leg']
ax=[np.arange(a,b,vox,dtype=np.float32) for a,b in((-92,92),(-76,78),(-2,214))]
G=np.meshgrid(*ax,indexing='ij',sparse=True)
V=lambda *a:np.array(a,np.float32)
def ell(p,c,r):
    q=[p[i]-c[i] for i in range(3)]
    k0=np.sqrt(sum((q[i]/r[i])**2 for i in range(3))); k1=np.sqrt(sum((q[i]/r[i]**2)**2 for i in range(3)))+1e-6
    return k0*(k0-1)/k1
def smin(a,b,k):
    h=np.maximum(k-np.abs(a-b),0)/k; return np.minimum(a,b)-h*h*k*.25
def smax(a,b,k): return -smin(-a,-b,k)
def cone(p,a,b,ra,rb):
    a=V(*a);b=V(*b);ab=b-a; t=np.clip(sum((p[i]-a[i])*ab[i] for i in range(3))/(ab@ab),0,1)
    return np.sqrt(sum((p[i]-a[i]-t*ab[i])**2 for i in range(3)))-(ra+(rb-ra)*t)
def box(p,c,s,r=0):
    q=[np.abs(p[i]-c[i])-s[i]/2+r for i in range(3)]
    return np.sqrt(sum(np.maximum(v,0)**2 for v in q))+np.minimum(np.maximum(np.maximum(q[0],q[1]),q[2]),0)-r
def bez(t,B):
    B=[V(*q) for q in B]; s=1-t; return s**3*B[0]+3*s*s*t*B[1]+3*s*t*t*B[2]+t**3*B[3]
U=lambda p:[p[i]/S for i in range(3)]
# ---- the look (same shapes as design/concept), in concept units
def torso(p): return ell(p,(0,.02,.96),(.81,.745,.72))
def head(p): return smin(ell(p,(0,0,1.98),(.70,.58,.56)),ell(p,(0,-.02,1.80),(.74,.58,.42)),.12)
def tail(p): return cone(p,(0,.52,.62),(0,.86,.57),.17,.06)
def crest(p):
    d=None
    for w,h,r0 in((.24,.25,.095),(-.15,.15,.075)):
        B=[(0,.02,2.42),(w*.05,.02,2.50+h*.5),(w*.45,.02,2.52+h),(w,.02,2.50+h*.80)]; ts=np.linspace(0,1,12)
        for a,b in zip(ts[:-1],ts[1:]):
            c=cone(p,bez(a,B),bez(b,B),r0*(1-.4*a),r0*(1-.4*b)); d=c if d is None else smin(d,c,.01)
    return d
def face(x,z):
    l=np.minimum(np.hypot(x-.235,z-2.03),np.hypot(x+.235,z-2.03))-.265
    return smin(l,(np.sqrt((x/.44)**2+((z-1.80)/.24)**2)-1)*.27,.10)
def belly(x,z): return (np.sqrt((x/.53)**2+((z-.90)/.56)**2)-1)*.5
def beak(p):
    x,y,z=p
    b=smin(ell(p,(0,-.56,1.785),(.215,.25,.155)),ell(p,(0,-.62,1.845),(.11,.21,.075)),.05)
    m=np.maximum((z-1.785-.9*x*x)/np.sqrt(1+(1.8*x)**2),(1.705+2.4*x*x-z)/np.sqrt(1+(4.8*x)**2))
    return smax(b,-np.maximum(m,y+.50),.022)
def rotell(p,c,r,axis,front):
    a=V(*axis);a/=np.linalg.norm(a); f=V(*front); f-=a*(f@a); f/=np.linalg.norm(f); w=np.cross(a,f)
    return ell([sum((p[i]-c[i])*u[i] for i in range(3)) for u in(w,f,a)],(0,0,0),r)
FL={-1:((-.82,-.06,.98),(-.42,-.12,-.9),(.45,-1,0)),1:((.88,-.08,1.46),(.72,-.12,.62),(-.1,-1,0))}
def flip(p,s): return rotell(p,FL[s][0],(.19,.10,.38),FL[s][1],FL[s][2])
def norm(d):   # turn a rough field into true distance near the surface
    g=np.gradient(d,vox); n=np.sqrt(sum(v*v for v in g)); return d/np.clip(n,.35,3)
# ---- legs and feet, sized for the servos
LX=P['servo'][2]/2+0.4+P['wall_leg']; LR=13.8                         # leg half width; radius round each joint axis
def cap(p,lo,hi,R,hx,c,rd=2):     # rounded bar between two side-to-side axes
    z=np.clip(p[2],lo,hi); d=np.sqrt(p[1]**2+(p[2]-z)**2)-R; return smax(d,np.abs(p[0]-c)-hx,rd*2)
def leg(p,s): return cap(p,P['ankle_z'],HZ,LR,LX,s*HX)
def sole(p,s): return (p[0]-s*HX)**2/88+(p[1]+6)**2/258                # same curvature as the simulated foot
def footsolid(p,s):
    c=s*HX; hw=P['foot_w']/2; L=P['foot_len']; f=ell(p,(c,-4,9),(hw,L/2-2,11))
    for k in(-1,0,1):
        f=smin(f,cone(p,(c+k*5,-12,10),(c+k*12.5,-6-L/2+6.5+2.5*abs(k),9.5),8.5,7.5),4)
    f=smin(f,smax(cap(p,P['ankle_z'],P['ankle_z'],LR+3.4,20.2,c),p[2]-30,3),5)
    return np.maximum(smax(f,sole(p,s)-p[2],1.5),1.0-s*p[0])
def leg_hole(p,s):                # room for the leg to tilt inside the foot
    d=None
    for a in np.radians(np.arange(-35,36,7)):
        y,z=p[1],p[2]-P['ankle_z']; q=[p[0],y*np.cos(a)-z*np.sin(a),y*np.sin(a)+z*np.cos(a)+P['ankle_z']]
        e=cap(q,P['ankle_z'],HZ,LR+.5,LX+.5,s*HX); d=e if d is None else np.minimum(d,e)
    return d
def foot(p,s): return footsolid(p,s)
def carrier(p,s):                 # U bracket: rolls with the leg, leg pitches inside it
    c=s*HX; o=cap(p,HZ,HZ,9,99,c); chk=np.maximum(o,np.maximum(LX+.5-np.abs(p[0]-c),np.abs(p[0]-c-s*.9)-LX-3.4))
    back=box(p,(c+s*.9,LR+1.7,HZ),(2*LX+6.8,2.2,18),1); arm=np.maximum(np.maximum(np.abs(p[0]-c-s*.9)-LX-3.4,LX+.5-np.abs(p[0]-c)),np.maximum(np.abs(p[2]-HZ)-9,np.maximum(-p[1],p[1]-LR-2.8)))
    return np.minimum(np.minimum(chk,back),arm)
def posed(fn,s,roll,pitch,level=False):
    r,t=np.radians(roll),np.radians(pitch); x,y,z=G[0]-s*HX,G[1],G[2]-HZ
    x1=x*np.cos(r)+z*np.sin(r); z1=-x*np.sin(r)+z*np.cos(r)           # undo roll (axis y)
    if level: y2=y+P['leg']*np.sin(t); z2=z1-P['leg']*(1-np.cos(t))   # ankle keeps the foot flat
    else: y2=y*np.cos(t)+z1*-np.sin(t); z2=y*np.sin(t)+z1*np.cos(t)
    return fn([x1+s*HX,y2,z2+HZ],s)
print('sampling',G[0].size*G[1].size*G[2].size/1e6,'M points',flush=True)
u=U(G)
B0=smin(smin(torso(u),ell(u,(0,.01,1.52),(.68,.655,.32)),.25),head(u),.30); B0=smin(B0,tail(u),.12)
pat=np.minimum(face(u[0],u[2]),belly(u[0],u[2])); st=np.clip(-pat/.03+.5,0,1); st=st*st*(3-2*st)
B0=B0-.010*st*(u[1]<-.05)
body=norm(B0*S); inner=body+np.where(G[2]>P['neck_z'],P['wall_head'],P['wall'])
# parts inside ------------------------------------------------------------
w,l,h=P['servo']; o=P['servo_shaft']; parts={}
for s,n in((-1,'R'),(1,'L')):
    parts['ankle servo '+n]=((s*HX,0,P['ankle_z']-o+l/2),(h,w,l))
    parts['hip pitch servo '+n]=((s*HX,0,HZ+o-l/2),(h,w,l))
    parts['hip roll servo '+n]=((s*HX,21.2+h/2,HZ-o+l/2),(w,h,l))
parts['battery']=((0,-31,80),P['battery']); parts['main board']=((0,11,98),P['pcb'])
for s,n in((-1,'R'),(1,'L')): parts['flipper servo '+n]=((s*(P['shoulder_x']-4.6-h/2),l/2-o,P['shoulder_z']),(h,l,w))
parts['USB-C charger']=((0,35,74),(20,33,8))
parts['head turn servo']=((0,l/2-o,P['neck_z']+6.2+h/2),(w,l,h))
parts['speaker']=((0,-33,134),P['speaker']); ez=2.03*S
parts['camera']=((-.245*S,-.525*S+5,ez),P['cam']); parts['head board']=((-.245*S,-.525*S+18,ez),(21,17.8,15))
chf={'main board':10}
fixed=[k for k in parts if 'ankle' not in k and 'pitch' not in k]
def pts(c,z,ch=0):
    hx,hy,hz=[v/2 for v in z]; xy=[(sx*hx,sy*(hy-ch)) for sx in(-1,1) for sy in(-1,1)]+[(sx*(hx-ch),sy*hy) for sx in(-1,1) for sy in(-1,1)]+[(0,hy),(0,-hy),(hx,0),(-hx,0),(0,0)]
    return np.array([(c[0]+a,c[1]+b,c[2]+k*hz) for a,b in xy for k in(-1,0,1)])
from scipy.ndimage import map_coordinates
samp=lambda F,q:map_coordinates(F,[(q[:,i]-ax[i][0])/vox for i in range(3)],order=1)
def earbox(k,c,z):
    if 'roll' in k: return (w,2.5,P['ear'])
    if 'flipper' in k: return (2.5,P['ear'],w)
    if 'head' in k: return (w,P['ear'],2.5)
    return (2.5,w,P['ear'])
ears={k:(c,earbox(k,c,z)) for k,(c,z) in parts.items() if 'servo' in k}
rep={'parts':{}}
for k in fixed: rep['parts'][k]=round(float(-samp(body,pts(*parts[k],chf.get(k,0))).max()-P['wall']),1)
# leg sweep ---------------------------------------------------------------
Gf=G; st_=max(1,int(round(1.6/vox))); G=[g.take(range(0,g.size,st_),axis=k) for k,g in enumerate(Gf)]
sw=None
for s in(-1,1):
    for r in np.linspace(-P['roll_max'],P['roll_max'],5):
        for t in np.linspace(-P['pitch_max'],P['pitch_max'],7):
            d=np.minimum(posed(leg,s,r,t),posed(foot,s,r,t,True)); d=np.minimum(d,posed(carrier,s,r,0)); sw=d if sw is None else np.minimum(sw,d)
G=Gf; cf=sw; tx=[np.arange(g.size,dtype=np.float32)/st_ for g in G]
for k in range(3):                       # linear interpolation, one axis at a time
    i0=np.minimum(tx[k].astype(int),cf.shape[k]-2); w1=(tx[k]-i0).reshape([-1 if m==k else 1 for m in range(3)]); cf=cf.take(i0,k)*(1-w1)+cf.take(i0+1,k)*w1
sw=cf.astype(np.float32)
rep['sweep_to_part']={k:round(float(samp(sw,pts(*parts[k],chf.get(k,0))).min()),1) for k in fixed}
# shell -------------------------------------------------------------------
shell=np.maximum(body,-inner); hs=np.clip((np.abs(G[0])-28)/14,0,1); hem=P['bottom_z']+18*hs*hs*(3-2*hs); keep=np.maximum(P['clear']-sw,hem-G[2]); rep['sweep_cuts_above_hem_mm3']=round(float(((shell<0)&(P['clear']-sw>0)&(G[2]>hem+.5)).sum())*vox**3,1)
rep['shell_removed_pct']=round(100*float(((shell<0)&(keep>0)).sum()/(shell<0).sum()),1)
rep['removed_top_z']=round(float((G[2]+0*shell)[(shell<0)&(keep>0)].max()),1)
shell=np.maximum(shell,keep)
g=P['gap']; X,Y,Z=G; fr=(Y+.05*S); F=face(u[0],u[2])*S; BE=belly(u[0],u[2])*S
hatch=np.maximum(BE,fr); mask=np.maximum(F,fr)
eye=lambda s:np.sqrt((X-s*.245*S)**2+(Z-ez)**2)-.112*S
eyes=np.minimum(eye(-1),eye(1)); eyecut=np.maximum(eyes,Y+.2*S)
bk=norm(beak(u)*S); bkin=np.maximum(bk,-(bk+P['wall'])); mouth=np.maximum(ell(u,(0,-.56,1.79),(.13,.3,.045))*S,Y+.3*S)
up=P['neck_z']-Z
P1={}
P1['head']=(np.maximum(np.maximum(shell,up+g),-(mask-g)),'86C3EE')
P1['face plate']=(np.maximum(np.maximum(np.maximum(shell,mask+g),-eyecut),-mouth),'F6F6F4')
shaft=np.sqrt(Y**2+(Z-P['shoulder_z'])**2)-5.5; shaft=np.maximum(shaft,40-np.abs(X))
P1['body']=(np.maximum(np.maximum(np.maximum(shell,-up+g),-(hatch-g)),-shaft),'86C3EE')
P1['belly hatch']=(np.maximum(np.maximum(shell,-up+g),hatch+g),'F6F6F4')
fl=np.maximum(np.maximum(bk-2.5,body+P['wall']+.15),-(body+P['wall']+1.6)); fl=np.maximum(fl,-np.maximum(mouth,-99))
P1['beak']=(np.minimum(np.maximum(bk,-(body+P['wall']+1)),fl),'F9A15A'); P1['face plate']=(np.maximum(np.maximum(P1['face plate'][0],up+g),-(bk-.2)),'F6F6F4')
cr=norm(crest(u)*S); P1['tuft']=(np.maximum(np.maximum(cr,-body),-(cr+1.0)),'86C3EE')
for s,n in((-1,'R'),(1,'L')):
    a=np.radians(P['flip_out']); Lf=P['flip_len']; sh=np.array([s*P['shoulder_x'],0,P['shoulder_z']]); ax_=np.array([s*np.sin(a),0,-np.cos(a)])
    base=sh+np.array([s*(5.0+P['hub']),0,0]); f=rotell(G,tuple(base+ax_*(Lf*.52)),(14.5,6.2,Lf*.50),tuple(ax_),(s*1.0,0,0.01))
    f=smin(f,cone(G,tuple(sh+np.array([s*(2.5+P['hub']),0,0])),tuple(base+ax_*8),7.5,6.5),8); f=np.maximum(f,P['shoulder_x']+1.0-s*G[0]); f=norm(f)
    P1['flipper '+n]=(np.maximum(f,-(f+1.0)),'86C3EE')
    d=norm(leg(G,s)); d=np.maximum(d,-(d+P['wall_leg']))
    for zz in(P['ankle_z'],HZ): d=np.maximum(d,4.6-np.sqrt(Y**2+(Z-zz)**2))              # openings for the servo horn and the bearing bolt
    P1['leg front '+n]=(np.maximum(d,Y+.1),'86C3EE'); P1['leg back '+n]=(np.maximum(d,.1-Y),'86C3EE')
    f=norm(footsolid(G,s)); hole=norm(leg_hole(G,s)); 
    P1['foot '+n]=(np.maximum(np.maximum(f,np.minimum(-(f+1.0),hole-1.2)),-hole),'D62F2B')
    P1['hip bracket '+n]=(carrier(G,s),'8A8F98')
    P1['eye '+n]=(np.maximum(ell(u,(s*.245,-.535,2.03),(.112,.075,.112))*S,-(ell(u,(s*.245,-.535,2.03),(.112,.075,.112))*S+1.0)),'060607')
# inner frame: servo cradles, deck and battery tray
fr_=np.minimum(np.maximum(np.maximum(box(G,(0,11,87.4),(80,56,1.6),0),(np.abs(X)+np.abs(Y-11)-58)/1.41),-np.minimum(box(G,(0,10,87),(56,36,9),6),1e3)),np.maximum(box(G,(0,-18.6,78),(56,1.6,20)),-box(G,(0,-18.6,77),(36,9,11),2)))
for s in(-1,1): fr_=np.minimum(fr_,np.minimum(box(G,(s*HX,34,82.5),(18,14,9)),box(G,(s*26,-18,87.2),(8,8,2))))

for s,n in((-1,'R'),(1,'L')):
    c,z=parts['hip roll servo '+n]; q=box(G,c,[v+.4 for v in z]); fr_=np.minimum(fr_,np.maximum(np.maximum(q-1.2,-q),-(Y-21.2)))
c,z=parts['battery']; q=box(G,c,[v+1 for v in z]); fr_=np.minimum(fr_,np.maximum(np.maximum(q-1.0,-q),Z-(c[2]+2)))
fr_=np.maximum(fr_,-(np.min([box(G,c,[v+.3 for v in z]) for k,(c,z) in parts.items() if 'roll' in k]+[box(G,c,[v+.6 for v in z]) for k,(c,z) in ears.items() if 'roll' in k],0))); P1['inner frame']=(np.maximum(fr_,P['clear']/2-sw),'8A8F98')
zb=P['neck_z']+.8; br=np.minimum(box(G,(0,10.5,zb),(14,66,2)),box(G,(0,5.5,zb),(100,14,2)))
br=np.minimum(br,np.minimum(box(G,(-5,-21,103),(18,1.6,34)),box(G,(8,42.6,103),(18,1.8,34)))); br=np.maximum(br,inner+.6)
P1['neck bridge']=(br,'8A8F98')
c,z=parts['head turn servo']; q=box(G,c,[v+.6 for v in z]); hf=np.maximum(np.maximum(q-1.2,-q),np.abs(Z-c[2])-5)
hf=np.minimum(hf,np.maximum(box(G,(0,c[1],c[2]),(120,12,2)),-q)); hf=np.maximum(np.maximum(hf,inner+.3),-(box(G,*ears['head turn servo'])-.4)); P1['head frame']=(hf,'8A8F98')
import trimesh
lg=norm(leg(G,1)); rep['leg_servo_clear']={k:[round(float(-samp(lg,pts(c,z)).max()-P['wall_leg']),1),round(float(-samp(lg,pts(*ears[k])).max()-P['wall_leg']),1)] for k,(c,z) in parts.items() if k in('ankle servo L','hip pitch servo L')}
a,b=parts['ankle servo L'][0][2]+P['ear']/2,parts['hip pitch servo L'][0][2]-P['ear']/2; rep['ears_gap_ankle_to_hip']=round(b-a,2)
rep['left_right_leg_gap']=round(2*(HX-LX),1); rep['left_right_bracket_gap']=round(2*(HX-LX-2.5),1); 
def surfpts(d):
    v,_,_,_=marching_cubes(d,0,spacing=(vox,)*3); return (v+V(*[a[0] for a in ax]))[::4]
fp=surfpts(P1['flipper L'][0]); hp=np.vstack([surfpts(P1[k][0]) for k in('beak','face plate','head')]); headf=np.minimum(np.maximum(body,up),np.maximum(bk,-1e9))
ins=lambda F,q:map_coordinates(F,[(q[:,i]-ax[i][0])/vox for i in range(3)],order=1,mode='nearest')
rep['flipper']={}
for th in range(-60,181,15):
    t=np.radians(th); q=fp.copy(); y,z=fp[:,1],fp[:,2]-P['shoulder_z']; q[:,1]=y*np.cos(t)+z*np.sin(t); q[:,2]=-y*np.sin(t)+z*np.cos(t)+P['shoulder_z']   # + swings forward and up
    far=(np.hypot(y,z)>9); vals=[float(ins(body,q)[far].min())]
    for yw in(-45,-22,22,45):
        w_=np.radians(yw); k=q.copy(); k[:,0]=q[:,0]*np.cos(w_)+q[:,1]*np.sin(w_); k[:,1]=-q[:,0]*np.sin(w_)+q[:,1]*np.cos(w_); vals.append(float(ins(headf,k)[far].min()))
    rep['flipper'][th]=[round(vals[0],1),round(min(vals[1:]),1),round(float(ins(sw,q).min()),1)]
bodyonly=np.maximum(body,-up+.01); rep['head_turn']={}
for yw in(0,15,30,45):
    w_=np.radians(yw); k=hp.copy(); k[:,0]=hp[:,0]*np.cos(w_)-hp[:,1]*np.sin(w_); k[:,1]=hp[:,0]*np.sin(w_)+hp[:,1]*np.cos(w_); rep['head_turn'][yw]=round(float(ins(bodyonly,k).min()),2)
ring=[]
for an in np.radians(np.arange(0,360,5)):
    t=np.linspace(20,70,400); q=np.stack([t*np.sin(an),-t*np.cos(an),0*t+P['neck_z']],1); ring.append(t[np.argmax(ins(body,q)>0)])
ring=np.array(ring); rep['seam_radius']=[round(float(ring.min()),1),round(float(ring.max()),1)]; rep['seam_step_at_45']=round(float(np.abs(ring-np.roll(ring,9)).max()),1)
rep['left_right_foot_gap']=2.0
tot=0; cm=0; W={}
for k,(d,c) in P1.items():
    v,f,_,_=marching_cubes(d,0,spacing=(vox,)*3); v=v+V(*[a[0] for a in ax]); m=trimesh.Trimesh(v,f[:,::-1])
    if m.volume<0: m.invert()
    cc=m.split(only_watertight=False); big=[q for q in cc if abs(q.volume)>.03*abs(m.volume)]
    if 1: m=trimesh.util.concatenate(big) if big else m
    vc=float(np.clip(.5-d/vox,0,1).sum())*vox**3/1000*P['pla']; g_=vc; W[k]=dict(g=round(g_,1),size=[int(round(e)) for e in m.extents],pieces=len(big),watertight=bool(m.is_watertight),color=c)
    tot+=g_; cm=cm+g_*m.center_mass; m.export(f"{out}/{k.replace(' ','_')}.stl")
ov={}
B={k:box(G,c,z) for k,(c,z) in parts.items()}; B['main board']=np.maximum(B['main board'],(np.abs(X)+np.abs(Y-11)-61)/1.41); B['battery plug room']=box(G,(18,-29,98.5),(12,22,9)); B.update({k+' ears':box(G,*ears[k]) for k in ears}); A={k:v[0] for k,v in P1.items()}; allp={**A,**B}
for p_,q_ in itertools.combinations(allp,2):
    if q_.startswith(p_): continue
    n_=float(((allp[p_]<-.25)&(allp[q_]<-.25)).sum())*vox**3
    if n_>4: ov[p_+' x '+q_]=round(n_)
rep['overlaps_mm3']=ov
rep['printed']=W; rep['printed_total_g']=round(tot,1)
mass={'servo':13.2,'battery':46,'main board':31,'speaker':12,'camera':1,'head board':6,'USB-C charger':3}   # board figures from docs/concept-design.md
em=0
for k,(c,z) in parts.items():
    m=mass['servo'] if 'servo' in k else mass[k]; em+=m; cm=cm+m*np.array(c)
rep['electronics_g']=round(em,1); rep['wires_screws_g']=25; rep['total_g']=round(em+tot+25,0); rep['com_mm']=[round(float(v),1) for v in cm/(em+tot)]; rep['boxes']={k:[list(map(float,c)),list(map(float,z))] for k,(c,z) in parts.items()}
json.dump(rep,open(out+'/fit.json','w'),indent=1)
r=dict(rep); r.pop('boxes'); r['printed']={k:(v['g'],v['size'],v['pieces'],v['watertight']) for k,v in W.items()}; print(json.dumps(r,indent=0))
