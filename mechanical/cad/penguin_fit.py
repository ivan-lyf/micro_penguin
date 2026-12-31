"""Buildable penguin: thin shell around boxes for the real parts. All sizes in mm, x=side, -y=front, z=up.
Change P and rerun: python penguin_fit.py VOXEL OUTDIR"""
import numpy as np, sys, json, itertools
from skimage.measure import marching_cubes
P=dict(lim_roll=20, lim_pitch=(-75,30), lim_ankle=45, fold=70, toe_gap=1.5, flip_range=(-100,180),   # joint limits in degrees for the simulation; hip pitch minus is foot forward
  height=210, raised=6, # the body was drawn for 210 mm; the hip servos lift it by 6 mm. All sums below are in body coordinates, where the floor is at -6
  wall=1.2, wall_head=1.0, wall_leg=1.0, hip_half=22, ankle_z=12.5, leg=45, floor=-6, pad=1.0,   # pad: rubber sheet glued under each foot; the printed sole is that much higher
       # ankle axis is 18.5 above the floor
  foot_len=72, foot_w=42, roll_max=20, pitch_max=30, clear=2.0, neck_z=119.5, yaw_max=45, flip_out=28, hub=4.0, shoulder_z=111.6, flip_len=78, flip_gap=58.3, flip_mid=40, flat=5.0,   # servo's middle position is with the flipper 40 degrees forward; flat side of the adapter, from its centre
  flip_wall=99, shoulder_x=52.5, bottom_z=42, side_z=51, gap=0.25,
  servo=(12.1,23.3,25.6), servo_shaft=5.95,     # Feetech SCS0009, measured in the maker's STEP file SCS009-20230110-S
  ear_mid=4.85, ear_t=1.6, hole=14.25, tip=15.7, # along the shaft from the case centre: ear plane, shaft tip; screw holes +-14.25 along the case
  horn_r=6.2, horn_t=2.0, hub_r=3.2, hub_len=2.4, horn_hole=4.7,   # pocket for a small printed adapter; only the adapter depends on the real horn
  leg_shift=1.3, pilot=0.8, insert=1.75,
  hd_case=(23,20), hd_near=9.5, hd_far=24.5, hd_disc=8, hd_face=14.5, hd_g=22, # leg servo Feetech HD-1910-C001, from the maker's STEP file: case 23 along the shaft, 20 wide, 34 long, a 16 mm output disc on both sides
  hd_up=22.5, hd_low=-7.5, hd_side=8, hd_pcd=6, m2=1.1,          # case screw holes measured from the shaft; disc screw circle radius; clearance hole radius
  battery=(60,17,25), pcb=(84,58,17.6), xiao=(21,15,17.8), cam=(8.5,6,8.5), speaker=(28,6,28), ear=32.5, plastic=1.05, fill=.25)
vox=float(sys.argv[1]); out=sys.argv[2]
S=P['height']/2.784; HX=P['hip_half']; HZ=P['ankle_z']+P['leg']
ax=[np.arange(a,b,vox,dtype=np.float32) for a,b in((-106,106),(-76,78),(-8,214))]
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
# ---- legs and feet, built round the leg servos. rel = distance outward from the leg's own middle
def cyl(p,k,c,R,lo,hi):           # cylinder along axis k through point c, from lo to hi
    a,b=[m for m in range(3) if m!=k]; return np.maximum(np.sqrt((p[a]-c[a])**2+(p[b]-c[b])**2)-R,np.maximum(lo-p[k],p[k]-hi))
def rng(v,lo,hi): return np.maximum(lo-v,v-hi)
AZ=P['ankle_z']; FZ=P['floor']; HF_=P['hd_face']; q4=[(sx*P['hd_pcd']*.7071,sy*P['hd_pcd']*.7071) for sx in(-1,1) for sy in(-1,1)]
def cap(p,lo,hi,R,hx,c,rd=2):     # rounded bar between two side-to-side axes
    z=np.clip(p[2],lo,hi); d=np.sqrt(p[1]**2+(p[2]-z)**2)-R; return smax(d,np.abs(p[0]-c)-hx,rd*2)
def sole(p,s): return FZ+(p[0]-s*HX)**2/88+(p[1]+6)**2/258             # same curvature as the simulated foot
def bb(q,*lohi): return box(q,[(a+b)/2 for a,b in lohi],[b-a for a,b in lohi])
def arms(q,a,b,lo,hi,R): z=np.clip(q[2],lo,hi); return np.maximum(np.sqrt(q[1]**2+(q[2]-z)**2)-R,rng(np.abs(q[0]),a,b))
def disc_holes(q,up):             # four screws, room for the shaft end, and a groove so the arm can slide on
    d=cyl(q,0,(0,0,0),3.0,-40,40); g_=np.maximum(np.maximum(np.abs(q[1])-3.0,-up*q[2]),HF_+1.1-99+np.abs(np.abs(q[0])-HF_-1.1+99)); g_=np.maximum(np.maximum(np.abs(q[1])-3.0,-up*q[2]),np.abs(q[0])-HF_-1.1)
    d=np.minimum(d,g_)
    for a,b in q4: d=np.minimum(d,cyl(q,0,(0,a,b),P['m2'],-40,40))
    return d
def notch(q): return bb(q,(-15,-11),(-9.2,9.2),(2.5,14.5))          # the two servo plugs and their wires, on the inner side
def case_holes(q,k): return np.minimum.reduce([cyl(q,k,(0,t*P['hd_side'],P['hd_up']) if k==0 else (t*P['hd_side'],0,P['hd_up']),P['m2'],-40,40) for t in(-1,1)])
def flipseat(q,c,floor):         # like hornseat, but the adapter has one flat side, so it goes in only one way
    a=np.radians(P['flip_mid']); y,z=q[1]-c[1],q[2]-c[2]; al=y*np.sin(a)-z*np.cos(a); ac=y*np.cos(a)+z*np.sin(a); rad=np.sqrt(y**2+z**2); x=q[0]    # al: along the screw line, ac: across it
    d=np.maximum(np.maximum(rad-P['horn_r'],ac-P['flat']),rng(x,floor,floor+P['horn_t']+.1)); d=np.minimum(d,np.maximum(rad-P['horn_r'],floor+P['horn_t']-x)); d=np.minimum(d,np.maximum(rad-P['hub_r'],rng(x,floor-9,floor+9)))
    for t in(-1,1): d=np.minimum(d,np.maximum(np.sqrt((al-t*P['horn_hole'])**2+ac**2)-P['pilot'],rng(x,floor-9,floor+9)))
    return d
def loc(p,s,z): return [s*(p[0]-s*HX),p[1],p[2]-z]
def leg(p,s,holes=False):         # the shin: a sleeve over the ankle servo and two arms up to the hip pitch discs
    q=loc(p,s,AZ); h=P['leg']; d=np.minimum(bb(q,(-17.1,17.1),(-10.4,10.4),(24.8,27.4)),np.maximum(arms(q,HF_+.1,17.1,25,h,9),24.8-q[2]))
    d=np.minimum(d,np.minimum(np.maximum(np.maximum(rng(np.abs(q[0]),11.8,14),np.abs(q[1])-11.5),rng(q[2],11,27.4)),np.maximum(np.maximum(rng(np.abs(q[1]),10.3,11.5),np.abs(q[0])-14),rng(q[2],-4,27.4))))
    d=np.maximum(d,np.where(q[2]<30,(np.abs(q[1])-6.6-(27.4-q[2])*.95)/1.38,-99))      # sloped top, so it passes under the hip roll servo when the leg swings back
    if holes:
        up=loc(p,s,HZ); d=np.maximum(d,-np.minimum(disc_holes(up,-1),np.minimum(case_holes(q,0),notch(q))))
    return d
def inshoe(q):                    # everything of the shin and its servo that turns inside the foot
    return np.minimum(np.minimum(bb(q,(-12.1,12.1),(-10.4,10.4),(-9.9,40)),bb(q,(-14.6,14.6),(-12.15,12.15),(-4.6,40))),cyl(q,0,(0,0,0),8.5,-14.6,14.6))
def leg_hole(p,s):
    d=None; q=loc(p,s,AZ)
    for a in np.radians(np.arange(-P['lim_ankle']-3,P['lim_ankle']+4,3)):
        y,z=q[1],q[2]; e=inshoe([q[0],y*np.cos(a)-z*np.sin(a),y*np.sin(a)+z*np.cos(a)]); d=e if d is None else np.minimum(d,e)
    return d
def footsolid(p,s,pad=0):
    c=s*HX; hw=P['foot_w']/2; L=P['foot_len']; z0=FZ; f=ell(p,(c,-4,z0+9),(hw,L/2-2,11))
    for k in(-1,0,1):
        f=smin(f,cone(p,(c+k*5,-12,z0+10),(c+k*12.5,-6-L/2+6.5+2.5*abs(k),z0+9.5),8.5,7.5),4)
    f=smin(f,smax(cap(p,AZ,AZ,10.5,18.6,c,1),p[2]-AZ-10.5,3),5)
    return np.maximum(smax(f,sole(p,s)+pad-p[2],1.5),1.0-s*p[0])
def foot(p,s): return footsolid(p,s)
def hornseat(q,k,c,floor,sgn,deep=30):  # recess for the disc, hole for its hub, two screw holes; disc goes in from the +sgn side
    lo,hi=(floor,floor+deep) if sgn>0 else (floor-deep,floor); d=cyl(q,k,c,P['horn_r'],lo,hi); d=np.minimum(d,cyl(q,k,c,P['hub_r'],floor-9,floor+9))
    b=[m for m in range(3) if m!=k][0]
    for t in(-1,1):
        cc=list(c); cc[b]+=t*P['horn_hole']; d=np.minimum(d,cyl(q,k,cc,P['pilot'],floor-9,floor+9))
    return d
def carrier(p,s,holes=False):     # hip bracket: screwed to the roll servo's front disc, holds the pitch servo, which points up
    q=loc(p,s,HZ); d=np.minimum(bb(q,(-14,14),(10.3,13.2),(-9.5,24.6)),np.maximum(np.maximum(rng(np.abs(q[0]),11.75,14),rng(q[1],-10,13.2)),rng(q[2],12,24.6)))
    if holes:
        d=np.maximum(d,-np.minimum(np.minimum(case_holes(q,0),notch(q)),cyl(q,1,(0,0,0),3.0,-40,40)))
        for a,b in q4: d=np.maximum(d,-np.minimum(cyl(q,1,(a,0,b),P['m2'],0,40),cyl(q,1,(a,0,b),2.1,0,11.7)))
    return d
def posed(fn,s,roll,pitch,level=False,tilt=0):   # tilt: toes up, for a foot that is not flat
    r,t=np.radians(roll),np.radians(pitch); x,y,z=G[0]-s*HX,G[1],G[2]-HZ
    x1=x*np.cos(r)+z*np.sin(r); z1=-x*np.sin(r)+z*np.cos(r)           # undo roll (axis y)
    if level: y2=y+P['leg']*np.sin(t); z2=z1-P['leg']*(1-np.cos(t)); w_=np.radians(tilt); ya,za=y2,z2+P['leg']; y2=ya*np.cos(w_)-za*np.sin(w_); z2=ya*np.sin(w_)+za*np.cos(w_)-P['leg']   # ankle keeps the foot flat, or tilted
    else: y2=y*np.cos(t)+z1*-np.sin(t); z2=y*np.sin(t)+z1*np.cos(t)
    return fn([x1+s*HX,y2,z2+HZ],s)
print('sampling',G[0].size*G[1].size*G[2].size/1e6,'M points',flush=True)
u=U(G)
B0=smin(smin(torso(u),ell(u,(0,.01,1.52),(.69,.655,.32)),.25),head(u),.30); B0=smin(B0,tail(u),.12)
pat=np.minimum(face(u[0],u[2]),belly(u[0],u[2])); st=np.clip(-pat/.03+.5,0,1); st=st*st*(3-2*st)
B0=B0-.010*st*(u[1]<-.05)
body=norm(B0*S); inner=body+np.where(G[2]>P['neck_z'],P['wall_head'],P['wall'])
# parts inside ------------------------------------------------------------
w,l,h=P['servo']; o=P['servo_shaft']; parts={}; so=l/2-o; SV={}
for s,n in((-1,'R'),(1,'L')):      # case centre, shaft direction, long direction (towards the shaft end)
    SV['flipper servo '+n]=((s*(P['shoulder_x']-1.0-h/2),so,P['shoulder_z']),(0,s),(1,-1))
SV['head turn servo']=((0,so,P['neck_z']+4.8+h/2),(2,-1),(1,-1))
HD={}                             # leg servos: middle of the shaft, shaft direction; all three point up
for s,n in((-1,'R'),(1,'L')):
    HD['ankle servo '+n]=((s*HX,0,AZ),0); HD['hip pitch servo '+n]=((s*HX,0,HZ),0); HD['hip roll servo '+n]=((s*HX,13.3+HF_,HZ),1)
def legservo(k,gr=0,G_=None):
    c,e=HD[k]; g3=G if G_ is None else G_; z=[P['hd_case'][1]+2*gr]*3; z[e]=P['hd_case'][0]+2*gr; z[2]=34+2*gr
    return np.minimum(box(g3,(c[0],c[1],c[2]+7.5),z),cyl(g3,e,c,P['hd_disc']+gr,c[e]-HF_-gr,c[e]+HF_+gr))
def dims(k,along,longd):
    e,lg_=SV[k][1][0],SV[k][2][0]; v=[w]*3; v[e]=along; v[lg_]=longd; return tuple(v)
def shift(k,a,b=0):
    c=list(SV[k][0]); e,l_=SV[k][1],SV[k][2]; c[e[0]]+=a*e[1]; c[l_[0]]+=b*l_[1]; return tuple(c)
for k in SV: parts[k]=(SV[k][0],dims(k,h,l))
ears={k:(shift(k,P['ear_mid']),dims(k,P['ear_t'],P['ear'])) for k in SV}
def servo(k,gr=0):                # the real servo's outline, grown by gr
    e=SV[k][1]; c=SV[k][0]; d=np.minimum(box(G,c,[v+2*gr for v in parts[k][1]]),box(G,ears[k][0],[v+2*gr for v in ears[k][1]]))
    a=sorted((c[e[0]]+e[1]*10,c[e[0]]+e[1]*(P['tip']+gr))); return np.minimum(d,cyl(G,e[0],shift(k,0,so),2.0+gr,*a))
def posts(k,deep=7,wide=10):      # blocks under the two ears, and the pilot holes for M2 screws
    a=P['ear_mid']-P['ear_t']/2; d=None; q=None; e=SV[k][1]
    for t in(-1,1):
        dd=list(dims(k,deep,5.4)); wi=[m for m in range(3) if m not in(e[0],SV[k][2][0])][0]; dd[wi]=wide
        b=box(G,shift(k,a-deep/2,t*(P['hole']+.35)),dd); c=shift(k,0,t*P['hole']); lo,hi=sorted((c[e[0]]+e[1]*(a-min(deep-.8,7)),c[e[0]]+e[1]*(a+8)))
        p_=cyl(G,e[0],c,P['pilot'],lo,hi); d=b if d is None else np.minimum(d,b); q=p_ if q is None else np.minimum(q,p_)
    return d,q
for k,(c,e) in HD.items():
    z=[20.,20.,34.]; z[e]=23.; parts[k]=((c[0],c[1],c[2]+7.5),tuple(z))
parts['battery']=((0,-30.4,80),P['battery']); parts['main board']=((0,11,98),P['pcb']); parts['USB-C charger']=((0,36.8,78),(20,33,8))
parts['speaker']=((0,-33,136.5),P['speaker']); ez=2.03*S
parts['camera']=((-.245*S,-.525*S+3,ez),P['cam']); parts['head board']=((-15.5,-21.8,161.5),(17.8,15,21))   # stands up, camera facing the eye
chf={'main board':10}
fixed=[k for k in parts if 'ankle' not in k and 'pitch' not in k]
def pts(c,z,ch=0):
    hx,hy,hz=[v/2 for v in z]; xy=[(sx*hx,sy*(hy-ch)) for sx in(-1,1) for sy in(-1,1)]+[(sx*(hx-ch),sy*hy) for sx in(-1,1) for sy in(-1,1)]+[(0,hy),(0,-hy),(hx,0),(-hx,0),(0,0)]
    return np.array([(c[0]+a,c[1]+b,c[2]+k*hz) for a,b in xy for k in(-1,0,1)])
from scipy.ndimage import map_coordinates
samp=lambda F,q:map_coordinates(F,[(q[:,i]-ax[i][0])/vox for i in range(3)],order=1)
rep={'parts':{}}
for k in fixed: rep['parts'][k]=round(float(-samp(body,pts(*parts[k],chf.get(k,0))).max()-P['wall']),1)
# leg sweep ---------------------------------------------------------------
Gf=G; st_=max(1,int(round(1.6/vox))); G=[g.take(range(0,g.size,st_),axis=k) for k,g in enumerate(Gf)]
sw=None
for s in(-1,1):
    for r in np.linspace(-P['roll_max'],P['roll_max'],5):
        for t in np.arange(-P['lim_pitch'][1],-P['lim_pitch'][0]+1,7.5):       # here plus is foot forward
            d=np.minimum(posed(leg,s,r,t),posed(foot,s,r,t,True,max(0,t-P['lim_ankle']))); sw=d if sw is None else np.minimum(sw,d)
        sw=np.minimum(sw,posed(carrier,s,r,0))
ts=None                           # where the toes go when they fold towards the belly, for getting up
for s in(-1,1):
    for r in(-10,0,10):
        for t in np.arange(30,-P['lim_pitch'][0]+1,7.5):
            for f_ in(50,60,P['fold']):
                if abs(f_-t)<=P['lim_ankle']: d=posed(foot,s,r,t,True,f_); ts=d if ts is None else np.minimum(ts,d)
def finer(cf):
    tx=[np.arange(g.size,dtype=np.float32)/st_ for g in Gf]
    for k in range(3):
        i0=np.minimum(tx[k].astype(int),cf.shape[k]-2); w1=(tx[k]-i0).reshape([-1 if m==k else 1 for m in range(3)]); cf=cf.take(i0,k)*(1-w1)+cf.take(i0+1,k)*w1
    return cf.astype(np.float32)
ts=finer(ts); G=Gf; cf=sw; tx=[np.arange(g.size,dtype=np.float32)/st_ for g in G]
for k in range(3):                       # linear interpolation, one axis at a time
    i0=np.minimum(tx[k].astype(int),cf.shape[k]-2); w1=(tx[k]-i0).reshape([-1 if m==k else 1 for m in range(3)]); cf=cf.take(i0,k)*(1-w1)+cf.take(i0+1,k)*w1
sw=cf.astype(np.float32)
if '--save-sweep' in sys.argv: np.savez(out+'/sweep.npz',sw=sw[::2,::2,::2],ax=np.array([(a[0],2*vox) for a in ax]))
rep['sweep_to_part']={k:round(float(samp(sw,pts(*parts[k],chf.get(k,0))).min()),1) for k in fixed}
# shell -------------------------------------------------------------------
shell=np.maximum(body,-inner); hs=np.clip((np.abs(G[0])-28)/14,0,1); hem=P['bottom_z']+(P['side_z']-P['bottom_z'])*hs*hs*(3-2*hs); hem=np.minimum(hem+7*np.clip(-(G[1]+15)/15,0,1),P['side_z']); keep=np.maximum(P['clear']-sw,hem-G[2]); rep['sweep_cuts_above_hem_mm3']=round(float(((shell<0)&(P['clear']-sw>0)&(G[2]>hem+.5)).sum())*vox**3,1)
rep['shell_removed_pct']=round(100*float(((shell<0)&(keep>0)).sum()/(shell<0).sum()),1)
rep['removed_top_z']=round(float((G[2]+0*shell)[(shell<0)&(keep>0)].max()),1)
shell=np.maximum(shell,keep)
# toe pockets: hollows in the belly, lined with the same wall
front=np.maximum(G[1]+20,G[2]-100); liner=np.maximum(np.maximum(rng(ts,P['toe_gap'],P['toe_gap']+P['wall']),body+.2),np.maximum(np.maximum(P['clear']-sw,hem-G[2]),front))
rep['toe_pocket_to']={k:round(float(samp(ts,pts(*parts[k])).min()),1) for k in('battery','main board')}
shell=np.minimum(np.maximum(shell,np.minimum(P['toe_gap']-ts,-front)),liner)
shell=np.maximum(shell,-np.minimum.reduce([servo('flipper servo R',.3),servo('flipper servo L',.3)]+[box(G,parts[k][0],[v+.6 for v in parts[k][1]]) for k in('head board',)]))   # slightly thinner where a part sits close
g=P['gap']; X,Y,Z=G; fr=(Y+.05*S); F=face(u[0],u[2])*S; BE=belly(u[0],u[2])*S
hatch=np.maximum(BE,fr); mask=np.maximum(F,fr)
eye=lambda s:np.sqrt((X-s*.245*S)**2+(Z-ez)**2)-.112*S
eyes=np.minimum(eye(-1),eye(1)); eyecut=np.maximum(eyes,Y+.2*S)
bk=norm(beak(u)*S); bkin=np.maximum(bk,-(bk+P['wall'])); mouth=np.maximum(ell(u,(0,-.56,1.79),(.13,.3,.045))*S,Y+.3*S)
up=P['neck_z']-Z
P1={}
P1['head']=(np.maximum(np.maximum(shell,up+g),-(mask-g)),'86C3EE')
P1['face plate']=(np.maximum(np.maximum(np.maximum(shell,mask+g),-eyecut),-mouth),'F6F6F4')
shaft=np.sqrt(Y**2+(Z-P['shoulder_z'])**2)-7.6; shaft=np.maximum(shaft,40-np.abs(X))
P1['body']=(np.maximum(np.maximum(np.maximum(shell,-up+g),-(hatch-g)),-shaft),'86C3EE')
shr=np.sqrt(Y**2+(Z-P['shoulder_z'])**2); shr=np.maximum(np.maximum(rng(shr,7.35,10),body+.3),rng(np.abs(X),52.1,60)); P1['body']=(np.minimum(P1['body'][0],np.maximum(shr,-up+g)),'86C3EE')
P1['belly hatch']=(np.maximum(np.maximum(shell,-up+g),hatch+g),'F6F6F4')
fl=np.maximum(np.maximum(bk-2.5,body+P['wall']+.15),-(body+P['wall']+1.6)); fl=np.maximum(fl,-np.maximum(mouth,-99))
spc,spz=parts['speaker']; q=[X,Y,Z-spc[2]]; rr=np.sqrt(X**2+q[2]**2); y0=spc[1]-spz[1]/2      # three-sided clip for the speaker, on the back of the beak
side=np.maximum(np.abs(q[2])-6.5,body+P['wall']+.3); clip=np.maximum(rng(rr,14.25,15.35),Y-(y0+7.4)); ledge=np.maximum(rng(rr,12.8,15.35),Y-(y0-.1)); nub=np.maximum(rng(rr,13.6,15.35),rng(Y,y0+6.3,y0+7.4))
clip=np.maximum(np.minimum(np.minimum(clip,ledge),nub),side)
P1['beak']=(np.minimum(np.maximum(np.maximum(bk,-(bk+1.2)),-(body+P['wall']+1)),np.minimum(fl,clip)),'F9A15A'); P1['face plate']=(np.maximum(np.maximum(P1['face plate'][0],up+g),-(bk-.35)),'F6F6F4')
cr=norm(crest(u)*S); P1['tuft']=(np.maximum(np.maximum(cr,-body),-(cr+1.0)),'86C3EE')
for s,n in((-1,'R'),(1,'L')):
    a=np.radians(P['flip_out']); Lf=P['flip_len']; sh=np.array([s*P['shoulder_x'],0,P['shoulder_z']]); ax_=np.array([s*np.sin(a),0,-np.cos(a)])
    base=sh+np.array([s*(5.0+P['hub']),0,0]); f=rotell(G,tuple(base+ax_*(Lf*.52)),(14.5,6.2,Lf*.50),tuple(ax_),(s*1.0,0,0.01))
    f=smin(f,cone(G,tuple(sh+np.array([s*(2.5+P['hub']),0,0])),tuple(base+ax_*8),8.6,6.8),8); f=np.maximum(f,P['flip_gap']-s*G[0]); f=np.minimum(f,cyl([s*G[0],G[1],G[2]],0,(0,0,P['shoulder_z']),7.0,53.6,60)); f=norm(f)
    ff=P['shoulder_x']-1.0+.3+P['hub_len']+.3; q=[s*X,Y,Z]; c=(0,0,P['shoulder_z']); fs=np.maximum(f,np.minimum(-(f+P['flip_wall']),np.sqrt(Y**2+(Z-c[2])**2)-7.5)); seat=np.maximum(flipseat(q,c,ff),40-q[0])
    P1['flipper '+n]=(np.maximum(fs,-seat),'86C3EE'); P1['flipper cap '+n]=(np.maximum(np.maximum(f,-(f+1.6)),np.maximum(cyl(q,0,c,P['horn_r']-.15,ff+P['horn_t']+1.5,99),-99)),'86C3EE')
    P1['shin '+n]=(leg(G,s,True),'86C3EE'); P1['hip bracket '+n]=(carrier(G,s,True),'8A8F98')
    q=loc(G,s,AZ); ft=np.maximum(norm(footsolid(G,s,P['pad'])),-norm(leg_hole(G,s))); ft=np.maximum(ft,-np.maximum(disc_holes(q,1),2.5-np.abs(q[0])))
    ft=np.maximum(ft,-np.maximum(np.maximum(np.sqrt(q[1]**2+q[2]**2)-10.6,17.2-np.abs(q[0])),-99-q[2])); P1['foot '+n]=(ft,'D62F2B')
    pad_=np.maximum(np.maximum(norm(footsolid(G,s)),G[2]-sole(G,s)-P['pad']),-99)      # the rubber, for its weight
    lh_=-leg_hole(G,s); th_=[(float(z_[0]),float(z_[-1])) for z_ in [np.asarray(ax[2])[(ft[i,j]<0)&(ax[2]<P['ankle_z'])] for i in range(0,len(ax[0]),3) if abs(s*ax[0][i]-HX)<12 for j in range(0,len(ax[1]),3) if abs(ax[1][j])<12] if len(z_)>0]; rep['foot_floor_thinnest '+n]=round(min(b-a+vox for a,b in th_),1); rep['pad_cm3 '+n]=round(float(np.clip(.5-pad_/vox,0,1).sum())*vox**3/1000,2)      # flat seat for the screw heads
    # eyes: thin dome with a seat for a clear 10 x 1 mm disc. The camera (66 degrees wide) looks out of the right eye; the left one is closed behind its disc
    e_=ell(u,(s*.245,-.535,2.03),(.112,.075,.112))*S+.15; cy=lambda R,lo,hi:cyl(G,1,(s*.245*S,0,ez),R,lo,hi); ys_=-43.9
    ey=np.maximum(np.minimum(np.maximum(e_,-(e_+1.0)),np.maximum(cy(6.4,ys_,ys_+1.2),e_)),-cy(5.1,-60,ys_))
    ey=np.maximum(ey,-cy(4.3,-60,ys_+2)) if s<0 else np.maximum(ey,-cy(5.0,-39.5,-20))
    if s<0: ey=np.maximum(ey,-box(G,parts['camera'][0],[v+.6 for v in parts['camera'][1]]))
    P1['eye '+n]=(ey,'060607')
# inner frame: servo cradles, deck and battery tray
deck=np.maximum(np.maximum(box(G,(0,11,87.4),(80,56,1.6),0),(np.abs(X)+np.abs(Y-11)-58)/1.41),-box(G,(0,10,87),(56,36,9),6))
fr_=np.minimum(deck,np.maximum(box(G,(0,-18.6,78),(56,1.6,20)),-box(G,(0,-18.6,77),(36,9,11),2)))
for s in(-1,1): fr_=np.minimum(fr_,np.minimum(box(G,(s*26,-18,87.2),(8,8,2)),box(G,(s*24,-20,75),(6,2.6,8))))
pil=None; BH=[(sx*33.5,11+sy*20.5) for sx in(-1,1) for sy in(-1,1)]; TG=[(sx*36.8,yy) for sx in(-1,1) for yy in(-4,26)]
for bx,by in BH: fr_=np.minimum(fr_,cyl(G,2,(bx,by,0),3.3,86.7,92.2))
for s in(-1,1):                   # each hip roll servo hangs from a plate behind it, tied to the deck by a wall and a shelf
    q=[s*G[0]-HX,G[1],G[2]-HZ]; yb=13.3+HF_+11.5+.2
    pl=bb(q,(-11.7,10.6),(yb,yb+2.3),(-9.5,30.7)); wl=bb(q,(-11.7,-10.3),(17,yb+2.3),(8,30.7)); sh=bb(q,(-11.7,10.6),(16.6,yb+2.3),(24.6,26.4))      # the servo pushes up against this shelf when a foot lands
    fr0=bb(q,(-11.7,10.6),(16.6,18),(24.8,30.7)); dk=bb(q,(-11.7,10.6),(34,yb+2.3),(29.1,30.7))
    fr_=np.minimum.reduce(np.broadcast_arrays(fr_,pl,wl,sh,fr0,dk)); hl=np.minimum.reduce([cyl(q,1,(t*P['hd_side'],0,z),P['m2'],20,60) for t in(-1,1) for z in(P['hd_up'],P['hd_low'])]+[cyl(q,1,(0,0,0),8.6,20,60),bb(q,(-10.4,10.6),(30,60),(2.5,14.5))]); fr_=np.maximum(fr_,-hl)
c,z=parts['battery']; q=box(G,c,[v+1 for v in z]); fr_=np.minimum(fr_,np.maximum(np.maximum(q-1.0,-q),Z-(c[2]+2)))
for bx,by in BH: fr_=np.maximum(fr_,-cyl(G,2,(bx,by,0),P['insert'],88,99))
for bx,by in TG: fr_=np.maximum(fr_,-cyl(G,2,(bx,by,0),1.4,80,99))
P1['inner frame']=(np.maximum(fr_,P['clear']/2-sw),'8A8F98')
# tongues on the body shell that carry the deck, and the neck bridge
NB=[(sx*8,yy) for sx in(-1,1) for yy in(-42,43)]; add=None; hol=None
for bx,by in TG:
    b=box(G,(np.sign(bx)*50,by,84.85),(35,7,3.5)); q=cyl(G,2,(bx,by,0),P['insert'],80,99); add=b if add is None else np.minimum(add,b); hol=q if hol is None else np.minimum(hol,q)
for t in(-1,1):
    b=box(G,(0,.5+t*47,P['neck_z']-2.1),(24,13,3.6)); add=np.minimum(add,b)
for bx,by in NB: hol=np.minimum(hol,cyl(G,2,(bx,by,0),P['insert'],110,125))
hol=np.minimum(hol,box(G,(0,58,78),(10,20,4.2),1))                # USB-C opening
UB,SX=(-16.1,107.6),-2.7                                          # brain USB (programming) and power switch, seen from behind; x = board x - 42
hol=np.minimum(hol,np.maximum(box(G,(UB[0],58,UB[1]),(15,24,10),2.5),hatch*0+40-Y)); hol=np.minimum(hol,box(G,(SX,58,95.3),(7.4,24,4.4),1))
# the switch slider: a plate inside the shell, a knob through the slot, and a fork around the board's tiny lever
fl=np.maximum(np.maximum(rng(body,-P['wall']-1.6,-P['wall']-.3),np.maximum(np.abs(X-SX)-6.4,np.abs(Z-95.3)-3.7)),-Y)
kn=np.maximum(box(G,(SX,50,95.3),(4.2,14,3.4),.5),np.maximum(-(body+P['wall']+1),body-1.6))
fk=np.maximum(np.maximum(box(G,(SX,47.3,95.2),(5.6,14.3,3.6)),body+P['wall']+.4),-box(G,(SX,40,95.2),(2.0,6,9)))     # reaches to 0.15 mm from the board edge; the lever sticks out about 0.9 mm
P1['switch slider']=(np.minimum(np.minimum(fl,kn),fk),'F28C28')
bd=np.minimum(P1['body'][0],np.maximum(np.maximum(add,body+.3),hatch*-1+g+1.5)); bd=np.maximum(bd,-hol)
zb=P['neck_z']+.8; br=np.minimum(box(G,(0,.5,zb),(25,92,2)),box(G,(0,so,zb),(80,14,2)))
for t in(-1,1): br=np.minimum(br,box(G,(t*38.7,so,zb),(8,34,2)))
br=np.minimum(br,cyl(G,2,(0,0,0),10.5,zb-1,zb+2.3)); br=np.maximum(br,-np.minimum(box(G,(0,-24,zb),(17,22,9),3),box(G,(0,28,zb),(17,18,9),3)))
hz_=P['neck_z']+4.8-.3-P['hub_len']; pil=None
for n in 'RL':
    b,q=posts('flipper servo '+n,deep=6,wide=12); b=np.minimum(b,1e9); br=np.minimum(br,b); pil=q if pil is None else np.minimum(pil,q)
    e_=SV['flipper servo '+n]; 
for t in(-1,1):
    for yy in(so-P['hole']-.35,so+P['hole']+.35): br=np.minimum(br,box(G,(t*(38.7+P['ear_mid']-.8-3),yy,118.5),(6,5.4,1.6)))
br=np.maximum(br,-np.minimum(np.minimum(servo('flipper servo R',.25),servo('flipper servo L',.25)),pil)); br=np.maximum(br,-np.maximum(hornseat(G,2,(0,0,0),hz_,-1),110-Z))
for bx,by in NB: br=np.maximum(br,-cyl(G,2,(bx,by,0),1.4,110,130))
br=np.maximum(br,inner+.5); P1['neck bridge']=(br,'8A8F98')
# head frame, held by two tongues inside the head
k='head turn servo'; b,pil=posts(k,deep=7,wide=12); ztop=SV[k][0][2]-P['ear_mid']+P['ear_t']/2+7
hf=np.minimum(b,box(G,(0,so,ztop-1),(16,35,2))); hf=np.minimum(hf,box(G,(0,so,ztop-1),(120,9,2)))
for t in(-1,1): hf=np.minimum(hf,box(G,(t*7.2,so,ztop-3.5),(1.4,35,7)))
hf=np.maximum(np.maximum(hf,-np.minimum(servo(k,.25),pil)),inner+.4); tg=None; th_=None
for t in(-1,1):
    b=box(G,(t*56,so,ztop+2.3),(28,7.5,4.4)); q=cyl(G,2,(t*46.5,so,0),P['insert'],ztop,ztop+3.8); tg=b if tg is None else np.minimum(tg,b); th_=q if th_ is None else np.minimum(th_,q); hf=np.maximum(hf,-cyl(G,2,(t*46.5,so,0),1.4,100,200))
c,z=parts['head board']; q=box(G,c,[v+.5 for v in z]); arm=box(G,(c[0],(c[1]+so)/2+1,ztop-1),(9,so-c[1]+4,2))          # arm and spring clip for the head board
up_=box(G,(c[0],c[1]+4.2,(ztop+c[2]-9)/2),(9,2,c[2]-9-ztop+4)); tray=np.maximum(np.maximum(box(G,(c[0],c[1],c[2]-6.5),(z[0]+2.7,z[1]+2.7,11)),-q),-box(G,(c[0],c[1]-5,c[2]-3),(12,12,14)))
hf=np.minimum(hf,np.maximum(np.maximum(np.minimum(np.minimum(arm,up_),tray),-q),inner+.4)); hf=np.maximum(hf,-np.minimum(servo('head turn servo',.25),box(G,parts['speaker'][0],[v+1 for v in parts['speaker'][1]])))
P1['head frame']=(hf,'8A8F98')
P1['horn adapter blank']=(np.maximum(cyl(G,2,(0,0,0),P['horn_r']-.2,hz_-P['horn_t'],hz_),-np.min([cyl(G,2,(t*P['horn_hole'],0,0),1.15,0,300) for t in(-1,1)]+[cyl(G,2,(0,0,0),P['hub_r'],0,300)],0)),'3A3F47')
ab_=P1['horn adapter blank'][0]; P1['flipper adapter blank']=(np.maximum(ab_,Y-P['flat']+.2),'3A3F47')      # same disc with one flat side; its two screws sit along x
# rim behind the face, and the magnet hatch
rim=np.maximum(np.maximum(rng(mask,-2.5,3),rng(body,-P['wall_head']-1.1,-P['wall_head']+.1)),np.maximum(up+g,-(bk-3)))
hd=np.minimum(np.minimum(P1['head'][0],np.maximum(rim,-eyes)),np.maximum(tg,body+.3)); P1['head']=(np.maximum(hd,-th_),'86C3EE')
ht=P1['belly hatch'][0]; ins0=lambda F,q:map_coordinates(F,[(np.asarray(q)[:,i]-ax[i][0])/vox for i in range(3)],order=1,mode='nearest')
ys=np.linspace(-60,0,1200); MG=[]
for mx,mz in((-35.4,74),(35.4,74)):
    ya=max(ys[np.argmax(ins0(inner,np.stack([0*ys+mx+4.4*np.cos(a),ys,0*ys+mz+4.4*np.sin(a)],1))<0)] for a in np.arange(0,6.28,.5)); MG.append((mx,mz,round(float(ya),1)))
    c=(mx,0,mz); ht=np.minimum(ht,np.maximum(cyl(G,1,c,4.4,-70,ya+2.5),body+.4)); ht=np.maximum(ht,-cyl(G,1,c,3.1,ya+.4,ya+9))
    sx=np.sign(mx); b=np.minimum(cyl(G,1,c,4.4,ya+2.8,ya+5.4),np.maximum(box(G,(mx+sx*15,ya+4.1,mz),(30,2.6,7)),-1e9)); b=np.maximum(np.maximum(b,body+.3),-cyl(G,1,c,3.1,ya,ya+4.9)); bd=np.minimum(bd,b)
tab=np.maximum(np.maximum(rng(body,-P['wall']-1.5,-P['wall']-.3),np.abs(X)-9),np.maximum(rng(Z,102,113),Y)); tab=np.minimum(tab,np.maximum(np.maximum(rng(body,-P['wall']-1.5,-.4),np.abs(X)-9),np.maximum(rng(Z,102,107),Y))); ht=np.minimum(ht,tab)
# ---- all pieces done; print_files.py runs everything above this line in finer detail
rep['magnets']=MG; P1['belly hatch']=(ht,'F6F6F4'); P1['body']=(bd,'86C3EE')
# a low frame inside each side wall marks where stick-on weights go, to balance the penguin left and right
WY,WZ,WL,WH=5,68,26,16; o_=np.maximum(np.abs(Y-WY)-WL/2-1.2,np.abs(Z-WZ)-WH/2-1.2); i_=np.maximum(np.abs(Y-WY)-WL/2,np.abs(Z-WZ)-WH/2)
wf=np.maximum(np.maximum(np.maximum(o_,-i_),rng(body,-P['wall']-1.2,-P['wall']+.4)),40-np.abs(X)); P1['body']=(np.minimum(P1['body'][0],wf),'86C3EE')
xs_=np.arange(40,70,.25); xi=min(float(xs_[np.argmax(samp(inner,np.stack([xs_,0*xs_+y,0*xs_+z],1))>0)]) for y in(WY-WL/2,WY+WL/2) for z in(WZ-WH/2,WZ+WH/2))
rep['balance_weight']={'wall_x':round(xi,1),'gap_to_moving_leg_with_9mm_stack':round(float(min(samp(sw,np.array([[t*(xi-9),y,z]]))[0] for t in(-1,1) for y in np.linspace(WY-WL/2,WY+WL/2,7) for z in np.linspace(WZ-WH/2,WZ+WH/2,5))),1)}
wb=np.maximum(np.maximum(i_,rng(np.abs(X),xi-9,xi)),-1e9)
import trimesh
rep['left_right_leg_gap']=round(2*(HX-17.1),1)

def surfpts(d):
    v,_,_,_=marching_cubes(d,0,spacing=(vox,)*3); return (v+V(*[a[0] for a in ax]))[::4]
fp=surfpts(P1['flipper L'][0]); hp=np.vstack([surfpts(P1[k][0]) for k in('beak','face plate','head')]); headf=np.minimum(np.maximum(body,up),np.maximum(bk,-1e9))
ins=lambda F,q:map_coordinates(F,[(q[:,i]-ax[i][0])/vox for i in range(3)],order=1,mode='nearest')
rep['flipper']={}
for th in range(-105,181,15):
    t=np.radians(th); q=fp.copy(); y,z=fp[:,1],fp[:,2]-P['shoulder_z']; q[:,1]=y*np.cos(t)+z*np.sin(t); q[:,2]=-y*np.sin(t)+z*np.cos(t)+P['shoulder_z']   # + swings forward and up
    far=(np.hypot(y,z)>7.2); vals=[float(ins(body,q)[far].min())]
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
from scipy.ndimage import distance_transform_edt as edt
def grams(d):                     # printed weight: full plastic within 1 mm of any surface, `fill` further in
    w_=np.argwhere(d<0); sl=tuple(slice(max(0,a-1),b+2) for a,b in zip(w_.min(0),w_.max(0))); q=np.pad(d[sl]<0,1); core=float((edt(q)*vox-vox/2>1.0).sum()); return (float(np.clip(.5-d/vox,0,1).sum())-core*(1-P['fill']))*vox**3/1000*P['plastic']
tot=0; cm=0; W={}
for k,(d,c) in P1.items():
    v,f,_,_=marching_cubes(d,0,spacing=(vox,)*3); v=v+V(*[a[0] for a in ax])+V(0,0,P['raised']); m=trimesh.Trimesh(v,f[:,::-1])
    if m.volume<0: m.invert()
    cc=m.split(only_watertight=False); big=[q for q in cc if abs(q.volume)>.03*abs(m.volume)]
    if 1: m=trimesh.util.concatenate(big) if big else m
    g_=grams(d); W_solid=0; W[k]=dict(g=round(g_,1),size=[int(round(e)) for e in m.extents],pieces=len(big),piece_at=[[int(v) for v in q.bounds.mean(0)]+[int(v) for v in q.extents]+[round(q.volume/1000,2)] for q in big] if len(big)>1 else [],watertight=bool(m.is_watertight),color=c)
    tot+=g_; cm=cm+g_*m.center_mass; m.export(f"{out}/{k.replace(' ','_')}.stl")
ov={}
B={k:box(G,c,z) for k,(c,z) in parts.items() if k not in SV and k not in HD}; B.update({k:servo(k) for k in SV}); B.update({k:legservo(k) for k in HD})
bu=lambda x0,x1,y0,y1,h0,h1:box(G,((x0+x1)/2-42,40-(y0+y1)/2,93.8+(h0+h1)/2),(x1-x0,y1-y0,h1-h0))    # board coordinates: x from its left edge, y from its back edge, h above its top
bd_=[np.maximum(bu(0,84,0,58,-4.6,0),(np.abs(X)+np.abs(Y-11)-61)/1.41),bu(17,34.8,.4,21.4,0,16),bu(37.6,41,-.9,6,0,1.4),bu(9.3,15.8,9.3,15.9,0,12),bu(44.1,52.3,.8,9,0,12),bu(49.9,56.5,43.8,50.4,0,12),bu(13.2,24.2,48.5,58,0,11),
  bu(27.6,46,52.4,58,0,16),bu(46.6,62,52,58.2,0,16),bu(62.8,73,52,58.2,0,16),bu(41.4,51.8,10,23.1,0,16),bu(57,67.4,42.9,48.6,0,11.3),bu(31,76,2,38,0,11)]
bd_+=[bu(a,b,y-5.1,y+5.1,0,7) for y in(19.4,30.4,41.3) for a,b in((-5.2,7),(77,89.2))]; B['main board']=np.min(np.broadcast_arrays(*bd_),0)
B['brain USB plug']=bu(19.4,32.4,-30,.2,10.3,17.3)
B['battery plug room']=box(G,(-23.3,-29,99.3),(11,22,11)); B['balance weights']=wb; A={k:v[0] for k,v in P1.items()}; allp={**A,**B}
for p_,q_ in itertools.combinations(allp,2):
    if q_.startswith(p_) or 'blank' in p_+q_: continue      # the adapter blanks are drawn loose, not in place
    n_=float(((allp[p_]<-.25)&(allp[q_]<-.25)).sum())*vox**3
    if n_>4: w_=np.argwhere((allp[p_]<-.25)&(allp[q_]<-.25)).mean(0); ov[p_+' x '+q_]=[round(n_)]+[int(ax[i][int(w_[i])]) for i in range(3)]
rep['overlaps_mm3']=ov
rep['printed']=W; rep['printed_total_g']=round(tot,1)
mass={'servo':13.2,'battery':46,'main board':31,'speaker':12,'camera':1,'head board':6,'USB-C charger':3}   # board figures from docs/concept-design.md
em=0
for k,(c,z) in parts.items():
    m=P['hd_g'] if k in HD else mass['servo'] if 'servo' in k else mass[k]; em+=m; cm=cm+m*(np.array(c)+[0,0,P['raised']])
rep['electronics_g']=round(em,1); rep['wires_screws_g']=25; rep['total_g']=round(em+tot+25,0); rep['com_mm']=[round(float(v),1) for v in cm/(em+tot)]; rep['boxes']={k:[[float(c[0]),float(c[1]),float(c[2]+P['raised'])],list(map(float,z))] for k,(c,z) in parts.items()}
rep['ears']={k:[[float(c[0]),float(c[1]),float(c[2]+P['raised'])],list(map(float,z))] for k,(c,z) in ears.items()}; rep['shafts']={}
for k in SV:
    z=[3.4]*3; z[SV[k][1][0]]=2.9; rep['shafts'][k]=[(np.array(shift(k,P['tip']-1.45,so))+[0,0,P['raised']]).tolist(),z]
for k,(c,e) in HD.items():
    for t in(-1,1):
        z=[15.]*3; z[e]=2.9; cc=list(c); cc[e]+=t*13; cc[2]+=P['raised']; rep['shafts'][k+(' a' if t<0 else ' b')]=[list(map(float,cc)),z]; rep['ears'][k+(' a' if t<0 else ' b')]=rep['shafts'][k+(' a' if t<0 else ' b')]
json.dump(rep,open(out+'/fit.json','w'),indent=1)
r=dict(rep); r.pop('boxes'); r.pop('ears'); r.pop('shafts'); r['printed']={k:(v['g'],v['size'],v['pieces'],v['piece_at']) for k,v in W.items()}; print(json.dumps(r,indent=0))
