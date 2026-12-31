"""How far each leg can move before touching anything. Usage: python limits.py VOXEL OUTDIR (reruns penguin_fit.py first)"""
import sys,json,os
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'penguin_fit.py')).read())
fixed_=np.minimum.reduce([P1[k][0] for k in('body','belly hatch','inner frame')]+[servo('hip roll servo L'),servo('hip roll servo R')]+[B[k] for k in('battery','main board','USB-C charger')])
fixed_=norm(np.clip(fixed_,-6,40))
def tf(q,roll,pitch,level=False):       # move left-leg points: pitch about the hip, then roll
    r_,t=np.radians(roll),np.radians(pitch); q=q-np.array([HX,0,HZ]); x,y,z=q.T
    if level: y2=y-P['leg']*np.sin(t); z2=z+P['leg']*(1-np.cos(t))
    else: y2=y*np.cos(t)+z*np.sin(t); z2=-y*np.sin(t)+z*np.cos(t)
    return np.stack([x*np.cos(r_)-z2*np.sin(r_)+HX,y2,x*np.sin(r_)+z2*np.cos(r_)+HZ],1)
LEG=np.vstack([surfpts(P1[k][0]) for k in('leg main L','leg cover L')]+[surfpts(servo(k))[::2] for k in('ankle servo L','hip pitch servo L')]); FT=surfpts(P1['foot L'][0]); BR=surfpts(P1['hip bracket L'][0])
FTa=FT
def gap(roll,pitch,ank=None):
    a=float(ins(fixed_,tf(LEG,roll,pitch)).min()); b=float(ins(fixed_,tf(FT,roll,pitch,True)).min()); c=float(ins(fixed_,tf(BR,roll,0)).min()); return a,b,c
rolls=range(-35,36,5); pit=range(-45,46,5); tab={}
print('roll + = foot swings inward' if tf(np.array([[HX,0,0.]]),10,0)[0,0]<HX else 'roll + = foot swings outward'); print('pitch + = foot', 'forward' if tf(np.array([[HX,0,0.]]),0,10)[0,1]<0 else 'back')
print('gap in mm (min of leg, foot, bracket)'); print('roll\\pitch',*pit)
for a in rolls:
    row=[gap(a,b) for b in pit]; tab[a]=[[round(v,1) for v in g_] for g_ in row]; print(a,*[round(min(g_),1) for g_ in row],'| worst:',['leg','foot','bracket'][int(np.argmin([min(g_[i] for g_ in row) for i in range(3)]))])
json.dump(tab,open(out+'/limits.json','w'))
o_=body[:,:,np.argmin(np.abs(ax[2]-35))]; 
for xx in(0,10,15,20): 
    c_=o_[np.argmin(np.abs(ax[0]-xx))]; ii=np.where(c_<0)[0]; print('hem outline x',xx,'y',ax[1][ii[0]],ax[1][ii[-1]])
# do the feet meet? left foot turned inward by a, right by b (outward is negative)
fr_r=norm(P1['foot R'][0]) 
def feet(a,b):
    q=tf(FT,-a,0,True); r_=np.radians(b); q=q-np.array([-HX,0,HZ]); x,z=q[:,0].copy(),q[:,2].copy()      # into the right foot's own frame
    ang=r_; q[:,0]=x*np.cos(ang)-z*np.sin(ang)*-1; q[:,2]=-x*np.sin(ang)+z*np.cos(ang); return float(ins(fr_r,q+np.array([-HX,0,HZ])).min())
print('feet gap, left inward / right inward:',{f'{a}/{b}':round(feet(a,b),1) for a,b in((0,0),(1,0),(2,0),(3,0),(1,1),(10,-10),(-10,10),(20,-20),(12,-10),(15,-10))})
# stand: two side rails under the body hem, joined behind the feet
zi=int(np.argmin(np.abs(ax[2]-52))); band=np.repeat(body[:,:,zi:zi+1],len(ax[2]),2)
rail=np.maximum(np.maximum(rng(band,-3.6,2.6),44.8-np.abs(X)),np.abs(Y)-26); hz0=P['side_z']
post=np.maximum(rail,rng(Z,0,hz0+4)); groove=np.maximum(np.minimum(rng(body,-P['wall']-.5,.5),rng(band,-P['wall']-.6,.5)),hz0+.5-Z); post=np.maximum(post,-groove)
post=np.maximum(post,-np.minimum.reduce([box(G,(0,t*13,24),(200,17,26),5) for t in(-1,1)]))            # windows, to save plastic
base=np.maximum(np.maximum(rng(band,-3.6,12),44.8-np.abs(X)),np.maximum(np.abs(Y)-36,rng(Z,0,4))); bar=box(G,(0,41,2),(120,12,4),1.5)
st_d=np.minimum(np.minimum(post,base),bar); st_d=np.maximum(st_d,-Z)
fixedall=np.minimum.reduce([P1[k][0] for k in P1 if 'adapter' not in k])
print('stand overlap mm3',round(float(((st_d<-.25)&(fixedall<-.25)).sum())*vox**3,1),'volume g solid',round(float(np.clip(.5-st_d/vox,0,1).sum())*vox**3/1000*1.24,1))
v,f,_,_=marching_cubes(st_d,0,spacing=(vox,)*3); m=trimesh.Trimesh(v+V(*[a[0] for a in ax]),f[:,::-1]); print('stand',m.extents.round(),len(m.split(only_watertight=False)),m.is_watertight); m.export(out+'/stand.stl')

# ankle: every mix of hip roll, hip pitch and ankle within the agreed ranges
def rot(q,c,t):
    t=np.radians(t); q=q-np.array(c); x,y,z=q.T; return np.stack([x,y*np.cos(t)+z*np.sin(t),-y*np.sin(t)+z*np.cos(t)],1)+np.array(c)
legf=norm(np.clip(np.minimum.reduce([P1['leg main L'][0],P1['leg cover L'][0],servo('ankle servo L')]),-6,30)); brf=norm(np.clip(P1['hip bracket L'][0],-6,40)); A_=(HX,0,P['ankle_z']); H_=(HX,0,HZ)
# leave out the joint itself: the horn hub region round the ankle axis
far_=np.hypot(FT[:,1],FT[:,2]-P['ankle_z'])>8.6
print('foot to own leg',{a:round(float(ins(legf,rot(FT,A_,a))[far_].min()),2) for a in range(-40,41,5)})
from collections import defaultdict
g_=defaultdict(lambda:9)
for a in range(-30,31,5):
    for p in range(-30,31,5):
        f2=rot(rot(FT,A_,a),H_,p)
        for r_ in range(-20,21,10): g_[(p+a)]=min(g_[p+a],float(ins(fixed_,tf(f2,r_,0)).min()),float(ins(brf,f2).min()))
print('gap by (hip pitch + ankle), + = toes up/forward:',{k:round(g_[k],1) for k in sorted(g_)})
print('toes',"up" if rot(np.array([[HX,-40,5.]]),A_,20)[0,2]>5 else "down",'for + ankle')
