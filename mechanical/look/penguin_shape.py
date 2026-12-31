"""Penguin concept shape as a signed distance field. Usage: python penguin_shape.py 0.0085  (writes mesh.npz)"""
import numpy as np, sys
from skimage.measure import marching_cubes
vox=float(sys.argv[1])
ax=[np.arange(a,b,vox,dtype=np.float32) for a,b in((-1.35,1.35),(-1.1,1.1),(-.03,2.95))]
def V(*a): return np.array(a,np.float32)
def ell(p,c,r):
    q=[(p[i]-c[i]) for i in range(3)]
    k0=np.sqrt(sum((q[i]/r[i])**2 for i in range(3)))
    k1=np.sqrt(sum((q[i]/r[i]**2)**2 for i in range(3)))+1e-6
    return k0*(k0-1)/k1
def smin(a,b,k):
    h=np.maximum(k-np.abs(a-b),0)/k
    return np.minimum(a,b)-h*h*k*.25
def smax(a,b,k): return -smin(-a,-b,k)
def cone(p,a,b,ra,rb):
    a=V(*a);b=V(*b);ab=b-a
    t=np.clip(sum((p[i]-a[i])*ab[i] for i in range(3))/(ab@ab),0,1)
    return np.sqrt(sum((p[i]-a[i]-t*ab[i])**2 for i in range(3)))-(ra+(rb-ra)*t)
def bez(t,P):
    P=[V(*q) for q in P]; s=1-t
    return s**3*P[0]+3*s*s*t*P[1]+3*s*t*t*P[2]+t**3*P[3]
P=np.meshgrid(*ax,indexing='ij',sparse=True)
def torso(p): return ell(p,(0,.02,.96),(.79,.67,.72))
def head(p): return smin(ell(p,(0,.0,1.98),(.70,.58,.56)),ell(p,(0,-.02,1.80),(.74,.58,.42)),.12)
def rotell(p,c,r,axis,front):
    a=V(*axis);a/=np.linalg.norm(a); f=V(*front); f-=a*(f@a); f/=np.linalg.norm(f); w=np.cross(a,f)
    q=[sum((p[i]-c[i])*u[i] for i in range(3)) for u in(w,f,a)]
    return ell(q,(0,0,0),r)
def flips(p):
    a=rotell(p,(-.82,-.06,.98),(.19,.10,.38),(-.42,-.12,-.9),(.45,-1,0))
    b=rotell(p,(.88,-.08,1.46),(.19,.10,.38),(.72,-.12,.62),(-.1,-1,0))
    return np.minimum(a,b)
def feet(p):
    d=None
    for s in(-1,1):
        f=ell(p,(s*.34,-.16,.09),(.24,.34,.10))
        for k in(-1,0,1):
            f=smin(f,cone(p,(s*.34+k*.05,-.15,.09),(s*.34+k*.17,-.50+.05*abs(k),.075),.09,.075),.05)
        d=f if d is None else np.minimum(d,f)
    return smax(d,-p[2]+.0,.02)
def crest(p):
    # soft swept tuft: three fat rounded feathers curling to one side
    # two fat rounded feathers curling apart
    d=None
    for w,h,r0 in((.24,.25,.095),(-.15,.15,.075)):
        B=[(0,.02,2.42),(w*.05,.02,2.50+h*.5),(w*.45,.02,2.52+h),(w,.02,2.50+h*.80)]
        ts=np.linspace(0,1,12)
        for t0,t1 in zip(ts[:-1],ts[1:]):
            c=cone(p,bez(t0,B),bez(t1,B),r0*(1-.40*t0),r0*(1-.40*t1)); d=c if d is None else smin(d,c,.01)
    return d
def body(p):
    d=smin(torso(p),head(p),.42)
    for s in(-1,1): d=smin(d,cone(p,(s*.32,.02,.42),(s*.34,.0,.17),.24,.17),.08)
    d=smin(d,cone(p,(0,.52,.55),(0,.86,.50),.17,.06),.12)
    d=smin(d,flips(p),.16); return smin(d,crest(p),.08)
def beak(p): return smin(ell(p,(0,-.56,1.80),(.215,.25,.125)),ell(p,(0,-.62,1.845),(.11,.21,.075)),.05)
def smile(p):
    x,y,z=p; up=1.785+.9*x*x; lo=1.685+2.9*x*x
    return np.maximum((z-up)/np.sqrt(1+(1.8*x)**2),(lo-z)/np.sqrt(1+(4.6*x)**2))
def face(x,z):
    l=np.minimum(np.hypot(x-.235,z-2.03),np.hypot(x+.235,z-2.03))-.265
    return smin(l,(np.sqrt((x/.44)**2+((z-1.80)/.24)**2)-1)*.27,.10)
def belly(x,z): return (np.sqrt((x/.53)**2+((z-.90)/.56)**2)-1)*.5
def patch(x,z): return np.minimum(face(x,z),belly(x,z))
def st(t): t=np.clip(t,0,1); return t*t*(3-2*t)
x,y,z=P
d=body(P)-.014*st(-patch(x,z)/.03+.5)*(y<-.05)
d=smin(d,beak(P),.012); d=smin(d,feet(P),.012)
cav=np.maximum(np.maximum(smile(P),y+.50),-(y+1.05))
d=smax(d,-cav,.022)
v,f,n,_=marching_cubes(d,0,spacing=(vox,)*3); v+=V(*[a[0] for a in ax]); q=list(v.T)
fl=flips(q)
np.savez('mesh.npz',v=v,f=f[:,::-1],
 bel=np.where((q[1]<-.05)&(fl>.03),patch(q[0],q[2]),.5),
 spa=np.minimum(beak(q),feet(q))-np.maximum(body(q)-.014*st(-patch(q[0],q[2])/.03+.5)*(q[1]<-.05),-.05),
 mo=np.maximum(smile(q),q[1]+.505), depth=np.minimum(beak(q),body(q)))
print(len(v),v.min(0),v.max(0))
