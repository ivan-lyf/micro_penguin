"""Render mesh.npz with Blender (pip install bpy). Usage: python penguin_render.py /abs/out.png front|three|side|back W H SAMPLES"""
import bpy,numpy as np,sys,math
from mathutils import Vector
out,view,W,H,S=sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),int(sys.argv[5])
bpy.ops.wm.read_factory_settings(use_empty=True)
sc=bpy.context.scene; D=bpy.data
def lin(h): 
    c=[int(h[i:i+2],16)/255 for i in(0,2,4)]
    return tuple(((u+.055)/1.055)**2.4 if u>.04 else u/12.92 for u in c)+(1,)
def mat(name,col,rough=.28,coat=.5,sss=.06):
    m=D.materials.new(name); m.use_nodes=True; b=m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=lin(col) if isinstance(col,str) else col
    b.inputs['Roughness'].default_value=rough; b.inputs['Coat Weight'].default_value=coat
    b.inputs['Coat Roughness'].default_value=.12
    b.inputs['Subsurface Weight'].default_value=sss; b.inputs['Subsurface Radius'].default_value=(.1,.04,.025)
    b.inputs['Subsurface Scale'].default_value=.3
    return m,b
z=np.load('mesh.npz')
me=D.meshes.new('dino'); me.from_pydata(z['v'].tolist(),[],z['f'].tolist())
for k in('bel','spa','mo','depth'):
    a=me.attributes.new(k,'FLOAT','POINT'); a.data.foreach_set('value',z[k].astype(np.float32))
me.shade_smooth(); ob=D.objects.new('dino',me); sc.collection.objects.link(ob)
sm=ob.modifiers.new('s','SMOOTH'); sm.factor=.5; sm.iterations=4
m,b=mat('skin','F2694F'); N=m.node_tree.nodes; L=m.node_tree.links
def attr(k): 
    n=N.new('ShaderNodeAttribute'); n.attribute_name=k; return n.outputs['Fac']
def below(s,e,w):   # 1 where s<e
    n=N.new('ShaderNodeMapRange'); n.interpolation_type='SMOOTHSTEP'
    n.inputs[1].default_value=e-w; n.inputs[2].default_value=e+w; n.inputs[3].default_value=1; n.inputs[4].default_value=0
    L.new(s,n.inputs[0]); return n.outputs[0]
def mul(a,c):
    n=N.new('ShaderNodeMath'); n.operation='MULTIPLY'; L.new(a,n.inputs[0]); L.new(c,n.inputs[1]); return n.outputs[0]
def mix(f,a,c):
    n=N.new('ShaderNodeMix'); n.data_type='RGBA'; L.new(f,n.inputs[0])
    for s,i in((a,6),(c,7)):
        if isinstance(s,str): n.inputs[i].default_value=lin(s)
        else: L.new(s,n.inputs[i])
    return n.outputs[2]
c=mix(below(attr('bel'),0,.004),'86C3EE','F6F6F4')
geo=N.new('ShaderNodeNewGeometry'); sz=N.new('ShaderNodeSeparateXYZ'); L.new(geo.outputs['Position'],sz.inputs[0])
FEET=mix(below(sz.outputs[2],.6,.01),'F9A15A','D62F2B')
c=mix(below(attr('spa'),0,.006),c,FEET)
mm=mul(below(attr('mo'),.006,.006),below(attr('depth'),-.022,.006))
c=mix(mm,c,'4A1420')
L.new(c,b.inputs['Base Color']); me.materials.append(m)
def sphere(name,c,r,mt,rot=(0,0,0)):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=96,ring_count=64,location=c,rotation=rot)
    o=bpy.context.object; o.name=name; o.scale=r if hasattr(r,'__len__') else (r,)*3
    bpy.ops.object.shade_smooth(); o.data.materials.append(mt); return o
tong,_=mat('tongue','F0838A',.3,.4)
sphere('tongue',(0,-.62,1.705),(.095,.13,.045),tong)
em,_=mat('eye','060607',.06,1,0); hl=D.materials.new('hl'); hl.use_nodes=True; hb=hl.node_tree.nodes['Principled BSDF']
hb.inputs['Emission Color'].default_value=(1,1,1,1); hb.inputs['Emission Strength'].default_value=1.1
ch,_=mat('cheek','F79C8E',.4,.3)
import bmesh
from mathutils.bvhtree import BVHTree
bm=bmesh.new(); bm.from_mesh(me); bv=BVHTree.FromBMesh(bm)
def on(x,z): 
    h=bv.ray_cast(Vector((x,-2,z)),Vector((0,1,0))); return h[0],h[1]
def disc(name,x,z,rx,rz,th,mt):
    p,n=on(x,z); o=sphere(name,p,(rx,rz,th),mt); o.rotation_mode='QUATERNION'; o.rotation_quaternion=n.to_track_quat('Z','Y'); return p,n
for s in(-1,1):
    p,n=disc('eye',s*.245,2.03,.118,.118,.06,em)
    disc('cheek',s*.385,1.845,.075,.05,.012,ch)
    sphere('glint',p+n*.045+Vector((-.032,0,.048)),(.024,.012,.028),hl)
    sphere('glint',p+n*.045+Vector((.030,.0,-.045)),(.011,.007,.012),hl)
# backdrop
bg,_=mat('bg','17181B',.75,0,0)
bpy.ops.mesh.primitive_plane_add(size=60,location=(0,0,0)); bpy.context.object.data.materials.append(bg); bpy.context.object.is_shadow_catcher=True; sc.render.film_transparent=True
w=D.worlds.new('w'); sc.world=w; w.use_nodes=True; nt=w.node_tree
nt.nodes['Background'].inputs[0].default_value=(1,1,1,1); nt.nodes['Background'].inputs[1].default_value=.38
def area(loc,size,e,col=(1,1,1),tgt=(0,0,1.3)):
    l=D.lights.new('a','AREA'); l.energy=e; l.size=size; l.color=col
    o=D.objects.new('a',l); o.location=loc; o.rotation_euler=(Vector(tgt)-Vector(loc)).to_track_quat('-Z','Y').to_euler(); sc.collection.objects.link(o)
A={'front':0,'three':-38,'side':-90,'back':-150}[view]
t=math.radians(A); rot=lambda x,y,zz:(x*math.cos(t)-y*math.sin(t),x*math.sin(t)+y*math.cos(t),zz)
area(rot(-2.6,-4.2,4.4),2.6,230,(1,.97,.93)); area(rot(3.6,-3.6,2.2),3,75,(.95,.97,1))
area(rot(-2.4,3,3.4),1.6,150); area(rot(2.8,2.8,3),1.6,150); area(rot(0,-5,.9),3,30)
cam=D.cameras.new('c'); cam.lens=85; co=D.objects.new('c',cam); sc.collection.objects.link(co); sc.camera=co
co.location=rot(0,-9.6 if view=='front' else -10.6,1.75); co.rotation_euler=(Vector((0 if view=='front' else 0,0,1.36))-co.location).to_track_quat('-Z','Y').to_euler()
sc.render.engine='CYCLES'; sc.cycles.device='CPU'; sc.cycles.samples=S; sc.cycles.use_denoising=True
sc.render.resolution_x=W; sc.render.resolution_y=H; sc.view_settings.view_transform='Standard'
sc.render.filepath=out
if view=='front': bpy.ops.wm.save_as_mainfile(filepath=out.rsplit('/',1)[0]+'/penguin.blend',compress=True)
bpy.ops.render.render(write_still=True)

from PIL import Image
im=Image.open(out).convert('RGBA');
q=np.array(im).astype(np.float32); al=q[...,3]/255          # soften the caught shadow only
sh=(q[...,:3].max(-1)<10)&(al<.97); q[...,3]=np.where(sh,255*.5*al**1.5,q[...,3]); im=Image.fromarray(q.astype(np.uint8),'RGBA')
b=Image.new('RGBA',im.size,(255,255,255,255)); b.alpha_composite(im); b.convert('RGB').save(out)
