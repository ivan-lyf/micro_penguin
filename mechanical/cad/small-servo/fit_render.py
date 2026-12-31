import bpy,json,math,sys,numpy as np
from mathutils import Vector
from PIL import Image
D0,out,mode,az,W,H,SM=sys.argv[1],sys.argv[2],sys.argv[3],float(sys.argv[4]),int(sys.argv[5]),int(sys.argv[6]),int(sys.argv[7])
rep=json.load(open(D0+'/fit.json')); bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene; D=bpy.data
lin=lambda h:tuple(((int(h[i:i+2],16)/255+.055)/1.055)**2.4 for i in(0,2,4))+(1,)
def mat(c,a=1,r=.3):
    m=D.materials.new(c); m.use_nodes=True; b=m.node_tree.nodes['Principled BSDF']; b.inputs['Base Color'].default_value=lin(c); b.inputs['Roughness'].default_value=r; b.inputs['Coat Weight'].default_value=.4; b.inputs['Alpha'].default_value=a; return m
EX={'head':(0,0,62),'face plate':(0,-60,62),'beak':(0,-95,62),'eye R':(0,-85,66),'eye L':(0,-85,66),'tuft':(0,0,76),'belly hatch':(0,-75,10),'flipper R':(-45,0,15),'flipper cap R':(-62,0,15),'flipper cap L':(62,0,15),'neck bridge':(0,0,14),'head frame':(0,0,50),'head turn servo':(0,0,50),'flipper L':(45,0,15),'inner frame':(0,0,0),'body':(0,70,10)}
def ex(k):
    if k in EX: return EX[k]
    s=-1 if k.endswith('R') else 1
    if 'leg main' in k: return(s*14,-8,-38)
    if 'leg cover' in k: return(s*36,-8,-38)
    if 'foot' in k: return(s*14,0,-80)
    if 'hip bracket' in k: return(s*14,0,-14)
    if 'pitch' in k or 'ankle' in k: return(s*14,-8,-38)
    if 'speaker' in k or 'camera' in k: return(0,-72,62)
    if 'head board' in k: return(0,0,50)
    return(0,0,0)
cut=mode=='cut'
for k,v in rep['printed'].items():
    if 'blank' in k: continue
    bpy.ops.wm.stl_import(filepath=f"{D0}/{k.replace(' ','_')}.stl"); o=bpy.context.object; o.data.shade_smooth()
    m=o.modifiers.new('s','SMOOTH'); m.factor=.5; m.iterations=3
    if mode in('front','explode'): o.data.materials.append(mat(v['color']))
    if cut:
        if k in('head','body','face plate','belly hatch','leg front R','leg back R','leg front L','leg back L','foot R','foot L','flipper R','flipper L','beak'): o.data.materials.append(mat(v['color'],.20))
        else: o.data.materials.append(mat(v['color']))
    if mode=='explode': o.location=Vector(ex(k))
    if mode=='front' and k in('flipper L','flipper cap L'):
        from mathutils import Matrix
        p=Matrix.Translation((0,0,111.6)); o.matrix_world=p@Matrix.Rotation(math.radians(-160),4,'X')@p.inverted()
if mode!='front':
    col={'servo':'3A3F47','battery':'F2C230','main board':'2E9E5B','speaker':'8E5BD0','camera':'E0457B','USB-C charger':'2E9E5B','head board':'2E9E5B'}
    for k,(c,z) in rep['boxes'].items():
        bpy.ops.mesh.primitive_cube_add(size=1,location=Vector(c)+(Vector(ex(k)) if mode=='explode' else Vector())); o=bpy.context.object; o.scale=z
        o.data.materials.append(mat(col['servo' if 'servo' in k else k],1,.5)); bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
        b=o.modifiers.new('b','BEVEL'); b.width=.8; b.segments=3
if mode!='front':
    for k,(c,z) in rep['ears'].items():
        for cc,zz in((c,z),rep['shafts'][k]):
            bpy.ops.mesh.primitive_cube_add(size=1,location=Vector(cc)+(Vector(ex(k)) if mode=='explode' else Vector())); o=bpy.context.object; o.scale=zz; o.data.materials.append(mat('3A3F47',1,.5))
w=D.worlds.new('w'); sc.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(1,1,1,1); w.node_tree.nodes['Background'].inputs[1].default_value=.55
t=math.radians(az); rot=lambda x,y,z:Vector((x*math.cos(t)-y*math.sin(t),x*math.sin(t)+y*math.cos(t),z)); ctr=Vector((0,0,102 if mode!='explode' else 98))
def area(l,s,e):
    a=D.lights.new('a','AREA'); a.energy=e; a.size=s; o=D.objects.new('a',a); o.location=rot(*l); o.rotation_euler=(ctr-o.location).to_track_quat('-Z','Y').to_euler(); sc.collection.objects.link(o)
area((-200,-320,340),200,1.5e6); area((280,-280,170),230,5e5); area((0,300,260),140,7e5)
cam=D.cameras.new('c'); cam.type='ORTHO'; cam.ortho_scale={'front':262,'cut':232,'explode':430}[mode]; cam.clip_end=5000; o=D.objects.new('c',cam); o.location=rot(0,-900,102+(120 if mode!='front' else 25)); o.rotation_euler=(ctr-o.location).to_track_quat('-Z','Y').to_euler(); sc.collection.objects.link(o); sc.camera=o
sc.render.engine='CYCLES'; sc.cycles.samples=SM; sc.cycles.use_denoising=True; sc.cycles.transparent_max_bounces=24; sc.render.film_transparent=True
sc.render.resolution_x=W; sc.render.resolution_y=H; sc.view_settings.view_transform='Standard'; sc.render.filepath=out; bpy.ops.render.render(write_still=True)
i=Image.open(out).convert('RGBA'); b=Image.new('RGBA',i.size,'white'); b.alpha_composite(i); b.convert('RGB').save(out)
