"""Blender: render a labelled grid of kitchen asset variants. Usage: blender -b -P contact_sheet.py -- category out.png [max]"""
import bpy, sys, glob, os, math
from mathutils import Vector
cat, out, mx = (sys.argv[sys.argv.index('--')+1:] + ['12'])[:3]
bpy.ops.wm.read_factory_settings(use_empty=True)
root = os.path.join(os.path.dirname(__file__), '../assets-src/kitchen', cat)
dirs = sorted(os.path.dirname(p) for p in glob.glob(root + '/**/model.xml', recursive=True))
step = max(1, len(dirs)//int(mx)); dirs = dirs[::step][:int(mx)]
cols = 6
for i, d in enumerate(dirs):
    objs = []
    for f in glob.glob(d + '/visual*/*.obj'):
        bpy.ops.wm.obj_import(filepath=f, forward_axis='Y', up_axis='Z')
        tex = glob.glob(d + '/visual*/T_BC001.png')
        for o in bpy.context.selected_objects:
            m = bpy.data.materials.new('m'); m.use_nodes = True
            b = m.node_tree.nodes['Principled BSDF']; b.inputs['Roughness'].default_value = .35
            if 'Clear' in f: b.inputs['Alpha'].default_value = .3
            if tex:
                t = m.node_tree.nodes.new('ShaderNodeTexImage'); t.image = bpy.data.images.load(tex[0], check_existing=True)
                m.node_tree.links.new(t.outputs[0], b.inputs[0])
            o.data.materials.clear(); o.data.materials.append(m); objs.append(o)
    bpy.context.view_layer.update()
    pts = [o.matrix_world @ Vector(c) for o in objs for c in o.bound_box]
    lo = Vector(map(min, zip(*pts))); hi = Vector(map(max, zip(*pts))); s = 1/max(hi-lo); c = (lo+hi)/2
    e = bpy.data.objects.new('e', None); bpy.context.collection.objects.link(e)
    for o in objs: o.parent = e
    e.scale = (s,)*3; e.location = Vector(((i%cols)*1.25, 0, -(i//cols)*1.4)) - c*s
    bpy.ops.object.text_add(location=((i%cols)*1.25-.5, -.8, -(i//cols)*1.4-.68), rotation=(math.pi/2,0,0))
    t = bpy.context.object; t.data.body = os.path.basename(d) + ' ' + 'x'.join(f'{v:.2f}' for v in hi-lo); t.data.size = .085
    print('SIZE', os.path.basename(d), [round(v,3) for v in lo], [round(v,3) for v in hi])
rows = (len(dirs)+cols-1)//cols
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c')); bpy.context.collection.objects.link(cam)
cam.data.type='ORTHO'; W=cols*1.25; H=rows*1.4; cam.data.ortho_scale=max(W,H)
cam.location=(W/2-.62,-10*math.cos(.3),-(rows-1)*.7+10*math.sin(.3)); cam.rotation_euler=(math.pi/2-.3,0,0)
sc=bpy.context.scene; sc.camera=cam; sc.render.engine='BLENDER_EEVEE_NEXT'
w=bpy.data.worlds.new('w'); sc.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.75,.75,.78,1)
sun=bpy.data.objects.new('s',bpy.data.lights.new('s','SUN')); sun.data.energy=2; sun.rotation_euler=(.7,.3,0); bpy.context.collection.objects.link(sun)
sc.render.resolution_x=1500; sc.render.resolution_y=int(1500*H/W); sc.render.filepath=out; bpy.ops.render.render(write_still=True)
