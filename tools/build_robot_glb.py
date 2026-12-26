"""Blender: turn Unitree STL links into public/robot.glb. One node per link, origin at the link frame.
Usage: blender -b -P tools/build_robot_glb.py -- [preview.png]"""
import bpy, sys, os, math
import xml.etree.ElementTree as ET
from mathutils import Matrix, Vector, Euler
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); ROB = R + '/assets-src/unitree_ros/robots/'
bpy.ops.wm.read_factory_settings(use_empty=True)

def mat(name, col, rough, metal=0, coat=0):
    m = bpy.data.materials.new(name); m.use_nodes = True; b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*col, 1); b.inputs['Roughness'].default_value = rough; b.inputs['Metallic'].default_value = metal; b.inputs['Coat Weight'].default_value = coat
    return m
M = dict(shell=mat('shell', (.80, .81, .82), .32, 0, .5), alu=mat('alu', (.62, .64, .67), .34, 1), dark=mat('dark', (.018, .019, .022), .42, 0, .15),
         rubber=mat('rubber', (.012, .012, .013), .85), visor=mat('visor', (.004, .004, .006), .06, 0, 1), logo=mat('logo', (.02, .02, .02), .4), graphite=mat('graphite', (.07, .073, .08), .38, .7))
RULE = [('AGV_link', 'shell'), ('Wheel', 'rubber'), ('Caster', 'graphite'), ('LZ_ot', 'shell'), ('LZ_mt', 'alu'), ('LZ_it', 'alu'), ('Pitching', 'graphite'), ('Yaw_Link', 'graphite'),
        ('torso_link', 'shell'), ('logo', 'logo'), ('head', 'visor'), ('shoulder_pitch', 'graphite'), ('shoulder_roll', 'shell'), ('shoulder_yaw', 'shell'), ('elbow', 'graphite'), ('wrist_roll', 'shell'),
        ('wrist_pitch', 'graphite'), ('wrist_yaw', 'shell'), ('palm', 'graphite'), ('hand_thumb_0', 'graphite'), ('hand', 'shell'), ('Lidar', 'visor'), ('Camera', 'visor'), ('camera', 'dark')]
links, parent = {}, {}
def load(f, base):
    r = ET.parse(f).getroot()
    for l in r.findall('link'):
        m = l.find('visual/geometry/mesh')
        if m is not None and 'dex1' not in l.get('name'): links[l.get('name')] = base + m.get('filename')
    for j in r.findall('joint'):
        if j.get('name') == 'floating_base_joint': continue
        o = j.find('origin'); xyz = Vector(map(float, o.get('xyz', '0 0 0').split())); rpy = Euler(list(map(float, o.get('rpy', '0 0 0').split())))
        parent[j.find('child').get('link')] = (j.find('parent').get('link'), Matrix.Translation(xyz) @ rpy.to_matrix().to_4x4())
load(ROB + 'g1_d_description/g1_d_with_dex1_1.urdf', ROB + 'g1_d_description/')
for s in 'lr': load(ROB + f'dexterous_hand_description/dex3_1/dex3_1_{s}.urdf', ROB + 'dexterous_hand_description/dex3_1/')
for s, y in (('left', .003), ('right', -.003)): parent[f'{s}_hand_palm_link'] = (f'{s}_wrist_yaw_link', Matrix.Translation((.0415, y, 0)))
for s in ('left', 'right'): # wrist camera, same part Unitree fits to its gripper
    links[f'{s}_wrist_camera'] = ROB + 'g1_d_description/meshes/Camera.STL'; parent[f'{s}_wrist_camera'] = (f'{s}_hand_palm_link', Matrix.Translation((.045, 0, .052)) @ Euler((math.pi/2, .5236, 0)).to_matrix().to_4x4())
def world(l): return world(parent[l][0]) @ parent[l][1] if l in parent else Matrix()
info = []
for n, f in links.items():
    bpy.ops.wm.stl_import(filepath=f); o = bpy.context.object; o.name = n; o.data.name = n
    bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT'); bpy.ops.mesh.remove_doubles(threshold=1e-5); bpy.ops.object.mode_set(mode='OBJECT')
    if len(o.data.polygons) > 9000:
        d = o.modifiers.new('d', 'DECIMATE'); d.ratio = 9000/len(o.data.polygons); bpy.ops.object.modifier_apply(modifier='d')
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(32))
    key = next(v for k, v in RULE if k in n); o.data.materials.clear(); o.data.materials.append(M[key]); info.append((o, n))
exec(open(R + '/tools/robot_paint.py').read()) if os.path.exists(R + '/tools/robot_paint.py') else None
args = sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
bpy.ops.object.select_all(action='SELECT')
bpy.ops.export_scene.gltf(filepath=R + '/public/robot.glb', export_yup=False, export_apply=True, export_materials='EXPORT', export_texcoords=False)
print('GLB', os.path.getsize(R + '/public/robot.glb')/1e6, 'MB', sum(len(o.data.polygons) for o, _ in info), 'faces')
if args:
    for o, n in info: o.matrix_world = world(n)
    for x in ('left', 'right'): pass
    sc = bpy.context.scene; sc.render.engine = 'CYCLES'; sc.cycles.samples = 48; sc.cycles.use_denoising = True
    p = bpy.context.preferences.addons['cycles'].preferences; p.compute_device_type = 'METAL'; p.get_devices(); [setattr(d, 'use', True) for d in p.devices]; sc.cycles.device = 'GPU'
    w = bpy.data.worlds.new('w'); sc.world = w; w.use_nodes = True; w.node_tree.nodes['Background'].inputs[0].default_value = (.8, .85, .95, 1); w.node_tree.nodes['Background'].inputs[1].default_value = .6
    l = bpy.data.objects.new('a', bpy.data.lights.new('a', 'AREA')); l.data.energy = 60; l.data.size = 1.5; l.location = (2, 1.5, 2.4); l.rotation_euler = (Vector((0, 0, .6))-l.location).to_track_quat('-Z', 'Y').to_euler(); bpy.context.collection.objects.link(l)
    bpy.ops.mesh.primitive_plane_add(size=20, location=(0, 0, -.116))
    c = bpy.data.objects.new('c', bpy.data.cameras.new('c')); bpy.context.collection.objects.link(c); sc.camera = c; c.data.lens = 50
    sc.render.resolution_x = 900; sc.render.resolution_y = 1000
    for k, (loc, tgt, lens) in enumerate([((2.0, 1.5, 1.25), (0, 0, .55), 42), ((1.0, -.75, 1.25), (.1, -.08, .95), 50)]):
        c.location = loc; c.data.lens = lens; c.rotation_euler = (Vector(tgt)-c.location).to_track_quat('-Z', 'Y').to_euler()
        sc.render.filepath = args[0].replace('.png', f'{k}.png'); bpy.ops.render.render(write_still=True)
