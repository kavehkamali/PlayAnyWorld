"""Blender: turn scanned things into small GLBs, centred, z up, scaled so half-extents are 1 (long side along y when lying).
Usage: blender -b -P tools/build_things.py   -> public/things/<name>.glb and fabric textures"""
import bpy, os, math, shutil
from mathutils import Vector, Matrix
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); OUT = R + '/public/things/'; os.makedirs(OUT, exist_ok=True)
#        file, part, lying: turn z to y
SRC = dict(apple=('food_apple_01', None, 0), lemon=('lemon', None, 1), lime=('food_lime_01', None, 1), kiwi=('food_kiwi_01', None, 1), avocado=('food_avocado_01', None, 1), pear=('food_pears_asian_01', '_a', 0), onion=('yellow_onion', None, 0), potato=('sweet_potato', None, 1),
           pomegranate=('food_pomegranate_01', None, 0), croissant=('croissant', None, 2), wooden_spoon=('wooden_spoon', None, 0))
for n, (f, part, lie) in SRC.items():
    bpy.ops.wm.read_factory_settings(use_empty=True); bpy.ops.import_scene.gltf(filepath=f'{R}/assets-src/models/{f}/{f}.gltf'); obs = [o for o in bpy.data.objects if o.type == 'MESH' and (not part or o.name.endswith(part))]
    X = Matrix.Rotation(-math.pi/2, 4, 'X') if lie == 1 else Matrix.Rotation(math.pi/2, 4, 'Z') if lie == 2 else Matrix.Identity(4); bpy.context.view_layer.update()
    for o in obs: M = X @ o.matrix_world; o.parent = None; o.data.transform(M); o.matrix_world = Matrix.Identity(4)
    P = [v.co for o in obs for v in o.data.vertices]; lo = Vector(map(min, zip(*P))); hi = Vector(map(max, zip(*P))); c = (lo+hi)/2; h = (hi-lo)/2; s = Matrix.Diagonal((1/h.x, 1/h.y, 1/h.z, 1)) @ Matrix.Translation(-c)
    for o in obs: o.data.transform(s); o.data.update()
    bpy.ops.object.select_all(action='DESELECT'); [o.select_set(True) for o in obs]; bpy.context.view_layer.objects.active = obs[0]; bpy.ops.export_scene.gltf(filepath=OUT + n + '.glb', use_selection=True, export_yup=False, export_image_format='JPEG', export_jpeg_quality=88); print('THING', n, [round(v, 3) for v in h], os.path.getsize(OUT + n + '.glb')//1024, 'KB', flush=True)
for n in ('terry', 'waffle', 'linen'):
    for k in ('diff', 'nor_gl'): shutil.copyfile(f'{R}/assets-src/tex/{n}_{k}_2k.jpg', f'{OUT}{n}_{k}.jpg')
