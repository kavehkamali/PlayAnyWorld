"""Blender: build one room from tools/plans.py, path-trace its light into lightmaps, export public/scenes/<id>/*.
Usage: blender -b -P tools/build_scene.py -- <scene> [preview out.png] | [bake SAMPLES]"""
import bpy, bmesh, sys, os, math, json, glob
import numpy as np
from mathutils import Vector, Matrix
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'); sys.path.insert(0, R + '/tools'); import plans; T = R + '/assets-src/tex/'; K = R + '/assets-src/kitchen/'
args = sys.argv[sys.argv.index('--')+1:]; S = plans.SCENES[args.pop(0)]; ID = S['id']; LOOK = S.get('palette', ID); TOP, DEEP, TH = plans.TOP, plans.DEEP, plans.TH; PH = R + '/assets-src/models/'
bpy.ops.wm.read_factory_settings(use_empty=True); sc = bpy.context.scene; col = bpy.context.collection
G = {'shell': [], 'cabinets': [], 'props': [], 'glass': []}

# ---------- materials ----------
def mat(name, color=(.8,.8,.8), rough=.5, metal=0, tex=None, nor=1., tint=None, coat=0, alpha=1):
    m = bpy.data.materials.new(name); m.use_nodes = True; nt = m.node_tree; b = nt.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*color, 1); b.inputs['Roughness'].default_value = rough; b.inputs['Metallic'].default_value = metal; b.inputs['Coat Weight'].default_value = coat; b.inputs['Alpha'].default_value = alpha
    def img(f, data):
        n = nt.nodes.new('ShaderNodeTexImage'); n.image = bpy.data.images.load(f, check_existing=True)
        if data: n.image.colorspace_settings.name = 'Non-Color'
        return n
    if tex:
        if tint is None: nt.links.new(img(T + tex + '_diff_2k.jpg', 0).outputs[0], b.inputs['Base Color'])
        n = nt.nodes.new('ShaderNodeNormalMap'); n.inputs[0].default_value = nor; nt.links.new(img(T + tex + '_nor_gl_2k.jpg', 1).outputs[0], n.inputs[1]); nt.links.new(n.outputs[0], b.inputs['Normal'])
        nt.links.new(img(T + tex + '_rough_2k.jpg', 1).outputs[0], b.inputs['Roughness'])
    return m
TH_ = dict(  # palette per room: cabinet, inside, worktop, backsplash, floor, wall, shelf wood
  garden=dict(cab=((.185,.255,.195), None), inner=(.05,.065,.055), top='marble_warm', tile='zellige_cream', floor='floor_garden', wall='wall_garden', wood='oak', metal=(.80,.56,.27), basin=(.70,.68,.63)),
  loft=dict(cab=(None, 'walnut'), inner=(.03,.02,.015), top='soapstone', tile='zellige_ochre', floor='floor_loft', wall='wall_loft', wood='walnut', metal=(.82,.55,.25), basin=(.60,.57,.52)),
  galley=dict(cab=((.040,.085,.135), None), inner=(.015,.025,.035), top='marble_cool', tile='zellige_white', floor='checker', wall='wall_galley', wood='oak', metal=(.80,.58,.30), basin=(.72,.73,.73)),
  laundry=dict(cab=((.42,.20,.13), None), inner=(.10,.05,.035), top='oak', tile='zellige_green', floor='floor_laundry', wall='wall_laundry', wood='oak', metal=(.80,.56,.27), basin=(.7,.7,.7)))[LOOK]
cab = TH_['cab']; stone = TH_['top']
M = dict(floor=mat('floor', tex=TH_['floor'], nor=.7), wall=mat('wall', tex=TH_['wall'], nor=.6), ceiling=mat('ceiling', (.84,.81,.76), .95), tile=mat('tile', tex=TH_['tile'], nor=1.), wood=mat('oak', tex=TH_['wood'], nor=.5),
  cab=mat('cabinet', cab[0] or (.8,.8,.8), .38, tex=cab[1], nor=.35, coat=.12), inner=mat('cabinet_dark', TH_['inner'], .7), top=mat('counter', tex=stone, nor=.35), basin=mat('basin', TH_['basin'], .6),
  steel=mat('steel', (.60,.61,.62), .26, 1), brass=mat('brass', TH_['metal'], .24, 1), frame=mat('frame', (.80,.775,.72), .42), cream=mat('cream', (.80,.73,.62), .33, coat=.4), clay=mat('clay', (.60,.27,.16), .42, coat=.3), sky=mat('blue', (.23,.37,.45), .33, coat=.4),
  blush=mat('blush', (.72,.44,.35), .4, coat=.3), ochre=mat('ochre', (.70,.42,.13), .4, coat=.3), ink=mat('ink', (.035,.045,.055), .4), paper=mat('paper', (.86,.82,.74), .9), lamp=mat('lamp', (.80,.74,.64), .5), linen=mat('linen', tex='linen', nor=.8), white=mat('enamel', (.80,.80,.78), .22, coat=.5), rubber=mat('rubber', (.03,.03,.032), .6), dark=mat('drum', (.02,.022,.025), .15, .6), brick=mat('brick', tex='brick', nor=1.2))
def glow(name, c, k):
    m = mat(name, c, .5); b = m.node_tree.nodes['Principled BSDF']; b.inputs['Emission Color'].default_value = (*c, 1); b.inputs['Emission Strength'].default_value = k; return m
M['bulb'] = glow('bulb', (1., .66, .33), 14)

# ---------- geometry ----------
def uvbox(o, s=1., rot=False):
    me = o.data; uv = me.uv_layers.get('UVMap') or me.uv_layers.new(name='UVMap'); mw = o.matrix_world
    for p in me.polygons:
        n = p.normal; a = max(range(3), key=lambda i: abs(n[i]))
        for li in p.loop_indices:
            c = mw @ me.vertices[me.loops[li].vertex_index].co; u, v = ((c.y, c.z), (c.x, c.z), (c.x, c.y))[a]
            uv.data[li].uv = ((v, u) if rot else (u, v)) if s == 1 else ((v/s, u/s) if rot else (u/s, v/s))
def put(me_or_o, name, m, g, bevel=0, seg=2, s=1., rot=False, smooth=True):
    o = me_or_o if isinstance(me_or_o, bpy.types.Object) else bpy.data.objects.new(name, me_or_o)
    if o.name not in col.objects: col.objects.link(o)
    o.data.materials.clear(); o.data.materials.append(M[m] if isinstance(m, str) else m)
    bpy.context.view_layer.objects.active = o; bpy.ops.object.select_all(action='DESELECT'); o.select_set(True)
    if bevel:
        b = o.modifiers.new('b', 'BEVEL'); b.width = bevel; b.segments = seg; b.limit_method = 'ANGLE'; b.harden_normals = False; bpy.ops.object.modifier_apply(modifier='b')
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    if smooth: bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
    uvbox(o, s, rot); G[g].append(o); return o
def cube(name, x0, x1, y0, y1, z0, z1, m, g, bevel=.0015, **k):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1); me = bpy.data.meshes.new(name); bm.to_mesh(me)
    for v in me.vertices: v.co = Vector(((x0+x1)/2+v.co.x*(x1-x0), (y0+y1)/2+v.co.y*(y1-y0), (z0+z1)/2+v.co.z*(z1-z0)))
    return put(me, name, m, g, bevel, **k)
def cut(o, x0, x1, y0, y1, z0, z1, r=0):
    c = cube('cut', x0, x1, y0, y1, z0, z1, 'frame', 'glass', 0); G['glass'].remove(c)
    if r:
        bm = bmesh.new(); bm.from_mesh(c.data); bmesh.ops.bevel(bm, geom=[e for e in bm.edges if abs((e.verts[0].co-e.verts[1].co).normalized().z) > .9], offset=r, segments=12, affect='EDGES', profile=.5); bm.to_mesh(c.data)
    b = o.modifiers.new('c', 'BOOLEAN'); b.operation = 'DIFFERENCE'; b.object = c; bpy.context.view_layer.objects.active = o; bpy.ops.object.modifier_apply(modifier='c'); bpy.data.objects.remove(c)
def lathe(name, prof, x, y, z, m, g, n=48):
    bm = bmesh.new(); rings = [[bm.verts.new((r*math.cos(2*math.pi*i/n), r*math.sin(2*math.pi*i/n), h)) for i in range(n)] if r > 1e-5 else [bm.verts.new((0,0,h))] for r, h in prof]
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            q = [a[i % len(a)], a[(i+1) % len(a)], b[(i+1) % len(b)], b[i % len(b)]]; q = list(dict.fromkeys(q))
            if len(q) > 2: bm.faces.new(q)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); me = bpy.data.meshes.new(name); bm.to_mesh(me); o = bpy.data.objects.new(name, me); o.location = (x, y, z); return put(o, name, m, g)
def rod(name, a, b, r, m, g):
    a, b = Vector(a), Vector(b); bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=(b-a).length, vertices=20, location=(a+b)/2, rotation=(b-a).to_track_quat('Z','Y').to_euler()); return put(bpy.context.object, name, m, g, .0008)
def door(x0, x1, z0, z1, y, m='cab', handle=None, g='cabinets', shaker=True):
    gap = .0018; o = cube('door', x0+gap, x1-gap, y-.02, y, z0+gap, z1-gap, m, g, 0)
    if shaker:
        bm = bmesh.new(); bm.from_mesh(o.data); f = [f for f in bm.faces if f.normal.y < -.9]
        bmesh.ops.inset_region(bm, faces=f, thickness=min(.058, (z1-z0)*.24)); bmesh.ops.translate(bm, verts=list({v for q in f for v in q.verts}), vec=(0, .010, 0)); bm.to_mesh(o.data)
    b = o.modifiers.new('b', 'BEVEL'); b.width = .0018; b.segments = 2; bpy.context.view_layer.objects.active = o; o.select_set(True); bpy.ops.object.modifier_apply(modifier='b'); bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35))
    if handle:
        hx, hz, ln, vert = handle; d = Vector((0, 0, ln/2)) if vert else Vector((ln/2, 0, 0)); c = Vector((hx, y-.05, hz)); rod('handle', c-d, c+d, .0058, 'brass', g)
        for k in (-.8, .8): rod('post', c+d*k, c+d*k+Vector((0, .032, 0)), .004, 'brass', g)
def asset(cat, name, x, y, z, g='props', rot=0, scale=(1,1,1), metal=0, rough=.35, back=False, color=None, skip=None):
    """Place an NVIDIA kitchen asset: x centre, y centre (or back face), z underside."""
    d = f'{K}{cat}/{cat}/{name}'; obs = []
    for f in sorted(glob.glob(d + '/visual*/*.obj')):
        bpy.ops.wm.obj_import(filepath=f, forward_axis='Y', up_axis='Z')
        for o in list(bpy.context.selected_objects):
            if skip and skip in o.name: bpy.data.objects.remove(o); continue
            clear = 'Clear' in f; m = mat(f'{name}_{"clear" if clear else "m"}', (.9,.95,.95) if clear else color or (.8,.8,.8), .05 if clear else rough, 0 if clear else metal, alpha=.22 if clear else 1)
            t = glob.glob(d + '/visual*/T_BC001.png')
            if t and not clear and not color: n = m.node_tree.nodes.new('ShaderNodeTexImage'); n.image = bpy.data.images.load(t[0], check_existing=True); m.node_tree.links.new(n.outputs[0], m.node_tree.nodes['Principled BSDF'].inputs[0])
            o.data.materials.clear(); o.data.materials.append(m); o['clear'] = clear; obs.append(o)
    bpy.context.view_layer.update(); X = Matrix.Rotation(rot, 4, 'Z') @ Matrix.Diagonal((*scale, 1))
    for o in obs: o.matrix_world = X @ o.matrix_world
    bpy.context.view_layer.update(); P = [o.matrix_world @ v.co for o in obs for v in o.data.vertices]; lo = Vector(map(min, zip(*P))); hi = Vector(map(max, zip(*P)))
    off = Vector((x-(lo.x+hi.x)/2, y-(hi.y if back else (lo.y+hi.y)/2), z-lo.z))
    for o in obs: o.matrix_world = Matrix.Translation(off) @ o.matrix_world; G['glass' if o['clear'] else g].append(o)
    bpy.ops.object.select_all(action='DESELECT'); [o.select_set(True) for o in obs]; bpy.context.view_layer.objects.active = obs[0]; bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return lo+off, hi+off


def scan(name, x, y, z, rot=0, scale=1, g='props', only=None, skip=None, axis=None):
    """Place a scanned Poly Haven model: centre x, y and underside z."""
    before = set(bpy.data.objects); bpy.ops.import_scene.gltf(filepath=f'{PH}{name}/{name}.gltf'); new = [o for o in bpy.data.objects if o not in before]; obs = [o for o in new if o.type == 'MESH' and (not only or any(k in o.name for k in only)) and not (skip and any(k in o.name for k in skip))]
    bpy.context.view_layer.update(); W = {o: o.matrix_world.copy() for o in obs}
    for o in new:
        if o not in obs: bpy.data.objects.remove(o)
    X = Matrix.Rotation(rot, 4, 'Z') @ Matrix.Scale(scale, 4)
    for o in obs: o.parent = None; o.matrix_world = X @ W[o]
    bpy.context.view_layer.update(); P = [o.matrix_world @ v.co for o in obs for v in o.data.vertices]; lo = Vector(map(min, zip(*P))); hi = Vector(map(max, zip(*P))); off = Vector((x-(lo.x+hi.x)/2, y-(lo.y+hi.y)/2, z-lo.z))
    for o in obs:
        o.matrix_world = Matrix.Translation(off) @ o.matrix_world
        for u in o.data.uv_layers: u.name = 'UVMap'; break
        G[g].append(o)
    bpy.ops.object.select_all(action='DESELECT'); [o.select_set(True) for o in obs]; bpy.context.view_layer.objects.active = obs[0]; bpy.ops.object.make_single_user(object=True, obdata=True); bpy.ops.object.transform_apply(location=True, rotation=True, scale=True); return lo+off, hi+off

class Frame:
    """Everything built inside `with Frame(run)` is made against a wall at y=0 and then moved to where the run stands."""
    def __init__(self, run): self.run = run
    def __enter__(self): self.n = {k: len(v) for k, v in G.items()}
    def __exit__(self, *e):
        if e[0]: return
        obs = [o for k, v in G.items() for o in v[self.n[k]:]]; X = Matrix.Translation((self.run['x'], self.run['y'], 0)) @ Matrix.Rotation(self.run.get('turn', 0)*math.pi/2, 4, 'Z')
        for o in obs: o.data.transform(X @ o.matrix_world); o.matrix_world = Matrix.Identity(4)

r = S['room']; H = r['h']; X0, X1, Y0, Y1 = (r[k] for k in ('x0', 'x1', 'y0', 'y1')); WT = .16; YB = -DEEP+.03
# ---------- shell ----------
FS = dict(garden=1.7, loft=2.2, galley=1.6, laundry=1.9)[LOOK]; WS = 2.6
cube('floor', X0, X1, Y0, Y1, -.02, 0, 'floor', 'shell', 0, s=FS, rot=ID == 'loft'); cube('ceil', X0, X1, Y0, Y1, H, H+.02, 'ceiling', 'shell', 0)
W = dict(back=lambda a, b, d0, d1, z0, z1: (a, b, Y1+d0, Y1+d1, z0, z1), front=lambda a, b, d0, d1, z0, z1: (a, b, Y0-d1, Y0-d0, z0, z1), left=lambda a, b, d0, d1, z0, z1: (X0-d1, X0-d0, a, b, z0, z1), right=lambda a, b, d0, d1, z0, z1: (X1+d0, X1+d1, a, b, z0, z1))
span = dict(back=(X0, X1), front=(X0, X1), left=(Y0, Y1), right=(Y0, Y1)); feature = dict(loft='back').get(ID)
for n, f in W.items():
    wins = [w for w in S['windows'] if w['wall'] == n]; o = cube(n, *f(*span[n], 0, WT if wins else .02, 0, H), 'brick' if n == feature else 'wall', 'shell', 0, s=1.45 if n == feature else WS)
    for w in wins: cut(o, *f(w['a0'], w['a1'], -.1, 1, w['z0']-(.1 if w['z0'] <= 0 else 0), w['z1']))
    for w in wins:
        a0, a1, z0, z1, wd = w['a0'], w['a1'], max(w['z0'], 0), w['z1'], .05; n_m = max(1, round((a1-a0)/.95)); mull = [a0+(a1-a0)*i/n_m for i in range(1, n_m)]; bars = [z0+(z1-z0)*.68] if z1-z0 > 1.05 else []
        P = lambda a, b, c, d, t0=.075, t1=.125: cube('wf', *f(a, b, t0, t1, c, d), 'frame', 'shell', .003)
        P(a0, a0+wd, z0, z1); P(a1-wd, a1, z0, z1); P(a0+wd, a1-wd, z0, z0+wd); P(a0+wd, a1-wd, z1-wd, z1); [P(m-.02, m+.02, z0+wd, z1-wd) for m in mull]; [P(a0+wd, a1-wd, b-.013, b+.013, .085, .115) for b in bars]
        if w['z0'] > 0: cube('sill', *f(a0-.04, a1+.04, -.05, .075, w['z0']-.024, w['z0']+.004), 'wood', 'shell', .004, s=1.2)
    segs = [span[n]]
    for w in wins:
        if w['z0'] <= 0: segs = [(span[n][0], w['a0']-.02), (w['a1']+.02, span[n][1])]
    for a, b in segs: cube('skirt', *f(a, b, -.014, 0, 0, .11), 'frame', 'shell', .003)

# ---------- runs ----------
def pull(x, z, ln, vert, y): door_handle(x, z, ln, vert, y)
def fronts(x0, x1, t, zt):
    n = t.get('doors'); 
    if n:
        E = [x0+(x1-x0)*i/n for i in range(n+1)]
        for i, (a, b) in enumerate(zip(E, E[1:])): hx = b-.05 if (i % 2 == 0 and n > 1) or (n == 1 and i == 0) else a+.05; door(a, b, .1, zt, YB, handle=(hx, zt-.14, .15, True))
    k = t.get('drawers')
    if k:
        hs = [.1+(zt-.1)*q for q in ([0, .37, .73, 1] if k == 3 else [0, .5, 1])]
        for a, b in zip(hs, hs[1:]): door(x0, x1, a, b, YB, handle=((x0+x1)/2, (a+b)/2, min(.30, (x1-x0)*.4), False))
def worktop(x0, x1, holes=(), back=0., g='cabinets', y0=-DEEP):
    b = cube('top', x0, x1, y0, back, TOP-TH, TOP, 'top', g, 0, s=1.5)
    for q in holes: cut(b, *q, TOP-.1, TOP+.1, .035)
    b.data.materials.clear(); b.data.materials.append(M['top']); q = b.modifiers.new('b', 'BEVEL'); q.width = .002; q.segments = 2; q.limit_method = 'ANGLE'; q.angle_limit = math.radians(60); bpy.context.view_layer.objects.active = b; bpy.ops.object.modifier_apply(modifier='b'); bpy.ops.object.select_all(action='DESELECT'); b.select_set(True); bpy.ops.object.shade_smooth_by_angle(angle=math.radians(30))
def sink(t):
    y0, y1, z = -.56, -.18, .74; x0, x1 = t['sx0'], t['sx1']; bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1); e = .004
    for vv in bm.verts: vv.co = Vector(((x0+x1)/2+vv.co.x*(x1-x0+2*e), (y0+y1)/2+vv.co.y*(y1-y0+2*e), (z+TOP-.025)/2+vv.co.z*(TOP-.025-z)))
    bmesh.ops.delete(bm, geom=[q for q in bm.faces if q.normal.z > .9], context='FACES'); bmesh.ops.bevel(bm, geom=[q for q in bm.edges if not q.is_boundary], offset=.039, segments=8, affect='EDGES', profile=.5); bmesh.ops.reverse_faces(bm, faces=bm.faces)
    me = bpy.data.meshes.new('basin'); bm.to_mesh(me); put(me, 'basin', 'basin', 'cabinets'); cx, cy = (x0+x1)/2, (y0+y1)/2; lathe('drain', [(0,.002),(.022,.002),(.026,.004),(.04,.004),(.043,.0005)], cx, cy+.06, z, 'steel', 'cabinets')
    cu = bpy.data.curves.new('fc', 'CURVE'); cu.dimensions = '3D'; cu.bevel_depth = .0115; cu.bevel_resolution = 6; sp = cu.splines.new('POLY'); fy = y1+.075
    pts = [(cx, fy, TOP), (cx, fy, TOP+.27)] + [(cx, fy-.085+.085*math.cos(a), TOP+.27+.085*math.sin(a)) for a in np.linspace(.1, math.pi, 18)] + [(cx, fy-.17, TOP+.215)]
    sp.points.add(len(pts)-1); [setattr(p, 'co', (*q, 1)) for p, q in zip(sp.points, pts)]; o = bpy.data.objects.new('faucet', cu); col.objects.link(o); bpy.context.view_layer.objects.active = o; bpy.ops.object.select_all(action='DESELECT'); o.select_set(True); bpy.ops.object.convert(target='MESH'); put(bpy.context.object, 'faucet', 'brass', 'cabinets')
    lathe('fbase', [(0,.012),(.024,.012),(.026,.009),(.026,0)], cx, fy, TOP, 'brass', 'cabinets'); lathe('ftip', [(.0135,.04),(.0135,0),(0,0)], cx, fy-.17, TOP+.19, 'brass', 'cabinets'); rod('lever', (cx+.02, fy, TOP+.06), (cx+.085, fy, TOP+.085), .005, 'brass', 'cabinets')
def washer(x0, x1):
    cx, z, yf = (x0+x1)/2, .47, -.60; cube('washer', x0+.004, x1-.004, yf, -.02, .012, .855, 'white', 'cabinets', .012, seg=3); cube('panel', x0+.02, x1-.02, yf-.004, yf+.01, .745, .84, 'white', 'cabinets', .003)
    def ringy(name, prof, m):
        o = lathe(name, prof, 0, 0, 0, m, 'cabinets', 72); o.data.transform(Matrix.Translation((cx, yf, z)) @ Matrix.Rotation(math.pi/2, 4, 'X')); uvbox(o)
    ringy('ring', [(.150,0),(.205,0),(.212,.008),(.208,.026),(.190,.034),(.166,.030),(.150,.012)], 'steel'); ringy('gasket', [(.120,.004),(.152,.004),(.152,.016),(.120,.010)], 'rubber'); ringy('drum', [(0,.020),(.06,.0195),(.11,.014),(.135,.006)], 'dark')
    ringy('knob', [(0,.030),(.026,.030),(.030,.024),(.031,0)], 'steel'); k = G['cabinets'][-1]; k.data.transform(Matrix.Translation((0, 0, .792-z))); cube('screen', cx+.08, cx+.20, yf-.006, yf, .775, .81, 'dark', 'cabinets', .001); cube('drawer', x0+.03, cx-.09, yf-.007, yf, .762, .825, 'white', 'cabinets', .003)
def shelf(x0, x1, z, deep=.23):
    cube('shelf', x0, x1, -deep, 0, z-.032, z, 'wood', 'cabinets', .003, s=1.2)
    for x in (x0+.08, x1-.08): cube('brk', x-.008, x+.008, -deep+.03, 0, z-.046, z-.032, 'brass', 'cabinets')
def stove(t, name):
    cx = (t['x0']+t['x1'])/2; lo, hi = asset('stoves', name, cx, -.01, 0, 'cabinets', metal=.85, rough=.3, back=True); return cx
def hood(x0, x1):
    cx = (x0+x1)/2; cube('hood', x0, x1, -.48, -.009, 1.62, 1.675, 'steel', 'cabinets', .004, seg=3); cube('duct', cx-.13, cx+.13, -.27, -.009, 1.675, H, 'steel', 'cabinets', .003); cube('filter', x0+.04, x1-.04, -.44, -.05, 1.616, 1.621, 'inner', 'cabinets', 0)
def uppers(x0, x1, n, z0=1.45, z1=2.2):
    cube('ubox', x0, x1, -.33, 0, z0, z1, 'inner', 'cabinets', 0); E = [x0+(x1-x0)*i/n for i in range(n+1)]
    for i, (a, b) in enumerate(zip(E, E[1:])): door(a, b, z0, z1, -.33, handle=((b-.045 if i % 2 == 0 else a+.045), z0+.12, .13, True))
def cup(x, y, z, m, rr=.036, h=.09): lathe('cup', [(0,.004),(rr*.8,.004),(rr*.82,0),(rr*.9,.003),(rr,h*.35),(rr,h-.001),(rr-.0015,h),(rr-.003,h-.001),(rr-.003,h*.3),(rr*.75,.008),(0,.008)], x, y, z, m, 'props')
def bowl(x, y, z, m, rr=.08, h=.06, n=1):
    for i in range(n): lathe('bowl', [(0,.003),(rr*.42,.003),(rr*.45,0),(rr*.5,.004),(rr*.85,h*.5),(rr,h),(rr-.004,h),(rr*.8,h*.5),(rr*.45,.009),(0,.008)], x, y, z+i*.016, m, 'props')
def plates(x, y, z, m, rr=.11, n=5):
    for i in range(n): lathe('plates', [(0,.002),(rr*.6,.002),(rr*.62,0),(rr*.68,.003),(rr,.016),(rr-.002,.018),(rr*.66,.006),(0,.005)], x, y, z+i*.007, m, 'props', 64)
def jar(x, y, z, m, rr=.045, h=.13, lid='wood'): lathe('jar', [(0,0),(rr*.94,0),(rr,.006),(rr,h-.012),(rr*.92,h)], x, y, z, m, 'props'); lathe('lid', [(rr*.95,0),(rr*.97,.004),(rr*.97,.014),(rr*.9,.018),(0,.018)], x, y, z+h, lid, 'props')
def books(x, y, z, cols):
    for i, (w, h, m) in enumerate(cols): cube('book', x, x+w, y-.15, y, z, z+h, m, 'props', .002); x += w+.001
def pendant(x, y, z):
    lathe('shade', [(.018,.17),(.05,.165),(.12,.11),(.165,0),(.161,0),(.116,.106),(.048,.160),(0,.162)], x, y, z, 'brass' if ID != 'garden' else 'lamp', 'props', 64); rod('cord', (x, y, z+.165), (x, y, H), .003, 'ink', 'props'); lathe('rose', [(.05,0),(.05,-.02),(0,-.02)], x, y, H, 'brass', 'props'); lathe('bulb', [(0,-.035),(.022,-.028),(.032,-.005),(.026,.02),(.012,.045),(0,.05)], x, y, z+.06, 'bulb', 'props', 24)
    if ID in ('loft', 'galley'): l = bpy.data.objects.new('pl', bpy.data.lights.new('pl', 'POINT')); col.objects.link(l); l.location = (x, y, z-.01); l.data.energy = 9 if ID == 'loft' else 5; l.data.color = (1, .68, .38); l.data.shadow_soft_size = .05
def art(wall, a, z, W_, H_, shapes):
    f = W[wall]; cube('art', *f(a-W_/2, a+W_/2, -.025, 0, z-H_/2, z+H_/2), 'wood', 'props', .002); cube('art', *f(a-W_/2+.018, a+W_/2-.018, -.027, -.02, z-H_/2+.018, z+H_/2-.018), 'paper', 'props', 0)
    for i, (da, dz, rr, m) in enumerate(shapes): q = f(a+da, a+da, -.0277-.0007*i, -.0277-.0007*i, z+dz, z+dz); bpy.ops.mesh.primitive_cylinder_add(radius=rr, depth=.002, vertices=64, location=(q[0], q[2], q[4]), rotation=(0, math.pi/2, 0) if wall in ('left', 'right') else (math.pi/2, 0, 0)); put(bpy.context.object, 'dot', m, 'props')

FRIDGE = dict(garden='Refrigerator035', loft='Refrigerator035', galley='Refrigerator035'); STOVE = 'Stove027'
for run in S['runs']:
    with Frame(run):
        I = run['items']; isl = run.get('island'); last = None
        for t in I:
            x0, x1, k = t['x0'], t['x1'], t['t']; zt = TOP-TH-.004
            if k in ('base', 'sink'):
                cube('carcass', x0, x1, YB, 0, .1, (.72 if k == 'sink' else TOP-TH), 'inner', 'cabinets', 0); cube('kick', x0, x1, YB+.05, 0, 0, .1, 'inner', 'cabinets', 0); cube('rail', x0, x1, YB, YB+.02, .6, TOP-TH, 'inner', 'cabinets', 0); fronts(x0, x1, t, zt)
                if k == 'sink': sink(t)
            elif k == 'fridge':
                asset('fridges', FRIDGE[LOOK], (x0+x1)/2, 0, 0, 'cabinets', metal=.92, rough=.28, back=True, color=(.62,.62,.62), scale=(.985, .92, 1.0)); top = H-.28
                for a in (x0-.02, x1): cube('fside', a, a+.02, -.72, 0, 0, top, 'cab', 'cabinets')
                cube('ftop', x0, x1, -.69, 0, 1.985, top, 'inner', 'cabinets', 0); m_ = (x0+x1)/2; door(x0, m_, 1.985, top, -.69, handle=(m_-.04, 2.07, .12, True)); door(m_, x1, 1.985, top, -.69, handle=(m_+.04, 2.07, .12, True))
            elif k == 'tall':
                cube('tall', x0, x1, YB, 0, .1, t['h'], 'inner', 'cabinets', 0); cube('kick', x0, x1, YB+.05, 0, 0, .1, 'inner', 'cabinets', 0); m_ = (x0+x1)/2
                for a, b, hx in ((x0, m_, m_-.045), (m_, x1, m_+.045)): door(a, b, .1, t['h'], YB, handle=(hx, 1.1, .3, True))
            elif k == 'stove': stove(t, STOVE); hood(x0, x1)
            elif k == 'washer': washer(x0, x1)
        # one worktop per stretch without a tall thing or stove in between
        st = []; 
        for t in I:
            if t['t'] in ('base', 'sink', 'washer') and st and abs(st[-1][-1]['x1']-t['x0']) < .04: st[-1].append(t)
            elif t['t'] in ('base', 'sink', 'washer'): st.append([t])
        for q in st: worktop(q[0]['x0'], q[-1]['x1'], [(t['sx0'], t['sx1'], -.56, -.18) for t in q if t['t'] == 'sink'])
        if isl:
            a, b = I[0]['x0'], I[-1]['x1']; cube('iback', a, b, 0, .02, 0, TOP-TH, 'cab', 'cabinets', .002, s=1.)
            for x in (a-.018, b): cube('iend', x, x+.018, YB, .02, 0, TOP-TH, 'cab', 'cabinets', .002, rot=True)
        else:
            lo = min(t['x0'] for t in I if t['t'] in ('base', 'sink', 'stove', 'washer')); hi = max(t['x1'] for t in I if t['t'] in ('base', 'sink', 'stove', 'washer')); wall = ('back', 'left', 'front', 'right')[run.get('turn', 0)]
            tz = {'garden': 1.60, 'loft': 1.50, 'galley': 1.60, 'laundry': 1.45}[LOOK]; b = cube('tiles', lo, hi, -.009, 0, TOP-.002, tz, 'tile', 'shell', 0, s=dict(garden=1.0, loft=1.25, galley=1.0, laundry=1.1)[LOOK])
            for w in S['windows']:
                if w['wall'] != wall: continue
                c0, c1 = {0: (w['a0'], w['a1']), 1: (w['a0'], w['a1']), 2: (-w['a1'], -w['a0']), 3: (-w['a1'], -w['a0'])}[run.get('turn', 0)]; c0 -= run['x'] if wall in ('back', 'front') else 0; c1 -= run['x'] if wall in ('back', 'front') else 0; cut(b, c0, c1, -.1, .1, w['z0'], w['z1'])
exec(open(R + '/tools/dress.py').read())

# ---------- light ----------
sun = bpy.data.objects.new('sun', bpy.data.lights.new('sun', 'SUN')); col.objects.link(sun); d = Vector(S['sun']['dir']).normalized(); sun.rotation_euler = (-d).to_track_quat('-Z', 'Y').to_euler(); sun.data.energy = S['sun']['energy']; sun.data.color = S['sun']['color']; sun.data.angle = math.radians(.8)
def fill(loc, tgt, sz, en, c=(1, .95, .88)):
    a = bpy.data.objects.new('fill', bpy.data.lights.new('fill', 'AREA')); col.objects.link(a); a.location = loc; a.rotation_euler = (Vector(tgt)-Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); a.data.shape = 'RECTANGLE'; a.data.size, a.data.size_y = sz; a.data.energy = en; a.data.color = c; a.visible_glossy = False; a.visible_camera = False
[fill(*q) for q in FILLS]
wd = bpy.data.worlds.new('w'); sc.world = wd; wd.use_nodes = True; nt = wd.node_tree; bg = nt.nodes['Background']; en = nt.nodes.new('ShaderNodeTexEnvironment'); en.image = bpy.data.images.load(T + S['sky']['file'] + '_4k.hdr')
mp = nt.nodes.new('ShaderNodeMapping'); tc = nt.nodes.new('ShaderNodeTexCoord'); mp.inputs['Rotation'].default_value[2] = S['sky']['yaw']; cl = nt.nodes.new('ShaderNodeVectorMath'); cl.operation = 'MINIMUM'; cl.inputs[1].default_value = (6, 6, 6)
nt.links.new(tc.outputs['Generated'], mp.inputs[0]); nt.links.new(mp.outputs[0], en.inputs[0]); nt.links.new(en.outputs[0], cl.inputs[0]); nt.links.new(cl.outputs[0], bg.inputs[0]); bg.inputs[1].default_value = S['sky']['strength']
p = bpy.context.preferences.addons['cycles'].preferences; p.compute_device_type = 'METAL'; p.get_devices(); [setattr(x, 'use', True) for x in p.devices]
sc.render.engine = 'CYCLES'; sc.cycles.device = 'GPU'; sc.cycles.max_bounces = 10; sc.cycles.diffuse_bounces = 8; sc.cycles.caustics_reflective = False; sc.cycles.caustics_refractive = False; sc.cycles.sample_clamp_indirect = 4
print('objects', {k: len(o) for k, o in G.items()})
if args[0] == 'preview':
    sc.cycles.samples = 32; sc.cycles.use_denoising = True; sc.view_settings.view_transform = 'AgX'; sc.view_settings.look = 'AgX - Medium High Contrast'; sc.view_settings.exposure = .2
    cam = bpy.data.objects.new('c', bpy.data.cameras.new('c')); col.objects.link(cam); sc.camera = cam; cam.data.lens = 24; sc.render.resolution_x = 1280; sc.render.resolution_y = 760; v = S['view']
    cam.location = v['eye']; cam.rotation_euler = (Vector(v['at'])-Vector(v['eye'])).to_track_quat('-Z', 'Y').to_euler(); sc.render.filepath = args[1]; bpy.ops.render.render(write_still=True)
else: exec(open(R + '/tools/bake.py').read())
