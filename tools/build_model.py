"""Build public/scenes/<id>/world.xml (MuJoCo) from Unitree's G1-D body and Dex3-1 hand URDFs plus the kitchen colliders.

Only primitive colliders go in the XML. Visual meshes live in GLB files whose node names match body names.
Scenes come from tools/plans.py, shared with the Blender build. Usage: build_model.py [scene ...]
"""
import json, os, re, sys
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
ROB = ROOT + '/assets-src/unitree_ros/robots/'
sys.path.insert(0, ROOT + '/tools'); import plans
L = {}
body = ET.parse(ROB + 'g1_d_description/g1_d_with_dex1_1.urdf').getroot()
hands = {s: ET.parse(ROB + f'dexterous_hand_description/dex3_1/dex3_1_{s[0]}.urdf').getroot() for s in ('left', 'right')}

links, children = {}, {}
def load(root):
    for l in root.findall('link'): links[l.get('name')] = l
    for j in root.findall('joint'): children.setdefault(j.find('parent').get('link'), []).append(j)
load(body); [load(h) for h in hands.values()]
SKIP = ('dex1',)

def cap(a, b, r, **k): return dict(type='capsule', fromto=f'{a} {b}', size=str(r), **k)
def box(p, s, **k): return dict(type='box', pos=p, size=s, **k)
COL = {
    'AGV_link': [box('0 0 .01', '.25 .16 .075'), box('0 0 .045', '.262 .25 .035')],
    'LZ_ot_Link': [dict(type='cylinder', pos='0 0 -.22', size='.07 .21')],
    'torso_link': [box('.01 0 .15', '.06 .09 .14')],
    'head_link': [dict(type='ellipsoid', pos='.004 0 .43', size='.07 .075 .1')],
}
for s, y in (('left', 1), ('right', -1)):
    COL[f'{s}_shoulder_yaw_link'] = [cap('0 0 .06', '0 0 -.06', .034)]
    COL[f'{s}_elbow_link'] = [cap('.02 0 -.01', '.11 0 -.01', .028)]
    COL[f'{s}_wrist_pitch_link'] = [cap('0 0 0', '.045 0 0', .027)]

PAD = dict(friction='1.6 .02 .001', condim='4', solref='.008 1', solimp='.9 .97 .002')
def hand_parts(link):
    """Finger and palm colliders. The Dex3-1 touch cells are left out on purpose: the robot works from cameras and motors."""
    side = link.split('_')[0]; g = []; m = 1 if side == 'right' else -1
    f = link.replace(f'{side}_hand_', '').replace('_link', '')
    d = m if f.startswith('thumb') else 1  # the left thumb points the other way
    if f == 'palm':
        g = [box('.043 0 0', '.043 .016 .040', **PAD)]
    elif f in ('index_0', 'middle_0', 'thumb_1'):
        a = '0 {} 0' if f.startswith('thumb') else '{} 0 0'
        g = [cap(a.format(.006*d), a.format(.040*d), .0115, **PAD)]
    elif f in ('index_1', 'middle_1', 'thumb_2'):
        a = '0 {} 0' if f.startswith('thumb') else '{} 0 0'
        g = [cap(a.format(.002*d), a.format(.041*d), .0098, **PAD)]
    return g

acts, armj = [], []
KP = {'shoulder': 400, 'elbow': 300, 'wrist_roll': 160, 'wrist_pitch': 90, 'wrist_yaw': 90}
def attrs(d): return ' '.join(f'{k}="{v}"' for k, v in d.items())

def emit(name, joint, ind):
    l = links[name]; pad = '  '*ind; o = joint.find('origin') if joint is not None else None
    pos = o.get('xyz') if o is not None else f'{L["robot"]["x"]} {L["robot"]["y"]} .1165'
    rpy = o.get('rpy', '0 0 0') if o is not None else f'0 0 {L["robot"]["yaw"]}'
    upper = not (name.startswith(('AGV', 'Left_W', 'RIght_W', 'Caster', 'LZ_ot', 'Lidar', 'Agv')))
    out = [f'{pad}<body name="{name}" pos="{pos}" euler="{rpy}"' + (' gravcomp="1">' if upper else '>')]
    if joint is None: out.append(f'{pad}  <freejoint name="base"/>')
    elif joint.get('type') != 'fixed' and not name.startswith('Caster'):
        jn, ty, lim, ax = joint.get('name'), joint.get('type'), joint.find('limit'), joint.find('axis').get('xyz')
        hand, wheel = '_hand_' in jn, 'Wheel' in jn
        eff = float(lim.get('effort'))
        d = dict(name=jn, axis=ax, type='slide' if ty == 'prismatic' else 'hinge')
        if wheel: d.update(damping='.05', armature='.02')
        else:
            d.update(range=f'{lim.get("lower")} {lim.get("upper")}', limited='true')
            if hand: d.update(damping='.06', armature='.002', frictionloss='.01')
            elif ty == 'prismatic': d.update(damping='800', armature='2', actuatorgravcomp='true')
            elif jn in ('Yaw_Joint', 'torso_Joint'): d.update(damping='12', armature='.1', actuatorgravcomp='true')
            else: d.update(damping='4' if 'wrist' not in jn else '1', armature='.03' if 'wrist' not in jn else '.01', actuatorgravcomp='true')
        out.append(f'{pad}  <joint {attrs(d)}/>')
        if wheel: acts.append(f'<velocity name="{jn}" joint="{jn}" kv="25" forcerange="-{eff} {eff}"/>')
        else:
            kp = 1.6 if hand else 9000 if ty == 'prismatic' else 700 if jn == 'Yaw_Joint' else 300 if jn == 'torso_Joint' else next(v for k, v in KP.items() if k in jn)
            acts.append(f'<position name="{jn}" joint="{jn}" kp="{kp}" ctrlrange="{lim.get("lower")} {lim.get("upper")}" forcerange="-{eff} {eff}"/>')
    i = l.find('inertial')
    if i is not None and float(i.find('mass').get('value')) > 0:
        I = i.find('inertia'); g = lambda k: I.get(k)
        io = i.find('origin')
        out.append(f'{pad}  <inertial pos="{io.get("xyz")}" mass="{i.find("mass").get("value")}" fullinertia="{g("ixx")} {g("iyy")} {g("izz")} {g("ixy")} {g("ixz")} {g("iyz")}"/>')
    geoms = hand_parts(name) if '_hand_' in name else COL.get(name, [])
    for g in geoms: out.append(f'{pad}  <geom class="robot" {attrs(g)}/>')
    if 'Wheel_Link' in name and 'Caster' not in name:
        out.append(f'{pad}  <geom class="wheel" type="cylinder" size=".085 .02" euler="1.5707963 0 0"/>')
    if name == 'AGV_link':
        for x in (.142, -.191):
            for y in (.171, -.171): out.append(f'{pad}  <geom class="caster" pos="{x} {y} -.0815" size=".03"/>')
        out.append(f'{pad}  <site name="base"/>')
    if name.endswith('hand_palm_link'):
        s = name.split('_')[0]; m = 1 if s == 'right' else -1
        # grasp centre: middle of the space enclosed by thumb and fingers
        out.append(f'{pad}  <site name="{s}_grasp" pos=".086 {m*.054} 0"/>')
        out.append(f'{pad}  <camera name="{s}_wrist" pos=".055 0 .062" xyaxes="0 -1 0 .5 0 .866" fovy="75"/>')
    if name == 'torso_link':
        out.append(f'{pad}  <camera name="head" pos=".062 0 .415" xyaxes="0 -1 0 .66 0 .7513" fovy="62"/>')
    for j in children.get(name, []):
        c = j.find('child').get('link')
        if j.find('parent').get('link') == name and not any(k in c for k in SKIP) and j.get('name') != 'floating_base_joint': out += emit(c, j, ind+1)
    if name.endswith('_wrist_yaw_link'):
        s = name.split('_')[0]
        jj = ET.fromstring(f'<joint name="{s}_hand_palm_joint" type="fixed"><origin xyz="0.0415 {0.003 if s=="left" else -0.003} 0" rpy="0 0 0"/></joint>')
        out += emit(f'{s}_hand_palm_link', jj, ind+1)
    return out + [f'{pad}</body>']

nl = '\n'
def world(S):
    """MuJoCo text for one scene."""
    global L
    acts.clear(); L = S; robot = emit('AGV_link', None, 2); f = lambda v: ' '.join(f'{q:.4f}' for q in v); K = []
    for g in plans.solids(S):
        if g['type'] == 'box': x0, x1, y0, y1, z0, z1 = g['b']; at = f'pos="{f([(x0+x1)/2, (y0+y1)/2, (z0+z1)/2])}" size="{f([(x1-x0)/2, (y1-y0)/2, (z1-z0)/2])}"'
        elif g['type'] == 'capsule': at = f'fromto="{f(g["f"])}" size="{f(g["s"])}"'
        else: at = f'pos="{f(g["p"])}" size="{f(g["s"])}"'
        K.append(f'<geom name="{g["name"]}" class="fixed" type="{g["type"]}" {at}/>')
    objs = []
    for o in S['objects']:
        G = plans.geoms(o); soft = 'solref=".02 1" solimp=".8 .95 .006"' if o['name'] == 'sponge' else 'solref=".006 1" solimp=".92 .98 .001"'
        objs.append(f'''    <body name="{o['name']}" pos="{o['x']} {o['y']} {o.get('z', plans.TOP)+plans.height(o)/2+.001:.4f}" euler="0 0 {o.get('yaw', 0)}">
      <freejoint name="{o['name']}"/>''')
        for t, size, pos, extra in G: objs.append(f'      <geom type="{t}" size="{f(size)}"' + (f' pos="{f(pos)}"' if pos else '') + f' mass="{o["mass"]/len(G):.4f}" friction="1 .012 .002" condim="6" {soft} {extra}/>')
        objs.append('    </body>')
    return f'''<mujoco model="homebot">
  <!-- Generated by tools/build_model.py. Robot: Unitree G1-D and Dex3-1 (BSD-3-Clause, Unitree Robotics). -->
  <compiler angle="radian" eulerseq="XYZ" autolimits="true" boundmass="1e-4" boundinertia="1e-7" balanceinertia="true"/>
  <option timestep=".002" integrator="implicitfast" cone="elliptic" impratio="30" iterations="30" ls_iterations="20" noslip_iterations="30"/>
  <default>
    <default class="robot"><geom contype="1" conaffinity="2" density="0" group="3" priority="1"/></default>
    <default class="wheel"><geom contype="1" conaffinity="2" friction="1.1 .005 .0001" condim="4" density="0" group="3" priority="1"/></default>
    <default class="caster"><geom type="sphere" contype="1" conaffinity="2" friction=".005 .0001 .0001" condim="3" density="0" group="3" priority="2" solref=".03 1"/></default>
    <default class="fixed"><geom contype="2" conaffinity="3" friction=".8 .005 .0001" group="3"/></default>
    <geom contype="3" conaffinity="3"/>
    <position kv="0"/>
  </default>
  <worldbody>
    <geom name="floor" type="plane" size="6 6 .1" class="fixed"/>
    {(nl+'    ').join(K)}
{nl.join(robot)}
{nl.join(objs)}
  </worldbody>
  <actuator>
    {(nl+'    ').join(acts)}
  </actuator>
</mujoco>
'''
for k in sys.argv[1:] or plans.SCENES:
    S = plans.SCENES[k]; d = f'{ROOT}/public/scenes/{k}'; os.makedirs(d, exist_ok=True); xml = world(S); open(d + '/world.xml', 'w').write(xml); json.dump({**S, 'glass': k in ('garden', 'loft'), 'solids': [g['b'] for g in plans.solids(S) if g['type'] == 'box']}, open(d + '/scene.json', 'w')); print(k, len(S['objects']), 'things')
# Test bench: one empty kitchen with every different thing from all scenes, parked at the back of the worktop.
every = {o['name']: o for S in plans.SCENES.values() if not S.get('gym') for o in S['objects']}; B = {**plans.SCENES['garden'], 'id': 'bench', 'bowl': None}
spot = [(x, y) for y in (1.90, 1.72, 1.54) for x in (-1.3, -1.12, -.94, -.76, .06, .24, .42, .60, .78, 1.84, 2.02, 2.20)]
B['objects'] = [{**o, 'x': spot[i][0], 'y': spot[i][1], 'yaw': 0, 'z': plans.TOP} for i, o in enumerate(every.values())]
open(ROOT + '/test/bench.xml', 'w').write(world(B)); json.dump(B, open(ROOT + '/test/bench.json', 'w')); print('bench', len(every), 'things')
# The brain gets its own copy of the robot only: no room, no objects, start pose zeroed.
bare = world(dict(robot=dict(x=0, y=0, yaw=0), room=S['room'], runs=[], tables=[], stools=[], objects=[]))
solo = re.sub(r'<worldbody>.*?(?=\n\s*<body name="AGV_link")', '<worldbody>', bare, flags=re.S)
solo = re.sub(r'<body name="AGV_link" pos="[^"]*" euler="[^"]*"', '<body name="AGV_link" pos="0 0 0" euler="0 0 0"', solo)
assert len(re.findall(r'<geom name=|freejoint', solo)) == 1, 'room data leaked into the robot model'
open(ROOT + '/public/robot.xml', 'w').write(solo); json.dump([dict(id=k, title=s['title'], **({'trains': s['trains']} if s.get('gym') else {})) for k, s in plans.SCENES.items()], open(ROOT + '/public/scenes/list.json', 'w')); print(len(acts), 'motors')
