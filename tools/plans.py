"""Every scene in one place: room, furniture, loose things, light and chores.

build_model.py turns a plan into physics (public/scenes/<id>/world.xml), build_scene.py into Blender geometry.
Furniture stands in "runs". A run has its own frame: x along the wall, wall at y=0, room toward -y.
place() turns a run into the room frame; `turn` counts quarter turns. Units: metres.
"""
import math

TOP, DEEP, TH = .90, .62, .03   # worktop height, depth, thickness

def place(run, x, y, z=0):
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][run.get('turn', 0) % 4]
    return run['x'] + c*x - s*y, run['y'] + s*x + c*y, z
def bounds(run, x0, x1, y0, y1):
    a, b = place(run, x0, y0), place(run, x1, y1)
    return min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1])

# --- loose things. r, l, h are half-width, half-length or height of the simple shape that carries the contact ---
def ball(n, x, y, r, m, **k): return dict(name=n, shape='sphere', x=x, y=y, r=r, mass=m, **k)
def egg(n, x, y, r, l, m, **k): return dict(name=n, shape='ellipsoid', x=x, y=y, r=r, l=l, mass=m, **k)
def block(n, x, y, size, m, **k): return dict(name=n, shape='box', x=x, y=y, size=size, mass=m, **k)
def can(n, x, y, r, h, m, **k): return dict(name=n, shape='cylinder', x=x, y=y, r=r, h=h, mass=m, **k)
def cupish(n, x, y, r, h, m, **k): return dict(name=n, shape='cup', x=x, y=y, r=r, h=h, mass=m, **k)      # hollow, open on top
def dish(n, x, y, r, h, m, **k): return dict(name=n, shape='dish', x=x, y=y, r=r, h=h, mass=m, **k)        # plate or bowl with a raised rim
def stick(n, x, y, r, l, m, **k): return dict(name=n, shape='stick', x=x, y=y, r=r, l=l, mass=m, **k)      # spoon, whisk: a rod lying down; head = half sizes of the far end
def pan(n, x, y, r, h, m, **k): return dict(name=n, shape='pan', x=x, y=y, r=r, h=h, mass=m, **k)          # open pot with a side handle along its own +y

SCENES = {}

# ---------------------------------------------------------------- one wall, garden light
SCENES['garden'] = dict(
    title='Garden kitchen', room=dict(x0=-2.4, x1=2.4, y0=-2.8, y1=2.0, h=2.7), robot=dict(x=.35, y=-.2, yaw=1.5708),
    runs=[dict(x=0, y=2.0, turn=0, items=[
        dict(t='fridge', x0=-2.36, x1=-1.44, deep=.8, h=1.95), dict(t='base', x0=-1.4, x1=-.88, doors=1), dict(t='sink', x0=-.88, x1=.2, sx0=-.62, sx1=-.06, doors=2),
        dict(t='base', x0=.2, x1=1.0, drawers=3), dict(t='stove', x0=1.02, x1=1.72), dict(t='base', x0=1.72, x1=2.4, doors=1)])],
    windows=[dict(wall='back', a0=-1.0, a1=.32, z0=1.12, z1=2.12), dict(wall='left', a0=-2.35, a1=-.25, z0=0, z1=2.25)],
    tables=[dict(shape='round', x=1.5, y=-1.35, r=.42, h=.74)], stools=[dict(x=.88, y=-1.75)],
    bowl=dict(x=2.03, y=1.62, rx=.165, ry=.117, h=.104),
    objects=[cupish('cup', .42, 1.5, .036, .12, .22), ball('apple', .70, 1.52, .037, .17), egg('lemon', .17, 1.53, .026, .036, .10), ball('orange', 1.86, 1.50, .036, .17), block('sponge', -.80, 1.50, [.032, .05, .015], .03),
        cupish('mug', -.98, 1.55, .036, .09, .20), can('soap', -.72, 1.70, .032, .193, .30), egg('kiwi', .30, 1.62, .024, .031, .08), egg('lime', .56, 1.64, .024, .029, .07),
        dish('plate', .90, 1.50, .085, .026, .24), stick('teaspoon', -1.12, 1.53, .009, .085, .025, head=[.018, .026, .008]), cupish('egg_cup', .03, 1.66, .023, .05, .06), can('sugar_jar', -1.29, 1.55, .04, .11, .35)],
    chores=['Put the lemon in the sink', 'Put all the fruit in the wooden bowl', 'Put the blue mug next to the coffee machine', 'Tidy up: dishes in the sink, fruit in the bowl'],
    sun=dict(dir=[-.42, .72, .56], energy=16, color=[1., .86, .68]), sky=dict(file='ballawley_park', yaw=0., strength=3.),
    view=dict(eye=[-1.72, -2.45, 1.62], at=[.12, .55, .92]))

# ---------------------------------------------------------------- L with island, walnut, sunset
SCENES['loft'] = dict(
    title='Sunset loft', room=dict(x0=-2.7, x1=2.7, y0=-2.9, y1=2.3, h=2.9), robot=dict(x=-1.2, y=-1.6, yaw=1.0),
    runs=[dict(x=0, y=2.3, turn=0, items=[
            dict(t='base', x0=-2.7, x1=-1.7, drawers=2), dict(t='base', x0=-1.7, x1=-1.1, doors=1), dict(t='sink', x0=-1.1, x1=-.1, sx0=-.88, sx1=-.32, doors=2), dict(t='base', x0=-.1, x1=.9, drawers=3), dict(t='stove', x0=.9, x1=1.6), dict(t='base', x0=1.6, x1=2.7, doors=1)]),
          dict(x=2.7, y=0, turn=3, items=[dict(t='base', x0=-1.68, x1=-.7, doors=2), dict(t='fridge', x0=-.66, x1=.26, deep=.8, h=1.95), dict(t='tall', x0=.28, x1=.9, h=2.2)]),
          dict(x=-.35, y=.52, turn=0, island=True, items=[dict(t='base', x0=-.85, x1=.85, drawers=3)])],
    windows=[dict(wall='back', a0=-1.5, a1=.3, z0=1.15, z1=2.3), dict(wall='left', a0=-1.9, a1=1.2, z0=.25, z1=2.45)],
    tables=[], stools=[dict(x=-.75, y=-.75), dict(x=.05, y=-.75)],
    bowl=dict(x=.25, y=.28, rx=.165, ry=.117, h=.104),
    objects=[cupish('espresso_cup', -.95, .06, .031, .062, .13), cupish('mug', -.72, .10, .037, .092, .22), dish('plate', -.42, .12, .085, .026, .24), can('moka_pot', .62, 1.98, .04, .165, .45), can('coffee_tin', .30, 1.98, .041, .12, .28), can('pepper_mill', -.05, .10, .024, .15, .18),
        stick('wooden_spoon', .05, 1.84, .009, .13, .04), egg('pear', -1.02, .30, .031, .034, .15), egg('avocado', -.55, .36, .031, .042, .16), egg('onion', .42, 1.80, .033, .035, .14), block('sponge', -1.25, 1.86, [.032, .05, .015], .03), can('soap', -1.22, 2.06, .032, .193, .30),
        can('sugar_jar', .14, 2.05, .04, .11, .35), pan('saucepan', 1.86, 1.90, .075, .07, .35, grip=.13, yaw=1.5708), stick('whisk', 2.28, 1.85, .008, .13, .07, head=[.026, .05, .026]), cupish('jug', 2.08, 2.06, .045, .14, .32), stick('fork', -.28, .10, .0085, .10, .045, head=[.014, .032, .0075]), stick('teaspoon', -.84, .10, .009, .085, .025, head=[.018, .026, .008])],
    chores=['Put the espresso cup by the coffee machine', 'Clear the island: dishes in the sink, fruit in the bowl', 'Set out coffee: moka pot and coffee tin next to the cups', 'Put the wooden spoon in the sink'],
    sun=dict(dir=[-.80, .42, .30], energy=19, color=[1., .62, .34]), sky=dict(file='venice_sunset', yaw=2.2, strength=1.8),
    view=dict(eye=[-2.2, -2.6, 1.7], at=[.1, .7, .95]))

# ---------------------------------------------------------------- two facing runs, blue and marble, morning
SCENES['galley'] = dict(
    title='Blue galley', room=dict(x0=-2.6, x1=2.2, y0=-1.75, y1=1.75, h=2.75), robot=dict(x=-1.3, y=0, yaw=0),
    runs=[dict(x=0, y=1.75, turn=0, items=[
            dict(t='fridge', x0=-1.9, x1=-.98, deep=.8, h=1.95), dict(t='base', x0=-.94, x1=-.3, drawers=3), dict(t='stove', x0=-.3, x1=.4), dict(t='base', x0=.4, x1=1.3, doors=2), dict(t='base', x0=1.3, x1=2.2, drawers=2)]),
          dict(x=0, y=-1.75, turn=2, items=[dict(t='base', x0=-2.2, x1=-1.2, doors=2), dict(t='sink', x0=-1.2, x1=-.2, sx0=-.98, sx1=-.42, doors=2), dict(t='base', x0=-.2, x1=.7, drawers=3)])],
    windows=[dict(wall='right', a0=-.75, a1=.75, z0=.95, z1=2.3), dict(wall='front', a0=.25, a1=1.15, z0=1.2, z1=2.1)],
    tables=[], stools=[], bowl=dict(x=1.62, y=1.42, rx=.165, ry=.117, h=.104),
    objects=[cupish('glass', .62, 1.27, .034, .11, .16), cupish('mug', .82, 1.30, .037, .092, .22), dish('plate', 1.12, 1.29, .085, .026, .24), dish('cereal_bowl', -.62, 1.28, .064, .05, .22, foot=.6), stick('wooden_spoon', -.40, -1.27, .009, .13, .04), can('jam_jar', 1.40, 1.24, .033, .085, .28), egg('apple', -.02, -1.26, .037, .037, .17),
        egg('kiwi', .16, -1.29, .024, .031, .08), egg('potato', 1.55, -1.28, .030, .046, .14), ball('tomato', 1.36, -1.26, .031, .11), block('sponge', 1.10, -1.28, [.032, .05, .015], .03), can('soap', 1.16, -1.50, .032, .193, .30),
        block('milk', .48, 1.40, [.033, .033, .095], .38), block('tea_box', -.84, 1.42, [.033, .055, .045], .12), cupish('egg_cup', .945, 1.42, .023, .05, .06), egg('egg', 1.78, -1.30, .022, .028, .055), stick('fork', 1.26, 1.28, .0085, .10, .045, head=[.014, .032, .0075]), stick('spatula', -.57, -1.31, .009, .14, .07, head=[.030, .042, .008]), dish('small_bowl', -.435, 1.29, .053, .045, .16, foot=.6)],
    chores=['Load the sink with every dirty dish', 'Bring the mug across to the other counter', 'Put the jam jar beside the plate', 'Gather the vegetables next to the stove'],
    sun=dict(dir=[.88, .16, .36], energy=21, color=[1., .80, .56]), sky=dict(file='kiara_3_morning', yaw=0., strength=2.),
    view=dict(eye=[-2.35, -.55, 1.62], at=[.7, .2, .95]))

# ---------------------------------------------------------------- laundry: folding table, basket left, basket right
SCENES['laundry'] = dict(
    title='Laundry room', room=dict(x0=-2.1, x1=2.1, y0=-2.5, y1=1.7, h=2.6), robot=dict(x=0, y=-1.15, yaw=1.5708),
    runs=[dict(x=0, y=1.7, turn=0, items=[dict(t='washer', x0=-1.45, x1=-.83), dict(t='washer', x0=-.80, x1=-.18), dict(t='base', x0=-.15, x1=1.3, doors=3)])],
    windows=[dict(wall='left', a0=-1.7, a1=.1, z0=.9, z1=2.2)],
    # open legs, so the robot base can slide under the edge
    tables=[dict(shape='rect', x=0, y=-.05, w=1.32, d=.62, h=.78, thick=.035, leg=.05)], stools=[], bowl=None,
    baskets=[dict(name='basket_left', x=-.46, y=-.16, w=.30, d=.40, h=.12), dict(name='basket_right', x=.46, y=-.16, w=.30, d=.40, h=.12)],
    cloths=[dict(name='towel_sand', w=.34, h=.34, fabric='terry'), dict(name='towel_sage', w=.34, h=.34, fabric='waffle'), dict(name='towel_clay', w=.34, h=.34, fabric='linen'), dict(name='towel_blue', w=.34, h=.34, fabric='terry')],
    objects=[], chores=['Fold the laundry and put it in the right basket', 'Fold one towel', 'Take one towel out and lay it flat on the table'],
    sun=dict(dir=[-.55, -.75, .42], energy=18, color=[1., .80, .58]), sky=dict(file='kiara_3_morning', yaw=0., strength=2.),
    view=dict(eye=[1.75, -2.2, 1.75], at=[-.1, .1, .85]))

# ---------------------------------------------------------------- training rooms: plain shapes only, one room for each part of the robot
import random
HUES = ['#e8a598', '#9fc5b4', '#f0c987', '#a9b8dc', '#c9add0', '#efe3cf', '#8fb7c9', '#d9b48f']
def shapes(seed, spots, z, tall=False):
    q = random.Random(seed); out = []
    for i, (x, y) in enumerate(spots):
        n = f'shape_{i+1}'; k = dict(z=z, color=q.choice(HUES), yaw=round(q.uniform(-3, 3), 2)); u = lambda a, b: round(q.uniform(a, b), 4)
        if tall: out.append(block(n, x, y, [u(.03, .05), u(.03, .05), u(.10, .20)], 1.2, **k) if i % 2 else can(n, x, y, u(.03, .05), u(.2, .4), 1.2, **k)); continue
        s = ('block', 'can', 'ball', 'egg', 'long')[i % 5]
        if s == 'block': out.append(block(n, x, y, [u(.015, .036), u(.015, .045), u(.02, .08)], u(.05, .4), **k))
        elif s == 'can': out.append(can(n, x, y, u(.014, .038), u(.05, .18), u(.05, .4), **k))
        elif s == 'ball': out.append(ball(n, x, y, u(.018, .04), u(.03, .25), **k))
        elif s == 'egg': out.append(egg(n, x, y, u(.018, .034), u(.03, .06), u(.03, .25), **k))
        else: out.append(block(n, x, y, [u(.010, .018), u(.06, .10), u(.010, .018)], u(.03, .15), **k))
    return out
_gym = dict(room=dict(x0=-2.4, x1=2.4, y0=-2.4, y1=2.0, h=2.7), windows=[dict(wall='left', a0=-1.5, a1=.5, z0=.9, z1=2.3)], stools=[], bowl=None, palette='laundry', gym=True,
    runs=[dict(x=0, y=2.0, turn=0, items=[dict(t='base', x0=1.5, x1=2.3, doors=2)])], sun=dict(dir=[-.55, -.6, .5], energy=16, color=[1., .90, .76]), sky=dict(file='kiara_3_morning', yaw=0., strength=2.), view=dict(eye=[2.0, -2.1, 1.85], at=[-.1, .2, .75]))
SCENES['gym_hands'] = dict(_gym, title='Gym: hands', trains='hands', robot=dict(x=0, y=-1.2, yaw=1.5708), tables=[dict(shape='rect', x=0, y=.35, w=1.7, d=.62, h=.78, thick=.035, leg=.05)],
    objects=shapes(4, [(-.7 + .2 * i, .16 + .2 * (i % 2)) for i in range(8)] + [(-.6 + .3 * i, .53) for i in range(5)], .78), chores=['Train your hands', 'Pick up every shape once and put it back'])
SCENES['gym_arms'] = dict(_gym, title='Gym: arms', trains='arms', robot=dict(x=0, y=-1.2, yaw=1.5708), tables=[dict(shape='rect', x=0, y=.35, w=1.5, d=.62, h=.74, thick=.035, leg=.05)],
    objects=shapes(9, [(-.5, .22), (-.18, .4), (.12, .2), (.45, .36), (.62, .15)], .74, True), chores=['Train your arms', 'Point at every post without touching it'])
SCENES['gym_wheels'] = dict(_gym, title='Gym: wheels', trains='wheels', robot=dict(x=0, y=-1.5, yaw=1.5708), tables=[dict(shape='round', x=-1.0, y=.7, r=.32, h=.72), dict(shape='round', x=.95, y=-.45, r=.26, h=.72), dict(shape='rect', x=.55, y=1.25, w=.7, d=.4, h=.6, thick=.03, leg=.05)],
    objects=shapes(2, [(-1.0, .7), (.95, -.45)], .72), chores=['Train your wheels', 'Drive once around every table'])

for k, s in SCENES.items(): s['id'] = k

# --- solid furniture for physics ---
def solids(S):
    out = []; R = S['room']
    def box(n, x0, x1, y0, y1, z0, z1): out.append(dict(name=n, type='box', b=[x0, x1, y0, y1, z0, z1]))
    box('wall_back', R['x0'], R['x1'], R['y1'], R['y1']+.1, 0, R['h']); box('wall_front', R['x0'], R['x1'], R['y0']-.1, R['y0'], 0, R['h'])
    box('wall_left', R['x0']-.1, R['x0'], R['y0'], R['y1'], 0, R['h']); box('wall_right', R['x1'], R['x1']+.1, R['y0'], R['y1'], 0, R['h'])
    for i, run in enumerate(S['runs']):
        for j, t in enumerate(run['items']):
            n = f'{t["t"]}_{i}{j}'; B = lambda a, b, c, d, z0, z1, k='': box(n+k, *bounds(run, a, b, c, d), z0, z1)
            deep = t.get('deep', .64 if t['t'] == 'stove' else DEEP); h = {'fridge': t.get('h'), 'tall': t.get('h'), 'stove': TOP+.01, 'washer': .86}.get(t['t'], TOP)
            if t['t'] != 'sink': B(t['x0'], t['x1'], -deep, 0, 0, h); continue
            y0, y1, z = -.56, -.18, .74; t.update(sy0=y0, sy1=y1, sz=z)
            B(t['x0'], t['x1'], -DEEP+.03, 0, 0, z-.01)
            for k, q in enumerate(((t['x0'], t['sx0'], -DEEP, 0), (t['sx1'], t['x1'], -DEEP, 0), (t['sx0'], t['sx1'], -DEEP, y0), (t['sx0'], t['sx1'], y1, 0))): B(*q, z-.01, TOP, f'_{k}')
    for i, t in enumerate(S['tables']):
        if t['shape'] == 'round':
            for k, r, z0, z1 in (('', t['r'], t['h']-.028, t['h']), ('_post', .05, 0, t['h']-.028), ('_foot', .24, 0, .014)): out.append(dict(name=f'table{i}{k}', type='cylinder', p=[t['x'], t['y'], (z0+z1)/2], s=[r, (z1-z0)/2]))
            continue
        w, d, l = t['w']/2, t['d']/2, t['leg']; box(f'table{i}', t['x']-w, t['x']+w, t['y']-d, t['y']+d, t['h']-t['thick'], t['h'])
        for a in (-1, 1):
            for b in (-1, 1): cx, cy = t['x']+a*(w-l), t['y']+b*(d-l); box(f'leg{i}_{a}{b}', cx-l/2, cx+l/2, cy-l/2, cy+l/2, 0, t['h']-t['thick'])
    for i, t in enumerate(S['stools']): # as drawn: four legs, seat, low back
        q = lambda k, x0, x1, y0, y1, z0, z1: box(f'stool{i}{k}', t['x']+x0, t['x']+x1, t['y']+y0, t['y']+y1, z0, z1)
        q('', -.17, .17, -.176, .143, .60, .70); q('_back', -.17, .17, .08, .176, .70, .84)
        for k, x in enumerate((-.16, .16)): q(f'_f{k}', x-.012, x+.012, -.173, -.147, 0, .60); q(f'_b{k}', x-.012, x+.012, .10, .157, 0, .60)
    for b in S.get('baskets', []):
        z, w, d, t = S['tables'][0]['h'], b['w']/2, b['d']/2, .012; n = b['name']
        box(n+'_floor', b['x']-w, b['x']+w, b['y']-d, b['y']+d, z, z+.01)
        for k, q in enumerate(((-w, -w+t, -d, d), (w-t, w, -d, d), (-w, w, -d, -d+t), (-w, w, d-t, d))): box(f'{n}_{k}', b['x']+q[0], b['x']+q[1], b['y']+q[2], b['y']+q[3], z, z+b['h'])
    w = S.get('bowl')
    if w:
        out.append(dict(name='bowl', type='ellipsoid', p=[w['x'], w['y'], TOP+.008], s=[w['rx']*.72, w['ry']*.72, .012]))
        for i in range(14):
            a = 2*math.pi*i/14; c, s = math.cos(a), math.sin(a)
            out.append(dict(name=f'bowl{i}', type='capsule', f=[w['x']+w['rx']*.62*c, w['y']+w['ry']*.62*s, TOP+.016, w['x']+w['rx']*.95*c, w['y']+w['ry']*.95*s, TOP+w['h']-.008], s=[.016]))
    return out

def geoms(o):
    """Contact shapes of a loose thing in its own frame: list of (type, size, pos, extra). Origin at mid height."""
    s, r, h = o['shape'], o.get('r', 0), o.get('h', 0)
    if s == 'sphere': return [('sphere', [r], None, '')]
    if s == 'ellipsoid': return [('ellipsoid', [r, o['l'], r], None, '')]
    if s == 'box': return [('box', o['size'], None, '')]
    if s == 'cylinder': return [('cylinder', [r, h/2], None, '')]
    if s == 'stick': return [('capsule', [r, o['l']-r], None, 'euler="1.5707963 0 0"'), ('ellipsoid', o.get('head', [r*2.3, r*3.1, r*.95]), [0, o['l']-r, 0], '')]
    if s == 'cup': return [('cylinder', [r, h/2], None, '')]  # filled shape: the hand wraps it, small things rarely go inside
    if s in ('dish', 'pan'):
        # flat foot and a wall of 18 flat staves leaning out from the foot to the rim
        foot, n, t = r*o.get('foot', .82), 18, .0028; r1, z0, z1 = r-t, -h/2+.004, h/2; dr, dz = r1-foot, z1-z0; q = math.hypot(dr, dz); G = [('cylinder', [foot+.002, .004], [0, 0, -h/2+.004], '')]
        for i in range(n):
            a = 2*math.pi*i/n; c, e = math.cos(a), math.sin(a); G.append(('box', [(r1+foot)/2*math.tan(math.pi/n)+.001, q/2, t], [(foot+r1)/2*c, (foot+r1)/2*e, (z0+z1)/2], f'xyaxes="{-e:.5f} {c:.5f} 0 {c*dr/q:.5f} {e*dr/q:.5f} {dz/q:.5f}"'))
        if s == 'pan': G.append(('capsule', [.0095, o['grip']/2], [0, r+o['grip']/2+.004, h/2-.012], 'euler="1.5707963 0 0"'))
        return G
    raise ValueError(s)
def height(o): return {'sphere': 2*o.get('r', 0), 'ellipsoid': 2*o.get('r', 0), 'box': 2*o.get('size', [0, 0, 0])[2], 'stick': 2*o.get('r', 0)}.get(o['shape'], o.get('h'))
