# Runs inside build_scene.py: fixed dressing and fill light per room. Loose things the robot can take live in plans.py.
v_ = S['view']['eye']
for t in S['tables']:
    x, y, h = t['x'], t['y'], t['h']
    if t['shape'] == 'round': q = t['r']; lathe('ttop', [(0,0),(q-.012,0),(q,.012),(q,.024),(q-.004,.028),(0,.028)], x, y, h-.028, 'wood', 'props', 96); lathe('tleg', [(0,0),(.24,0),(.24,.012),(.06,.03),(.035,.1),(.035,.6),(.07,.712),(0,.712)], x, y, 0, 'ink', 'props', 64)
    else:
        w, d, l = t['w']/2, t['d']/2, t['leg']; cube('ttop', x-w, x+w, y-d, y+d, h-t['thick'], h, 'wood', 'cabinets', .004, seg=3, s=1.4)
        for a in (-1, 1):
            for b in (-1, 1): cx, cy = x+a*(w-l), y+b*(d-l); cube('leg', cx-l/2, cx+l/2, cy-l/2, cy+l/2, 0, h-t['thick'], 'wood', 'cabinets', .004, rot=True)
        cube('apron', x-w+l, x+w-l, y+d-l-.01, y+d-l+.01, h-.12, h-t['thick'], 'wood', 'cabinets', .002)
for i, t in enumerate(S['stools']): asset('stool', 'Stool010', t['x'], t['y'], 0)
bw = S.get('bowl')
if bw: asset('fruit_bowl', 'FruitBowl001', bw['x'], bw['y'], TOP, skip='Prop')
if ID == 'garden':
    with Frame(dict(x=0, y=Y1)):
        shelf(.40, .96, 1.62); shelf(.40, .96, 1.97); cup(.48, -.12, 1.62, 'cream'); cup(.57, -.10, 1.62, 'clay'); bowl(.70, -.12, 1.62, 'cream', n=4); plates(.86, -.12, 1.62, 'sky', .085); bowl(.50, -.12, 1.97, 'blush', .07, .055, 3); jar(.64, -.11, 1.97, 'ochre'); asset('plant', 'Plant024', .82, -.12, 1.97)
        asset('coffee_machines', 'CoffeeMachine075', -1.17, -.2, TOP, metal=.3, rough=.3); asset('kettle', 'Kettle001', 1.24, -.21, TOP+.022, color=(.60,.27,.16), rough=.18, rot=.5); asset('utensil_set', 'UtensilSet010', .84, -.15, TOP); cube('board', .36, .60, -.045, -.022, TOP, TOP+.36, 'wood', 'props', .006, s=.9, rot=True)
    asset('plant', 'Plant006', .16, Y1+.02, S['windows'][0]['z0']+.004, scale=(.62,.62,.62)); asset('plant', 'Plant010', -.86, Y1+.015, S['windows'][0]['z0']+.004, scale=(.55,.55,.55)); scan('ceramic_vase_03', S['tables'][0]['x']+.08, S['tables'][0]['y']+.05, S['tables'][0]['h'], scale=.7); bowl(S['tables'][0]['x']-.17, S['tables'][0]['y']-.1, S['tables'][0]['h'], 'sky', .075, .05); pendant(S['tables'][0]['x'], S['tables'][0]['y'], 1.62)
    art('right', -.35, 1.55, .5, .7, [(.05,.1,.13,'clay'), (-.06,-.05,.10,'ochre'), (.04,-.16,.07,'cab')]); art('right', .3, 1.55, .5, .7, [(-.04,.08,.09,'sky'), (.05,-.08,.14,'blush'), (-.07,-.17,.05,'clay')])
    FILLS = [((.2, -2.7, 1.5), (.2, 1, 1.2), (4.2, 2.), 34), ((-2.3, -1.3, 1.2), (1, -1, 1.), (2., 2.1), 26)]
if ID == 'loft':
    with Frame(dict(x=0, y=Y1)):
        shelf(-2.6, -1.75, 1.60, .26); shelf(-2.6, -1.75, 1.98, .26); plates(-2.44, -.13, 1.60, 'cream', .11, 7); bowl(-2.18, -.13, 1.60, 'clay', .085, .06, 4); cup(-1.99, -.10, 1.60, 'ink'); cup(-1.90, -.15, 1.60, 'ink'); jar(-2.46, -.12, 1.98, 'ochre', .05, .15); jar(-2.33, -.12, 1.98, 'cream', .05, .12); asset('plant', 'Plant024', -2.05, -.13, 1.98)
        uppers(1.75, 2.36, 2, 1.45, 2.25); asset('coffee_machines', 'CoffeeMachine075', -2.0, -.22, TOP, metal=.3, rough=.3); asset('kettle', 'Kettle001', 1.12, -.21, TOP+.022, color=(.06,.065,.07), rough=.25, rot=.6); asset('utensil_set', 'UtensilSet010', .76, -.13, TOP); scan('wooden_cutting_board', 2.2, -.045, TOP+.01, scale=.9); o = G['props'][-1]
        o.data.transform(Matrix.Translation((2.2, -.05, TOP+.12)) @ Matrix.Rotation(math.radians(82), 4, 'X') @ Matrix.Translation((-2.2, .045, -TOP-.02)))
    with Frame(dict(x=X1, y=0, turn=3)): asset('knife_block', 'KnifeBlock001', -1.5, -.2, TOP, rot=.3); asset('toasters', 'Toaster001', -1.05, -.24, TOP, metal=.5, rough=.25); shelf(-1.65, -.75, 1.6, .24); books(-1.6, -.03, 1.6, [(.03,.22,'clay'), (.025,.2,'cream'), (.035,.24,'ink'), (.02,.21,'ochre'), (.03,.19,'sky')]); jar(-1.2, -.12, 1.6, 'cream'); jar(-1.06, -.12, 1.6, 'clay', .04, .1); asset('plant', 'Plant010', -.88, -.13, 1.6, scale=(.7, .7, .7))
    [pendant(x, .20, 1.72) for x in (-.80, .10)]; asset('plant', 'Plant006', -1.3, Y1+.02, S['windows'][0]['z0']+.004, scale=(.62, .62, .62)); art('right', -2.25, 1.6, .62, .86, [(.04,.12,.17,'clay'), (-.08,-.10,.12,'ink'), (.10,-.2,.08,'ochre')])
    FILLS = [((.0, -2.8, 1.6), (.2, 1, 1.), (4.6, 2.), 15, (1, .84, .68)), ((-2.6, -.4, 1.4), (1, .2, .9), (2.6, 2.), 20, (1, .74, .5))]
if ID == 'galley':
    with Frame(dict(x=0, y=Y1)):
        uppers(.44, 1.36, 2, 1.45, 2.25); shelf(1.44, 2.1, 1.62, .25); shelf(1.44, 2.1, 1.98, .25); plates(1.60, -.13, 1.62, 'white', .11, 6); bowl(1.86, -.13, 1.62, 'sky', .08, .06, 3); cup(2.02, -.12, 1.62, 'ochre'); jar(1.56, -.12, 1.98, 'white'); jar(1.70, -.12, 1.98, 'sky', .04, .11); asset('plant', 'Plant024', 1.92, -.12, 1.98)
        asset('coffee_machines', 'CoffeeMachine075', -.72, -.2, TOP, metal=.3, rough=.3); asset('kettle', 'Kettle001', -.08, -.21, TOP+.022, color=(.72,.42,.12), rough=.18, rot=.5); asset('utensil_set', 'UtensilSet010', .52, -.14, TOP); scan('wooden_cutting_board', 1.05, -.05, TOP, scale=.85); o = G['props'][-1]; o.data.transform(Matrix.Translation((1.05, -.05, TOP+.11)) @ Matrix.Rotation(math.radians(82), 4, 'X') @ Matrix.Translation((-1.05, .05, -TOP-.02)))
    with Frame(dict(x=0, y=Y0, turn=2)): shelf(-2.1, -1.25, 1.62, .24); shelf(.0, .65, 1.62, .24); scan('tea_set_01', -1.7, -.12, 1.62, scale=.7, only=['saucer', 'plate']); plates(.15, -.12, 1.62, 'white', .1, 5); cup(.36, -.1, 1.62, 'sky'); cup(.46, -.14, 1.62, 'sky'); jar(.58, -.12, 1.62, 'ochre', .04, .12); asset('dish_rack', 'DishRack001', -.02, -.3, TOP, metal=.4)
    asset('plant', 'Plant006', X1+.03, .55, S['windows'][0]['z0']+.004, scale=(.7, .7, .7)); scan('potted_plant_04', X1+.02, -.55, S['windows'][0]['z0']+.004, scale=.8)
    [pendant(x, 0, 1.95) for x in (-.7, .7)]
    FILLS = [((-2.5, 0, 1.6), (1, 0, 1.), (2.6, 2.), 30, (1., .93, .84)), ((0, 0, 2.7), (0, 0, 0), (3.6, 1.4), 10)]
if ID == 'laundry':
    for b in S['baskets']:
        lo, hi = scan('wicker_basket_01', b['x'], b['y'], S['tables'][0]['h'], rot=math.pi/2); o = G['props'][-1]; c = (lo+hi)/2; z = S['tables'][0]['h']; o.data.transform(Matrix.Translation((b['x'], b['y'], z)) @ Matrix.Diagonal((b['w']/(hi.x-lo.x), b['d']/(hi.y-lo.y), b['h']/(hi.z-lo.z), 1)) @ Matrix.Translation((-c.x, -c.y, -lo.z)))
    with Frame(dict(x=0, y=Y1)):
        shelf(-1.4, 1.3, 1.62, .27); shelf(-1.4, .2, 2.0, .27)
        scan('multi_cleaner_bottle', -1.25, -.14, 1.62); jar(-1.08, -.13, 1.62, 'white', .055, .17); jar(-.94, -.13, 1.62, 'cream', .055, .13); scan('wicker_basket_02', -.55, -.15, 1.62, scale=.8, skip=['lid']); asset('plant', 'Plant024', .0, -.13, 1.62); jar(.95, -.13, 1.62, 'sky', .05, .16); plates(.4, -.13, 1.62, 'cream', .09, 3); scan('wicker_basket_02', -1.05, -.14, 2.0, scale=.75, skip=['lid']); asset('plant', 'Plant010', -.5, -.13, 2.0, scale=(.8, .8, .8))
        for i, (m, h) in enumerate((('linen', .05), ('sky', .045), ('linen', .05), ('blush', .04))): cube('stack', .52+.004*(i % 2), .80-.003*i, -.40, -.12, TOP+sum(q[1] for q in (('linen', .05), ('sky', .045), ('linen', .05), ('blush', .04))[:i]), TOP+sum(q[1] for q in (('linen', .05), ('sky', .045), ('linen', .05), ('blush', .04))[:i+1])-.003, m, 'props', .018, seg=5, s=.5)
        scan('ceramic_vase_03', 1.1, -.2, TOP, scale=.75)
    scan('potted_plant_04', X0-.03, -.2, S['windows'][0]['z0']+.004, scale=.9); art('right', -.4, 1.55, .6, .8, [(.05,.1,.15,'cab'), (-.07,-.07,.11,'ochre'), (.05,-.2,.08,'sky')]); pendant(0, -.05, 1.85)
    FILLS = [((.2, -2.4, 1.6), (0, 1, .9), (3.6, 1.8), 24, (1, .92, .8)), ((0, -.1, 2.5), (0, -.1, 0), (1.6, .8), 8)]
if S.get('gym'):
    with Frame(dict(x=0, y=Y1)): asset('plant', 'Plant024', 1.9, -.25, TOP)
    pendant(0, .3, 2.0)
    FILLS = [((.2, -2.3, 1.7), (0, 1, .9), (3.6, 1.8), 26, (1, .95, .88)), ((0, 0, 2.6), (0, 0, 0), (2.4, 1.6), 14)]
