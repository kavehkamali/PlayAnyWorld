"""Scanned textures, small things and skies from Poly Haven (CC0) into assets-src/. Skips what is already there."""
import json, os, urllib.request
from concurrent.futures import ThreadPoolExecutor
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../assets-src'); H = {'User-Agent': 'asset-fetch/1.0'}
TEX = 'natural_walnut_veneer smoked_walnut_veneer oak_veneer_03 marble_01 terrazzo_tiles terracotta_floor_tiles rectangular_parquet wood_floor square_tiles_03 red_brick_plaster_patch_02 painted_brick yellow_plaster_02 clay_plaster white_plaster_02 terry_cloth waffle_pique_cotton rough_linen poly_wool_herringbone checkered_pavement_tiles interior_tiles'.split()
MOD = 'food_apple_01 lemon food_lime_01 food_kiwi_01 food_avocado_01 food_pears_asian_01 food_pomegranate_01 yellow_onion sweet_potato bananas croissant wicker_basket_01 wicker_basket_02 wooden_spoon wooden_bowl_01 wooden_cutting_board pot_enamel_01 tea_set_01 brass_pan_01 potted_plant_04 calathea_orbifolia_01 hanging_picture_frame_01 multi_cleaner_bottle ceramic_vase_03 vintage_electric_kettle modern_ceiling_lamp_01 wall_clock jug_01'.split()
SKY = 'venice_sunset kiara_3_morning'.split()
def get(u, f):
    if os.path.exists(f) and os.path.getsize(f): return
    os.makedirs(os.path.dirname(f), exist_ok=True); d = urllib.request.urlopen(urllib.request.Request(u, headers=H), timeout=120).read(); open(f + '.part', 'wb').write(d); os.rename(f + '.part', f)
def files(a): return json.load(urllib.request.urlopen(urllib.request.Request('https://api.polyhaven.com/files/' + a, headers=H), timeout=60))
def tex(a):
    j = files(a)
    for k, n in (('Diffuse', 'diff'), ('nor_gl', 'nor_gl'), ('Rough', 'rough')):
        if k in j: get(j[k]['2k']['jpg']['url'], f'{R}/tex/{a}_{n}_2k.jpg')
        else: print('no', k, a)
def mod(a):
    j = files(a)['gltf']['1k']['gltf']; get(j['url'], f'{R}/models/{a}/{a}.gltf')
    for p, q in j['include'].items(): get(q['url'], f'{R}/models/{a}/{p}')
def sky(a): get(files(a)['hdri']['4k']['hdr']['url'], f'{R}/tex/{a}_4k.hdr')
def safe(f, a):
    try: f(a); return 1
    except Exception as e: print('FAIL', a, e); return 0
with ThreadPoolExecutor(8) as p: r = list(p.map(lambda q: safe(*q), [(tex, a) for a in TEX] + [(mod, a) for a in MOD] + [(sky, a) for a in SKY]))
print(sum(r), 'of', len(r))
