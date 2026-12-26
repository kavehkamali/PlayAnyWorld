# Runs inside build_scene.py. Lightmap = all light minus direct sun, because the app casts live sun shadows.
SIZES = dict(shell=2048, cabinets=4096, props=2048); N = int(args[1]); sc.cycles.samples = N; sc.cycles.use_denoising = False; OUT = f'{R}/public/scenes/{ID}/'; os.makedirs(OUT, exist_ok=True); fills = [o for o in bpy.data.objects if o.type == 'LIGHT' and o.data.type != 'SUN']
def pick(obs):
    bpy.ops.object.select_all(action='DESELECT'); [o.select_set(True) for o in obs]; bpy.context.view_layer.objects.active = obs[0]
def pixels(im): z = im.size[0]; a = np.empty(z*z*4, 'f'); im.pixels.foreach_get(a); return a.reshape(z, z, 4)
def bake(o, name, filt):
    SIZE = SIZES[o.name]
    im = bpy.data.images.new(name, SIZE, SIZE, float_buffer=True, alpha=True); im.colorspace_settings.name = 'Linear Rec.709'
    for ms in o.material_slots:
        nt = ms.material.node_tree; n = nt.nodes.get('BAKE') or nt.nodes.new('ShaderNodeTexImage'); n.name = 'BAKE'; n.image = im; nt.nodes.active = n
    pick([o]); bpy.ops.object.bake(type='DIFFUSE', pass_filter=filt, margin=8, use_clear=True); return im
def denoise_save(a, name):
    SIZE = SIZES[name]
    im = bpy.data.images.new(name + '_raw', SIZE, SIZE, float_buffer=True, alpha=True); im.colorspace_settings.name = 'Linear Rec.709'; a[..., 3] = 1; im.pixels.foreach_set(a.ravel()); im.update()
    sc.use_nodes = True; nt2 = sc.node_tree; nt2.nodes.clear(); i = nt2.nodes.new('CompositorNodeImage'); i.image = im; d = nt2.nodes.new('CompositorNodeDenoise'); c2 = nt2.nodes.new('CompositorNodeComposite')
    nt2.links.new(i.outputs[0], d.inputs[0]); nt2.links.new(d.outputs[0], c2.inputs[0])
    rs = sc.render; rs.resolution_x = rs.resolution_y = SIZE; rs.resolution_percentage = 100; rs.image_settings.file_format = 'OPEN_EXR'; rs.image_settings.color_depth = '16'; rs.image_settings.exr_codec = 'DWAA'; rs.image_settings.color_mode = 'RGB'; rs.filepath = OUT + name + '.exr'
    s0 = sc.cycles.samples; sc.cycles.samples = 1; bpy.ops.render.render(write_still=True); sc.cycles.samples = s0; sc.use_nodes = False
cm = bpy.data.objects.new('cc', bpy.data.cameras.new('cc')); col.objects.link(cm); sc.camera = cm; cm.location = (0, 0, 50); cm.rotation_euler = (0, math.pi/2, 0)
J = {}
for g in ('shell', 'cabinets', 'props', 'glass'):
    if not G[g]: continue
    pick(G[g]); bpy.ops.object.join(); o = bpy.context.object; o.name = g; o.data.name = g; J[g] = o
    for uv in list(o.data.uv_layers):
        if uv.name != 'UVMap': o.data.uv_layers.remove(uv)
    if g == 'glass': continue
    lm = o.data.uv_layers.new(name='lm'); o.data.uv_layers.active = lm; bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(78), island_margin=.0008, area_weight=0, scale_to_bounds=False); bpy.ops.object.mode_set(mode='OBJECT'); print('uv', g, len(o.data.polygons), flush=True)
    if g == 'cabinets':
        # Rounded worktop edges are only ~2 mm wide, too thin for clean light texels: reuse the flat top next to them.
        from mathutils.kdtree import KDTree
        me = o.data; uvd = me.uv_layers['lm'].data; ci = [i for i, ms in enumerate(o.material_slots) if ms.material.name == 'counter']
        ps = [q for q in me.polygons if q.material_index in ci]; big = [q for q in ps if q.area > 1e-3 and q.normal.z > .9]; src = [l for q in big for l in q.loop_indices]
        kd = KDTree(len(src)); [kd.insert(me.vertices[me.loops[l].vertex_index].co, i) for i, l in enumerate(src)]; kd.balance(); n = 0
        for q in ps:
            if q.area > 1e-3: continue
            hit = [kd.find(me.vertices[me.loops[l].vertex_index].co) for l in q.loop_indices]
            if max(h[2] for h in hit) < .006:
                n += 1
                for l, h in zip(q.loop_indices, hit): uvd[l].uv = uvd[src[h[1]]].uv
        print('edge faces reusing top light', n, 'of', len(ps), flush=True)
import time
for g in ('shell', 'cabinets', 'props'):
    t0 = time.time(); a = pixels(bake(J[g], g + '_all', {'DIRECT', 'INDIRECT'})).copy()
    wd.node_tree.nodes['Background'].inputs[1].default_value = 0; [setattr(x, 'hide_render', True) for x in fills]; sc.cycles.samples = 48
    b2 = pixels(bake(J[g], g + '_sun', {'DIRECT'})); sc.cycles.samples = N
    wd.node_tree.nodes['Background'].inputs[1].default_value = S['sky']['strength']; [setattr(x, 'hide_render', False) for x in fills]
    a[..., :3] = np.clip(a[..., :3] - b2[..., :3], 0, None); denoise_save(a, g); print('baked', g, round(time.time()-t0, 1), 's mean', a[..., :3].mean(), flush=True)
for g, o in J.items():
    for ms in o.material_slots:
        n = ms.material.node_tree.nodes.get('BAKE'); n and ms.material.node_tree.nodes.remove(n)
    if g != 'glass': o.data.uv_layers.active_index = 0; o.data.uv_layers['UVMap'].active_render = True
    pick([o]); bpy.ops.export_scene.gltf(filepath=OUT + g + '.glb', use_selection=True, export_yup=False, export_image_format='JPEG', export_jpeg_quality=88, export_tangents=False)
    print(g, os.path.getsize(OUT + g + '.glb')/1e6, 'MB')


# sky for the view through the windows: sRGB, one quarter of the real brightness
im = en.image; w_, h_ = im.size; a = np.empty(w_*h_*4, 'f'); im.pixels.foreach_get(a); a = a.reshape(h_, w_, 4); a[..., :3] = np.clip(a[..., :3]/4, 0, 1)**(1/2.2); a[..., 3] = 1
q = bpy.data.images.new('sky', w_, h_); q.colorspace_settings.name = 'Non-Color'; q.pixels.foreach_set(a.ravel()); q.filepath_raw = OUT + 'sky.jpg'; q.file_format = 'JPEG'; sc.render.image_settings.quality = 90; q.save(); print('BAKE DONE', ID, flush=True)
