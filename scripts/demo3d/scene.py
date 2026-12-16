"""Renders the 3D demo video's frames in Blender (step 2 of 3).

  blender -b --python scripts/demo3d/scene.py -- PLAN.json FRAMES_DIR [--start N] [--end M]
          [--width 1280 --height 720] [--samples 32] [--still FRAME] [--gpu 0|1]
          [--gi 1] [--dof 1] [--bloom 1] [--ao 1] [--soft 1] [--ssr 0]

Blender 4.0 to 4.5. EEVEE by default; --gpu 1 renders with Cycles on the GPU
(OptiX, CUDA, HIP, oneAPI or Metal, whichever has a device; the option is not
called --cycles because Blender's Cycles add-on reads --cycles-* options). On a machine
without a display, run it under xvfb-run. PLAN.json comes from prepare.py. One
PNG per frame, FRAMES_DIR/00000.png, ...; frames already there are skipped, so
an interrupted render resumes, and several Blender processes can share the
work with --start/--end.

The scene: the three floors drawn FLOOR_GAP apart as concrete slabs with the
true walls (1.4 m, the outer ones cut down) and furniture, the glass lift
shaft and its platform, the robot at mfslam's online pose estimate with its
LiDAR fan, and each floor's map growing out of the scans mfslam put in it,
freshest points brightest. Options set to 0 turn off: --gi bounce light
(EEVEE Legacy bakes it, slow on a CPU), --dof depth of field, --bloom, --ao
ambient occlusion, --soft soft shadows; --ssr 1 adds screen-space reflections.
"""

import json
import math
import os
import sys

import bmesh
import bpy
from mathutils import Vector

FLOOR_COLOURS = [(0.10, 0.70, 1.00), (0.25, 1.00, 0.45), (1.00, 0.30, 0.85), (1.0, 0.8, 0.2)]
SCAN_COLOUR = (1.0, 0.35, 0.08)
WALL_HEIGHT = 1.4
OUTER_WALL_HEIGHT = 0.45
ROBOT_SCALE = 1.8


def setattrs(obj, **values):
    """Sets the attributes this Blender version has (4.0 to 4.5 differ)."""
    for key, value in values.items():
        if hasattr(obj, key):
            try:
                setattr(obj, key, value)
            except (TypeError, ValueError):
                pass


def engine_ids():
    return {e.identifier for e in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items}


def use_gpu():
    """Cycles on the first GPU backend that has a device (OptiX, CUDA, HIP, oneAPI, Metal)."""
    prefs = bpy.context.preferences.addons['cycles'].preferences
    for backend in ('OPTIX', 'CUDA', 'HIP', 'ONEAPI', 'METAL'):
        try:
            prefs.compute_device_type = backend
        except TypeError:
            continue
        prefs.get_devices()
        gpus = [d for d in prefs.devices if d.type == backend]
        if gpus:
            for d in prefs.devices:
                d.use = d.type == backend
            print(f'Cycles on {backend}: {", ".join(d.name for d in gpus)}', flush=True)
            return backend
    print('no GPU found for Cycles: rendering on the CPU', flush=True)
    return None


def add_glare(sc):
    """Bloom in the compositor (Cycles and EEVEE from Blender 4.2 have no bloom setting)."""
    try:
        sc.use_nodes = True
        nt = sc.node_tree
        nt.nodes.clear()
        rl = nt.nodes.new('CompositorNodeRLayers')
        out = nt.nodes.new('CompositorNodeComposite')
        glare = nt.nodes.new('CompositorNodeGlare')
        setattrs(glare, glare_type='FOG_GLOW', quality='HIGH', threshold=1.0, size=7, mix=-0.6)
        for name, value in (('Threshold', 1.0), ('Strength', 0.4), ('Size', 0.6)):
            if name in glare.inputs:
                glare.inputs[name].default_value = value
        nt.links.new(rl.outputs['Image'], glare.inputs['Image'])
        nt.links.new(glare.outputs['Image'], out.inputs['Image'])
    except Exception as e:  # the compositor's API changes between versions
        print(f'no bloom: {e}', flush=True)


def args():
    argv = sys.argv[sys.argv.index('--') + 1:]
    opts = {'plan': argv[0], 'out': argv[1], 'start': 0, 'end': None, 'width': 1280, 'height': 720,
            'samples': 32, 'still': None, 'gpu': 0}
    i = 2
    while i < len(argv):
        key = argv[i].lstrip('-')
        opts[key] = argv[i + 1] if key in ('plan', 'out') else int(argv[i + 1])
        i += 2
    return opts


# ---------------------------------------------------------------- materials

def material(name, colour=(0.8, 0.8, 0.8), emission=None, strength=0.0, alpha=1.0, rough=0.5, metal=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes['Principled BSDF']
    p.inputs['Base Color'].default_value = (*colour, 1)
    p.inputs['Roughness'].default_value = rough
    p.inputs['Metallic'].default_value = metal
    p.inputs['Alpha'].default_value = alpha
    if emission is not None:
        p.inputs['Emission Color'].default_value = (*emission, 1)
        p.inputs['Emission Strength'].default_value = strength
    if alpha < 1:
        setattrs(m, blend_method='BLEND', shadow_method='NONE', show_transparent_back=False)
    return m


def emission_material(name, colour, strength, alpha=1.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new('ShaderNodeOutputMaterial')
    em = nt.nodes.new('ShaderNodeEmission')
    em.inputs['Color'].default_value = (*colour, 1)
    em.inputs['Strength'].default_value = strength
    if alpha < 1:
        tr = nt.nodes.new('ShaderNodeBsdfTransparent')
        mix = nt.nodes.new('ShaderNodeMixShader')
        mix.inputs['Fac'].default_value = alpha
        nt.links.new(tr.outputs[0], mix.inputs[1])
        nt.links.new(em.outputs[0], mix.inputs[2])
        nt.links.new(mix.outputs[0], out.inputs['Surface'])
        setattrs(m, blend_method='BLEND', shadow_method='NONE')
    else:
        nt.links.new(em.outputs[0], out.inputs['Surface'])
    return m


def map_point_material(name, colour):
    """Emission that fades from white-hot (just seen) to the floor colour, by
    the instance's 'age' attribute (seconds since the point appeared)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new('ShaderNodeOutputMaterial')
    em = nt.nodes.new('ShaderNodeEmission')
    attr = nt.nodes.new('ShaderNodeAttribute')
    attr.attribute_type = 'INSTANCER'
    attr.attribute_name = 'age'
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    mr = nt.nodes.new('ShaderNodeMapRange')
    mr.inputs['From Min'].default_value = 0.0
    mr.inputs['From Max'].default_value = 6.0
    nt.links.new(attr.outputs['Fac'], mr.inputs['Value'])
    nt.links.new(mr.outputs['Result'], ramp.inputs['Fac'])
    ramp.color_ramp.elements[0].color = (1.0, 0.95, 0.85, 1)
    ramp.color_ramp.elements[1].position = 0.35
    ramp.color_ramp.elements[1].color = (*colour, 1)
    strength = nt.nodes.new('ShaderNodeMapRange')
    strength.inputs['From Min'].default_value = 0.0
    strength.inputs['From Max'].default_value = 4.0
    strength.inputs['To Min'].default_value = 14.0
    strength.inputs['To Max'].default_value = 3.0
    nt.links.new(attr.outputs['Fac'], strength.inputs['Value'])
    nt.links.new(ramp.outputs['Color'], em.inputs['Color'])
    nt.links.new(strength.outputs['Result'], em.inputs['Strength'])
    nt.links.new(em.outputs[0], out.inputs['Surface'])
    return m


# ---------------------------------------------------------------- geometry

def mesh_object(name, verts, faces=(), edges=(), mat=None):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, list(edges), list(faces))
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    if mat is not None:
        ob.data.materials.append(mat)
    return ob


def box_faces(o):
    return [(o, o + 1, o + 2, o + 3), (o + 4, o + 7, o + 6, o + 5), (o, o + 4, o + 5, o + 1),
            (o + 1, o + 5, o + 6, o + 2), (o + 2, o + 6, o + 7, o + 3), (o + 3, o + 7, o + 4, o)]


def box_verts(cx, cy, cz, sx, sy, sz, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for z in (cz - sz / 2, cz + sz / 2):
        for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            x, y = dx * sx / 2, dy * sy / 2
            out.append((cx + c * x - s * y, cy + s * x + c * y, z))
    return out


def boxes_object(name, boxes, mat):
    verts, faces = [], []
    for b in boxes:
        faces += box_faces(len(verts))
        verts += box_verts(*b)
    return mesh_object(name, verts, faces, mat=mat)


def time_group(name, size, mat, path=False, radius=0.03):
    """Geometry nodes: keep points whose 'appear' <= Time; instance a cube on
    each (or, for a path, turn the kept edges into a tube). Time is the Value
    node named 'Time', set from Python per frame."""
    g = bpy.data.node_groups.new(name, 'GeometryNodeTree')
    g.interface.new_socket('Geometry', in_out='INPUT', socket_type='NodeSocketGeometry')
    g.interface.new_socket('Geometry', in_out='OUTPUT', socket_type='NodeSocketGeometry')
    n, L = g.nodes, g.links
    gin = n.new('NodeGroupInput')
    gout = n.new('NodeGroupOutput')
    t = n.new('ShaderNodeValue')
    t.name = 'Time'
    attr = n.new('GeometryNodeInputNamedAttribute')
    attr.data_type = 'FLOAT'
    attr.inputs['Name'].default_value = 'appear'
    cmp = n.new('FunctionNodeCompare')
    cmp.data_type = 'FLOAT'
    cmp.operation = 'GREATER_THAN'
    L.new(attr.outputs['Attribute'], cmp.inputs[0])
    L.new(t.outputs[0], cmp.inputs[1])
    delete = n.new('GeometryNodeDeleteGeometry')
    delete.domain = 'POINT'
    L.new(gin.outputs[0], delete.inputs['Geometry'])
    L.new(cmp.outputs[0], delete.inputs['Selection'])
    if path:
        m2c = n.new('GeometryNodeMeshToCurve')
        circ = n.new('GeometryNodeCurvePrimitiveCircle')
        circ.inputs['Resolution'].default_value = 6
        circ.inputs['Radius'].default_value = radius
        c2m = n.new('GeometryNodeCurveToMesh')
        setm = n.new('GeometryNodeSetMaterial')
        setm.inputs['Material'].default_value = mat
        L.new(delete.outputs[0], m2c.inputs['Mesh'])
        L.new(m2c.outputs[0], c2m.inputs['Curve'])
        L.new(circ.outputs[0], c2m.inputs['Profile Curve'])
        L.new(c2m.outputs[0], setm.inputs['Geometry'])
        L.new(setm.outputs[0], gout.inputs[0])
    else:
        cube = n.new('GeometryNodeMeshCube')
        cube.inputs['Size'].default_value = (size, size, size * 1.6)
        setm = n.new('GeometryNodeSetMaterial')
        setm.inputs['Material'].default_value = mat
        L.new(cube.outputs[0], setm.inputs['Geometry'])
        inst = n.new('GeometryNodeInstanceOnPoints')
        L.new(delete.outputs[0], inst.inputs['Points'])
        L.new(setm.outputs[0], inst.inputs['Instance'])
        # age = Time - appear, stored on the instances for the shader.
        attr2 = n.new('GeometryNodeInputNamedAttribute')
        attr2.data_type = 'FLOAT'
        attr2.inputs['Name'].default_value = 'appear'
        cap = n.new('GeometryNodeCaptureAttribute')
        if hasattr(cap, 'capture_items'):
            cap.capture_items.new('FLOAT', 'appear')
        else:
            cap.data_type = 'FLOAT'
        cap.domain = 'POINT'
        # 4.0/4.1 have one hidden socket per type; take the enabled float one.
        cap_in = next(s for s in cap.inputs[1:] if s.enabled)
        cap_out = next(s for s in cap.outputs[1:] if s.enabled)
        L.new(delete.outputs[0], cap.inputs['Geometry'])
        L.new(attr2.outputs['Attribute'], cap_in)
        L.new(cap.outputs['Geometry'], inst.inputs['Points'])
        sub = n.new('ShaderNodeMath')
        sub.operation = 'SUBTRACT'
        L.new(t.outputs[0], sub.inputs[0])
        L.new(cap_out, sub.inputs[1])
        store = n.new('GeometryNodeStoreNamedAttribute')
        store.data_type = 'FLOAT'
        store.domain = 'INSTANCE'
        store.inputs['Name'].default_value = 'age'
        L.new(inst.outputs[0], store.inputs['Geometry'])
        L.new(sub.outputs[0], store.inputs['Value'])
        L.new(store.outputs[0], gout.inputs[0])
    return g


def timed_points_object(name, pts, z, group, edges_max_dt=None):
    """Mesh of points (x, y, appear) at height z with an 'appear' attribute,
    edges between consecutive points if edges_max_dt is given."""
    verts = [(x, y, z) for x, y, _ in pts]
    edges = []
    if edges_max_dt is not None:
        edges = [(i, i + 1) for i in range(len(pts) - 1) if pts[i + 1][2] - pts[i][2] <= edges_max_dt]
    ob = mesh_object(name, verts, edges=edges)
    a = ob.data.attributes.new('appear', 'FLOAT', 'POINT')
    a.data.foreach_set('value', [p[2] for p in pts])
    mod = ob.modifiers.new('time', 'NODES')
    mod.node_group = group
    return ob


def noise_material(name, c0, c1, scale=4.0, rough=(0.45, 0.6), bump=0.05, metal=0.0, wave=False):
    """Principled material whose colour and roughness vary with a noise (or,
    for wood, a wave) texture: concrete, plaster, wood."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes['Principled BSDF']
    p.inputs['Metallic'].default_value = metal
    coord = nt.nodes.new('ShaderNodeTexCoord')
    if wave:
        tex = nt.nodes.new('ShaderNodeTexWave')
        tex.inputs['Scale'].default_value = scale
        tex.inputs['Distortion'].default_value = 6.0
        tex.inputs['Detail'].default_value = 3.0
        tex.bands_direction = 'X'
    else:
        tex = nt.nodes.new('ShaderNodeTexNoise')
        tex.inputs['Scale'].default_value = scale
        tex.inputs['Detail'].default_value = 8.0
        tex.inputs['Roughness'].default_value = 0.55
    nt.links.new(coord.outputs['Object'], tex.inputs['Vector'])
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].position = 0.3
    ramp.color_ramp.elements[0].color = (*c0, 1)
    ramp.color_ramp.elements[1].position = 0.75
    ramp.color_ramp.elements[1].color = (*c1, 1)
    nt.links.new(tex.outputs['Fac'], ramp.inputs['Fac'])
    nt.links.new(ramp.outputs['Color'], p.inputs['Base Color'])
    mr = nt.nodes.new('ShaderNodeMapRange')
    mr.inputs['To Min'].default_value, mr.inputs['To Max'].default_value = rough
    nt.links.new(tex.outputs['Fac'], mr.inputs['Value'])
    nt.links.new(mr.outputs['Result'], p.inputs['Roughness'])
    if bump > 0:
        b = nt.nodes.new('ShaderNodeBump')
        b.inputs['Strength'].default_value = bump
        nt.links.new(tex.outputs['Fac'], b.inputs['Height'])
        nt.links.new(b.outputs['Normal'], p.inputs['Normal'])
    return m


def cylinder(name, r, depth, loc, mat, rot=(0, 0, 0), verts=32, parent=None):
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=depth, location=loc, rotation=rot, vertices=verts)
    ob = bpy.context.active_object
    ob.name = name
    ob.data.materials.append(mat)
    bpy.ops.object.shade_smooth()
    if parent is not None:
        ob.parent = parent
    return ob


def robot():
    """Compact delivery-style robot (orange body, black bumper, wheels, a 2D
    LiDAR in front and a 3D LiDAR on a mast), parented to an empty."""
    root = bpy.data.objects.new('robot', None)
    bpy.context.collection.objects.link(root)
    paint = material('robot_paint', (0.92, 0.36, 0.05), rough=0.28, metal=0.15)
    rubber = material('rubber', (0.02, 0.02, 0.022), rough=0.85)
    dark = material('robot_dark', (0.05, 0.05, 0.055), rough=0.35, metal=0.3)
    alu = material('aluminium', (0.75, 0.76, 0.78), rough=0.25, metal=1.0)
    glow = emission_material('lidar_glow', (0.2, 0.85, 1.0), 14.0)
    body = boxes_object('body', [(0, 0, 0.14, 0.46, 0.34, 0.13)], paint)
    bev = body.modifiers.new('bevel', 'BEVEL')
    bev.width, bev.segments = 0.035, 4
    bumper = boxes_object('bumper', [(0, 0, 0.085, 0.48, 0.36, 0.04)], rubber)
    bb = bumper.modifiers.new('bevel', 'BEVEL')
    bb.width, bb.segments = 0.015, 2
    deck = boxes_object('deck', [(-0.02, 0, 0.21, 0.36, 0.26, 0.015)], dark)
    strip = boxes_object('leds', [(0.0, 0.172, 0.16, 0.30, 0.004, 0.012), (0.0, -0.172, 0.16, 0.30, 0.004, 0.012),
                                  (0.232, 0, 0.16, 0.004, 0.22, 0.012)], glow)
    parts = [body, bumper, deck, strip]
    for y in (0.185, -0.185):
        parts.append(cylinder('wheel', 0.065, 0.045, (0.04, y, 0.065), rubber, rot=(math.pi / 2, 0, 0)))
        parts.append(cylinder('hub', 0.035, 0.05, (0.04, y, 0.065), alu, rot=(math.pi / 2, 0, 0)))
    parts.append(cylinder('lidar2d', 0.04, 0.045, (0.15, 0, 0.24), dark))
    parts.append(cylinder('lidar2d_window', 0.041, 0.012, (0.15, 0, 0.245), glow))
    parts.append(cylinder('mast', 0.012, 0.22, (-0.12, 0, 0.32), alu, verts=16))
    parts.append(cylinder('lidar3d', 0.05, 0.07, (-0.12, 0, 0.46), alu))
    parts.append(cylinder('lidar3d_band', 0.051, 0.025, (-0.12, 0, 0.455), dark))
    for p in parts:
        p.parent = root
    root.scale = (ROBOT_SCALE,) * 3
    light = bpy.data.lights.new('robot_light', 'POINT')
    light.energy = 60
    light.color = (0.6, 0.85, 1.0)
    light.shadow_soft_size = 0.5
    light.use_shadow = False  # a shadow cube map per sample: too slow in software GL
    lo = bpy.data.objects.new('robot_light', light)
    bpy.context.collection.objects.link(lo)
    lo.parent = root
    lo.location = (0, 0, 0.6)
    return root


def prism_object(name, polys, z0, height, mat):
    """Extruded polygons (furniture outlines) from z0 to z0 + height."""
    verts, faces = [], []
    for poly in polys:
        o, n = len(verts), len(poly)
        verts += [(x, y, z0) for x, y in poly] + [(x, y, z0 + height) for x, y in poly]
        faces.append(tuple(range(o + n - 1, o - 1, -1)))
        faces.append(tuple(range(o + n, o + 2 * n)))
        for i in range(n):
            j = (i + 1) % n
            faces.append((o + i, o + j, o + n + j, o + n + i))
    return mesh_object(name, verts, faces, mat=mat)


def slab_boxes(z, shaft, thickness):
    """Floor slab (building footprint + 0.2 m) minus the lift shaft, as boxes."""
    x0, y0, x1, y1 = -0.2, -0.2, 30.2, 14.2
    sx0, sy0, sx1, sy1 = shaft
    zc = z - thickness / 2
    return [((x0 + sx0) / 2, (y0 + y1) / 2, zc, sx0 - x0, y1 - y0, thickness),
            ((sx1 + x1) / 2, (y0 + y1) / 2, zc, x1 - sx1, y1 - y0, thickness),
            ((sx0 + sx1) / 2, (y0 + sy0) / 2, zc, sx1 - sx0, sy0 - y0, thickness),
            ((sx0 + sx1) / 2, (sy1 + y1) / 2, zc, sx1 - sx0, y1 - sy1, thickness)]


# ---------------------------------------------------------------- scene

def build(plan, opts):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    cycles = opts['gpu'] == 1
    if cycles:
        sc.render.engine = 'CYCLES'
        backend = use_gpu()
        sc.cycles.device = 'GPU' if backend else 'CPU'
        sc.cycles.samples = opts['samples']
        setattrs(sc.cycles, use_adaptive_sampling=True, max_bounces=6, transparent_max_bounces=16,
                 use_denoising=True, denoiser='OPTIX' if backend == 'OPTIX' else 'OPENIMAGEDENOISE')
    else:
        # EEVEE Next (Blender 4.2 to 4.5) or EEVEE Legacy (4.0, 4.1).
        sc.render.engine = 'BLENDER_EEVEE_NEXT' if 'BLENDER_EEVEE_NEXT' in engine_ids() else 'BLENDER_EEVEE'
    legacy = not cycles and hasattr(sc.eevee, 'use_bloom')
    sc.render.resolution_x, sc.render.resolution_y = opts['width'], opts['height']
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = 'PNG'
    ee = sc.eevee
    setattrs(ee, taa_render_samples=opts['samples'], use_gtao=opts.get('ao', 1) == 1, gtao_distance=0.8,
             gtao_factor=1.2, use_soft_shadows=opts.get('soft', 1) == 1, shadow_cascade_size='2048',
             use_ssr=opts.get('ssr', 0) == 1)
    if legacy:
        setattrs(ee, use_bloom=opts.get('bloom', 1) == 1, bloom_threshold=1.0, bloom_intensity=0.05,
                 bloom_radius=5.0)
    else:
        if not cycles:
            # EEVEE Next: ray-traced reflections and bounce light instead of a baked probe.
            setattrs(ee, use_raytracing=opts.get('gi', 1) == 1, use_shadows=True, use_volumetric_shadows=False,
                     shadow_ray_count=2, shadow_step_count=8)
        if opts.get('bloom', 1) == 1:
            add_glare(sc)
    try:
        sc.view_settings.view_transform = 'AgX'
        sc.view_settings.look = 'AgX - Medium High Contrast'
    except TypeError:
        sc.view_settings.view_transform = 'Filmic'

    # Dusk sky: deep blue overhead, warmer at the horizon (ambient light too).
    world = bpy.data.worlds.new('world')
    sc.world = world
    world.use_nodes = True
    nt = world.node_tree
    bg = nt.nodes['Background']
    coord = nt.nodes.new('ShaderNodeTexCoord')
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    nt.links.new(coord.outputs['Generated'], sep.inputs[0])
    nt.links.new(sep.outputs['Z'], ramp.inputs['Fac'])
    ramp.color_ramp.elements[0].position = 0.5
    ramp.color_ramp.elements[0].color = (0.10, 0.075, 0.07, 1)
    ramp.color_ramp.elements[1].position = 0.75
    ramp.color_ramp.elements[1].color = (0.018, 0.03, 0.065, 1)
    nt.links.new(ramp.outputs['Color'], bg.inputs['Color'])
    bg.inputs['Strength'].default_value = 1.6

    gap = plan['floor_gap']
    floors = sorted(int(k) for k in plan['walls'])
    top = gap * max(floors)

    asphalt = noise_material('asphalt', (0.035, 0.035, 0.038), (0.07, 0.07, 0.072), scale=40, rough=(0.6, 0.9))
    boxes_object('ground', [(15, 7, -0.45, 200, 160, 0.1)], asphalt)

    sun = bpy.data.lights.new('sun', 'SUN')
    sun.energy = 3.2
    sun.angle = math.radians(3)
    sun.color = (1.0, 0.78, 0.55)
    so = bpy.data.objects.new('sun', sun)
    bpy.context.collection.objects.link(so)
    so.rotation_euler = (math.radians(55), math.radians(0), math.radians(-50))
    fill = bpy.data.lights.new('fill', 'AREA')
    fill.energy = 6000
    fill.size = 30
    fill.color = (0.55, 0.7, 1.0)
    fill.use_shadow = False
    fo = bpy.data.objects.new('fill', fill)
    bpy.context.collection.objects.link(fo)
    fo.location = (5, -22, top + 16)
    fo.rotation_euler = (math.radians(45), 0, math.radians(-15))

    state = {'rims': {}, 'labels': {}, 'groups': []}
    concrete = noise_material('concrete', (0.36, 0.355, 0.34), (0.52, 0.51, 0.49), scale=2.5, rough=(0.3, 0.55))
    slab_edge = noise_material('slab_edge', (0.22, 0.22, 0.21), (0.32, 0.31, 0.3), scale=8, rough=(0.7, 0.9))
    plaster = noise_material('plaster', (0.80, 0.79, 0.76), (0.90, 0.89, 0.86), scale=12, rough=(0.75, 0.9),
                             bump=0.02)
    wall_top = material('wall_top', (0.08, 0.08, 0.085), rough=0.8)
    wood = noise_material('wood', (0.33, 0.19, 0.09), (0.50, 0.32, 0.16), scale=9.0, rough=(0.35, 0.5),
                          bump=0.01, wave=True)
    dark_metal = material('dark_metal', (0.08, 0.085, 0.09), rough=0.35, metal=0.8)
    shaft_xy = (plan['lift'][0] - 0.75, plan['lift'][1] - 0.75, plan['lift'][0] + 0.75, plan['lift'][1] + 0.75)
    for k in floors:
        z = k * gap
        col = FLOOR_COLOURS[k % len(FLOOR_COLOURS)]
        slab = boxes_object(f'slab_{k}', slab_boxes(z, shaft_xy, 0.25), concrete)
        slab.data.materials.append(slab_edge)
        rim_mat = emission_material(f'rim_{k}', col, 1.0)
        boxes_object(f'rim_{k}', [(15, -0.2, z + 0.01, 30.42, 0.03, 0.03), (15, 14.2, z + 0.01, 30.42, 0.03, 0.03),
                                  (-0.2, 7, z + 0.01, 0.03, 14.42, 0.03), (30.2, 7, z + 0.01, 0.03, 14.42, 0.03)],
                     rim_mat)
        state['rims'][k] = rim_mat
        walls, caps = [], []
        for x0, y0, x1, y1 in plan['walls'][str(k)]:
            L = math.hypot(x1 - x0, y1 - y0)
            if L < 1e-3:
                continue
            yaw = math.atan2(y1 - y0, x1 - x0)
            # Cut-away: the outer walls are kept low so the camera sees in.
            outer = (x0 == x1 and x0 in (0, 30)) or (y0 == y1 and y0 in (0, 14))
            hgt = OUTER_WALL_HEIGHT if outer else WALL_HEIGHT
            walls.append(((x0 + x1) / 2, (y0 + y1) / 2, z + hgt / 2, L + 0.1, 0.1, hgt, yaw))
            caps.append(((x0 + x1) / 2, (y0 + y1) / 2, z + hgt + 0.005, L + 0.1, 0.102, 0.01, yaw))
        boxes_object(f'walls_{k}', walls, plaster)
        boxes_object(f'wall_caps_{k}', caps, wall_top)
        polys = plan['furniture'][str(k)]
        small = [p for p in polys if len(p) == 4]
        other = [p for p in polys if len(p) != 4]
        prism_object(f'desks_{k}', small, z, 0.78, wood)
        prism_object(f'planters_{k}', other, z, 0.6, dark_metal)
        # Floor label, turned to the camera each frame.
        # West end, north corner: out of the lift shot (camera south-west of the lift).
        bpy.ops.object.text_add(location=(-1.0, 13.2, z + 1.1))
        txt = bpy.context.active_object
        txt.data.body = f'FLOOR {k}'
        txt.data.size = 0.85
        txt.data.extrude = 0.015
        txt.data.align_x = 'RIGHT'
        lab = emission_material(f'label_{k}', col, 1.0)
        txt.data.materials.append(lab)
        state['labels'][k] = lab
        state.setdefault('label_objects', []).append(txt)
        g = time_group(f'map_{k}', 0.05, map_point_material(f'map_{k}', col))
        timed_points_object(f'map_{k}', plan['map'][str(k)], z + 0.05, g)
        state['groups'].append(g)
        pg = time_group(f'path_{k}', 0, emission_material(f'path_{k}', (1.0, 0.85, 0.55), 3.0), path=True,
                        radius=0.03)
        timed_points_object(f'path_{k}', plan['path'][str(k)], z + 0.04, pg, edges_max_dt=1.0)
        state['groups'].append(pg)

    # Lift: glass on three sides (open to the east, where the robot drives in), steel posts.
    lx, ly = plan['lift']
    glass = material('glass', (0.55, 0.75, 0.85), alpha=0.16, rough=0.05)
    h = top + 2.0
    boxes_object('shaft_glass', [(lx - 0.8, ly, h / 2 - 0.2, 0.02, 1.6, h), (lx, ly - 0.8, h / 2 - 0.2, 1.6, 0.02, h),
                                 (lx, ly + 0.8, h / 2 - 0.2, 1.6, 0.02, h)], glass)
    boxes_object('shaft_posts', [(lx + dx * 0.8, ly + dy * 0.8, h / 2 - 0.2, 0.06, 0.06, h)
                                 for dx in (-1, 1) for dy in (-1, 1)], dark_metal)
    platform = boxes_object('platform', [(0, 0, -0.05, 1.48, 1.48, 0.1)],
                            material('platform', (0.45, 0.47, 0.5), rough=0.3, metal=0.9))
    platform.location = (lx, ly, 0)
    state['platform'] = platform

    state['robot'] = robot()
    state['fan'] = mesh_object('fan', [], mat=emission_material('fan', SCAN_COLOUR, 1.2, alpha=0.14))
    hits_group = time_group('hits', 0.05, emission_material('hits', SCAN_COLOUR, 16.0))
    hits = mesh_object('hits', [])
    hits.modifiers.new('time', 'NODES').node_group = hits_group
    state['hits'] = hits

    cam_data = bpy.data.cameras.new('camera')
    cam_data.lens = 32
    cam_data.dof.use_dof = opts.get('dof', 1) == 1
    cam_data.dof.aperture_fstop = 6.0
    cam = bpy.data.objects.new('camera', cam_data)
    bpy.context.collection.objects.link(cam)
    sc.camera = cam
    target = bpy.data.objects.new('target', None)
    bpy.context.collection.objects.link(target)
    track = cam.constraints.new('TRACK_TO')
    track.target = target
    track.track_axis = 'TRACK_NEGATIVE_Z'
    track.up_axis = 'UP_Y'
    for txt in state['label_objects']:
        c = txt.constraints.new('TRACK_TO')
        c.target = cam
        c.track_axis = 'TRACK_Z'
        c.up_axis = 'UP_Y'
    state['camera'], state['target'] = cam, target

    if legacy and opts.get('gi', 1) == 1:
        # Bounce light from the floors and walls (EEVEE Legacy: baked once).
        bpy.ops.object.lightprobe_add(type='GRID', location=(15, 7, top / 2 + 0.7))
        probe = bpy.context.active_object
        probe.scale = (16, 8, top / 2 + 1.5)
        probe.data.grid_resolution_x, probe.data.grid_resolution_y, probe.data.grid_resolution_z = 12, 6, 6
        setattrs(ee, gi_diffuse_bounces=2)
        bpy.ops.scene.light_cache_bake()
    return state


def update(state, plan, f):
    fr = plan['frames'][f]
    t = fr['t']
    for g in state['groups']:
        g.nodes['Time'].outputs[0].default_value = t
    x, y, z, yaw = fr['robot']
    rob = state['robot']
    rob.location = (x, y, z)
    rob.rotation_euler = (0, 0, yaw)
    lx, ly = plan['lift']
    near_lift = math.hypot(x - lx, y - ly) < 0.9
    if near_lift or fr['riding']:
        state['platform'].location.z = z
    # Active floor: its rim and label glow.
    for k, m in state['rims'].items():
        on = (k == fr['floor'] and not fr['riding'])
        m.node_tree.nodes['Emission'].inputs['Strength'].default_value = 8.0 if on else 0.5
        state['labels'][k].node_tree.nodes['Emission'].inputs['Strength'].default_value = 6.0 if on else 0.5
    # Scan fan and hits in the world (LiDAR at 0.2 m * scale above base).
    hz = z + 0.245 * ROBOT_SCALE
    ox, oy = x + 0.15 * ROBOT_SCALE * math.cos(yaw), y + 0.15 * ROBOT_SCALE * math.sin(yaw)
    pts = [(ox + r * math.cos(yaw + a), oy + r * math.sin(yaw + a), hz) for r, a in fr['scan']]
    verts = [(ox, oy, hz)] + pts
    faces = []
    for i in range(len(fr['scan']) - 1):
        (r0, a0), (r1, a1) = fr['scan'][i], fr['scan'][i + 1]
        if a1 - a0 < 0.06 and abs(r1 - r0) < 0.5:
            faces.append((0, i + 1, i + 2))
    for ob, v, fc in ((state['fan'], verts, faces), (state['hits'], pts, [])):
        me = ob.data
        me.clear_geometry()
        me.from_pydata(v, [], fc)
        if ob is state['hits']:
            a = me.attributes.new('appear', 'FLOAT', 'POINT')
            a.data.foreach_set('value', [t - 1.0] * len(v))
        me.update()
    cam, target = state['camera'], state['target']
    cam.location = fr['cam']
    target.location = fr['look']
    # Focus on the robot unless the camera looks at the whole building.
    d_robot = (Vector(fr['cam']) - Vector((x, y, z))).length
    d_look = (Vector(fr['cam']) - Vector(fr['look'])).length
    cam.data.dof.focus_object = None
    cam.data.dof.focus_distance = min(d_robot, d_look) if d_robot < 25 else d_look


def main():
    opts = args()
    with open(opts['plan']) as fh:
        plan = json.load(fh)
    state = build(plan, opts)
    os.makedirs(opts['out'], exist_ok=True)
    sc = bpy.context.scene
    frames = range(len(plan['frames']))
    if opts['still'] is not None:
        frames = [opts['still']]
    else:
        frames = range(opts['start'], opts['end'] if opts['end'] is not None else len(plan['frames']))
    for f in frames:
        path = os.path.join(opts['out'], f'{f:05d}.png')
        if os.path.exists(path) and opts['still'] is None:
            continue
        update(state, plan, f)
        sc.render.filepath = path
        try:
            bpy.ops.render.render(write_still=True)
        except RuntimeError as e:
            # Some Linux distributions' Blender has no denoiser: render without it.
            if 'Denoiser' not in str(e) or not sc.cycles.use_denoising:
                raise
            print('no denoiser in this Blender build: rendering without it (use more samples)', flush=True)
            sc.cycles.use_denoising = False
            bpy.ops.render.render(write_still=True)
        print(f'frame {f} done', flush=True)


main()
