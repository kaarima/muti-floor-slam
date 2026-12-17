"""Renders the 3D demo video's frames in Blender (step 2 of 3).

  blender -b --python scripts/demo3d/scene.py -- PLAN.json FRAMES_DIR [--start N] [--end M]
          [--width 1280 --height 720] [--samples 32] [--still FRAME] [--gpu 0|1]
          [--gi 1] [--dof 1] [--bloom 1] [--ao 1] [--soft 1] [--ssr 0] [--outline 1]
          [--exposure 0.0]

Blender 4.0 to 4.5. EEVEE by default; --gpu 1 renders with Cycles on the GPU
(OptiX, CUDA, HIP, oneAPI or Metal, whichever has a device; the option is not
called --cycles because Blender's Cycles add-on reads --cycles-* options). On a machine
without a display, run it under xvfb-run. PLAN.json comes from prepare.py. One
PNG per frame, FRAMES_DIR/00000.png, ...; frames already there are skipped, so
an interrupted render resumes, and several Blender processes can share the
work with --start/--end.

The scene, at dusk: the three floors drawn FLOOR_GAP apart, each with its own
look (a tiled lobby, a wooden office, a lab), lit from inside, with the true
walls (cut down so the camera sees in), desks, plants and sofas; the glass
lift shaft with its platform and a barometer gauge that follows the
barometric height; a small robot with a screen face at mfslam's online pose
estimate, its 2D LiDAR rays and hits, and each floor's map growing out of the
scans mfslam put in it, freshest points brightest.

The story, from the plan: the building stands from the first frame, the robot
pops up in the lift and floor 0's map sweeps in; during a lift ride
the robot looks puzzled (a "?" over its head) until mfslam declares the floor,
then smiles while a ring spreads over the floor it found (a floor it knew
already: its map flashes). At the end the building sinks away, the floor maps
fall onto one plane (what one 2D map would hold), spring back apart, and the
lift links that join them in one pose graph light up.

Options set to 0 turn off: --gi bounce light (EEVEE Legacy bakes it, slow on
a CPU), --dof depth of field, --bloom, --ao ambient occlusion, --soft soft
shadows, --outline the ink lines on walls, furniture and the robot (Freestyle);
--ssr 1 adds screen-space reflections; --exposure shifts the exposure (in
stops, e.g. -0.5 if a Blender version renders the scene too bright).
"""

import json
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

FLOOR_COLOURS = [(0.10, 0.70, 1.00), (0.25, 1.00, 0.45), (1.00, 0.30, 0.85), (1.0, 0.8, 0.2)]
SCAN_COLOUR = (1.0, 0.10, 0.06)
WALL_HEIGHT = 1.25
OUTER_WALL_HEIGHT = 0.45
ROBOT_SCALE = 2.0
XRAY_RADIUS = 1.1   # m, hole cut through the walls between the camera and the robot
XRAY_START = 0.7    # m from the robot's centre, towards the camera
# Per floor: name, floor ('tile' colours or 'wood'), wall paint, skirting band.
THEMES = [
    dict(name='LOBBY', floor=('tile', (0.55, 0.30, 0.20), (0.66, 0.40, 0.27)), wall=(0.86, 0.78, 0.64),
         band=(0.05, 0.42, 0.50), sofa=(0.05, 0.50, 0.55)),
    dict(name='OFFICE', floor=('wood', (0.38, 0.22, 0.11), (0.55, 0.36, 0.19)), wall=(0.55, 0.68, 0.84),
         band=(0.12, 0.25, 0.55), sofa=(0.95, 0.55, 0.15)),
    dict(name='LAB', floor=('tile', (0.62, 0.64, 0.70), (0.74, 0.76, 0.82)), wall=(0.78, 0.68, 0.88),
         band=(0.45, 0.20, 0.60), sofa=(0.90, 0.25, 0.55)),
]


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
        opts[key] = float(argv[i + 1]) if key == 'exposure' else int(argv[i + 1])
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
    # Gain: set per frame, > 1 while the floor's map flashes (floor recognised).
    gain = nt.nodes.new('ShaderNodeValue')
    gain.name = 'Gain'
    gain.outputs[0].default_value = 1.0
    mul = nt.nodes.new('ShaderNodeMath')
    mul.operation = 'MULTIPLY'
    nt.links.new(strength.outputs['Result'], mul.inputs[0])
    nt.links.new(gain.outputs[0], mul.inputs[1])
    nt.links.new(ramp.outputs['Color'], em.inputs['Color'])
    nt.links.new(mul.outputs[0], em.inputs['Strength'])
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


def ease_out(x):
    x = min(max(x, 0.0), 1.0)
    return 1 - (1 - x) ** 3


def ease_out_back(x):
    """0 to 1 with a small overshoot (a landing bounce)."""
    x = min(max(x, 0.0), 1.0)
    c = 1.4
    return 1 + (c + 1) * (x - 1) ** 3 + c * (x - 1) ** 2


def smooth(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def set_strength(mat, value):
    mat.node_tree.nodes['Emission'].inputs['Strength'].default_value = value


def set_colour(mat, colour):
    mat.node_tree.nodes['Emission'].inputs['Color'].default_value = (*colour, 1)


def no_shadow(ob):
    """The object casts no shadow (Cycles, EEVEE Next; EEVEE Legacy: material)."""
    setattrs(ob, visible_shadow=False)
    for m in ob.data.materials:
        setattrs(m, shadow_method='NONE')


def attach(ob, root, z):
    """Parents ob to a floor's root empty placed at height z, keeping ob where
    it is; scaling the root then scales about the floor."""
    ob.parent = root
    ob.location.z -= z
    return ob


def empty(name, loc=(0, 0, 0)):
    ob = bpy.data.objects.new(name, None)
    bpy.context.collection.objects.link(ob)
    ob.location = loc
    return ob


def spheres_object(name, spheres, mat, subdiv=2):
    """One mesh of icospheres [(x, y, z, r)] (plant leaves, lamp bulbs)."""
    bm = bmesh.new()
    for x, y, z, r in spheres:
        bmesh.ops.create_icosphere(bm, subdivisions=subdiv, radius=r,
                                   matrix=Matrix.Translation((x, y, z)))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    ob.data.materials.append(mat)
    return ob


def rounded_box(name, centre, size, mat, bevel, segments=6):
    ob = boxes_object(name, [(*centre, *size)], mat)
    b = ob.modifiers.new('bevel', 'BEVEL')
    b.width, b.segments = bevel, segments
    setattrs(b, limit_method='NONE')
    for p in ob.data.polygons:
        p.use_smooth = True
    setattrs(ob.data, use_auto_smooth=True, auto_smooth_angle=math.radians(40))
    return ob


def xray(mat, cutter):
    """Cuts a round hole through the material along the line from the robot
    to the camera, so walls never hide the robot. cutter is an empty at the
    robot, its Z axis turned to the camera: inside a cylinder of radius
    XRAY_RADIUS around that axis, past XRAY_START, the material is transparent.
    Moving the cutter far away turns it off."""
    nt = mat.node_tree
    p = nt.nodes['Principled BSDF']
    tc = nt.nodes.new('ShaderNodeTexCoord')
    tc.object = cutter
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    nt.links.new(tc.outputs['Object'], sep.inputs[0])
    rho = nt.nodes.new('ShaderNodeVectorMath')
    rho.operation = 'LENGTH'
    comb = nt.nodes.new('ShaderNodeCombineXYZ')
    nt.links.new(sep.outputs['X'], comb.inputs['X'])
    nt.links.new(sep.outputs['Y'], comb.inputs['Y'])
    nt.links.new(comb.outputs[0], rho.inputs[0])
    ring = nt.nodes.new('ShaderNodeMapRange')  # 0 inside the radius, 1 outside
    ring.inputs['From Min'].default_value = XRAY_RADIUS - 0.2
    ring.inputs['From Max'].default_value = XRAY_RADIUS
    nt.links.new(rho.outputs['Value'], ring.inputs['Value'])
    along = nt.nodes.new('ShaderNodeMapRange')  # 1 near the robot, 0 past XRAY_START
    along.inputs['From Min'].default_value = XRAY_START
    along.inputs['From Max'].default_value = XRAY_START + 0.2
    along.inputs['To Min'].default_value = 1.0
    along.inputs['To Max'].default_value = 0.0
    nt.links.new(sep.outputs['Z'], along.inputs['Value'])
    alpha = nt.nodes.new('ShaderNodeMath')
    alpha.operation = 'MAXIMUM'
    nt.links.new(ring.outputs['Result'], alpha.inputs[0])
    nt.links.new(along.outputs['Result'], alpha.inputs[1])
    nt.links.new(alpha.outputs[0], p.inputs['Alpha'])
    setattrs(mat, blend_method='HASHED', shadow_method='HASHED', surface_render_method='DITHERED')
    return mat


def tile_material(name, c0, c1, tile=0.6, width=1.0, row=1.0, offset=0.0, mortar=0.012, rough=0.28):
    """Floor tiles (or, long and thin, planks): brick texture with thin
    grout, slightly glossy."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes['Principled BSDF']
    coord = nt.nodes.new('ShaderNodeTexCoord')
    brick = nt.nodes.new('ShaderNodeTexBrick')
    brick.offset = offset
    brick.inputs['Color1'].default_value = (*c0, 1)
    brick.inputs['Color2'].default_value = (*c1, 1)
    brick.inputs['Mortar'].default_value = (0.12, 0.11, 0.10, 1)
    brick.inputs['Scale'].default_value = 1.0 / tile
    brick.inputs['Mortar Size'].default_value = mortar
    brick.inputs['Brick Width'].default_value = width
    brick.inputs['Row Height'].default_value = row
    brick.inputs['Bias'].default_value = -0.2
    nt.links.new(coord.outputs['Object'], brick.inputs['Vector'])
    nt.links.new(brick.outputs['Color'], p.inputs['Base Color'])
    p.inputs['Roughness'].default_value = rough
    bump = nt.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = 0.15
    bump.invert = True
    nt.links.new(brick.outputs['Fac'], bump.inputs['Height'])
    nt.links.new(bump.outputs['Normal'], p.inputs['Normal'])
    return m


def text_object(name, body, loc, size, mat, align='CENTER'):
    bpy.ops.object.text_add(location=loc)
    txt = bpy.context.active_object
    txt.name = name
    txt.data.body = body
    txt.data.size = size
    txt.data.extrude = 0.02
    txt.data.align_x = align
    txt.data.align_y = 'CENTER'
    txt.data.materials.append(mat)
    return txt


# ---------------------------------------------------------------- the robot

def box_verts_rx(cx, cy, cz, sx, sy, sz, rx):
    """Box turned by rx about the x axis (for the eyes' strokes)."""
    c, s = math.cos(rx), math.sin(rx)
    out = []
    for dz in (-sz / 2, sz / 2):
        for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            x, y = dx * sx / 2, dy * sy / 2
            out.append((cx + x, cy + c * y - s * dz, cz + s * y + c * dz))
    return out


def strokes_object(name, strokes, mat):
    verts, faces = [], []
    for st in strokes:
        faces += box_faces(len(verts))
        verts += box_verts_rx(*st)
    return mesh_object(name, verts, faces, mat=mat)


def eye_object(name, loc, scale, mat):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=1.0, location=loc, segments=24, ring_count=12)
    ob = bpy.context.active_object
    ob.name = name
    ob.scale = scale
    ob.data.materials.append(mat)
    bpy.ops.object.shade_smooth()
    return ob


def robot(outlined):
    """A small, friendly delivery robot: rounded white shell with a coloured
    belt, a black screen face with glowing eyes and pink cheeks, a 2D LiDAR on
    its chin, a spinning 3D LiDAR on its head and an antenna whose bulb shows
    the floor it believes it is on. Forward is +x. Returns the root empty and
    the parts update() animates."""
    root = empty('robot')
    shell = material('shell', (0.86, 0.88, 0.91), rough=0.22)
    setattrs(shell.node_tree.nodes['Principled BSDF'].inputs.get('Coat Weight'), default_value=0.6)
    belt = material('belt', (0.95, 0.2, 0.1), rough=0.35)
    screen = material('screen', (0.01, 0.012, 0.02), rough=0.08)
    rubber = material('rubber', (0.025, 0.025, 0.03), rough=0.85)
    dark = material('robot_dark', (0.05, 0.05, 0.06), rough=0.3, metal=0.4)
    alu = material('aluminium', (0.78, 0.79, 0.81), rough=0.25, metal=1.0)
    eye_mat = emission_material('eyes', (0.45, 0.95, 1.0), 7.0)
    cheek = emission_material('cheeks', (1.0, 0.35, 0.55), 2.5)
    laser = emission_material('lidar_window', SCAN_COLOUR, 10.0)
    bulb = emission_material('antenna_bulb', FLOOR_COLOURS[0], 8.0)
    spin_glow = emission_material('lidar3d_glow', (0.4, 0.9, 1.0), 12.0)

    parts = []
    body = rounded_box('body', (0, 0, 0.21), (0.46, 0.38, 0.26), shell, 0.09)
    band = rounded_box('belt', (0, 0, 0.105), (0.475, 0.395, 0.07), belt, 0.03, 4)
    face = rounded_box('face', (0.214, 0, 0.225), (0.03, 0.28, 0.16), screen, 0.012, 3)
    parts += [body, band, face]
    for y in (0.15, -0.15):
        for x in (0.14, -0.14):
            parts.append(cylinder('wheel', 0.055, 0.045, (x, y * 1.27, 0.055), rubber, rot=(math.pi / 2, 0, 0)))
            parts.append(cylinder('hub', 0.03, 0.05, (x, y * 1.27, 0.055), alu, rot=(math.pi / 2, 0, 0)))
    # 2D LiDAR on the chin.
    parts.append(cylinder('lidar2d', 0.038, 0.045, (0.225, 0, 0.105), dark))
    parts.append(cylinder('lidar2d_window', 0.0395, 0.014, (0.225, 0, 0.108), laser))
    # 3D LiDAR on the head, with a window that spins.
    parts.append(cylinder('lidar3d_base', 0.07, 0.03, (-0.02, 0, 0.355), dark))
    parts.append(cylinder('lidar3d', 0.064, 0.055, (-0.02, 0, 0.395), alu))
    spin = boxes_object('lidar3d_window', [(0.062, 0, 0, 0.008, 0.04, 0.022)], spin_glow)
    spin.location = (-0.02, 0, 0.395)
    parts.append(spin)
    # Antenna, leaning back, with a bulb.
    ant = cylinder('antenna', 0.008, 0.16, (-0.15, 0.09, 0.40), alu, rot=(math.radians(-12), math.radians(-18), 0),
                   verts=12)
    parts.append(ant)
    parts.append(spheres_object('bulb', [(-0.175, 0.106, 0.485, 0.026)], bulb))
    # Face: cheeks always; three sets of eyes, one shown at a time.
    xf = 0.231
    parts.append(spheres_object('cheeks', [(xf - 0.006, 0.098, 0.19, 0.018), (xf - 0.006, -0.098, 0.19, 0.018)],
                                cheek))
    eyes = {
        'normal': [eye_object('eye_l', (xf, 0.058, 0.232), (0.006, 0.026, 0.040), eye_mat),
                   eye_object('eye_r', (xf, -0.058, 0.232), (0.006, 0.026, 0.040), eye_mat)],
        'question': [eye_object('eye_lq', (xf, 0.058, 0.245), (0.006, 0.024, 0.032), eye_mat),
                     eye_object('eye_rq', (xf, -0.058, 0.228), (0.006, 0.030, 0.018), eye_mat)],
        # Happy: "^ ^", two strokes per eye.
        'happy': [strokes_object('eye_happy', [
            (xf, y + dy * 0.017, 0.232, 0.006, 0.042, 0.011, -dy * math.radians(42))
            for y in (0.058, -0.058) for dy in (-1, 1)], eye_mat)],
    }
    for obs in eyes.values():
        parts += obs
    for p in parts:
        p.parent = root
    for p in (body, band, face):
        outlined.objects.link(p)
    root.scale = (ROBOT_SCALE,) * 3
    light = bpy.data.lights.new('robot_light', 'POINT')
    light.energy = 35
    light.color = (0.6, 0.85, 1.0)
    light.shadow_soft_size = 0.05
    light.use_shadow = False  # a shadow cube map per sample: too slow in software GL
    # No highlight of its own on glass (it showed as a big disc on the shaft).
    setattrs(light, specular_factor=0.0)
    lo = bpy.data.objects.new('robot_light', light)
    bpy.context.collection.objects.link(lo)
    lo.parent = root
    lo.location = (0.3, 0, 0.7)
    return root, {'eyes': eyes, 'bulb': bulb, 'spin': spin}


# ---------------------------------------------------------------- furniture

def furnish(k, polys, z, theme, mats):
    """Turns the furniture outlines into objects: a small square is a potted
    plant, an oblong one a desk with a screen and a chair, a large one a sofa,
    anything else a planter with shrubs. Returns the objects."""
    tops, legs, screens, glows, chairs, pots, sofas, cushions, planters, leaves = ([] for _ in range(10))
    for poly in polys:
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
        cx, cy, w, d = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        area = w * d
        if len(poly) != 4:
            planters.append(poly)
            r = 0.25
            leaves += [(sum(xs) / len(xs) + dx, sum(ys) / len(ys) + dy, z + 0.75 + dz, r)
                       for dx, dy, dz in ((0, 0, 0.1), (0.2, 0.1, 0), (-0.15, 0.15, -0.05), (0.05, -0.2, 0))]
        elif area < 0.5:
            pots.append((cx, cy, z + 0.2, w * 0.8, d * 0.8, 0.4))
            rr = min(w, d) * 0.42
            leaves += [(cx, cy, z + 0.62, rr), (cx + rr * 0.5, cy, z + 0.82, rr * 0.8),
                       (cx - rr * 0.4, cy + rr * 0.3, z + 0.9, rr * 0.7), (cx, cy - rr * 0.4, z + 1.02, rr * 0.6)]
        elif area > 2.6:
            sofas.append((cx, cy, z + 0.2, w - 0.05, d - 0.05, 0.4))
            long_x = w >= d
            for i in range(2 if area < 5 else 3):
                n = 2 if area < 5 else 3
                f = (i + 0.5) / n - 0.5
                cushions.append((cx + (f * w if long_x else 0), cy + (0 if long_x else f * d), z + 0.47,
                                 (w / n - 0.1) if long_x else w - 0.25, d - 0.25 if long_x else (d / n - 0.1), 0.14))
        else:
            tops.append((cx, cy, z + 0.74, w, d, 0.05))
            for sx in (-1, 1):
                for sy in (-1, 1):
                    legs.append((cx + sx * (w / 2 - 0.06), cy + sy * (d / 2 - 0.06), z + 0.36, 0.05, 0.05, 0.72))
            # Screen on the far half, chair on the near side, across the short axis.
            along_x = w >= d
            if along_x:
                screens.append((cx, cy + d * 0.25, z + 0.98, min(0.7, w * 0.5), 0.04, 0.38))
                glows.append((cx, cy + d * 0.25 - 0.022, z + 0.98, min(0.64, w * 0.45), 0.004, 0.32))
                chairs.append((cx, cy - d / 2 - 0.3, z + 0.25, 0.48, 0.48, 0.5))
            else:
                screens.append((cx + w * 0.25, cy, z + 0.98, 0.04, min(0.7, d * 0.5), 0.38))
                glows.append((cx + w * 0.25 - 0.022, cy, z + 0.98, 0.004, min(0.64, d * 0.45), 0.32))
                chairs.append((cx - w / 2 - 0.3, cy, z + 0.25, 0.48, 0.48, 0.5))
    obs = []
    if tops:
        obs.append(boxes_object(f'desks_{k}', tops, mats['wood']))
        obs.append(boxes_object(f'desk_legs_{k}', legs, mats['metal']))
        obs.append(boxes_object(f'screens_{k}', screens, mats['screen']))
        obs.append(boxes_object(f'screen_glow_{k}', glows, mats['screen_glow']))
        obs.append(rounded_box_list(f'chairs_{k}', chairs, mats[f'accent_{k}'], 0.08))
    if pots:
        obs.append(rounded_box_list(f'pots_{k}', pots, mats['pot'], 0.06))
    if sofas:
        obs.append(rounded_box_list(f'sofas_{k}', sofas, mats[f'accent_{k}'], 0.1))
        obs.append(rounded_box_list(f'cushions_{k}', cushions, mats['cushion'], 0.06))
    if planters:
        obs.append(prism_object(f'planters_{k}', planters, z, 0.6, mats['pot']))
    if leaves:
        obs.append(spheres_object(f'plants_{k}', leaves, mats['leaves']))
    return obs


def rounded_box_list(name, boxes, mat, bevel):
    ob = boxes_object(name, boxes, mat)
    b = ob.modifiers.new('bevel', 'BEVEL')
    b.width, b.segments = bevel, 4
    return ob


# ---------------------------------------------------------------- scene

def colour_management(sc, exposure):
    """AgX with more contrast where this Blender has it (the look's name
    changed between versions), otherwise Filmic with a contrast look."""
    vs = sc.view_settings
    try:
        vs.view_transform = 'AgX'
        looks = ('AgX - Medium High Contrast', 'Medium High Contrast', 'AgX - Punchy', 'Punchy')
    except TypeError:
        vs.view_transform = 'Filmic'
        looks = ('Filmic - Medium High Contrast', 'Medium High Contrast')
    for look in looks:
        try:
            vs.look = look
            break
        except TypeError:
            continue
    vs.exposure = exposure
    print(f'colour: {vs.view_transform}, look {vs.look}, exposure {vs.exposure}', flush=True)


def freestyle(sc, outlined, width):
    """Dark ink lines on the silhouettes and creases of the walls, furniture
    and robot (only the objects in the 'outlined' collection)."""
    sc.render.use_freestyle = True
    setattrs(sc.render, line_thickness_mode='ABSOLUTE', line_thickness=max(1.0, 1.3 * width / 1920))
    fs = bpy.context.view_layer.freestyle_settings
    setattrs(fs, crease_angle=math.radians(140), use_culling=True)
    ls = fs.linesets[0] if len(fs.linesets) else fs.linesets.new('ink')
    ls.select_by_visibility = True
    ls.visibility = 'VISIBLE'
    ls.select_by_collection = True
    ls.collection = outlined
    ls.select_by_edge_types = True
    for e in ('select_silhouette', 'select_border', 'select_crease'):
        setattr(ls, e, True)
    if ls.linestyle is None:
        ls.linestyle = bpy.data.linestyles.new('ink')
    ls.linestyle.color = (0.04, 0.035, 0.05)
    ls.linestyle.thickness = 1.0
    ls.linestyle.alpha = 0.85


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
        setattrs(ee, use_bloom=opts.get('bloom', 1) == 1, bloom_threshold=1.0, bloom_intensity=0.06,
                 bloom_radius=5.0)
    else:
        if not cycles:
            # EEVEE Next: ray-traced reflections and bounce light instead of a baked probe.
            setattrs(ee, use_raytracing=opts.get('gi', 1) == 1, use_shadows=True, use_volumetric_shadows=False,
                     shadow_ray_count=2, shadow_step_count=8)
        if opts.get('bloom', 1) == 1:
            add_glare(sc)
    colour_management(sc, opts.get('exposure', 0.0))
    outlined = bpy.data.collections.new('outlined')
    sc.collection.children.link(outlined)
    outlined.hide_render = False

    # Dusk sky: deep blue overhead, a warm glow at the horizon.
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
    ramp.color_ramp.elements[0].color = (0.16, 0.07, 0.09, 1)
    ramp.color_ramp.elements[1].position = 0.72
    ramp.color_ramp.elements[1].color = (0.012, 0.02, 0.055, 1)
    nt.links.new(ramp.outputs['Color'], bg.inputs['Color'])
    bg.inputs['Strength'].default_value = 0.9

    gap = plan['floor_gap']
    floors = sorted(int(k) for k in plan['walls'])
    top = gap * max(floors)

    asphalt = noise_material('asphalt', (0.03, 0.03, 0.035), (0.06, 0.06, 0.065), scale=40, rough=(0.6, 0.9))
    boxes_object('ground', [(15, 7, -0.45, 200, 160, 0.1)], asphalt)
    # A lit plaza around the building.
    plaza = noise_material('plaza', (0.16, 0.15, 0.15), (0.22, 0.21, 0.2), scale=6, rough=(0.5, 0.8))
    boxes_object('plaza', [(14, 7, -0.37, 40, 26, 0.06)], plaza)

    # Golden-hour sun from the south-west and a cool rim light from the north-east.
    sun = bpy.data.lights.new('sun', 'SUN')
    sun.energy = 2.4
    sun.angle = math.radians(3)
    sun.color = (1.0, 0.72, 0.48)
    so = bpy.data.objects.new('sun', sun)
    bpy.context.collection.objects.link(so)
    so.rotation_euler = (math.radians(55), math.radians(0), math.radians(-50))
    rim = bpy.data.lights.new('rim', 'SUN')
    rim.energy = 0.7
    rim.color = (0.45, 0.6, 1.0)
    setattrs(rim, use_shadow=False)
    ro = bpy.data.objects.new('rim', rim)
    bpy.context.collection.objects.link(ro)
    ro.rotation_euler = (math.radians(60), 0, math.radians(140))

    cutter = empty('xray_cutter')
    state = {'cutter': cutter, 'rims': {}, 'labels': {}, 'label_objects': {}, 'groups': [], 'floor_roots': {}, 'map_roots': {},
             'map_mats': {}, 'outlined': outlined}
    slab_edge = noise_material('slab_edge', (0.20, 0.20, 0.21), (0.28, 0.28, 0.29), scale=8, rough=(0.7, 0.9))
    wall_cap = xray(material('wall_top', (0.05, 0.05, 0.06), rough=0.7), cutter)
    mats = {
        'wood': noise_material('desk_wood', (0.42, 0.25, 0.12), (0.60, 0.40, 0.21), scale=9.0, rough=(0.3, 0.45),
                               bump=0.01, wave=True),
        'metal': material('dark_metal', (0.08, 0.085, 0.09), rough=0.35, metal=0.8),
        'screen': material('monitor', (0.02, 0.02, 0.025), rough=0.2),
        'screen_glow': emission_material('monitor_glow', (0.35, 0.65, 1.0), 4.0),
        'pot': material('pot', (0.85, 0.82, 0.76), rough=0.5),
        'cushion': material('cushion', (0.92, 0.88, 0.80), rough=0.8),
        'leaves': noise_material('leaves', (0.05, 0.28, 0.08), (0.18, 0.55, 0.15), scale=6, rough=(0.4, 0.6),
                                 bump=0.1),
    }
    shaft_xy = (plan['lift'][0] - 0.75, plan['lift'][1] - 0.75, plan['lift'][0] + 0.75, plan['lift'][1] + 0.75)
    for k in floors:
        z = k * gap
        col = FLOOR_COLOURS[k % len(FLOOR_COLOURS)]
        th = THEMES[k % len(THEMES)]
        mats[f'accent_{k}'] = material(f'accent_{k}', th['sofa'], rough=0.6)
        root = empty(f'floor_{k}', (0, 0, z))
        state['floor_roots'][k] = root
        obs = []
        slab = boxes_object(f'slab_{k}', slab_boxes(z - 0.02, shaft_xy, 0.25), slab_edge)
        no_shadow(slab)
        if th['floor'][0] == 'tile':
            fm = tile_material(f'floor_{k}', th['floor'][1], th['floor'][2])
        else:
            # Planks 1.2 m by 0.2 m.
            fm = tile_material(f'floor_{k}', th['floor'][1], th['floor'][2], tile=1.0, width=1.2, row=0.2,
                               offset=0.5, mortar=0.006, rough=0.35)
        top_surface = boxes_object(f'floor_top_{k}', slab_boxes(z, shaft_xy, 0.04), fm)
        no_shadow(top_surface)
        obs += [slab, top_surface]
        rim_mat = emission_material(f'rim_{k}', col, 1.0)
        obs.append(boxes_object(f'rim_{k}', [(15, -0.2, z + 0.01, 30.42, 0.04, 0.04),
                                             (15, 14.2, z + 0.01, 30.42, 0.04, 0.04),
                                             (-0.2, 7, z + 0.01, 0.04, 14.42, 0.04),
                                             (30.2, 7, z + 0.01, 0.04, 14.42, 0.04)], rim_mat))
        state['rims'][k] = rim_mat
        walls, caps, bands, glass, mullions = [], [], [], [], []
        for x0, y0, x1, y1 in plan['walls'][str(k)]:
            L = math.hypot(x1 - x0, y1 - y0)
            if L < 1e-3:
                continue
            yaw = math.atan2(y1 - y0, x1 - x0)
            mx, my = (x0 + x1) / 2, (y0 + y1) / 2
            # Cut-away: the outer walls are kept low, with glass above, so the camera sees in.
            outer = (x0 == x1 and x0 in (0, 30)) or (y0 == y1 and y0 in (0, 14))
            hgt = OUTER_WALL_HEIGHT if outer else WALL_HEIGHT
            walls.append((mx, my, z + hgt / 2, L + 0.1, 0.1, hgt, yaw))
            caps.append((mx, my, z + hgt + 0.01, L + 0.1, 0.11, 0.02, yaw))
            bands.append((mx, my, z + 0.09, L + 0.104, 0.104, 0.18, yaw))
            # Windows, but none near the lift (the lift shot looks in through there).
            near_lift = math.hypot(mx - plan['lift'][0], my - plan['lift'][1]) < 4.5 or (x0 == x1 == 0)
            if outer and not near_lift:
                glass.append((mx, my, z + 1.05, L, 0.02, 1.1, yaw))
                n = max(1, int(L / 2.5))
                for i in range(n + 1):
                    f = i / n - 0.5
                    mullions.append((mx + f * L * math.cos(yaw), my + f * L * math.sin(yaw), z + 1.05, 0.05, 0.05,
                                     1.1, yaw))
        paint = noise_material(f'paint_{k}', [c * 0.92 for c in th['wall']], th['wall'], scale=10,
                               rough=(0.6, 0.8), bump=0.01)
        wall_ob = boxes_object(f'walls_{k}', walls, xray(paint, cutter))
        band_ob = boxes_object(f'bands_{k}', bands, xray(material(f'band_{k}', th['band'], rough=0.4), cutter))
        cap_ob = boxes_object(f'wall_caps_{k}', caps, wall_cap)
        glass_ob = boxes_object(f'windows_{k}', glass, material(f'window_{k}', (0.6, 0.8, 0.9), alpha=0.12,
                                                                rough=0.05))
        no_shadow(glass_ob)
        mull_ob = boxes_object(f'mullions_{k}', mullions, mats['metal'])
        obs += [wall_ob, band_ob, cap_ob, glass_ob, mull_ob]
        outlined.objects.link(wall_ob)
        outlined.objects.link(mull_ob)
        furn = furnish(k, plan['furniture'][str(k)], z, th, mats)
        for ob in furn:
            if not ob.name.startswith(('plants', 'screen_glow')):
                outlined.objects.link(ob)
        obs += furn
        # Warm ceiling light over each half of the floor.
        for lx_ in (8.0, 22.0):
            li = bpy.data.lights.new(f'room_{k}', 'AREA')
            li.shape = 'RECTANGLE'
            li.size, li.size_y = 13.0, 12.0
            li.energy = 260
            li.color = (1.0, 0.86, 0.72)
            li.use_shadow = False
            lo = bpy.data.objects.new(f'room_{k}', li)
            bpy.context.collection.objects.link(lo)
            lo.location = (lx_, 7, z + 3.6)
            obs.append(lo)
        # Floor label (west end, north corner: out of the lift shot), turned to the camera each frame.
        lab = emission_material(f'label_{k}', col, 1.0)
        txt = text_object(f'label_{k}', f'FLOOR {k} · {th["name"]}', (-1.0, 13.2, z + 1.1), 0.8, lab, 'RIGHT')
        obs.append(txt)
        state['labels'][k] = lab
        state['label_objects'][k] = txt
        for ob in obs:
            attach(ob, root, z)
        # The floor's map and path, under their own root (they fall to one plane at the end).
        mroot = empty(f'map_root_{k}')
        state['map_roots'][k] = mroot
        mm = map_point_material(f'map_{k}', col)
        state['map_mats'][k] = mm
        g = time_group(f'map_{k}', 0.06, mm)
        timed_points_object(f'map_{k}', plan['map'][str(k)], z + 0.07, g).parent = mroot
        state['groups'].append(g)
        pg = time_group(f'path_{k}', 0, emission_material(f'path_{k}', (1.0, 0.85, 0.55), 3.0), path=True,
                        radius=0.035)
        timed_points_object(f'path_{k}', plan['path'][str(k)], z + 0.06, pg, edges_max_dt=1.0).parent = mroot
        state['groups'].append(pg)

    # Lift: glass on three sides (open to the east, where the robot drives in), steel posts.
    lx, ly = plan['lift']
    lift_root = empty('lift_root')
    state['lift_root'] = lift_root
    glass = material('glass', (0.55, 0.75, 0.85), alpha=0.14, rough=0.05)
    h = top + 2.0
    shaft = boxes_object('shaft_glass', [(lx - 0.8, ly, h / 2 - 0.2, 0.02, 1.6, h),
                                         (lx, ly - 0.8, h / 2 - 0.2, 1.6, 0.02, h),
                                         (lx, ly + 0.8, h / 2 - 0.2, 1.6, 0.02, h)], glass)
    no_shadow(shaft)
    shaft.parent = lift_root
    # One object per post, so a post between the camera and the robot can be hidden.
    state['posts'] = []
    for dx in (-1, 1):
        for dy in (-1, 1):
            px, py = lx + dx * 0.8, ly + dy * 0.8
            post = boxes_object(f'shaft_post_{dx}_{dy}', [(px, py, h / 2 - 0.2, 0.07, 0.07, h)], mats['metal'])
            outlined.objects.link(post)
            post.parent = lift_root
            state['posts'].append((post, (px, py)))
    platform = boxes_object('platform', [(0, 0, -0.05, 1.48, 1.48, 0.1)],
                            material('platform', (0.45, 0.47, 0.5), rough=0.3, metal=0.9))
    platform.location = (lx, ly, 0)
    state['platform'] = platform

    # Barometer gauge on the shaft's south-west corner: a glass tube whose
    # glowing fill follows the barometric height, with a ring per floor.
    gx, gy = lx - 1.05, ly - 1.05
    tube = cylinder('gauge_tube', 0.11, h, (gx, gy, h / 2 - 0.2), material('gauge_glass', (0.7, 0.85, 1.0),
                                                                          alpha=0.18, rough=0.05))
    no_shadow(tube)
    tube.parent = lift_root
    state['gauge_xy'] = (gx, gy)
    state['gauge_parts'] = [tube]
    fill_mat = emission_material('gauge_fill', (1.0, 0.72, 0.3), 5.0)
    fill = cylinder('gauge_fill', 0.065, 1.0, (gx, gy, 0.5), fill_mat, verts=24)
    bpy.context.scene.cursor.location = (gx, gy, -0.2)
    bpy.ops.object.origin_set(type='ORIGIN_CURSOR')
    no_shadow(fill)
    state['gauge_fill'] = fill
    for k in floors:
        bpy.ops.mesh.primitive_torus_add(major_radius=0.15, minor_radius=0.018, location=(gx, gy, k * gap))
        tick = bpy.context.active_object
        tick.data.materials.append(emission_material(f'tick_{k}', FLOOR_COLOURS[k % len(FLOOR_COLOURS)], 6.0))
        tick.parent = lift_root
        state['gauge_parts'].append(tick)
    bpy.ops.mesh.primitive_torus_add(major_radius=0.2, minor_radius=0.025, location=(gx, gy, 0))
    marker = bpy.context.active_object
    marker.data.materials.append(emission_material('gauge_marker', (1.0, 0.95, 0.85), 14.0))
    state['gauge_marker'] = marker
    # Its label rides beside the marker (a label at the top of the shaft was
    # cut off by the frame in the lift shots).
    baro_label = text_object('baro_label', 'BAROMETER', (gx, gy, 0.5), 0.18,
                             emission_material('baro_label', (1.0, 0.72, 0.3), 3.0))
    baro_label.parent = lift_root
    state['baro_label'] = baro_label
    state['billboards'] = [baro_label]

    # Lift links of the pose graph (lit at the end): a beam up the shaft and a node per floor.
    link_mat = emission_material('links', (1.0, 0.8, 0.35), 0.0)
    beam = cylinder('link_beam', 0.07, top, (lx, ly, top / 2), link_mat, verts=16)
    nodes = spheres_object('link_nodes', [(lx, ly, k * gap + 0.1, 0.28) for k in floors], link_mat)
    state['links'] = (link_mat, [beam, nodes])

    state['robot'], state['robot_parts'] = robot(outlined)

    # LiDAR: a faint fan, rays, a bright sweep of rays and the hits.
    state['fan'] = mesh_object('fan', [], mat=emission_material('fan', SCAN_COLOUR, 1.0, alpha=0.035))
    state['rays'] = mesh_object('rays', [], mat=emission_material('rays', SCAN_COLOUR, 3.5, alpha=0.55))
    state['sweep'] = mesh_object('sweep', [], mat=emission_material('sweep', (1.0, 0.3, 0.18), 7.0))
    hits_group = time_group('hits', 0.075, emission_material('hits', SCAN_COLOUR, 22.0))
    hits = mesh_object('hits', [])
    hits.modifiers.new('time', 'NODES').node_group = hits_group
    state['hits'] = hits
    for ob in (state['fan'], state['rays'], state['sweep'], hits):
        no_shadow(ob)

    # Floor found: a ring that spreads over the floor.
    bpy.ops.mesh.primitive_torus_add(major_radius=1.0, minor_radius=0.025, major_segments=96, minor_segments=8)
    ring = bpy.context.active_object
    ring_mat = emission_material('ring', FLOOR_COLOURS[0], 0.0)
    ring.data.materials.append(ring_mat)
    no_shadow(ring)
    state['ring'] = (ring, ring_mat)
    # The robot's doubt: a "?" over its head while the floor is open.
    q = text_object('question', '?', (0, 0, 0), 0.75, emission_material('question', (1.0, 0.82, 0.2), 9.0))
    state['question'] = q
    state['billboards'].append(q)

    cam_data = bpy.data.cameras.new('camera')
    cam_data.lens = 30
    cam_data.dof.use_dof = opts.get('dof', 1) == 1
    cam_data.dof.aperture_fstop = 5.0
    cam = bpy.data.objects.new('camera', cam_data)
    bpy.context.collection.objects.link(cam)
    sc.camera = cam
    target = bpy.data.objects.new('target', None)
    bpy.context.collection.objects.link(target)
    track = cam.constraints.new('TRACK_TO')
    track.target = target
    track.track_axis = 'TRACK_NEGATIVE_Z'
    track.up_axis = 'UP_Y'
    for txt in list(state['label_objects'].values()) + state['billboards']:
        c = txt.constraints.new('TRACK_TO')
        c.target = cam
        c.track_axis = 'TRACK_Z'
        c.up_axis = 'UP_Y'
    c = cutter.constraints.new('TRACK_TO')
    c.target = cam
    c.track_axis = 'TRACK_Z'
    c.up_axis = 'UP_Y'
    state['camera'], state['target'] = cam, target
    if opts.get('outline', 1) == 1:
        freestyle(sc, outlined, opts['width'])

    if legacy and opts.get('gi', 1) == 1:
        # Bounce light from the floors and walls (EEVEE Legacy: baked once).
        bpy.ops.object.lightprobe_add(type='GRID', location=(15, 7, top / 2 + 0.7))
        probe = bpy.context.active_object
        probe.scale = (16, 8, top / 2 + 1.5)
        probe.data.grid_resolution_x, probe.data.grid_resolution_y, probe.data.grid_resolution_z = 12, 6, 6
        setattrs(ee, gi_diffuse_bounces=2)
        bpy.ops.scene.light_cache_bake()
    return state


def in_front(p, cam, robot, radius):
    """True if the vertical line at p (x, y) stands between the camera and the
    robot (seen from above), within radius of the line of sight."""
    vx, vy = robot[0] - cam[0], robot[1] - cam[1]
    l2 = vx * vx + vy * vy
    if l2 < 1e-9:
        return False
    u = ((p[0] - cam[0]) * vx + (p[1] - cam[1]) * vy) / l2
    if not 0.0 < u < 1.0:
        return False
    return abs((p[0] - cam[0]) * vy - (p[1] - cam[1]) * vx) / math.sqrt(l2) < radius


def set_mesh(ob, verts, faces=(), appear=None):
    me = ob.data
    me.clear_geometry()
    me.from_pydata(verts, [], list(faces))
    if appear is not None:
        a = me.attributes.new('appear', 'FLOAT', 'POINT')
        a.data.foreach_set('value', [appear] * len(verts))
    me.update()


def update(state, plan, f):
    fr = plan['frames'][f]
    fps = plan['fps']
    vt = f / fps
    t = fr['t']
    gap = plan['floor_gap']
    # Maps and paths: in the intro, what was mapped before the video starts sweeps in.
    for g in state['groups']:
        g.nodes['Time'].outputs[0].default_value = fr.get('map_t', t)
    x, y, z, yaw = fr['robot']
    rob = state['robot']
    rob.location = (x, y, z)
    rob.rotation_euler = (0, 0, yaw)
    parts = state['robot_parts']
    lx, ly = plan['lift']

    # Intro: the building stands from the first frame (no empty ground); the
    # robot pops up in the lift while floor 0's map sweeps in.
    intro = plan['intro']
    dissolve, collapse, links = fr.get('dissolve', 0.0), fr.get('collapse', 0.0), fr.get('links', 0.0)
    for k, root in state['floor_roots'].items():
        root.location.z = k * gap
        s = max(1.0 - dissolve, 0.001)
        root.scale = (1, 1, s)
        root.hide_render = dissolve > 0.99
        for ch in root.children:
            ch.hide_render = dissolve > 0.99
    lift_s = max(1.0 - dissolve, 0.001)
    state['lift_root'].scale = (1, 1, max(lift_s, 0.001))
    for ch in list(state['lift_root'].children) + [state['gauge_fill'], state['gauge_marker']]:
        ch.hide_render = lift_s < 0.01
    pop = ease_out_back((vt - 0.1 * intro) / (0.2 * intro))
    rob.scale = (ROBOT_SCALE * max(pop, 0.001),) * 3
    state['platform'].hide_render = lift_s < 0.5
    near_lift = math.hypot(x - lx, y - ly) < 0.9
    if near_lift or fr['riding']:
        state['platform'].location.z = z

    # Outro: the floor maps fall onto one plane and come back; the lift links light up.
    for k, mroot in state['map_roots'].items():
        mroot.location.z = -k * gap * collapse
    link_mat, link_obs = state['links']
    set_strength(link_mat, 14.0 * links)
    for ob in link_obs:
        ob.hide_render = links < 0.01

    # Barometer gauge: fill and marker at the barometric height (drawn scale).
    zb = max(fr['baro'], -0.1) * gap / plan['floor_height']
    state['gauge_fill'].scale = (1, 1, max(zb + 0.2, 0.01) * max(lift_s, 0.001))
    state['gauge_marker'].location.z = zb * lift_s

    # Floors found: ring spreading from the robot, label pops, a known floor's map flashes.
    ring, ring_mat = state['ring']
    ring.hide_render = True
    gains = {k: 1.0 + 1.5 * dissolve for k in state['map_mats']}
    pops = {k: 1.0 for k in state['label_objects']}
    for ev in plan.get('events', []):
        p = (vt - ev['vt']) / 1.8
        k = ev['floor']
        if 0 <= p <= 1:
            ring.hide_render = False
            r = 0.6 + 14.0 * ease_out(p)
            ring.location = (x, y, k * gap + 0.12)
            ring.scale = (r, r, 1)
            set_colour(ring_mat, FLOOR_COLOURS[k % len(FLOOR_COLOURS)])
            set_strength(ring_mat, 16.0 * (1 - p) ** 1.5)
            pops[k] = 1 + 0.45 * math.sin(math.pi * p)
        q = (vt - ev['vt']) / 2.5
        if ev['kind'] == 'revisit' and 0 <= q <= 1:
            gains[k] = 1 + 4.0 * (1 - q) * (0.75 + 0.25 * math.cos(q * 20))
    for k, m in state['map_mats'].items():
        m.node_tree.nodes['Gain'].outputs[0].default_value = gains[k]

    # Active floor: its rim and label glow; the antenna bulb shows it.
    mood = fr.get('mood', 'normal')
    for k, m in state['rims'].items():
        on = (k == fr['floor'] and not fr['riding'] and mood != 'question')
        set_strength(m, 9.0 if on else 0.6)
        set_strength(state['labels'][k], 6.0 if on else 0.6)
    if mood == 'question':
        set_colour(parts['bulb'], (1.0, 0.82, 0.2))
        set_strength(parts['bulb'], 4.0 + 8.0 * abs(math.sin(vt * 6.0)))
    else:
        set_colour(parts['bulb'], FLOOR_COLOURS[fr['floor'] % len(FLOOR_COLOURS)])
        set_strength(parts['bulb'], 10.0)

    # Face: blink now and then; "?" and puzzled eyes while the floor is open.
    blink = (vt % 3.7) < 0.12 and mood == 'normal'
    for name, obs in parts['eyes'].items():
        for ob in obs:
            ob.hide_render = name != mood
            if name == 'normal':
                ob.scale.z = 0.006 if blink else 0.040
    q = state['question']
    q.hide_render = mood != 'question'
    q.location = (x, y, z + 1.35 + 0.08 * math.sin(vt * 4.0))
    parts['spin'].rotation_euler.z = vt * 9.0

    # LiDAR: fan, rays (every third beam), a bright sweep turning with the
    # 3D LiDAR, and the hits; all in the world, from the chin sensor.
    S = ROBOT_SCALE * max(pop, 0.001)
    hz = z + 0.108 * S
    ox, oy = x + 0.225 * S * math.cos(yaw), y + 0.225 * S * math.sin(yaw)
    scan = fr['scan']
    pts = [(ox + r * math.cos(yaw + a), oy + r * math.sin(yaw + a), hz) for r, a in scan]
    faces = []
    for i in range(len(scan) - 1):
        (r0, a0), (r1, a1) = scan[i], scan[i + 1]
        if a1 - a0 < 0.06 and abs(r1 - r0) < 0.5:
            faces.append((0, i + 1, i + 2))
    set_mesh(state['fan'], [(ox, oy, hz)] + pts, faces)
    sweep_a = (vt * 2 * math.pi * 0.45) % (2 * math.pi) - math.pi
    ray_v, ray_f, sw_v, sw_f = [], [], [], []
    for i, (r, a) in enumerate(scan):
        rel = math.atan2(math.sin(a - sweep_a), math.cos(a - sweep_a))
        in_sweep = abs(rel) < 0.3
        if not in_sweep and i % 3:
            continue
        th = yaw + a
        w = (0.012 if in_sweep else 0.010) * min(r, 6.0)
        nx, ny = -math.sin(th) * w / 2, math.cos(th) * w / 2
        ex, ey = pts[i][0], pts[i][1]
        vv, ff = (sw_v, sw_f) if in_sweep else (ray_v, ray_f)
        o = len(vv)
        vv += [(ox, oy, hz), (ex + nx, ey + ny, hz), (ex - nx, ey - ny, hz)]
        ff.append((o, o + 1, o + 2))
    set_mesh(state['rays'], ray_v, ray_f)
    set_mesh(state['sweep'], sw_v, sw_f)
    set_mesh(state['hits'], pts, appear=t - 1.0)
    for name in ('fan', 'rays', 'sweep', 'hits'):
        state[name].hide_render = not scan or pop < 0.5

    # X-ray cut through the walls in the chase and lift shots (not the orbits).
    end = len(plan['frames']) / fps
    chase = plan['intro'] + 1.0 < vt < end - plan['outro']
    # Off: shrunk, so that only points on its axis would count as inside.
    state['cutter'].location = (x, y, z + 0.5) if chase else (0, 0, -1000)
    state['cutter'].scale = (1, 1, 1) if chase else (1e-4,) * 3
    cam, target = state['camera'], state['target']
    cam.location = fr['cam']
    target.location = fr['look']
    cam_xy, rob_xy = (fr['cam'][0], fr['cam'][1]), (x, y)

    # Nothing thin and tall between the camera and the robot: a shaft post or
    # the gauge in front of it is hidden (on the far side they stay).
    for post, pxy in state['posts']:
        post.hide_render = lift_s < 0.01 or in_front(pxy, cam_xy, rob_xy, 1.0)
    gauge_hidden = lift_s < 0.01 or in_front(state['gauge_xy'], cam_xy, rob_xy, 0.8)
    for ob in state['gauge_parts'] + [state['gauge_fill'], state['gauge_marker'], state['baro_label']]:
        ob.hide_render = gauge_hidden
    # Barometer label just under the marker (in the lift shot it sits low
    # beside the robot, not over it, and stays in the frame).
    gx, gy = state['gauge_xy']
    state['baro_label'].location = (gx, gy, zb - 0.38)
    # Floor labels show only when the camera is far enough for the whole
    # label to fit in the frame (closer, they were cut off at its edge), not
    # in the intro's swoop, and pop when their floor is found.
    for k, txt in state['label_objects'].items():
        dist = (Vector(fr['cam']) - Vector((-1.0, 13.2, k * gap + 1.1))).length
        near = smooth((dist - 14.0) / 5.0) * smooth((vt - intro) / 0.6)
        txt.scale = (pops[k] * max(near, 0.001),) * 3
        txt.hide_render = near < 0.01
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
