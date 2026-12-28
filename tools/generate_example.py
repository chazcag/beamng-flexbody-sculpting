#!/usr/bin/env python3
"""Generate the flexbody sculpting demo vehicle (meshes, JBeam, materials).

Pure standard library. Deterministic: running it again rewrites the same files.

Outputs, under example/vehicles/flexbody_sculpt_demo/:
  sculpt_demo_body.dae            opaque host body (rounded box)
  sculpt_demo_orb.dae             sculpted sphere flexbody, non-colliding cage
  sculpt_demo_orb_contact.dae     same sphere, contact cage material
  sculpt_demo.jbeam               main part and slots
  sculpt_demo_body.jbeam          host body nodes, beams, triangles
  sculpt_demo_cage.jbeam          42-node cages (visual and contact) + flexbodies
  main.materials.json             flat-colour PBR materials (no textures)
  default.pc, contact.pc          configurations

Coordinate convention (BeamNG vehicle space): +X left, +Y back, +Z up, nose is -Y.
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "example", "vehicles", "flexbody_sculpt_demo"))

# ---------------------------------------------------------------- geometry
# Host body: rounded box, half extents and corner radius.
BODY_HX, BODY_HY, BODY_HZ, BODY_R = 1.10, 1.50, 0.55, 0.25
BODY_CZ = 0.60                       # body centre height
BODY_TOP = BODY_CZ + BODY_HZ         # 1.15

# Sculpted sphere rest pose: sits on top of the body, touching it.
ORB_R = 0.75
ORB_C = (0.0, 0.0, BODY_TOP + ORB_R)  # (0, 0, 1.90)

CAGE_NODE_WEIGHT = 0.35
CAGE_SPRING, CAGE_DAMP = 5.0, 1.25
TETHER_SPRING, TETHER_DAMP = 0.25, 0.08


def rounded_box_point(d):
    """Map a unit direction to the surface of the rounded box (centred at origin)."""
    dx, dy, dz = d
    hx, hy, hz, r = BODY_HX, BODY_HY, BODY_HZ, BODY_R
    # Ray from centre along d to the box shrunk by r, then offset by r along the
    # direction from the inner box to the hit point.
    ix, iy, iz = hx - r, hy - r, hz - r
    ts = []
    for comp, half in ((dx, ix), (dy, iy), (dz, iz)):
        if abs(comp) > 1e-12:
            ts.append(half / abs(comp))
    t = min(ts)
    px, py, pz = dx * t, dy * t, dz * t
    # clamp to inner box (ray hit is on the inner box surface by construction)
    qx = max(-ix, min(ix, px))
    qy = max(-iy, min(iy, py))
    qz = max(-iz, min(iz, pz))
    # point on outer surface: move from inner point toward the ray direction until
    # distance r from the inner box. Use the direction from q to p extended.
    vx, vy, vz = px - qx, py - qy, pz - qz
    vl = math.sqrt(vx * vx + vy * vy + vz * vz)
    if vl < 1e-9:
        # inside a face region: offset along the face normal
        ax = max(range(3), key=lambda i: abs((px, py, pz)[i]) / (ix, iy, iz)[i])
        n = [0.0, 0.0, 0.0]
        n[ax] = math.copysign(1.0, (px, py, pz)[ax])
        return (qx + r * n[0], qy + r * n[1], qz + r * n[2])
    return (qx + r * vx / vl, qy + r * vy / vl, qz + r * vz / vl)


def cube_sphere(n):
    """Points of a cube-sphere: n x n grid per cube face, mapped to directions."""
    faces = []
    for axis in range(3):
        for sign in (1, -1):
            faces.append((axis, sign))
    pts = {}
    grids = []
    for axis, sign in faces:
        grid = []
        for i in range(n):
            row = []
            for j in range(n):
                u = -1.0 + 2.0 * i / (n - 1)
                v = -1.0 + 2.0 * j / (n - 1)
                c = [0.0, 0.0, 0.0]
                c[axis] = float(sign)
                c[(axis + 1) % 3] = u
                c[(axis + 2) % 3] = v
                l = math.sqrt(sum(x * x for x in c))
                d = tuple(x / l for x in c)
                key = tuple(round(x, 6) for x in d)
                if key not in pts:
                    pts[key] = d
                row.append(key)
            grid.append(row)
        grids.append(((axis, sign), grid))
    return pts, grids


def build_body_mesh(n=9):
    pts, grids = cube_sphere(n)
    keys = sorted(pts)
    index = {k: i for i, k in enumerate(keys)}
    verts, norms = [], []
    for k in keys:
        p = rounded_box_point(pts[k])
        verts.append((p[0], p[1], p[2] + BODY_CZ))
        norms.append(pts[k])
    tris = []
    for (axis, sign), grid in grids:
        for i in range(n - 1):
            for j in range(n - 1):
                a = index[grid[i][j]]
                b = index[grid[i + 1][j]]
                c = index[grid[i + 1][j + 1]]
                d = index[grid[i][j + 1]]
                tris.append((a, b, c))
                tris.append((a, c, d))
    tris = fix_winding(verts, tris, (0.0, 0.0, BODY_CZ))
    return verts, norms, tris


def build_uv_sphere(radius, centre, segs=32, rings=20):
    verts, norms = [], []
    for r in range(rings + 1):
        phi = math.pi * 0.5 - math.pi * (r / rings)
        cp, sp = math.cos(phi), math.sin(phi)
        for s in range(segs):
            th = 2.0 * math.pi * (s / segs)
            nx, ny, nz = cp * math.cos(th), cp * math.sin(th), sp
            verts.append((centre[0] + radius * nx, centre[1] + radius * ny, centre[2] + radius * nz))
            norms.append((nx, ny, nz))
    tris = []
    for r in range(rings):
        for s in range(segs):
            sn = (s + 1) % segs
            i00, i01 = r * segs + s, r * segs + sn
            i10, i11 = (r + 1) * segs + s, (r + 1) * segs + sn
            if r == 0:
                tris.append((i00, i10, i11))
            elif r == rings - 1:
                tris.append((i00, i10, i01))
            else:
                tris.append((i00, i10, i11))
                tris.append((i00, i11, i01))
    # drop degenerate pole triangles
    tris = [t for t in tris if len(set(t)) == 3 and tri_area(verts, t) > 1e-12]
    tris = fix_winding(verts, tris, centre)
    # weld duplicate positions (pole rings, seam)
    remap, welded, wnorms = {}, [], []
    new_tris = []
    for t in tris:
        nt = []
        for vi in t:
            key = tuple(round(x, 6) for x in verts[vi])
            if key not in remap:
                remap[key] = len(welded)
                welded.append(verts[vi])
                wnorms.append(norms[vi])
            nt.append(remap[key])
        new_tris.append(tuple(nt))
    return welded, wnorms, new_tris


def tri_area(verts, t):
    a, b, c = (verts[i] for i in t)
    e1 = [b[k] - a[k] for k in range(3)]
    e2 = [c[k] - a[k] for k in range(3)]
    cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
    return 0.5 * math.sqrt(sum(x * x for x in cr))


def fix_winding(verts, tris, centre):
    out = []
    for t in tris:
        a, b, c = (verts[i] for i in t)
        e1 = [b[k] - a[k] for k in range(3)]
        e2 = [c[k] - a[k] for k in range(3)]
        cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        cen = [(a[k] + b[k] + c[k]) / 3.0 - centre[k] for k in range(3)]
        if sum(cr[k] * cen[k] for k in range(3)) < 0:
            t = (t[0], t[2], t[1])
        out.append(tuple(t))
    return out


# ---------------------------------------------------------------- COLLADA
def write_dae(path, objects):
    """objects: list of (node_name, material_name, verts, norms, tris, colour)."""
    mats = []
    for o in objects:
        if o[1] not in [m[0] for m in mats]:
            mats.append((o[1], o[5]))
    L = ['<?xml version="1.0" encoding="utf-8"?>',
         '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
         '  <asset>', '    <unit name="meter" meter="1"/>', '    <up_axis>Z_UP</up_axis>', '  </asset>',
         '  <library_effects>']
    for m, col in mats:
        L += ['    <effect id="%s-effect">' % m,
              '      <profile_COMMON><technique sid="common"><lambert>',
              '        <diffuse><color sid="diffuse">%s 1</color></diffuse>' % col,
              '      </lambert></technique></profile_COMMON>', '    </effect>']
    L += ['  </library_effects>', '  <library_materials>']
    for m, col in mats:
        L += ['    <material id="%s-material" name="%s">' % (m, m),
              '      <instance_effect url="#%s-effect"/>' % m, '    </material>']
    L += ['  </library_materials>', '  <library_geometries>']
    for name, mat, V, N, T, col in objects:
        pos = " ".join("%.5f" % x for v in V for x in v)
        nor = " ".join("%.5f" % x for v in N for x in v)
        p = " ".join("%d %d" % (i, i) for t in T for i in t)
        L += ['    <geometry id="%s-mesh" name="%s">' % (name, name), '      <mesh>',
              '        <source id="%s-positions">' % name,
              '          <float_array id="%s-positions-array" count="%d">%s</float_array>' % (name, len(V) * 3, pos),
              '          <technique_common>',
              '            <accessor source="#%s-positions-array" count="%d" stride="3">' % (name, len(V)),
              '              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>',
              '            </accessor>', '          </technique_common>', '        </source>',
              '        <source id="%s-normals">' % name,
              '          <float_array id="%s-normals-array" count="%d">%s</float_array>' % (name, len(N) * 3, nor),
              '          <technique_common>',
              '            <accessor source="#%s-normals-array" count="%d" stride="3">' % (name, len(N)),
              '              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>',
              '            </accessor>', '          </technique_common>', '        </source>',
              '        <vertices id="%s-vertices">' % name,
              '          <input semantic="POSITION" source="#%s-positions"/>' % name,
              '        </vertices>',
              '        <triangles material="%s-material" count="%d">' % (mat, len(T)),
              '          <input semantic="VERTEX" source="#%s-vertices" offset="0"/>' % name,
              '          <input semantic="NORMAL" source="#%s-normals" offset="1"/>' % name,
              '          <p>%s</p>' % p, '        </triangles>', '      </mesh>', '    </geometry>']
    L += ['  </library_geometries>', '  <library_visual_scenes>',
          '    <visual_scene id="Scene" name="Scene">']
    for name, mat, V, N, T, col in objects:
        L += ['      <node id="%s" name="%s" type="NODE">' % (name, name),
              '        <matrix sid="transform">1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</matrix>',
              '        <instance_geometry url="#%s-mesh" name="%s">' % (name, name),
              '          <bind_material>', '            <technique_common>',
              '              <instance_material symbol="%s-material" target="#%s-material"/>' % (mat, mat),
              '            </technique_common>', '          </bind_material>',
              '        </instance_geometry>', '      </node>']
    L += ['    </visual_scene>', '  </library_visual_scenes>', '  <scene>',
          '    <instance_visual_scene url="#Scene"/>', '  </scene>', '</COLLADA>', '']
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(L))


# ---------------------------------------------------------------- JBeam
def r4(x):
    return round(x, 4) + 0.0


def body_part():
    hx, hy = BODY_HX, BODY_HY
    zb, zt = BODY_CZ - BODY_HZ, BODY_TOP
    zm = BODY_CZ
    nodes = [
        ["id", "posX", "posY", "posZ"],
        {"nodeMaterial": "|NM_METAL"},
        {"frictionCoef": 0.6},
        {"collision": True},
        {"selfCollision": False},
        {"group": "sculpt_demo_body"},
        {"nodeWeight": 30.0},
        ["c0", 0.0, 0.0, 0.0],  # reference node at the vehicle origin
        ["cf", 0.0, -0.9, zm],
        ["cb", 0.0, 0.9, 0.0],  # back ref node, level with c0
        ["cl", 0.7, 0.0, 0.0],  # left ref node, level with c0
        ["cr", -0.7, 0.0, zm],
        ["top", 0.0, 0.0, zt],
        ["bot", 0.0, 0.0, zb],
    ]
    corners = {}
    for sx, xn in ((1, "l"), (-1, "r")):
        for sy, yn in ((-1, "f"), (1, "b")):
            for z, zn in ((zt, "u"), (zb, "d")):
                nm = "k_%s%s%s" % (yn, xn, zn)
                corners[(sx, sy, zn)] = nm
                nodes.append([nm, r4(sx * hx), r4(sy * hy), r4(z)])
    nodes.append({"group": ""})

    beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": 4.0e6, "beamDamp": 600.0, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"},
    ]
    names = [n[0] for n in nodes if isinstance(n, list) and isinstance(n[0], str) and n[0] != "id"]
    pairs = set()
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            pairs.add((names[i], names[j]))
    for a, b in sorted(pairs):
        beams.append([a, b])

    tris = [["id1:", "id2:", "id3:"], {"groundModel": "metal"}]
    K = corners
    faces = [
        # top (+z), bottom (-z), front (-y), back (+y), left (+x), right (-x)
        [K[(1, -1, "u")], K[(-1, -1, "u")], K[(-1, 1, "u")], K[(1, 1, "u")]],
        [K[(1, -1, "d")], K[(1, 1, "d")], K[(-1, 1, "d")], K[(-1, -1, "d")]],
        [K[(1, -1, "u")], K[(1, -1, "d")], K[(-1, -1, "d")], K[(-1, -1, "u")]],
        [K[(1, 1, "u")], K[(-1, 1, "u")], K[(-1, 1, "d")], K[(1, 1, "d")]],
        [K[(1, -1, "u")], K[(1, 1, "u")], K[(1, 1, "d")], K[(1, -1, "d")]],
        [K[(-1, -1, "u")], K[(-1, -1, "d")], K[(-1, 1, "d")], K[(-1, 1, "u")]],
    ]
    pos = {n[0]: n[1:4] for n in nodes if isinstance(n, list) and isinstance(n[0], str) and n[0] != "id"}
    for f in faces:
        for t in ((f[0], f[1], f[2]), (f[0], f[2], f[3])):
            a, b, c = (pos[x] for x in t)
            e1 = [b[k] - a[k] for k in range(3)]
            e2 = [c[k] - a[k] for k in range(3)]
            cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
            cen = [(a[k] + b[k] + c[k]) / 3.0 for k in range(3)]
            cen[2] -= zm
            if sum(cr[k] * cen[k] for k in range(3)) < 0:
                t = (t[0], t[2], t[1])
            tris.append(list(t))

    return {
        "information": {"authors": "", "name": "Sculpt Demo Body", "value": 1000},
        "slotType": "sculpt_demo_body",
        "slots": [
            ["type", "default", "description"],
            ["sculpt_demo_cage", "sculpt_demo_cage_visual", "Sculpted Cage"],
        ],
        "refNodes": [
            ["ref:", "back:", "left:", "up:", "leftCorner:", "rightCorner:"],
            ["c0", "cb", "cl", "top", "k_flu", "k_fru"],
        ],
        "cameraChase": {"distance": 7.0, "distanceMin": 3.0, "offset": {"x": 0, "y": 0, "z": 1.0}, "fov": 65},
        "cameraExternal": {"distance": 7.0, "distanceMin": 3.0, "offset": {"x": 0, "y": 0, "z": 0.8}, "fov": 65},
        "flexbodies": [
            ["mesh", "[group]:", "nonFlexMaterials"],
            ["sculpt_demo_body", ["sculpt_demo_body"]],
        ],
        "nodes": nodes,
        "beams": beams,
        "triangles": tris,
    }


def cage_layout():
    """42 nodes: top pole, 5 rings x 8, bottom pole, on the rest sphere."""
    cx, cy, cz = ORB_C
    nodes = [("cg_top", (cx, cy, cz + ORB_R))]
    rings = []
    for r in range(1, 6):
        phi = math.pi * 0.5 - math.pi * (r / 6.0)
        cp, sp = math.cos(phi), math.sin(phi)
        row = []
        for s in range(8):
            th = 2.0 * math.pi * s / 8.0
            nm = "cg_r%d_%d" % (r, s)
            nodes.append((nm, (cx + ORB_R * cp * math.cos(th), cy + ORB_R * cp * math.sin(th), cz + ORB_R * sp)))
            row.append(nm)
        rings.append(row)
    nodes.append(("cg_bot", (cx, cy, cz - ORB_R)))
    beams = []
    for s in range(8):
        beams.append(("cg_top", rings[0][s]))
    for r in range(5):
        for s in range(8):
            beams.append((rings[r][s], rings[r][(s + 1) % 8]))
            if r < 4:
                beams.append((rings[r][s], rings[r + 1][s]))
                beams.append((rings[r][s], rings[r + 1][(s + 1) % 8]))
    for s in range(8):
        beams.append(("cg_bot", rings[4][s]))
    tris = []
    for s in range(8):
        tris.append(("cg_top", rings[0][s], rings[0][(s + 1) % 8]))
    for r in range(4):
        for s in range(8):
            s1 = (s + 1) % 8
            tris.append((rings[r][s], rings[r + 1][s], rings[r + 1][s1]))
            tris.append((rings[r][s], rings[r + 1][s1], rings[r][s1]))
    for s in range(8):
        tris.append(("cg_bot", rings[4][(s + 1) % 8], rings[4][s]))
    pos = dict(nodes)
    fixed = []
    for t in tris:
        a, b, c = (pos[x] for x in t)
        e1 = [b[k] - a[k] for k in range(3)]
        e2 = [c[k] - a[k] for k in range(3)]
        cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        cen = [(a[k] + b[k] + c[k]) / 3.0 - ORB_C[k] for k in range(3)]
        if sum(cr[k] * cen[k] for k in range(3)) < 0:
            t = (t[0], t[2], t[1])
        fixed.append(t)
    tethers = [(rings[2][s], "c0") for s in (0, 2, 4, 6)]
    return nodes, beams, fixed, tethers


VARIABLES = [
    ["name", "type", "unit", "category", "default", "min", "max", "title", "description"],
    ["$sculptStretch", "range", "%", "Sculpt Demo", 100, 0, 200, "Stretch Amount",
     "How far the sphere stretches along the demo axis at full morph (0% = stays a sphere)", {"stepDis": 10}],
    ["$sculptPeriod", "range", "s", "Sculpt Demo", 6, 2, 20, "Demo Cycle Period",
     "Seconds for one sphere-stretch-sphere cycle in the automatic demo mode", {"stepDis": 1}],
]


def cage_part(contact):
    nodes_l, beams_l, tris_l, tethers = cage_layout()
    group = "cage_contact_nodes" if contact else "cage_nodes"
    if contact:
        flags = [
            {"nodeMaterial": "|NM_GLASS"},
            {"frictionCoef": 0.08},
            {"collision": True},
            {"staticCollision": True},
            {"selfCollision": False},
            {"group": group},
            {"nodeWeight": CAGE_NODE_WEIGHT},
        ]
    else:
        flags = [
            {"nodeMaterial": "|NM_GLASS"},
            {"frictionCoef": 0.0},
            {"collision": False},
            {"selfCollision": False},
            {"group": group},
            {"nodeWeight": CAGE_NODE_WEIGHT},
        ]
    nodes = [["id", "posX", "posY", "posZ"]] + flags
    for nm, p in nodes_l:
        nodes.append([nm, r4(p[0]), r4(p[1]), r4(p[2])])
    nodes.append({"group": ""})

    beams = [
        ["id1:", "id2:"],
        {"beamPrecompression": 1, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0},
        {"beamSpring": CAGE_SPRING, "beamDamp": CAGE_DAMP, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"},
    ]
    beams += [list(b) for b in beams_l]
    beams.append({"beamSpring": TETHER_SPRING, "beamDamp": TETHER_DAMP, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"})
    beams += [list(b) for b in tethers]

    mesh = "sculpt_demo_orb_contact" if contact else "sculpt_demo_orb"
    part = {
        "information": {
            "authors": "",
            "name": "Contact Cage (colliding nodes)" if contact else "Visual Cage (non-colliding)",
            "value": 500,
        },
        "slotType": "sculpt_demo_cage",
        "variables": VARIABLES,
        "controller": [
            ["fileName"],
            ["cageServo", {
                "cageGroup": group,
                "nodePrefix": "cg_",
                "refNode": "c0",
                "contact": contact,
                "stretch": "$sculptStretch",
                "period": "$sculptPeriod",
            }],
        ],
        "flexbodies": [
            ["mesh", "[group]:", "nonFlexMaterials"],
            [mesh, [group]],
        ],
        "nodes": nodes,
        "beams": beams,
    }
    if contact:
        # NONCOLLIDABLE: host nodes pass through the shell while it collapses into
        # the body, and other vehicles are not stopped by the shell either.
        # Aero coefficients are zero so the shell does not act as a wing.
        tris = [
            ["id1:", "id2:", "id3:"],
            {"triangleType": "NONCOLLIDABLE", "dragCoef": 0, "liftCoef": 0},
        ]
        tris += [list(t) for t in tris_l]
        part["triangles"] = tris
    return part


def main_part():
    return {
        "information": {"authors": "", "name": "Flexbody Sculpt Demo", "value": 1000},
        "slotType": "main",
        "slots": [
            ["type", "default", "description"],
            ["sculpt_demo_body", "sculpt_demo_body", "Body", {"coreSlot": True}],
        ],
        "controller": [
            ["fileName"],
            ["sculptHost"],
        ],
    }


def material(name, color, rough, metal, translucent=False, opacity=1.0, cubemap=False, clearcoat=0.0):
    stage = {
        "baseColorFactor": [color[0], color[1], color[2], opacity],
        "roughnessFactor": rough,
        "metallicFactor": metal,
    }
    m = {
        "name": name, "mapTo": name, "class": "Material",
        "Stages": [stage, {}, {}, {}],
        "materialTag0": "beamng", "materialTag1": "vehicle",
        "version": 1.5,
    }
    if clearcoat:
        stage["clearCoatFactor"] = clearcoat
        stage["clearCoatRoughnessFactor"] = 0.02
    if translucent:
        m["translucent"] = True
        m["translucentBlendOp"] = "LerpAlpha"
        stage["opacityFactor"] = opacity
        m["castShadows"] = False
        m["doubleSided"] = False
    if cubemap:
        m["dynamicCubemap"] = True
    return m


def dump(path, obj):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")


def main():
    os.makedirs(OUT, exist_ok=True)
    bv, bn, bt = build_body_mesh()
    write_dae(os.path.join(OUT, "sculpt_demo_body.dae"),
              [("sculpt_demo_body", "sculpt_demo_body_mat", bv, bn, bt, "0.55 0.57 0.60")])
    ov, on, ot = build_uv_sphere(ORB_R, ORB_C)
    write_dae(os.path.join(OUT, "sculpt_demo_orb.dae"),
              [("sculpt_demo_orb", "sculpt_demo_orb_glass", ov, on, ot, "0.85 0.94 1.0")])
    write_dae(os.path.join(OUT, "sculpt_demo_orb_contact.dae"),
              [("sculpt_demo_orb_contact", "sculpt_demo_orb_contact_mat", ov, on, ot, "0.95 0.75 0.35")])

    dump(os.path.join(OUT, "sculpt_demo.jbeam"), {"sculpt_demo": main_part()})
    dump(os.path.join(OUT, "sculpt_demo_body.jbeam"), {"sculpt_demo_body": body_part()})
    dump(os.path.join(OUT, "sculpt_demo_cage.jbeam"), {
        "sculpt_demo_cage_visual": cage_part(False),
        "sculpt_demo_cage_contact": cage_part(True),
    })
    dump(os.path.join(OUT, "main.materials.json"), {
        "sculpt_demo_body_mat": material("sculpt_demo_body_mat", (0.55, 0.57, 0.60), 0.35, 0.6, clearcoat=0.3),
        "sculpt_demo_orb_glass": material("sculpt_demo_orb_glass", (0.85, 0.94, 1.0), 0.02, 0.15,
                                          translucent=True, opacity=0.22, cubemap=True, clearcoat=1.0),
        "sculpt_demo_orb_contact_mat": material("sculpt_demo_orb_contact_mat", (0.95, 0.75, 0.35), 0.25, 0.2,
                                                translucent=True, opacity=0.55, cubemap=False, clearcoat=0.5),
    })
    base_pc = {
        "format": 2,
        "model": "flexbody_sculpt_demo",
        "mainPartName": "sculpt_demo",
        "parts": {"sculpt_demo_body": "sculpt_demo_body", "sculpt_demo_cage": "sculpt_demo_cage_visual"},
    }
    dump(os.path.join(OUT, "default.pc"), base_pc)
    contact_pc = json.loads(json.dumps(base_pc))
    contact_pc["parts"]["sculpt_demo_cage"] = "sculpt_demo_cage_contact"
    dump(os.path.join(OUT, "contact.pc"), contact_pc)
    nl, bl, tl, te = cage_layout()
    print("body mesh: %d verts, %d tris" % (len(bv), len(bt)))
    print("orb mesh: %d verts, %d tris" % (len(ov), len(ot)))
    print("cage: %d nodes, %d neighbour beams, %d tethers, %d triangles" % (len(nl), len(bl), len(te), len(tl)))


if __name__ == "__main__":
    main()
