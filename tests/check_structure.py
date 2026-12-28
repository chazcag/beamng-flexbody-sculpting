#!/usr/bin/env python3
"""Static checks for the flexbody sculpting demo. Standard library only.

Run from the repository root:  python3 tests/check_structure.py
"""
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V = os.path.join(ROOT, "example", "vehicles", "flexbody_sculpt_demo")
NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
passed = failed = 0


def check(cond, msg, detail=""):
    global passed, failed
    if cond:
        passed += 1
        print("  ok   " + msg)
    else:
        failed += 1
        print("  FAIL " + msg + ("  (%s)" % detail if detail != "" else ""))


def load(name):
    with open(os.path.join(V, name), encoding="utf-8") as f:
        return json.load(f)


def rows(section, header):
    return [r for r in section if isinstance(r, list) and r and isinstance(r[0], str) and not r[0].startswith(header)]


def node_props(section):
    """Return {name: props} with running defaults applied."""
    cur, out = {}, {}
    for r in section:
        if isinstance(r, dict):
            cur.update(r)
        elif isinstance(r, list) and r and r[0] != "id":
            out[r[0]] = (dict(cur), r[1:4])
    return out


def dae(name):
    root = ET.parse(os.path.join(V, name)).getroot()
    geo = root.find(".//c:geometry", NS)
    src = geo.find("c:mesh/c:source/c:float_array", NS)
    vals = [float(x) for x in src.text.split()]
    verts = list(zip(vals[0::3], vals[1::3], vals[2::3]))
    tri = geo.find("c:mesh/c:triangles", NS)
    idx = [int(x) for x in tri.find("c:p", NS).text.split()][0::2]
    tris = list(zip(idx[0::3], idx[1::3], idx[2::3]))
    mats = [m.get("name") for m in root.findall(".//c:library_materials/c:material", NS)]
    nodes = [n.get("name") for n in root.findall(".//c:visual_scene/c:node", NS)]
    images = root.findall(".//c:image", NS)
    return verts, tris, mats, nodes, geo.get("name"), images


def weld_by_position(verts, tris):
    """Merge vertices that share a position, so a sharp-edged mesh whose faces
    do not share vertex indices is still checked as one closed surface."""
    remap, welded, index = {}, [], {}
    for i, v in enumerate(verts):
        key = tuple(round(c, 5) for c in v)
        if key not in index:
            index[key] = len(welded)
            welded.append(v)
        remap[i] = index[key]
    return welded, [tuple(remap[i] for i in t) for t in tris]


def outward_and_closed(verts, tris, centre):
    bad = 0
    for a, b, c in tris:
        pa, pb, pc = verts[a], verts[b], verts[c]
        e1 = [pb[k] - pa[k] for k in range(3)]
        e2 = [pc[k] - pa[k] for k in range(3)]
        cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        cen = [(pa[k] + pb[k] + pc[k]) / 3 - centre[k] for k in range(3)]
        if sum(cr[k] * cen[k] for k in range(3)) <= 0:
            bad += 1
    directed = {}
    for t in tris:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            directed[(a, b)] = directed.get((a, b), 0) + 1
    und = {}
    for (a, b), n in directed.items():
        und[tuple(sorted((a, b)))] = und.get(tuple(sorted((a, b))), 0) + n
    open_edges = sum(1 for n in und.values() if n != 2)
    dup = sum(1 for n in directed.values() if n > 1)
    return bad, open_edges, dup


def main():
    print("JBeam")
    main_part = load("sculpt_demo.jbeam")["sculpt_demo"]
    body = load("sculpt_demo_body.jbeam")["sculpt_demo_body"]
    cages = load("sculpt_demo_cage.jbeam")
    check(main_part["slotType"] == "main", "main part has slotType main")
    check(body["slots"][1][0] == "sculpt_demo_cage", "body exposes the cage slot")

    body_nodes = node_props(body["nodes"])
    check(body_nodes["c0"][1] == [0.0, 0.0, 0.0], "reference node c0 is at the vehicle origin")
    check(body["refNodes"][1][0] == "c0", "refNodes ref is c0")
    rn = body["refNodes"][1]
    check(all(n in body_nodes for n in rn), "every refNodes entry names an existing body node", [n for n in rn if n not in body_nodes])
    ref, back, left, up = (body_nodes[n][1] for n in rn[:4])
    check(back[0] == ref[0] and back[2] == ref[2] and back[1] > ref[1], "back ref node is directly behind ref (same X and Z)", (ref, back))
    check(left[1] == ref[1] and left[2] == ref[2] and left[0] > ref[0], "left ref node is directly left of ref (same Y and Z)", (ref, left))
    check(up[0] == ref[0] and up[1] == ref[1] and up[2] > ref[2], "up ref node is directly above ref (same X and Y)", (ref, up))
    check(body["flexbodies"][1] == ["sculpt_demo_body", ["sculpt_demo_body"]], "body mesh bound to the body group")

    mats = load("main.materials.json")
    for key, group, collide in (("sculpt_demo_cage_visual", "cage_nodes", False),
                                ("sculpt_demo_cage_contact", "cage_contact_nodes", True)):
        p = cages[key]
        nodes = node_props(p["nodes"])
        cage = {n: v for n, v in nodes.items()}
        check(len(cage) == 42, "%s has 42 nodes" % key, len(cage))
        check(all(n.startswith("cg_") for n in cage), "%s node names use the cg_ prefix" % key)
        check(all(v[0].get("group") == group for v in cage.values()), "%s nodes are in group %s" % (key, group))
        check(all(bool(v[0].get("collision")) == collide for v in cage.values()), "%s collision flag is %s" % (key, collide))
        check(all(v[0].get("selfCollision") is False for v in cage.values()), "%s selfCollision is false" % key)
        if collide:
            check(all(v[0].get("staticCollision") is True for v in cage.values()), "%s staticCollision is true" % key)
        fb = p["flexbodies"][1]
        check(fb[1] == [group], "%s flexbody bound only to %s" % (key, group), fb)
        beams = rows(p["beams"], "id")
        tether = [b for b in beams if "c0" in (b[0], b[1])]
        check(len(tether) == 4, "%s has 4 tethers to c0" % key, len(tether))
        ids = set(cage) | {"c0"}
        dangling = [b for b in beams if b[0] not in ids or b[1] not in ids]
        check(not dangling, "%s beams reference existing nodes" % key, dangling[:3])
        ctrl = p["controller"][1]
        check(ctrl[0] == "cageServo" and ctrl[1]["cageGroup"] == group, "%s loads cageServo for its group" % key)
        if collide:
            tris = rows(p["triangles"], "id")
            props = [r for r in p["triangles"] if isinstance(r, dict)]
            check(len(tris) == 80, "contact cage has 80 triangles", len(tris))
            check(any(d.get("triangleType") == "NONCOLLIDABLE" for d in props), "contact cage triangles are NONCOLLIDABLE")
            check(all(d.get("dragCoef", 0) == 0 and d.get("liftCoef", 0) == 0 for d in props), "contact cage triangles have zero drag and lift")
            pos = {n: v[1] for n, v in cage.items()}
            bad = 0
            for a, b, c in tris:
                pa, pb, pc = pos[a], pos[b], pos[c]
                e1 = [pb[k] - pa[k] for k in range(3)]
                e2 = [pc[k] - pa[k] for k in range(3)]
                cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
                cen = [(pa[k] + pb[k] + pc[k]) / 3 - o for k, o in enumerate((0.0, 0.0, 1.9))]
                if sum(cr[k] * cen[k] for k in range(3)) <= 0:
                    bad += 1
            check(bad == 0, "contact cage triangles wind counter-clockwise from outside", bad)
        else:
            check("triangles" not in p, "visual cage has no triangles")
        # rest cage is the sphere of radius 0.75 about (0, 0, 1.9)
        radii = [math.dist(v[1], (0.0, 0.0, 1.9)) for v in cage.values()]
        check(max(abs(r - 0.75) for r in radii) < 2e-4, "%s rest nodes lie on the radius-0.75 sphere" % key)

    print("meshes and materials")
    for fname, centre, mesh in (("sculpt_demo_body.dae", (0, 0, 0.6), "sculpt_demo_body"),
                                ("sculpt_demo_orb.dae", (0, 0, 1.9), "sculpt_demo_orb"),
                                ("sculpt_demo_orb_contact.dae", (0, 0, 1.9), "sculpt_demo_orb_contact")):
        verts, tris, dmats, nodes, gname, images = dae(fname)
        check(gname == mesh and mesh in nodes, "%s geometry and node are named %s" % (fname, mesh))
        bad, _, _ = outward_and_closed(verts, tris, centre)
        welded, welded_tris = weld_by_position(verts, tris)
        _, open_edges, dup = outward_and_closed(welded, welded_tris, centre)
        check(bad == 0, "%s triangles face outward" % fname, bad)
        check(open_edges == 0 and dup == 0, "%s is closed and consistently oriented" % fname, "open=%s dup=%s" % (open_edges, dup))
        check(all(m in mats for m in dmats), "%s materials exist in main.materials.json" % fname, dmats)
        check(not images, "%s references no texture images" % fname)
        if mesh == "sculpt_demo_body":
            xs = [v[0] for v in verts]
            ys = [v[1] for v in verts]
            zs = [v[2] for v in verts]
            check(abs(min(xs) + 1.10) < 1e-4 and abs(max(xs) - 1.10) < 1e-4, "body mesh is 2.20 m wide", (min(xs), max(xs)))
            check(abs(min(ys) + 1.50) < 1e-4 and abs(max(ys) - 1.50) < 1e-4, "body mesh is 3.00 m long", (min(ys), max(ys)))
            check(abs(min(zs) - 0.05) < 1e-4 and abs(max(zs) - 1.15) < 1e-4, "body mesh runs from z 0.05 to the top at z 1.15", (min(zs), max(zs)))
            unique = {tuple(round(c, 5) for c in v) for v in verts}
            corners = {(x, y, z) for x in (-1.1, 1.1) for y in (-1.5, 1.5) for z in (0.05, 1.15)}
            check(unique == corners, "body mesh is a rectangular box: every vertex is one of the 8 sharp corners", sorted(unique))
            on_face = all(
                abs(abs(v[0]) - 1.10) < 1e-4 or abs(abs(v[1]) - 1.50) < 1e-4 or abs(v[2] - 1.15) < 1e-4 or abs(v[2] - 0.05) < 1e-4
                for v in verts
            )
            check(on_face, "body mesh vertices lie on the flat faces of the box")
        if mesh != "sculpt_demo_body":
            radii = [math.dist(v, (0.0, 0.0, 1.9)) for v in verts]
            check(max(abs(r - 0.75) for r in radii) < 1e-4, "%s matches the rest cage sphere" % fname)
    flex = {cages[k]["flexbodies"][1][0] for k in cages}
    check(flex == {"sculpt_demo_orb", "sculpt_demo_orb_contact"}, "cage flexbodies name the generated meshes", flex)

    print("configs and inputs")
    for pc, part in (("default.pc", "sculpt_demo_cage_visual"), ("contact.pc", "sculpt_demo_cage_contact")):
        d = load(pc)
        check(d["parts"].get("sculpt_demo_cage") == part, "%s selects %s" % (pc, part))
    print("info files")
    info = load("info.json")
    check("configs" not in info, "info.json has no configs object (per-config data lives in info_<config>.json)")
    for pc in ("default", "contact"):
        fn = "info_%s.json" % pc
        exists = os.path.isfile(os.path.join(V, fn))
        check(exists, "%s exists" % fn)
        if exists:
            ci = load(fn)
            check(isinstance(ci.get("Configuration"), str) and ci["Configuration"], "%s has a Configuration name" % fn)
    check(info.get("default_pc") == "default" and os.path.isfile(os.path.join(V, "default.pc")), "default_pc names an existing configuration")

    actions = load("input_actions.json")
    binds = load(os.path.join("inputmaps", "keyboard.json"))["bindings"]
    check(all(b["action"] in actions for b in binds), "keyboard bindings refer to defined actions")

    print("links and hygiene")
    for dp, _, fs in os.walk(ROOT):
        for f in fs:
            if f.endswith(".md"):
                path = os.path.join(dp, f)
                text = open(path, encoding="utf-8").read()
                for link in re.findall(r"\]\(([^)]+)\)", text):
                    if link.startswith("http") or link.startswith("#"):
                        continue
                    target = os.path.normpath(os.path.join(dp, link.split("#")[0]))
                    check(os.path.exists(target), "link %s in %s resolves" % (link, os.path.relpath(path, ROOT)))
    check(os.path.isfile(os.path.join(ROOT, "LICENSE")), "license file exists")
    bad_refs = []
    for dp, _, fs in os.walk(ROOT):
        for f in fs:
            if f.endswith((".md", ".lua", ".py", ".json", ".jbeam", ".dae")):
                t = open(os.path.join(dp, f), encoding="utf-8", errors="replace").read()
                if "/workspace/" in t and f.endswith((".md", ".json", ".jbeam", ".dae")):
                    bad_refs.append(f)
    check(not bad_refs, "docs contain no local /workspace paths", bad_refs)

    print("%d passed, %d failed" % (passed, failed))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
