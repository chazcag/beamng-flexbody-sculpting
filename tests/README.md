# Offline tests

Run everything from the repository root:

```bash
python3 tests/check_structure.py
BEAMNG_HARNESS=/path/to/beamng-harness lua5.1 tests/test_cage_servo.lua
BEAMNG_HARNESS=/path/to/beamng-harness luajit tests/test_cage_servo.lua
python3 tools/generate_example.py   # regenerates the example; output should not change
```

## `check_structure.py`

Standard-library Python. Checks the demo's JBeam (node counts, groups, collision flags, flexbody bindings, tethers, dangling beams, triangle type and winding), the DAE meshes (names, outward winding, closed surfaces, material names, no textures, sphere matches the rest cage), configurations, info files (no `configs` object in `info.json`, one `info_<config>.json` per configuration), refNodes (existing and aligned nodes), input bindings, relative links in the Markdown files, and that the license file exists.

## `test_cage_servo.lua`

Loads the real `cageServo.lua` and `sculptHost.lua` in the shared BeamNG mock harness and integrates the cage nodes with the harness spring-damper beam solver and gravity, with the host nodes held fixed.

The shared BeamNG mock harness is not included in this repository. Set `BEAMNG_HARNESS` to the directory that contains `vlua.lua`. Without the harness, the Lua tests cannot run; the structure check does not need it.

Covered:

- 42 cage nodes are found, and the host controller excludes them from its mass sum.
- Standstill hold of the rest sphere, and no standstill jitter.
- Stretch at full morph, thinning across the stretch axis, and staying above the body.
- Return to the sphere.
- Collapse into a tiny knot inside the body, no collapsed oscillation, and showing the shape again.
- Automatic demo cycle and speed-driven morph.
- Following a host acceleration of 20 m/s².
- Contact cage: hold, reaction force returned to the host anchor, collapse.
- Visual cage: no reaction force on the host.
- Finite node states and no force API errors.

## Limits

The mock does not reproduce BeamNG collision, contacts, flexbody skinning, materials, or rendering. The demo has not been run in the game. In-game checks still needed: spawn without a snap, visual smoothness, collapsed shape hidden inside the body, and, for the contact cage, resting on terrain, being hit, and collapsing without snagging on the body.
