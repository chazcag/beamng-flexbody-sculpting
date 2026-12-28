# Changelog

## 2026-12-28 — License

- Licensed the project under the GNU General Public License v2.0.

## 2026-12-28 — Initial release

- Added `README.md`, and copied the guides into `docs/`:
  - `docs/REALTIME_FLEXBODY_SCULPTING_v2.md`.
  - `docs/REALTIME_FLEXBODY_SCULPTING.md`, the earlier guide.
- Added `example/`, a generic demo vehicle (`flexbody_sculpt_demo`): passive rounded-box body, 42-node visual cage and 42-node contact cage, sphere flexbodies, flat-colour materials, two configurations, and two input actions (J collapse, L cycle mode).
- Added `example/vehicles/flexbody_sculpt_demo/lua/controller/cageServo.lua`, a generic 2,000 Hz PD + I servo following the v2 guide, with an example sphere-to-ellipsoid target and collapse.
- Added `example/vehicles/flexbody_sculpt_demo/lua/controller/sculptHost.lua`, which demonstrates excluding cage nodes from host node sums.
- Added `tools/generate_example.py`, which regenerates the demo meshes, JBeam, materials, and configurations.
- Added `tests/check_structure.py`, `tests/test_cage_servo.lua`, and `tests/README.md`.
- Cage neighbour beams were softened from the earlier guide's 10.0 / 2.5 to 5.0 / 1.25, and tethers from 0.5 / 0.15 to 0.25 / 0.08, because the offline simulation showed a sustained oscillation of the collapsed knot at the stiffer values.
