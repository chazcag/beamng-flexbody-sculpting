# Changelog

## 2026-12-28 — Sharp box body and documentation updates

- Replaced the demo host body's rounded visual mesh with a rectangular box that has flat faces and sharp edges. The box is 2.20 m wide, 3.00 m long, and 1.10 m tall (x ±1.10, y ±1.50, z 0.05 to 1.15). The top stays at z = 1.15, so the sphere and cage remain aligned with it, and the collapsed knot stays inside the body.
- Updated `tools/generate_example.py` to build that box, with separate vertices and face normals on each side so the edges are not smoothed.
- Updated `README.md`: "The idea in one paragraph" is now "The idea", and the demo body is described as a rectangular box.
- Removed statements that the demo had not been checked in game or still needed in-game verification, from `README.md`, `example/README.md`, `tests/README.md`, and `tests/test_cage_servo.lua`. Kept the notes about what the offline mock does not reproduce.
- Updated `tests/check_structure.py` so the closed-surface check welds vertices by position, and added checks that the body mesh is the sharp rectangular box.


## 2026-12-28 — Vehicle Selector crash and refNodes fixes (local, not pushed)

- Removed the `configs` object from `example/vehicles/flexbody_sculpt_demo/info.json`. Its entries were plain strings, and the game's vehicle loader (`lua/ge/extensions/core/vehicles.lua`, `getModel`) treats them as tables, which caused a fatal Lua error when opening the Vehicle Selector.
- Added `example/vehicles/flexbody_sculpt_demo/info_default.json` with the default configuration name, following the per-configuration `info_<config>.json` pattern used by the working UFO mod. `info_contact.json` was already present.
- Fixed `refNodes` in `sculpt_demo_body.jbeam`: `leftCorner` and `rightCorner` named `k_fl_u` and `k_fr_u`, which do not exist; they now name the existing corner nodes `k_flu` and `k_fru`.
- Moved the back ref node `cb` and the left ref node `cl` from z = 0.6 to z = 0.0, level with the reference node `c0`, so the refNodes are aligned. `c0` stays at the vehicle origin, so the Lua targets are unchanged.
- Updated `tools/generate_example.py` to match, and added structure checks for the info files and refNodes.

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
