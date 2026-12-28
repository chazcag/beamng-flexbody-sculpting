# Changelog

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
