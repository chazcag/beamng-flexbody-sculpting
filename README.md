# Real-Time Physics-Driven Mesh Sculpting for BeamNG.drive

A technique for changing the shape of a vehicle mesh in real time with BeamNG.drive's own physics solver. A dedicated cage of light auxiliary JBeam nodes carries a flexbody mesh, and a vehicle Lua controller applies forces at 2,000 Hz that pull each cage node toward a moving target. The flexbody follows the nodes, so the rendered mesh morphs inside the simulation. It is real geometry, not a shader.

The cage can be **non-colliding**, the usual choice for a visual effect, or **colliding**, so the morphed shape meets terrain and other vehicles.

## Contents

| Path | What it is |
|---|---|
| [docs/REALTIME_FLEXBODY_SCULPTING_v2.md](docs/REALTIME_FLEXBODY_SCULPTING_v2.md) | Version 2 guide: generic overview, servo, tuning, scaling, hiding, performance, and colliding cages. Start here. |
| [docs/REALTIME_FLEXBODY_SCULPTING.md](docs/REALTIME_FLEXBODY_SCULPTING.md) | The earlier guide, with the original implementation's code excerpts and engineering lessons. |
| [example/](example/) | A small, self-contained demo vehicle that uses the technique. See [example/README.md](example/README.md). |
| [tools/generate_example.py](tools/generate_example.py) | Regenerates the demo's meshes, JBeam, materials, and configurations (Python 3 standard library only). |
| [tests/](tests/) | Offline checks: Lua servo tests and a static structure check. |

## The idea in one paragraph

1. Add an auxiliary cage of light nodes in its own group, separate from the structural body.
2. Bind a flexbody mesh only to that cage group.
3. Every physics step (2,000 Hz), apply a mass-scaled PD + integral force to each cage node toward a target built in vehicle-local space.
4. Keep the cage out of every other controller that sums forces, mass, aerodynamics, or damage over nodes.

The target function is where the shape lives: store a direction or rest offset per node, map it onto the surface you want, and blend smoothly between surfaces.

## Using the example as a starting point

The demo vehicle is deliberately plain: a passive rounded-box body with a glass sphere resting on top. The sphere slowly stretches into an ellipsoid and back, and collapses into the body when hidden. To adapt it:

- Replace `computeTargetLocal` in `cageServo.lua` with your shape, and `updateDrive` with the vehicle state that drives it.
- Regenerate or replace the cage and mesh with `tools/generate_example.py`, keeping the rest pose close to the visible spawn shape.
- Keep the servo structure: solver-velocity damping, rotating-frame correction, separate clamps, capped integral, gravity cancellation, and host-acceleration feed-forward.
- Choose the cage type on purpose. The visual cage is non-colliding. The contact cage has colliding nodes with `selfCollision: false` and `NONCOLLIDABLE` triangles, and returns a clamped reaction force to the host.

## Status

The example has been checked offline only. It has **not** been spawned or tuned in BeamNG.drive. Offline tests use a simplified spring-damper model and cannot reproduce BeamNG collision, flexbody skinning, or rendering. See [tests/README.md](tests/README.md).

## License

This project is licensed under the [GNU General Public License v2.0](LICENSE).
