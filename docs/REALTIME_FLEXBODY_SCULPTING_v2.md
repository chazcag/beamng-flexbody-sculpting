# Real-Time Physics-Driven Mesh Sculpting in BeamNG.drive

**Version 2.** A generic overview of the servo-driven node cage technique.

The earlier guide, `REALTIME_FLEXBODY_SCULPTING.md`, is unchanged and still describes the original implementation in detail. This version generalizes that technique and adds colliding cages.

A **servo-driven node cage** sculpts a vehicle mesh in real time with BeamNG's own physics solver:

1. Add a dedicated **auxiliary cage of light JBeam nodes**, separate from the structural body.
2. Bind a **flexbody mesh only to that cage**.
3. On every physics step (**2,000 Hz**), a **vehicle Lua controller applies forces** that pull each cage node toward a target position.

The flexbody follows the nodes, so the rendered mesh morphs inside the simulation: a sphere stretching, a panel retracting, a shell inflating or collapsing. It is real geometry, not a shader or a screen-space distortion.

The cage can be **non-colliding**, which is the usual choice for a visual effect, or **colliding**, so the morphed shape pushes and is pushed by the world. Both are covered below.

## Why drive the mesh with physics?

- **Real 3D geometry.** The shape has correct parallax from every camera angle and the right depth against terrain and other vehicles.
- **Real reflections.** A PBR material with `dynamicCubemap: true` reflects the live world, including the host vehicle's own lights, from the deformed surface.
- **Native content.** Standard JBeam, flexbodies, materials, and a vehicle Lua controller. No custom shaders or post-processing.
- **Tied to vehicle state.** Targets can follow speed, orientation, power, or a toggle, so a power cut can collapse the shape without extra animation code.
- **Physical contact, if wanted.** A colliding cage can rest on terrain, be struck by other vehicles, and pass force back to the host.

Good fits include transforming bodywork, deployable wings and flaps, energy fields and shields, soft organic motion, and breakable surface layers such as ice or mud that should follow a host body.

## Architecture

```
 every physics step (2000 Hz)
 ┌──────────────────────────┐   vehicle state   ┌─────────────────────────────┐
 │ host controller          │ ────────────────► │ cage controller             │
 │ (cage nodes EXCLUDED     │  size, speed,     │ target per node in          │
 │  from thrust, attitude,  │  power, toggles   │ vehicle-local space → world │
 │  mass, damage, aero)     │                   │ PD + I force servo          │
 └──────────────────────────┘                   └──────────────┬──────────────┘
                                                               │ obj:applyForceVector(cid, F)
                                                               ▼
 ┌──────────────────────────────────────────────────────────────────────────┐
 │ auxiliary node cage (JBeam)                                              │
 │ light nodes · own flexbody group · soft neighbour beams · soft tethers   │
 │ collision off  — or —  collision on, with collision triangles if needed  │
 └──────────────────────────────┬───────────────────────────────────────────┘
                                │ flexbody bound only to the cage group
                                ▼
 ┌──────────────────────────────────────────────────────────────────────────┐
 │ sculpted flexbody mesh                                                   │
 └──────────────────────────────────────────────────────────────────────────┘
```

| Part | Role |
|---|---|
| **Node cage** | Light nodes in their own group, with a name prefix so controllers can find them. Soft beams between neighbours keep the skin smooth. A few very soft tethers to a host node keep the cage attached to the vehicle. |
| **Flexbody** | Skinned only to the cage group, so body deformation does not leak into the sculpted shape, and cage motion does not deform the body mesh. |
| **Exclusion** | Every other controller that sums forces, mass, centre of mass, aerodynamics, or damage over nodes must skip the cage. Otherwise it treats the cage as part of the vehicle and fights it. |
| **Servo** | An auxiliary controller. For each cage node it builds a target in vehicle-local space, converts it to the world, and applies a mass-scaled PD + integral force. |

**Rest pose.** Author the JBeam rest positions as the shape that should be visible at spawn, or as the shape the flexbody was modelled in. A large difference between the rest pose and the first target shows up as a snap, and a large stretch away from the bind pose shows up as lumps in the skin.

## The JBeam cage

Give the cage its own group and keep structural defaults from leaking into it. A non-colliding visual cage looks like this. The numbers are **example values** from a working non-colliding cage, not requirements:

```json
"nodes": [
  ["id", "posX", "posY", "posZ"],
  { "nodeMaterial": "|NM_GLASS" },
  { "frictionCoef": 0.0 },
  { "collision": false },
  { "selfCollision": false },
  { "group": "cage_nodes" },
  { "nodeWeight": 0.16 },
  ["cg_0", 0.0, 0.0, -1.3],
  ["cg_1", 0.62, 0.0, -1.47]
],
"beams": [
  ["id1:", "id2:"],
  { "beamSpring": 4.6, "beamDamp": 1.1, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX" },
  ["cg_0", "cg_1"],
  { "beamSpring": 0.23, "beamDamp": 0.07, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX" },
  ["cg_1", "c0"]
],
"flexbodies": [
  ["mesh", "[group]:", "nonFlexMaterials"],
  ["sculpted_mesh", ["cage_nodes"]]
]
```

Guidelines:

- **Node count.** Use the fewest nodes that describe the shape. More nodes cost solver time every step, and on a colliding cage they also cost collision checks. Prefer a lighter cage unless the silhouette clearly needs more points.
- **Node mass.** Light nodes respond quickly, but very light nodes are twitchier and make stiff beams harder to integrate. The servo multiplies acceleration by node mass, so changing mass does not by itself change the commanded acceleration. Mass does change how cage beams, tethers, and contacts behave.
- **Neighbour beams.** Soft enough that they do not fight the servo, firm enough that neighbours stay together and the skin does not spike. Unbreakable (`beamDeform` / `beamStrength` at `"FLT_MAX"`) unless the design is meant to tear. Beams that are too stiff make the shape lag, and a collapsed cage can fall into a sustained oscillation.
- **Tethers.** A few very soft beams from cage nodes to a host node, such as the reference node. They keep the cage from drifting away if the servo stops, without pinning the shape.
- **When the node count changes,** rescale node weight so total cage mass stays similar, and rescale beam spring and damping so the beams do not suddenly become stiff relative to the servo.
- **Canonical directions.** If targets are built from each node's direction on a rest shape, measure that direction from the **rest centroid**, not from the vehicle origin, when the cage is not centred on the origin.

## Flexbody binding

The important part of the flexbody entry is the group list. Bind the sculpted mesh **only** to the cage group:

```json
["sculpted_mesh", ["cage_nodes"]]
```

A smooth, evenly tessellated mesh deforms more cleanly than a mesh with uneven density. The flexbody is a skin: it does not collide. Collision, when wanted, comes from the cage nodes and from JBeam triangles, not from the DAE.

If the rest cage and the DAE are authored at different scales, the skin starts stretched and looks lumpy. Keep the bind pose and the visible pose close, and give each vehicle size its own rest cage when one shared rest pose would be badly stretched on the others.

## The 2,000 Hz force servo

Vehicle physics runs at 2,000 Hz, so `dt` is 0.0005 s. The cage controller should run in that fixed step (`updateFixedStep`, or the controller update that is called every physics step), not only on the graphics frame.

Work in **acceleration**, then multiply by the node's mass before `obj:applyForceVector`. That keeps the gains independent of `nodeWeight`.

For each cage node, every step:

1. Read the node position relative to a host reference node, in world axes.
2. Build the target in vehicle-local space, then rotate it into world axes with the vehicle basis.
3. Position error = target − node.
4. Damping uses the **solver's node velocity**, `obj:getNodeVelocityVector(cid)`, minus the host velocity. Do **not** damp on a finite difference of the position error.
5. Subtract the rigid rotation of the host about the reference node, `ω × r`, so a node that is exactly on target while the vehicle turns is not treated as moving.
6. Optionally add target-velocity feed-forward: compare node velocity with the target's velocity, estimated from the previous target, low-passed, and capped.
7. Add a clamped integral of the error to cancel steady sag from beam and tether tension.
8. Clamp the proportional + integral term separately, so the damping term is never clipped.
9. Cancel gravity on the cage (`+ 9.81` on world Z) and feed forward a low-passed host acceleration, so the cage does not lag when the vehicle accelerates.
10. Clamp the total commanded acceleration, multiply by node mass, and apply the force.

Example gains from a tuned non-colliding cage:

| Symbol | Example | Meaning |
|---|---|---|
| `KP` | 2200 1/s² | Position gain. Stiff hold. |
| `KD` | 105 1/s | Damping. With this `KP`, ζ ≈ 1.12, slightly overdamped, so the node does not ring. |
| `KI` | 6000 | Integral gain for steady sag. |
| `MAX_P_ACCEL` | 2000 m/s² | Clamp on P + I only. |
| `MAX_I_ACCEL` | 1500 m/s² | Clamp on the integral contribution. |
| `MAX_ACCEL` | 3500 m/s² | Safety clamp on the total. |
| `VEL_TAU` | 0.015 s | Low-pass, only if a fallback velocity must be estimated from node position. |
| `BASIS_TAU` | 0.015 s | Low-pass on the vehicle forward/up basis before targets are transformed. |

Low-pass the basis and re-orthonormalize it. Small reference-node vibration otherwise shakes every target.

Keep the 2,000 Hz loop allocation-free: flat parallel arrays for node ids, masses, and previous targets, and one reused scratch vector. Wrap the update in `pcall` and log the first error once, so a bad frame does not spam the log or disable the rest of the vehicle.

The target function is where the shape lives. Store a canonical direction or rest offset per node, map it onto the surface you want, and blend between surfaces. Blend with a smoothed factor rather than switching targets in one step.

## Tuning and stability

These are lessons from building and retuning servo cages, written as general rules.

**Jelly at standstill.** Estimating velocity by differencing the position *error* is unstable at 2,000 Hz: dividing by `dt = 0.0005` multiplies tiny reference-node jitter by 2,000, and the noisy damping force drives a visible limit cycle. Damp on the solver velocity. If that call is unavailable, difference the **node position alone**, never the error, and low-pass it. Also low-pass the basis, and damp relative to the rotating vehicle.

**Stiffer and overdamped beats soft and underdamped** for a shape that should hold still. Raise `KP` and `KD` together so the damping ratio stays at or slightly above 1. Clamp P + I separately so a large error cannot clip the damping force.

**Cage beams can fight the servo.** If neighbour beams are much stiffer than the servo can overcome, the morph lags, the shape sags toward the body, and a collapsed cage can oscillate. Soften the beams, or lower their stiffness when you add nodes, rather than raising servo gains without limit.

**Fast morphs lag.** A servo always trails a moving target a little. Target-velocity feed-forward reduces that lag. If the path passes close to solid bodywork, also bow the path outward in the middle of the motion, and add an analytical clearance projection that pushes targets that fall inside a clearance volume back outside it. Weight that clearance by the same blend used to hide the shape, or the collapsed shape will be pushed back out of the body.

**Drive morphs from state, not from inputs.** Instantaneous pedal or acceleration makes the shape pulse when the player eases off, and braking can reverse it. Use smoothed speed, boost, gear, or power, and low-pass the blend. Inputs are twitchy; vehicle state is smoother.

**Solver stability of the beams.** A useful check used on light auxiliary structures is `dt * sqrt(k / m)` and `dt * c / m`, kept well below about 0.5 at `dt = 0.0005`. Light nodes plus stiff beams are the combination that fails this. This is a design check, not a guarantee of visual smoothness.

**Collapsed oscillation.** Test the hidden state as carefully as the visible one. A tiny collapsed knot has short beams and can shake even when the expanded shape is calm.

## Scaling

If the vehicle has several sizes, write every target coordinate as a multiple of one size factor. Servo gains are accelerations, so they usually do not need rescaling.

Do not assume the JBeam rest cage is scaled just because the body is. If the cage part is not scaled with the body, the rest pose stays at its authored size and the servo moves the nodes to the scaled targets after spawn. That is acceptable if the spawn snap is brief and hidden, but the rest pose will not match the visible shape on the scaled sizes.

If a large stretch from the rest pose makes the flexbody lumpy, author a rest cage and mesh per size instead of stretching one rest pose.

Check that a collapsed shape stays inside the opaque body on **every** size. A collapse centre that is hidden on the reference size can poke out of a smaller body.

## Hiding a sculpted mesh

Collapse the cage into a tiny shape inside the opaque body, rather than deleting nodes or trying to hide the flexbody.

- Blend smoothly between the active targets and the collapsed targets.
- Let the shape travel inside the body on the way in. If a clearance projection stays fully on, it will hold the shape outside.
- Collapse when the feature is toggled off **and** when vehicle power is off, if a power cut should drop the effect.
- Confirm the collapsed knot is inside the body from outside cameras, on every size.

## Performance

Prefer the lighter option.

- Keep cage node counts modest. Each node is integrated at 2,000 Hz, and the servo touches every cage node every step.
- Non-colliding cages are cheaper than colliding ones. Collision is extra work, and colliding triangles add more.
- Official node documentation notes that heightmap collision costs less than static collision with map objects, and that a `NORMALTYPE` triangle costs extra when collidable nodes are within about 50 cm of it. A `NONCOLLIDABLE` triangle does not have that cost. A triangle with no collidable nodes within about 10 cm becomes inactive for collision detection.
- Dynamic cubemaps cost rendering time. Use them where live reflections matter, and consider a lower-opacity or non-cubemap variant.
- Do not allocate tables or vectors inside the per-node loop.
- Expensive queries, such as static ray probes, do not need to run every physics step. Running them every N steps, and holding the last result, is enough for a smooth cushion.

## Colliding cages

A cage does not have to be non-colliding. The same servo can drive nodes that participate in BeamNG collision. The visual technique stays the same: the flexbody still follows the nodes. What changes is that contacts can move those nodes, and those contacts can move the host.

### What actually collides

Official BeamNG documentation (`documentation.beamng.com`, Nodes and Triangles) states:

- Collision is handled by **nodes**. Beams do not collide.
- A node is a dimensionless point. A sparse cage can let another object pass between its nodes unless triangles fill the gaps.
- **Collision triangles** (coltris) collide only with **nodes**. They do not collide with other triangles, and they do not collide with static world objects. Terrain and map meshes are hit by nodes, not by triangles.
- Triangles have a front and a back. Both sides collide, but the front is less prone to phasing through on very hard impacts. Winding is counter-clockwise when viewed from the front.

So there are two different contacts:

| Contact | What stops it |
|---|---|
| Cage against terrain or map objects | Colliding **cage nodes**, if `collision` and `staticCollision` allow it. |
| Cage against another vehicle, or another vehicle against the cage | Cage **nodes** hitting the other vehicle's triangles, and the other vehicle's nodes hitting the cage's **triangles**. |
| Cage against its own host | Self-collision: cage nodes against host triangles, and host nodes against cage triangles. |

A cage with colliding nodes but no triangles is stopped by terrain and map objects, and its nodes can hit another vehicle's triangles. Other vehicles' nodes will pass through the gaps between cage nodes unless the cage has collision triangles. For a closed shell that should stop another vehicle, add triangles.

### Node flags

From the official Nodes documentation:

| Property | Default | Effect |
|---|---|---|
| `collision` | `true` | Master switch for all collision. If this is `false`, the other collision flags do not enable collision. |
| `selfCollision` | `false` | Only self-collision: triangles of the **same** vehicle. |
| `staticCollision` | same as `collision` | Static map objects and the heightmap. |
| `frictionCoef` | `1` | Static friction. If `slidingFrictionCoef` is omitted, sliding friction uses the same value. |
| `slidingFrictionCoef` | same as `frictionCoef` | Sliding friction, once the node is sliding. |
| `group` | | Flexbody binding, and also a self-collision filter. See below. |

`nodeMaterial` affects impact sounds and particles, not the collision response itself.

Dynamic collision is prioritized over static and heightmap collision. With enough force, a node can be pushed slightly through a wall or the ground and then pop back out.

### Triangle flags

From the official Triangles documentation:

| `triangleType` | Effect |
|---|---|
| `NORMALTYPE` (or `NORMAL`) | Collides with nodes. Default. |
| `NONCOLLIDABLE` | No collision, but anti-clip still runs. Documented for nodes that collide but have no triangles of their own, such as suspension and exhaust, so vehicles do not get stuck in each other. |

Triangles also carry aerodynamics (`dragCoef`, `liftCoef`, `stallAngle`). Drag and lift are applied to the triangle's nodes. A colliding cage that adds triangles therefore also adds aerodynamic force on those nodes, even if the triangles are `NONCOLLIDABLE`. If the cage should not act as a wing, set the aero coefficients low, and remember that a collapsed cage has little area, so its aero force falls with area.

Anti-clip starts applying near the triangle, about 2.5 cm from the front face, to keep a node on the correct side. `NONCOLLIDABLE` keeps that anti-clip without the collision response.

### Self-collision and groups

`selfCollision: false` on the cage nodes stops **those nodes** from colliding with triangles of the same vehicle, including the host body. It does **not** by itself stop **host nodes** from colliding with **cage triangles**.

That second direction is why a surface that sits on the host should not use ordinary collision triangles if the host must pass through it, or if the cage must pass through the host while collapsing.

A working colliding auxiliary surface, the dynamic rime-ice sheets, uses this pair:

- Surface nodes: `collision: true`, `staticCollision: true`, `selfCollision: false`, `frictionCoef: 0.08`. They can hit the world, curbs, and other vehicles, but they do not collide with the host's triangles.
- A helper node used only to give the flexbody thickness: `collision: false`, `staticCollision: false`, `selfCollision: false`.
- Sheet triangles: `triangleType: "NONCOLLIDABLE"`. Host nodes do not collide with the sheets. The sheets still generate native triangle drag and lift.

That combination is a verified pattern in that mod's JBeam. It is the right starting point when the cage is attached to, or stored inside, its host and should still collide with the outside world.

Official group rule: node `group` values also filter self-collision. A node will not collide with triangles whose nodes share its group, even if `selfCollision` is true. If a node has several groups, the **first** group is the one used for this test. The documentation also says this system may not work as intended if none of the groups assigned to the nodes contain any flexbodies. Treat group filtering as a tool to test, not as a substitute for `selfCollision: false` and `NONCOLLIDABLE` triangles, until it has been checked in game on the actual groups.

`selfCollision: true` on cage nodes is appropriate only when the cage is supposed to collide with the host body, for example a deployed panel that should rest on the bodywork. Expect extra contacts and extra cost.

### Friction

`frictionCoef: 0.0` is used on the non-colliding visual cages, where friction never matters because the nodes do not collide.

On a colliding cage, friction decides whether the shape slides or grips. The ice sheets use `0.08`, a low value, so they scrape rather than stick. A landing foot or a gripping shell would want more. Start low if the cage is meant to glance off, and raise it only if contacts chatter or the shape needs to hold.

Friction does not replace damping. A high-friction contact plus a stiff servo can stick and then jump.

### Force transfer back to the host

Contact forces act on the cage nodes. The host feels them only through connections and through any reaction the controller applies.

- **Tethers and beams** between cage and host transmit tension and compression. Very soft tethers transmit little, which is good for a visual cage and weak for a shield that should push the host.
- **The servo** applies force to the cage nodes to hold them on target. That force is not automatically applied, with opposite sign, to the host. If the servo is what holds a colliding or aerodynamic cage in place, the host can fail to feel the load unless the controller returns it.
- The rime-ice controller does return it, while a sheet is exposed: it sums the servo forces on the sheet, removes the gravity-compensation part, negates the sum, splits it across the sheet's host anchor nodes, and clamps each anchor to `±280 N`. When the sheet is broken, melted, or retracted, that reaction is zero. This is an explicit Lua reaction, not an automatic engine transfer.

For a colliding cage that should shove or carry the host:

1. Decide whether soft tethers are enough. They usually are not, if the servo is stiff and the tethers are weak.
2. If not, apply the opposite of the cage's servo force, or of the contact-related part of it, to host anchor nodes, and clamp it.
3. Do not also leave the cage in the host's mass, thrust, or damage sums unless that is intended. Exclusion and force transfer are separate choices: exclude the cage from automatic sums, then add back only the reaction you want.

A non-colliding cage normally wants **no** contact transfer. Its tethers stay soft so the visual cage cannot shove the host.

### Scripted repulsion is not node collision

A force-field style shield can look like it collides without using collision flags. One implemented shield keeps its cage non-colliding (`collision: false`, `selfCollision: false`, `frictionCoef: 0.0`) and fakes contact in two places:

- **Static obstacles.** A ring of `obj:castRayStatic` probes from the shield centre, refreshed every 10 physics steps. Penetration and closing speed produce a capped repulsion acceleration. That acceleration is applied to the **host hull nodes**, not to the shield cage, so the vehicle is cushioned before the hull hits.
- **Other vehicles.** A game-engine check treats other vehicles inside a shield ellipsoid and adds a velocity change to the other vehicle, with a short cooldown. The shield cage itself is not a collision surface.

Use scripted repulsion when the effect should be a soft field, when the cage must stay non-colliding, or when collision would snag on the host. Use real node and triangle collision when the shape should physically rest on the ground, be struck, scrape, or block another vehicle's nodes. Do not describe the scripted shield as a colliding cage.

### Stability of a colliding cage

Contacts add impulses the servo did not plan for.

- Keep the servo overdamped, and keep the total acceleration clamp. A contact that shoves a node off target should be pulled back without ringing.
- Do not make colliding cage nodes extremely light. A light node takes a large velocity change from the same contact impulse, and the servo then answers with a large correction.
- Keep cage beams soft relative to the servo, as with a non-colliding cage, unless the surface is meant to be stiff and brittle.
- Spawn clearance matters. The node documentation advises keeping about 3 to 3.5 cm between nodes and triangles when many nodes collide on spawn, because those contacts cost performance and can kick the structure.
- A collapsing cage that stays colliding can hit the host or snag while it passes through bodywork, unless self-collision is off and the cage triangles cannot catch host nodes.
- If the surface is meant to break, breakable beams plus a break group can release it. That is optional. An unbreakable colliding cage will deform and spring back under the servo instead.

### Turning collision on and off as the cage expands or collapses

JBeam `collision`, `selfCollision`, and `staticCollision` are properties of the spawned nodes. None of the mods checked here changes those flags at runtime.

The engine's spawn path does pass collision flags into an internal `setNode(...)` call, visible in Lua API stubs as a long argument list that includes `selfCollision`, `collision`, and `staticCollision`. That is **not** evidence of a supported runtime toggle from a vehicle controller, and no such call is used by these mods. Do not add a runtime collision switch unless it has been verified in the game version being targeted.

Practical ways that **are** implemented, or that follow directly from the flags:

- **Leave collision off** for the whole life of a visual cage, and use scripted repulsion only while the effect is active. The shield does this: repulsion runs only while the shield is on, power is on, and the expansion blend is above 0.5. While collapsed, the probes stop and the repulsion force is cleared.
- **Leave collision on, and collapse the shape** so the colliding nodes sit inside the host. The ice sheets collapse to a very small radius inside the host core. Because `selfCollision` is false and the sheet triangles are `NONCOLLIDABLE`, the collapsed nodes do not fight the host body. External objects meet the host first. The collapsed triangles also have tiny area, so leftover aerodynamic force is negligible.
- **Guide the path** while deploying or retracting, so the cage travels inside the body and only emerges at the surface. The ice sheets use an internal path for that reason.

Suggestions, not verified here:

- If a deployed cage must collide and a collapsed cage must not, prefer the collapse-inside-the-host approach over an unverified runtime flag change.
- If a runtime toggle is later confirmed, switch it only after the cage is clear of the host and of other objects, and switch it off before the cage re-enters the body. Switching collision on while nodes overlap geometry can produce a large separation impulse.
- Test expand, collapse, power-off, and respawn. A flag that is correct at spawn can still be wrong after a reset if controller state is not cleared.

## Testing

Keep tests for one mod in that mod's own folder. Offline Lua 5.1 tests can check the servo, the targets, scaling, and collapse, but they do not reproduce BeamNG collision. Collision behaviour has to be checked in the game.

Useful checks:

1. Spawn: no snap, rest pose matches the visible pose or the snap is hidden.
2. Standstill: the visible shape does not jitter.
3. Fast morph and hard acceleration: the cage does not enter the body.
4. Toggle off and power off: the shape collapses inside the body on every size.
5. Other controllers: thrust, attitude, mass, damage, and aero ignore the cage, unless a reaction is intentionally added.
6. If the cage collides: rest it on terrain, scrape it, hit it with another vehicle, and collapse it. Watch for snagging on the host, for objects passing between nodes, and for the host failing to feel the contact.
7. If triangles are `NONCOLLIDABLE`: confirm host nodes pass through the cage, and confirm other vehicles are or are not blocked, depending on the design. `NONCOLLIDABLE` means other vehicles' nodes are not stopped by those triangles either.
8. Performance: compare node count and collision on versus off, and avoid raising cage density without a visible need.

## Checklist

1. Put auxiliary nodes in their own group, with a name prefix.
2. Choose non-colliding or colliding on purpose. Non-colliding: `collision: false`, `selfCollision: false`. Colliding with the world but not the host: `collision: true`, `staticCollision: true`, `selfCollision: false`, and `NONCOLLIDABLE` triangles if host nodes must not hit the cage.
3. Keep neighbour beams soft relative to the servo, and tethers softer still.
4. Match the rest pose to the bind pose and to the visible spawn shape.
5. Bind the flexbody only to the cage group.
6. Exclude cage nodes from other node-summing controllers.
7. Servo at 2,000 Hz, in acceleration units, damped on solver node velocity, with separate clamps and a capped integral.
8. Drive morphs from smoothed state.
9. Hide by collapsing inside the body.
10. Scale targets with one size factor, and check collapse clearance on every size.
11. If contacts should move the host, transfer force through beams or an explicit, clamped reaction.
12. Do not assume collision flags can be toggled at runtime.
13. Keep the per-step loop allocation-free, and keep the cage as light as the shape allows.

## Sources

- The earlier technique guide, `REALTIME_FLEXBODY_SCULPTING.md`.
- Non-colliding servo cages, and a scripted force-field shield whose cage stays non-colliding.
- Colliding auxiliary sheet nodes, `NONCOLLIDABLE` triangles, and an explicit host reaction force, from a dynamic surface-ice mod.
- Official BeamNG documentation: [Nodes](https://documentation.beamng.com/modding/vehicle/sections/nodes/) and [Triangles](https://documentation.beamng.com/modding/vehicle/sections/triangles/).
