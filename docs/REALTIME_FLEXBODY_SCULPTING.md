# Real-Time Physics-Driven Mesh Sculpting in BeamNG.drive

**A non-colliding node cage + flexbody + 2,000 Hz Lua force servo**

Built and verified for the `ufo_saucer` mod (v0.8 → v0.8.2), this technique lets you **sculpt a vehicle mesh in real time using BeamNG's own physics solver**:

1. Build a dedicated **cage of light, non-colliding JBeam nodes**.
2. Bind a **flexbody mesh strictly to that cage**.
3. Every physics step (2,000 Hz), a **Lua controller applies forces** that pull each cage node toward a parametric target position.

The flexbody skin follows the nodes, so the rendered mesh morphs smoothly (an orb stretching into a crescent, a retracting panel, an inflating shield), all inside the real physics simulation, not a shader.

### Why not screen-space or camera distortion?

- **Real 3D geometry.** The shape is actual geometry in the world, so it has correct parallax from every camera angle and sits at the right depth against terrain and other vehicles.
- **Real reflections.** A PBR material with `dynamicCubemap: true` reflects the live world *and the vehicle's own lights* from the deformed surface. On our UFO, the glass field picks up the terrain, the sky, and the ship's dome lights and beam rings as it bends.
- **Native rendering.** No post-process passes or custom shaders. Everything is standard JBeam, flexbodies, materials, and a vehicle Lua controller.
- **It interacts with physics state.** The shape is driven by real vehicle state (speed, orientation, power on/off), so effects like a power cut collapsing the field come for free.

### What else can you build with it?

Transforming vehicles, retractable or morphing bodywork, speed-deployed wings and flaps, energy shields and sci-fi force fields, and soft organic/creature animation: anything where a mesh should change shape smoothly in response to gameplay.

## Architecture at a Glance

```
                 every physics step (2000 Hz)
 ┌──────────────────────────┐   ship state    ┌─────────────────────────────┐
 │ ufoFlight.lua            │ ──────────────► │ ufoField.lua                │
 │ main flight controller   │  hullScale,     │ parametric target per node  │
 │ (field nodes EXCLUDED    │  speed, power,  │ (ship-local) → world        │
 │  from thrust/gyro/mass)  │  boost          │ overdamped PD + I force     │
 └──────────────────────────┘                 │ servo per cage node         │
                                              └──────────────┬──────────────┘
                                                             │ obj:applyForceVector(cid, F)
                                                             ▼
 ┌────────────────────────────────────────────────────────────────────────┐
 │ field_nodes cage (JBeam)                                               │
 │ 42 nodes × 0.35 kg · collision:false · selfCollision:false             │
 │ 88 intra-cage beams (spring 10.0 / damp 2.5) + 4 soft c0 tethers       │
 └──────────────────────────────┬─────────────────────────────────────────┘
                                │ flexbody bound to ["field_nodes"]
                                ▼
 ┌────────────────────────────────────────────────────────────────────────┐
 │ ufo_saucer_field flexbody: 1,216-tri UV sphere                         │
 │ PBR 1.5 translucent glass, dynamicCubemap: true                        │
 └────────────────────────────────────────────────────────────────────────┘
```
**The four moving parts:**

| Part | What it does |
|---|---|
| **Node cage** | 42 nodes named `fn_*`, group `field_nodes`, `nodeWeight: 0.35` (14.7 kg total). Non-colliding and non-self-colliding, so the cage passes through anything and never shoves the hull. Soft intra-cage beams keep neighbouring nodes together (smooth skin, no spikes). Four very soft tethers to `c0` keep the cage loosely attached to the vehicle. |
| **Flexbody + glass** | A single-node 1,216-triangle UV sphere, bound only to `["field_nodes"]`, so it deforms purely with the cage. The translucent PBR 1.5 glass with `dynamicCubemap: true` supplies the live reflections. |
| **Exclusion from flight physics** | `ufoFlight.lua` skips every `fn_*` / `field_nodes` node when it caches nodes, so thrust, gyro torque, and mass/centre-of-mass calculations never see the cage. |
| **2,000 Hz servo** | `ufoField.lua` runs as an `auxiliary` controller. For each cage node it computes a target in ship-local space, converts it to world space, and applies a mass-scaled PD + integral force through `obj:applyForceVector`. |

The cage's **rest pose** is the hover shape: a radius-1.25 m sphere centred at `(0, 0, -2.55)` (`fn_top` at z = −1.3, `fn_bot` at z = −3.8). Because the rest pose matches the hover target, there is no snap at spawn.

## Code Patterns

All excerpts are from `ufo_saucer` v0.8.2 and trimmed only for length.

### 1. The cage and flexbody (JBeam)

`vehicles/ufo_saucer/ufo_saucer_field.jbeam`. The part is a modular slot (`slotType: "ufo_saucer_field"`) and carries the `ufoField` controller:

```json
"controller": [
  ["fileName"],
  ["ufoField", { "fieldStrength": "$gravityFieldStrength" }]
],
"flexbodies": [
  ["mesh", "[group]:", "nonFlexMaterials"],
  ["ufo_saucer_field", ["field_nodes"]]
],
"nodes": [
  ["id", "posX", "posY", "posZ"],
  { "nodeMaterial": "|NM_GLASS" },
  { "frictionCoef": 0.0 },
  { "collision": false },
  { "selfCollision": false },
  { "group": "field_nodes" },
  { "nodeWeight": 0.35 },
  ["fn_top",  0.0,    0.0,    -1.3],
  ["fn_r1_0", 0.625,  0.0,    -1.4675],
  // ... 5 rings × 8 nodes (fn_r1_* … fn_r5_*) ...
  ["fn_bot",  0.0,    0.0,    -3.8],
  { "group": "" }
],
```
Beams: 88 unbreakable intra-cage beams plus 4 soft tethers to the vehicle reference node `c0`:

```json
"beams": [
  ["id1:", "id2:"],
  { "beamPrecompression": 1, "beamType": "|NORMAL", "beamLongBound": 1.0, "beamShortBound": 1.0 },
  { "beamSpring": 10.0, "beamDamp": 2.5, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX" },
  ["fn_top", "fn_r1_0"],
  // ... 88 intra-cage beams total ...
  { "beamSpring": 0.5, "beamDamp": 0.15, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX" },
  ["fn_r3_0", "c0"],
  ["fn_r3_2", "c0"],
  ["fn_r3_4", "c0"],
  ["fn_r3_6", "c0"]
]
```

The key line is the flexbody group list `["field_nodes"]`: the mesh is skinned **only** to cage nodes, so hull deformation never leaks into the sculpted shape and vice versa.

### 2. The reflective glass material

> Note: the field glass materials are defined in `vehicles/ufo_saucer/main.materials.json`, not in `art/shapes/ufo_saucer/main.materials.json`.

```json
"ufo_saucer_field_glass": {
  "name": "ufo_saucer_field_glass", "mapTo": "ufo_saucer_field_glass", "class": "Material",
  "Stages": [
    {
      "baseColorFactor": [0.85, 0.94, 1, 0.18], "opacityFactor": 0.18,
      "roughnessFactor": 0.02, "metallicFactor": 0.15,
      "clearCoatFactor": 1, "clearCoatRoughnessFactor": 0.01
    },
    {}, {}, {}
  ],
  "dynamicCubemap": true, "doubleSided": false,
  "translucent": true, "translucentBlendOp": "LerpAlpha",
  "castShadows": false, "materialTag0": "beamng", "materialTag1": "vehicle",
  "version": 1.5
}
```

A second variant, `ufo_saucer_field_subtle`, is identical except for `opacityFactor: 0.09` (and alpha 0.09 in `baseColorFactor`). Low roughness (0.02) plus full clearcoat is what makes the reflections crisp enough to read as glass or a lens.

### 3. Keeping the cage out of the main physics

`vehicles/ufo_saucer/lua/controller/ufoFlight.lua`:

```lua
local function isFieldNode(n)
  if type(n) ~= "table" then return false end
  if type(n.name) == "string" and string.sub(n.name, 1, 3) == "fn_" then
    return true
  end
  local g = n.group
  if type(g) == "string" then
    return g == "field_nodes"
  elseif type(g) == "table" then
    for k, val in pairs(g) do
      if val == "field_nodes" or (k == "field_nodes" and val) then
        return true
      end
    end
  end
  return false
end

local function cacheNodes()
  -- ...
  for cid, n in pairs(v.data.nodes) do
    local id = cid
    if type(id) ~= "number" and type(n) == "table" and type(n.cid) == "number" then
      id = n.cid
    end
    if type(id) == "number" and not isFieldNode(n) then
      -- node is cached for thrust / gyro / mass here
```

If you skip this step, any controller that sums forces or mass over all nodes will treat the cage as part of the vehicle and fight it.

### 4. The 2,000 Hz servo (`ufoField.lua`)
Gains and clamps:

```lua
local G = 9.81
local KP = 2200.0           -- 1/s^2 (omega_n ~ 47 rad/s, stiff hold)
local KD = 105.0            -- 1/s   (zeta ~ 1.12, overdamped, zero ringing)
local MAX_I_ACCEL = 1500.0  -- m/s^2 clamp on integral (beam-tension) compensation
local MAX_P_ACCEL = 2000.0  -- m/s^2 clamp applied ONLY to the proportional term
local MAX_ACCEL = 3500.0    -- m/s^2 safety clamp on total commanded acceleration
local VEL_TAU = 0.015       -- s low-pass for fallback node velocity (nRel only)
local BASIS_TAU = 0.015     -- s low-pass for ship basis (fwd/up)
local KI = 6000.0
```
Per-node loop (runs for all 42 cage nodes every physics step):

```lua
-- Node position relative to refNode (c0) in world axes
local rp = obj:getNodePosition(cid)
local nRelX, nRelY, nRelZ = rp.x, rp.y, rp.z

-- Target in ship-local space, then to world-space relative vector
local tx, ty, tz = computeTargetLocal(fUx[i], fUy[i], fUz[i], uMorph, aBlend, dx, dy, s, vF)
local tRelX = leftX * tx + backX * ty + upX * tz
local tRelY = leftY * tx + backY * ty + upY * tz
local tRelZ = leftZ * tx + backZ * ty + upZ * tz

local errX, errY, errZ = tRelX - nRelX, tRelY - nRelY, tRelZ - nRelZ

-- Damping uses the solver's node velocity, never a differentiated error
local nv = obj:getNodeVelocityVector(cid)
local rvX, rvY, rvZ = nv.x - vx, nv.y - vy, nv.z - vz

-- Target-velocity feed-forward (per-node previous target, low-passed)
local tvX, tvY, tvZ = 0.0, 0.0, 0.0
if ffOK and pT[i] then
  tvX, tvY, tvZ = (tRelX - pT[i][1]) * ff, (tRelY - pT[i][2]) * ff, (tRelZ - pT[i][3]) * ff
  local tvl = sqrt(tvX * tvX + tvY * tvY + tvZ * tvZ)
  if tvl > 40.0 then local sc = 40.0 / tvl; tvX, tvY, tvZ = tvX * sc, tvY * sc, tvZ * sc end
end
pT[i] = pT[i] or {}
pT[i][1], pT[i][2], pT[i][3] = tRelX, tRelY, tRelZ

-- Remove the rigid rotation of the ship about its reference node
rvX = rvX - (om.y * nRelZ - om.z * nRelY)
rvY = rvY - (om.z * nRelX - om.x * nRelZ)
rvZ = rvZ - (om.x * nRelY - om.y * nRelX)

-- Clamped per-node integral removes steady sag from cage beam tension
local ix = (fInt.x[i] or 0) + errX * dt
-- ... same for iy, iz; rescale so KI * |integral| <= MAX_I_ACCEL ...

-- Clamp ONLY P + I so damping is never clipped
local pAx = clamp(KP * errX + KI * ix, -MAX_P_ACCEL, MAX_P_ACCEL)
local pAy = clamp(KP * errY + KI * iy, -MAX_P_ACCEL, MAX_P_ACCEL)
local pAz = clamp(KP * errZ + KI * iz, -MAX_P_ACCEL, MAX_P_ACCEL)
local ax = pAx - KD * (rvX - tvX) + smoothAccX
local ay = pAy - KD * (rvY - tvY) + smoothAccY
local az = pAz - KD * (rvZ - tvZ) + smoothAccZ + G

local aMag = sqrt(ax * ax + ay * ay + az * az)
if aMag > MAX_ACCEL then
  local sc = MAX_ACCEL / aMag
  ax, ay, az = ax * sc, ay * sc, az * sc
end

fvec:set(ax * m, ay * m, az * m)   -- acceleration → force, using the node's mass
obj:applyForceVector(cid, fvec)
```

Notes on the loop:
- **Everything is computed as acceleration, then multiplied by node mass.** Changing `nodeWeight` therefore doesn't change how the servo behaves.
- **Gravity is cancelled** by the `+ G` term on z, and **ship acceleration is fed forward** (`smoothAccX/Y/Z`, low-passed with tau 0.03 s and clamped to ±90 m/s²) so the cage doesn't lag when the ship accelerates.
- **The ship basis is low-passed** (`BASIS_TAU = 0.015 s`, re-orthonormalized) before targets are transformed, so tiny refNode vibration never shakes the targets.
- **Zero per-step allocations:** node data lives in flat parallel arrays, and one scratch `vec3` is reused.

The target function `computeTargetLocal(ux, uy, uz, morph, activeBlend, dx, dy, s, vFrac)` is where your *shape* lives. Each node has a canonical unit-sphere direction `(ux, uy, uz)` measured from the rest centroid. The function maps that direction to a position on whatever surface you want, then blends between surfaces. Ours blends a hover ball into a front-rim crescent, and blends everything toward a collapsed point when the field is off. An analytical clearance projection then pushes any target that falls inside the hull's oblate clearance ellipsoid (`R = 5.15·s`, `H = 1.65·s`, centre z `0.35·s`, margin `1.025`) back outside it.

## The 5 Hard-Won Engineering Lessons (v0.8 → v0.8.2)

### 1. Fixing "jello bounce" at standstill

**Symptom (v0.8):** the glass orb visibly wobbled like jelly even when the ship sat still.

**Cause:** the v0.8 servo estimated node velocity by finite-differencing the position *error*: `(err - prevErr) / dt`. At 2,000 Hz, `dt` is 0.0005 s, so dividing by it multiplies any difference by 2,000. Tiny refNode jitter, which the error inherits through the ship-relative frame, became large noisy damping forces, and those drove a visible limit cycle.

**Fix (v0.8.1):**

- Damp on the **physics solver's own node velocity**: `obj:getNodeVelocityVector(cid)` minus the ship velocity. If that isn't available, fall back to the finite-difference velocity of the **node position alone** (never the error), low-pass filtered with `tau = 0.015 s`.
- **Low-pass the ship basis** (fwd/up, `tau = 0.015 s`) before building targets.
- Damp **relative to the rotating ship** by subtracting `ω × r`, with ω estimated from the filtered basis. Otherwise a node riding a turning ship looks like it's moving even when it's exactly on target.
- Go **stiffer and overdamped**: `KP` 360 → 2200, `KD` 38 → 105 (ζ ≈ 1.12). Clamp only the P + I term (`MAX_P_ACCEL = 2000 m/s²`) so the damping force is never clipped. Add a clamped integral (`KI = 6000`) to cancel steady sag from beam tension.
- **Firm up the cage:** `nodeWeight` 0.15 → 0.35 kg, intra-cage beams 0.4/0.08 → **10.0/2.5**, `c0` tethers 0.25/0.05 → 0.5/0.15. We first tried spring 35, but in the 2,000 Hz simulation it fought the stretch, so the cage lagged and sagged into the hull at speed, and when collapsed it fell into a sustained ~2.5 m/s oscillation inside the hull. Spring 10 was the sweet spot.

**Result:** standstill jitter of about **0.001 m RMS** (~1 mm), while the cage still stretches and collapses cleanly.

### 2. Preventing hull clipping during fast morphs

A servo always lags a moving target a little. With the v0.8.2 swing, where the ball travels along an arc from under the belly to the front rim, the 2.2× Mothership's cage lagged during hard acceleration and dipped into the hull (per-step visual-hull q of 0.82, where values below 1 are inside).

Two changes fixed it:

- **Target-velocity feed-forward.** The damping term compares node velocity with the *target's* velocity (`- KD * (rv - tv)`), so the servo anticipates where the target is going instead of only reacting to where it is. The target velocity is estimated from each node's previous target, low-passed, and capped at 40 m/s.
- **Mid-swing outward bulge.** The swing radius gets `+ 2.6·s·sin(π·t)`. `sin(π·t)` is 0 at hover (t = 0) and 0 at full stretch (t = 1), and peaks halfway, so the path bows outward around the hull while both end shapes stay exactly as designed.

We also slowed the morph smoothing slightly (tau 0.16 → 0.24 s).

**Result:** per-step minimum clearance q is Classic 1.089, Scout 1.037, Mothership 1.114. Worst tracking error during a 50 m/s² launch was 0.303 m on Classic, within the 0.32 m × scale limit.

### 3. Cleanly hiding or toggling a flexbody off

**Collapse the cage into a tiny shape inside the opaque hull.**

- The collapsed target is a tiny sphere (`r = 0.05·s`, `rz = 0.04·s`) at the hull centre, `z = +0.15·s`.
- A smoothed blend `activeBlend` (tau 0.20 s) moves between 0 and 1. It goes to 0 when the field toggle (**I**) is off *or* ship power (**O**) is off. A smoothstep `e = ab²(3 − 2ab)` blends the active target toward the collapsed point.
- The hull-clearance push is **weighted by the same blend** (`e`), so the orb is allowed to travel inside the hull on its way in. Without that, clearance would keep pushing it back out.

In v0.8 the "off" state was still a visible ~0.5 m ball dangling under the belly. From v0.8.1 it folds completely into the hull, and that collapse is what makes the power-cut "UFO crash" look so good.

### 4. Avoiding pedal-lift flicker

**Symptom (v0.8.1):** the morph responded to instantaneous acceleration, so easing off the throttle at cruise made the shape pulse, and braking could change its direction.

**Fix (v0.8.2):** drive the morph from **horizontal speed plus boost state**, never from raw pedal or acceleration input:

```lua
local spdRatio = horizSpeed / max(10.0, maxSpeedNormal)
local warpBonus = boostActive and 0.25 or 0.0
local rawMorph = clamp((spdRatio * 1.05 + warpBonus) * fieldStrength, 0.0, 1.6)
morph = morph + (rawMorph - morph) * min(1.0, dt / 0.24)
```

The stretch axis follows the **horizontal velocity direction** whenever horizontal speed is above 1.5 m/s. Below that it gently relaxes toward the nose (−Y). Lifting the pedal at cruise now changes morph by less than 0.001, and light braking never flips the field backward.

Vertical flight is handled separately: a smoothed vertical-speed fraction `vFrac = clamp(|vz| / 25, 0, 1)` (tau 0.20 s) only flattens and widens the centred hover ball, and morph stays 0.

**Rule of thumb:** drive visual morphs from *state* (speed, gear, boost, power), not from *inputs* (pedal, button edges). Inputs are twitchy; state is smooth.

### 5. Scaling cleanly across vehicle sizes

The UFO ships in three hull sizes: Scout `hullScale = 0.6`, Classic `1.0`, and Mothership `2.2`. One controller drives all three because **every target coordinate is written as a multiple of `hullScale`** (`s`):

```lua
local hoverR  = (1.25 + 0.12 * vFrac) * s
local hoverRz = (1.05 - 0.22 * vFrac) * s
-- ...
swingR = swingR + 2.6 * s * sin(pi * t)
local colCz = 0.15 * s
local rEnv = CLEARANCE_R * s   -- 5.15 * s
```

`ufoField` reads `hullScale`, `maxSpeedNormal`, and `maxSpeedBoost` from `ufoFlight`'s `getConfig()`, and the power and boost state from its `getState()`. The servo gains are accelerations, so they don't need rescaling either.

One catch: the cage nodes themselves are **not** scaled by the chassis `scale`, because the field part isn't scaled with the hull. The rest cage is always the Classic-size 1.25 m sphere. That's fine, because the servo immediately drives the nodes to the scaled targets. Just don't assume the rest pose matches the hover shape on scaled hulls.

## Quick-Start Checklist: Adapting This to Your Mod

1. **Pick a cage layout.** Use enough nodes to describe your shape: 42 (2 poles + 5 rings × 8) worked for a sphere that stretches into a crescent. Put them in their own group (e.g. `field_nodes`) and give them a name prefix so controllers can find them.
2. **Make the cage non-colliding:** `collision: false`, `selfCollision: false`, `frictionCoef: 0.0`.
3. **Node mass:** we use `nodeWeight: 0.35`. Very light nodes (0.15) were twitchier. Because the servo scales force by mass, mass mostly affects how the cage beams and any contacts behave.
4. **Cage beams:** use soft-but-not-floppy unbreakable beams (`beamSpring: 10.0`, `beamDamp: 2.5`, `beamDeform`/`beamStrength: "FLT_MAX"`) between neighbours, plus a few very soft tethers to a hull node (`0.5 / 0.15`) so the cage stays attached. If beams are too stiff, they fight the servo: the shape lags, and you can get oscillation when collapsed.
5. **Match the rest pose to the default shape** so there's no snap at spawn. Measure each node's canonical direction from the **rest centroid**, not the vehicle origin, if the cage isn't centred there.
6. **Flexbody:** bind the mesh strictly to the cage group: `["your_mesh", ["field_nodes"]]`. A smooth, evenly tessellated mesh deforms best. Ours is a 1,216-triangle UV sphere.
7. **Exclude the cage** from every other controller that iterates nodes (thrust, gyros, mass/CoM, aero).
8. **Servo:** start from `KP = 2200`, `KD = 105`, `KI = 6000` and the clamps above. Damp on `obj:getNodeVelocityVector`, **never** on a differentiated error. Low-pass the vehicle basis. Add target-velocity feed-forward if the shape moves fast.
9. **Force limits:** the JBeam sets no `forceCap`. The limits live in Lua as acceleration clamps: `MAX_P_ACCEL = 2000`, `MAX_I_ACCEL = 1500`, `MAX_ACCEL = 3500` m/s². Clamp P + I separately so damping always gets through.
10. **Clearance:** if the shape passes near solid bodywork, add an analytical clearance projection around the hull, and consider a mid-motion outward bulge for fast morphs.
11. **Hide by collapsing** into the hull rather than deleting or hiding the mesh.
12. **Drive morphs from state**, not inputs, and smooth them (our morph tau is 0.24 s).
13. **Scale with a size factor** (`hullScale`) if the mod has multiple sizes.
14. **Material:** for glass or energy looks, use PBR 1.5 with `"translucent": true`, low `roughnessFactor` (0.02), `"clearCoatFactor": 1`, `"castShadows": false`, and `"dynamicCubemap": true` for live reflections of the world and your vehicle's lights. Dynamic cubemaps cost rendering time, so keep them for surfaces where reflections really matter, and offer a subtler variant (we ship 0.18 and 0.09 opacity) if players want a cheaper or cleaner look.
15. **Keep the 2,000 Hz loop allocation-free:** flat arrays, reused scratch vectors, and a `pcall` around `update` that logs the first error once.
