-- Offline tests for the flexbody sculpting demo.
-- Run from the repository root:
--   BEAMNG_HARNESS=/path/to/beamng-harness lua5.1 tests/test_cage_servo.lua
--   BEAMNG_HARNESS=/path/to/beamng-harness luajit tests/test_cage_servo.lua
-- Uses the shared BeamNG mock harness (override
-- with BEAMNG_HARNESS=/path). The harness is not part of this repository.
--
-- The mock integrates the cage nodes with a spring-damper beam solver and
-- gravity. It does not reproduce BeamNG collision, flexbody skinning, or
-- rendering, so in-game checks are still required.

local harness = assert(os.getenv("BEAMNG_HARNESS"), "Set BEAMNG_HARNESS to the directory containing vlua.lua")
package.path = harness .. "/?.lua;" .. package.path
local vlua = require("vlua")

local root = os.getenv("REPO_ROOT") or "."
local dir = root .. "/example/vehicles/flexbody_sculpt_demo"
local DT = 0.0005

local passed, failed = 0, 0
local function check(cond, msg, detail)
  if cond then
    passed = passed + 1
    print("  ok   " .. msg)
  else
    failed = failed + 1
    print("  FAIL " .. msg .. (detail and ("  (" .. tostring(detail) .. ")") or ""))
  end
end

local function setup(config)
  local env = vlua.new{ jbeam = dir, config = dir .. "/" .. config, refNode = "c0" }
  local cageGroup = (config == "contact.pc") and "cage_contact_nodes" or "cage_nodes"
  local cage, host = {}, {}
  for _, cid in ipairs(env.nodeOrder) do
    local n = env.nodes[cid]
    local g = n.group
    local inCage = false
    if type(g) == "table" then
      for _, gg in pairs(g) do if gg == cageGroup then inCage = true end end
    elseif g == cageGroup then inCage = true end
    if inCage then
      n.dynamic = true
      cage[#cage + 1] = cid
    else
      n.fixed = true
      host[#host + 1] = cid
    end
  end
  local C = env:load(dir .. "/lua/controller/cageServo.lua")
  local H = env:load(dir .. "/lua/controller/sculptHost.lua")
  env.controllers = env.controllers or {}
  env.controllers.cageServo = C
  env.controllers.sculptHost = H
  local args
  if config == "contact.pc" then
    args = { cageGroup = "cage_contact_nodes", nodePrefix = "cg_", refNode = "c0", contact = true, stretch = 100, period = 6 }
  else
    args = { cageGroup = "cage_nodes", nodePrefix = "cg_", refNode = "c0", contact = false, stretch = 100, period = 6 }
  end
  H.init({})
  C.init(args)
  return env, C, H, cage
end

-- Advance physics: controller, then beam/gravity integration of the cage.
local stats
local function run(env, C, cage, steps, perStep)
  for k = 1, steps do
    if perStep then perStep(k * DT) end
    env:step(C, 1, DT)
    env:stepBeams(DT, cage)
    if stats then
      for _, cid in ipairs(cage) do
        local p = env.nodes[cid].pos
        if p.z < stats.minZ then stats.minZ = p.z end
      end
    end
  end
end

local function cageStats(env, cage)
  local cx, cy, cz = 0, 0, 0
  local minx, maxx, miny, maxy, minz, maxz = 1e9, -1e9, 1e9, -1e9, 1e9, -1e9
  for _, cid in ipairs(cage) do
    local p = env.nodes[cid].pos
    cx, cy, cz = cx + p.x, cy + p.y, cz + p.z
    minx, maxx = math.min(minx, p.x), math.max(maxx, p.x)
    miny, maxy = math.min(miny, p.y), math.max(maxy, p.y)
    minz, maxz = math.min(minz, p.z), math.max(maxz, p.z)
  end
  local n = #cage
  return { cx = cx / n, cy = cy / n, cz = cz / n, ex = maxx - minx, ey = maxy - miny, ez = maxz - minz, minz = minz }
end

local function maxRestError(env, cage)
  local m = 0
  for _, cid in ipairs(cage) do
    local n = env.nodes[cid]
    m = math.max(m, (n.pos - n.spawnPos):length())
  end
  return m
end

local function allFinite(env)
  for _, cid in ipairs(env.nodeOrder) do
    local n = env.nodes[cid]
    for _, val in ipairs{ n.pos.x, n.pos.y, n.pos.z, n.vel.x, n.vel.y, n.vel.z } do
      if val ~= val or val == math.huge or val == -math.huge then return false end
    end
  end
  return true
end

print("visual cage (default.pc)")
do
  local env, C, H, cage = setup("default.pc")
  check(#cage == 42, "cage has 42 nodes", #cage)
  check(C.getState().nodeCount == 42, "controller cached 42 cage nodes", C.getState().nodeCount)

  local hs = H.getState()
  check(hs.excludedCageNodeCount == 42, "host excludes the 42 cage nodes", hs.excludedCageNodeCount)
  check(hs.hostNodeCount == 15, "host counts 15 structural nodes", hs.hostNodeCount)
  check(math.abs(hs.hostMass - 450.0) < 1e-6, "host mass excludes cage mass (450 kg)", hs.hostMass)

  -- Spawn / standstill hold in manual mode with morph 0 (rest sphere)
  C.setMode("manual")
  C.setManualMorph(0)
  run(env, C, cage, 4000)
  local err = maxRestError(env, cage)
  check(err < 0.002, "standstill: rest sphere held within 2 mm", string.format("%.5f m", err))

  -- Jitter at standstill over the next second
  local maxSpeed = 0
  for k = 1, 2000 do
    env:step(C, 1, DT)
    env:stepBeams(DT, cage)
    for _, cid in ipairs(cage) do
      maxSpeed = math.max(maxSpeed, env.nodes[cid].vel:length())
    end
  end
  check(maxSpeed < 0.01, "standstill: no jitter (max node speed < 0.01 m/s)", string.format("%.5f", maxSpeed))

  -- Stretch
  C.setManualMorph(1)
  run(env, C, cage, 6000)
  local st = cageStats(env, cage)
  check(st.ey > 2.6, "full morph stretches the sphere along Y", string.format("ey=%.3f", st.ey))
  check(st.ex < 1.3 and st.ez < 1.3, "full morph thins the sphere across Y", string.format("ex=%.3f ez=%.3f", st.ex, st.ez))
  check(st.minz > 1.15 - 0.02, "stretched shape stays above the body top (1.15 m)", string.format("minz=%.3f", st.minz))

  -- Back to sphere
  C.setManualMorph(0)
  run(env, C, cage, 6000)
  err = maxRestError(env, cage)
  check(err < 0.01, "returns to the sphere within 1 cm", string.format("%.5f m", err))

  -- Collapse
  C.toggleEnabled()
  stats = { minZ = 1e9 }
  run(env, C, cage, 6000)
  stats = nil
  st = cageStats(env, cage)
  check(st.ex < 0.2 and st.ey < 0.2 and st.ez < 0.2, "collapsed cage is a tiny knot", string.format("%.3f %.3f %.3f", st.ex, st.ey, st.ez))
  check(math.abs(st.cz - 0.60) < 0.05, "collapsed knot sits at the body centre (z 0.60)", string.format("cz=%.3f", st.cz))
  check(st.cz + st.ez / 2 < 1.15 and st.cz - st.ez / 2 > 0.05, "collapsed knot is inside the body", string.format("cz=%.3f ez=%.3f", st.cz, st.ez))
  local maxSpeed2 = 0
  for k = 1, 2000 do
    env:step(C, 1, DT)
    env:stepBeams(DT, cage)
    for _, cid in ipairs(cage) do maxSpeed2 = math.max(maxSpeed2, env.nodes[cid].vel:length()) end
  end
  check(maxSpeed2 < 0.02, "collapsed knot does not oscillate", string.format("%.5f m/s", maxSpeed2))

  -- Show again
  C.toggleEnabled()
  run(env, C, cage, 6000)
  err = maxRestError(env, cage)
  check(err < 0.01, "showing again restores the sphere", string.format("%.5f m", err))

  -- Automatic demo cycle reaches a stretched shape and comes back
  C.setMode("demo")
  local maxEy = 0
  run(env, C, cage, math.floor(6.0 / DT), function()
    local s = cageStats(env, cage)
    if s.ey > maxEy then maxEy = s.ey end
  end)
  check(maxEy > 2.4, "demo mode stretches during its cycle", string.format("max ey=%.3f", maxEy))

  -- Speed mode uses horizontal speed
  C.setMode("speed")
  env.vel:set(0, -15, 0)
  run(env, C, cage, 6000)
  st = cageStats(env, cage)
  check(st.ey > 2.6, "speed mode stretches at 15 m/s", string.format("ey=%.3f", st.ey))
  env.vel:set(0, 0, 0)
  run(env, C, cage, 6000)

  -- Host acceleration: cage should follow without large lag
  C.setMode("manual")
  C.setManualMorph(0)
  local worst = 0
  local refCid = env.nameToCid["c0"]
  local rel0 = {}
  for _, cid in ipairs(cage) do rel0[cid] = env.nodes[cid].pos - env.nodes[refCid].pos end
  for k = 1, 2000 do
    -- accelerate host at 20 m/s^2 along -Y, moving host nodes rigidly
    env.vel.y = env.vel.y - 20 * DT
    for _, cid in ipairs(env.nodeOrder) do
      local n = env.nodes[cid]
      if n.fixed then n.pos.y = n.pos.y + env.vel.y * DT; n.spawnPos.y = n.spawnPos.y + env.vel.y * DT end
    end
    env:step(C, 1, DT)
    env:stepBeams(DT, cage)
    if k > 400 then
      for _, cid in ipairs(cage) do
        local rel = env.nodes[cid].pos - env.nodes[refCid].pos
        worst = math.max(worst, (rel - rel0[cid]):length())
      end
    end
  end
  check(worst < 0.08, "cage follows a 20 m/s^2 host acceleration within 8 cm", string.format("%.4f m", worst))
  env.vel:set(0, 0, 0)

  check(allFinite(env), "all node states finite")
  check(#env.forceErrors == 0, "no force API errors", #env.forceErrors)
end

print("contact cage (contact.pc)")
do
  local env, C, H, cage = setup("contact.pc")
  check(#cage == 42, "contact cage has 42 nodes", #cage)
  check(C.getState().contact == true, "controller knows the cage is a contact cage")
  C.setMode("manual")
  C.setManualMorph(0)
  run(env, C, cage, 4000)
  local err = maxRestError(env, cage)
  check(err < 0.002, "contact cage holds the rest sphere", string.format("%.5f m", err))

  -- Reaction: push the cage off target by displacing it and check anchor forces.
  local anchor = env.nameToCid["top"]
  local seen = false
  local origApply = obj.applyForceVector
  local anchorForce = 0
  obj.applyForceVector = function(a, b, c)
    local id, f
    if a == obj then id, f = b, c else id, f = a, b end
    if id == anchor and f then anchorForce = anchorForce + math.abs(f.x) + math.abs(f.y) + math.abs(f.z) end
    return origApply(a, b, c)
  end
  for _, cid in ipairs(cage) do env.nodes[cid].pos.z = env.nodes[cid].pos.z + 0.3 end
  run(env, C, cage, 200)
  obj.applyForceVector = origApply
  seen = anchorForce > 0
  check(seen, "contact cage returns a reaction force to the host anchor", string.format("%.2f", anchorForce))

  C.toggleEnabled()
  run(env, C, cage, 6000)
  local st = cageStats(env, cage)
  check(st.ex < 0.2 and st.ey < 0.2 and st.ez < 0.2, "contact cage collapses into a tiny knot", string.format("%.3f %.3f %.3f", st.ex, st.ey, st.ez))
  check(allFinite(env), "contact cage states finite")
  check(#env.forceErrors == 0, "no force API errors (contact)", #env.forceErrors)
end

print("visual cage applies no reaction to the host")
do
  local env, C, H, cage = setup("default.pc")
  local anchor = env.nameToCid["top"]
  local anchorForce = 0
  local origApply = obj.applyForceVector
  obj.applyForceVector = function(a, b, c)
    local id, f
    if a == obj then id, f = b, c else id, f = a, b end
    if id == anchor then anchorForce = anchorForce + 1 end
    return origApply(a, b, c)
  end
  C.setMode("manual")
  run(env, C, cage, 100)
  obj.applyForceVector = origApply
  check(anchorForce == 0, "no reaction force on host anchor for the visual cage", anchorForce)
end

print(string.format("%d passed, %d failed", passed, failed))
if failed > 0 then os.exit(1) end
