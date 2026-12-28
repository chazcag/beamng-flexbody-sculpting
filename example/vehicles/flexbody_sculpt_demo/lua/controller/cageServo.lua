-- cageServo.lua
-- Generic 2,000 Hz force servo for a sculpted auxiliary node cage.
--
-- Each physics step, every cage node is pulled toward a target with a
-- mass-scaled PD + integral force (see docs/REALTIME_FLEXBODY_SCULPTING_v2.md):
--   * targets are built in vehicle-local space and rotated into world axes
--     with a low-passed vehicle basis;
--   * damping uses the solver's node velocity (obj:getNodeVelocityVector),
--     never a finite difference of the position error;
--   * the host's rigid rotation about the reference node (omega x r) is removed;
--   * target-velocity feed-forward reduces lag during fast morphs;
--   * a clamped integral cancels steady sag from cage beam and tether tension;
--   * P + I is clamped separately so damping is never clipped;
--   * gravity is cancelled and host acceleration is fed forward.
--
-- The demo target (a sphere that stretches into an ellipsoid, and collapses
-- into the body when hidden) is only an example. Replace computeTargetLocal
-- and updateDrive with your own shape.
--
-- JBeam controller arguments (all optional):
--   cageGroup   node group of the cage            (default "cage_nodes")
--   nodePrefix  name prefix of the cage nodes     (default "cg_")
--   refNode     host reference node               (default "c0")
--   contact     true for a colliding cage         (default false)
--   stretch     stretch amount in percent         (default 100)
--   period      demo cycle period in seconds      (default 6)
--   scale       size factor for every target      (default 1)
--   anchors     host nodes that receive the reaction of a contact cage
--               (default { "top" })

local M = {}
local K = {}   -- constants (one upvalue instead of many; Lua 5.1 allows 60 per function)
M.type = "auxiliary"
M.defaultOrder = 110

-- Servo gains (accelerations, so independent of node mass and size)
K.G = 9.81
K.KP = 2200.0
K.KD = 105.0
K.KI = 6000.0
K.MAX_I_ACCEL = 1500.0
K.MAX_P_ACCEL = 2000.0
K.MAX_ACCEL = 3500.0
K.VEL_TAU = 0.015
K.BASIS_TAU = 0.015
K.HOST_ACCEL_TAU = 0.03
K.MAX_HOST_ACCEL = 90.0
K.FF_MAX_SPEED = 40.0
K.TELEPORT_DIST = 25.0

-- Demo shape, in units of the size factor (reference size)
K.ORB_R = 0.75
K.ORB_CZ = 1.90          -- rest sphere centre height
K.COLLAPSE_CZ = 0.60     -- body centre
K.COLLAPSE_R = 0.05
K.STRETCH_MAX = 1.2      -- extra length factor at full morph and 100% stretch
K.MORPH_TAU = 0.24
K.BLEND_TAU = 0.20
K.SPEED_FULL = 15.0      -- m/s horizontal speed for full morph in speed mode

-- Contact-cage reaction returned to the host
K.REACTION_CLAMP = 280.0 -- N per anchor node, per axis

K.CAGE_FALLBACK_MASS = 0.35
local abs, sqrt, min, max, sin, cos, pi = math.abs, math.sqrt, math.min, math.max, math.sin, math.cos, math.pi

local function clamp(v, a, b)
  if v < a then return a end
  if v > b then return b end
  return v
end

local function smoothstep(x)
  x = clamp(x, 0.0, 1.0)
  return x * x * (3.0 - 2.0 * x)
end

-- Configuration
local cfg = {
  cageGroup = "cage_nodes",
  nodePrefix = "cg_",
  refNode = "c0",
  contact = false,
  stretch = 1.0,
  period = 6.0,
  scale = 1.0,
  anchors = { "top" },
}

-- Cage node storage: flat parallel arrays, no per-step allocation
local nCount = 0
local nCid, nMass = {}, {}
local nUx, nUy, nUz = {}, {}, {}
local prevNX, prevNY, prevNZ = {}, {}, {}
local fbVX, fbVY, fbVZ = {}, {}, {}
local hasPrev = {}
local intX, intY, intZ = {}, {}, {}
local prevTX, prevTY, prevTZ = {}, {}, {}
local hasPrevT = {}
local refCid = nil
local anchorCids = {}

-- Host basis (filtered) and angular velocity
local bInit = false
local bFx, bFy, bFz = 0, -1, 0
local bUx, bUy, bUz = 0, 0, 1
local pvFx, pvFy, pvFz, pvUx, pvUy, pvUz, pvLx, pvLy, pvLz = nil, nil, nil, nil, nil, nil, nil, nil, nil
local omX, omY, omZ = 0, 0, 0

-- Host velocity / acceleration feed-forward
local prevVX, prevVY, prevVZ = nil, nil, nil
local hostAX, hostAY, hostAZ = 0, 0, 0

-- Drive state
local mode = "demo"          -- "demo" (automatic cycle), "speed", or "manual"
local manualMorph = 0.0
local demoTime = 0.0
local morph = 0.0
local enabled = true
local activeBlend = 1.0
local horizSpeed = 0.0
local ffGain = 0.0
local loggedErr = false

local scratch = nil          -- reused vec3, created on first use
local react = nil

local function groupMatches(g, want)
  if type(g) == "string" then return g == want end
  if type(g) == "table" then
    for k, val in pairs(g) do
      if val == want or (k == want and val) then return true end
    end
  end
  return false
end

-- True for nodes that belong to this cage. Other controllers that sum forces,
-- mass, centre of mass, aerodynamics or damage over nodes should skip them.
local function isCageNode(n)
  if type(n) ~= "table" then return false end
  local p = cfg.nodePrefix
  if type(n.name) == "string" and p ~= "" and string.sub(n.name, 1, #p) == p then
    return true
  end
  return groupMatches(n.group, cfg.cageGroup)
end

local function nodeId(cid, n)
  if type(cid) == "number" then return cid end
  if type(n) == "table" and type(n.cid) == "number" then return n.cid end
  return nil
end

local function cacheNodes()
  nCount = 0
  refCid = nil
  anchorCids = {}
  if not (v and v.data and v.data.nodes) then return end
  local anchorWanted = {}
  for _, name in ipairs(cfg.anchors) do anchorWanted[name] = true end
  for cid, n in pairs(v.data.nodes) do
    local id = nodeId(cid, n)
    if id and type(n) == "table" then
      if n.name == cfg.refNode then refCid = id end
      if n.name and anchorWanted[n.name] and not isCageNode(n) then
        anchorCids[#anchorCids + 1] = id
      end
      if isCageNode(n) then
        local m = (obj and obj.getNodeMass) and (obj:getNodeMass(id) or 0) or K.CAGE_FALLBACK_MASS
        if not m or m <= 0 or m > 1e5 then m = K.CAGE_FALLBACK_MASS end
        local px, py, pz
        if n.pos ~= nil then
          local ok, x, y, z = pcall(function() return n.pos.x, n.pos.y, n.pos.z end)
          if ok and type(x) == "number" and type(y) == "number" and type(z) == "number" then
            px, py, pz = x, y, z
          end
        end
        nCount = nCount + 1
        nCid[nCount] = id
        nMass[nCount] = m
        nUx[nCount], nUy[nCount], nUz[nCount] = px or 0, py or 0, pz or 0
        prevNX[nCount], prevNY[nCount], prevNZ[nCount] = 0, 0, 0
        fbVX[nCount], fbVY[nCount], fbVZ[nCount] = 0, 0, 0
        hasPrev[nCount] = false
        intX[nCount], intY[nCount], intZ[nCount] = 0, 0, 0
        prevTX[nCount], prevTY[nCount], prevTZ[nCount] = 0, 0, 0
        hasPrevT[nCount] = false
      end
    end
  end
  -- Canonical directions are measured from the rest centroid, not the origin,
  -- because the cage is not centred on the vehicle origin.
  if nCount > 0 then
    local cx, cy, cz = 0, 0, 0
    for i = 1, nCount do cx, cy, cz = cx + nUx[i], cy + nUy[i], cz + nUz[i] end
    cx, cy, cz = cx / nCount, cy / nCount, cz / nCount
    for i = 1, nCount do
      local ox, oy, oz = nUx[i] - cx, nUy[i] - cy, nUz[i] - cz
      local len = sqrt(ox * ox + oy * oy + oz * oz)
      if len < 1e-6 then ox, oy, oz, len = 0, 0, 1, 1 end
      nUx[i], nUy[i], nUz[i] = ox / len, oy / len, oz / len
    end
  end
end

-- Example target: unit direction (ux, uy, uz) -> vehicle-local position.
-- morph in 0..1, blend in 0..1 (0 = collapsed/hidden), s = size factor.
local function computeTargetLocal(ux, uy, uz, uMorph, aBlend, s)
  local t = smoothstep(uMorph)
  local e = smoothstep(aBlend)
  local stretch = 1.0 + K.STRETCH_MAX * cfg.stretch * t

  -- Active shape: sphere stretched along the forward/back axis (-Y/+Y),
  -- thinned across it so the volume stays roughly similar.
  local thin = 1.0 / sqrt(stretch)
  local ax = K.ORB_R * thin * ux
  local ay = K.ORB_R * stretch * uy
  local az = K.ORB_CZ + K.ORB_R * thin * uz

  -- Collapsed shape: tiny knot inside the opaque body
  local kx = K.COLLAPSE_R * ux
  local ky = K.COLLAPSE_R * uy
  local kz = K.COLLAPSE_CZ + K.COLLAPSE_R * uz

  local tx = (kx + (ax - kx) * e) * s
  local ty = (ky + (ay - ky) * e) * s
  local tz = (kz + (az - kz) * e) * s

  -- No clearance projection here: the rest sphere already touches the body
  -- top, and stretching thins it vertically, so active targets never enter
  -- the body. A shape that swings past bodywork would add one, weighted by
  -- the same blend e (see the v2 guide, "Fast morphs lag").
  return tx, ty, tz
end

local function updateDrive(dt)
  local raw
  if mode == "speed" then
    raw = clamp(horizSpeed / K.SPEED_FULL, 0.0, 1.0)
  elseif mode == "manual" then
    raw = manualMorph
  else
    demoTime = demoTime + dt
    raw = 0.5 - 0.5 * cos(2.0 * pi * demoTime / max(cfg.period, 0.5))
  end
  morph = morph + (raw - morph) * min(1.0, dt / K.MORPH_TAU)
  local targetActive = enabled and 1.0 or 0.0
  activeBlend = activeBlend + (targetActive - activeBlend) * min(1.0, dt / K.BLEND_TAU)
end

local function updateBasisAndHost(dt, fwd, up, vel)
  -- Low-pass and re-orthonormalize the basis
  local a = bInit and min(1.0, dt / K.BASIS_TAU) or 1.0
  bInit = true
  bFx = bFx + (fwd.x - bFx) * a
  bFy = bFy + (fwd.y - bFy) * a
  bFz = bFz + (fwd.z - bFz) * a
  bUx = bUx + (up.x - bUx) * a
  bUy = bUy + (up.y - bUy) * a
  bUz = bUz + (up.z - bUz) * a
  local fl = sqrt(bFx * bFx + bFy * bFy + bFz * bFz)
  if fl < 1e-6 then bFx, bFy, bFz, fl = fwd.x, fwd.y, fwd.z, 1.0 end
  bFx, bFy, bFz = bFx / fl, bFy / fl, bFz / fl
  local d = bUx * bFx + bUy * bFy + bUz * bFz
  bUx, bUy, bUz = bUx - d * bFx, bUy - d * bFy, bUz - d * bFz
  local ul = sqrt(bUx * bUx + bUy * bUy + bUz * bUz)
  if ul < 1e-6 then bUx, bUy, bUz, ul = up.x, up.y, up.z, 1.0 end
  bUx, bUy, bUz = bUx / ul, bUy / ul, bUz / ul

  -- left = up x forward
  local lx = bUy * bFz - bUz * bFy
  local ly = bUz * bFx - bUx * bFz
  local lz = bUx * bFy - bUy * bFx
  local ll = sqrt(lx * lx + ly * ly + lz * lz)
  if ll > 1e-9 then lx, ly, lz = lx / ll, ly / ll, lz / ll end

  -- Angular velocity from the filtered basis: omega = 0.5 * sum(axis x d(axis)/dt)
  if pvFx ~= nil then
    local dfx, dfy, dfz = (bFx - pvFx) / dt, (bFy - pvFy) / dt, (bFz - pvFz) / dt
    local dux, duy, duz = (bUx - pvUx) / dt, (bUy - pvUy) / dt, (bUz - pvUz) / dt
    local dlx, dly, dlz = (lx - pvLx) / dt, (ly - pvLy) / dt, (lz - pvLz) / dt
    local wx = 0.5 * ((bFy * dfz - bFz * dfy) + (bUy * duz - bUz * duy) + (ly * dlz - lz * dly))
    local wy = 0.5 * ((bFz * dfx - bFx * dfz) + (bUz * dux - bUx * duz) + (lz * dlx - lx * dlz))
    local wz = 0.5 * ((bFx * dfy - bFy * dfx) + (bUx * duy - bUy * dux) + (lx * dly - ly * dlx))
    local wA = min(1.0, dt / 0.02)
    omX = omX + (wx - omX) * wA
    omY = omY + (wy - omY) * wA
    omZ = omZ + (wz - omZ) * wA
  end
  pvFx, pvFy, pvFz = bFx, bFy, bFz
  pvUx, pvUy, pvUz = bUx, bUy, bUz
  pvLx, pvLy, pvLz = lx, ly, lz

  -- Host acceleration feed-forward
  if prevVX ~= nil then
    local rax = clamp((vel.x - prevVX) / dt, -K.MAX_HOST_ACCEL, K.MAX_HOST_ACCEL)
    local ray = clamp((vel.y - prevVY) / dt, -K.MAX_HOST_ACCEL, K.MAX_HOST_ACCEL)
    local raz = clamp((vel.z - prevVZ) / dt, -K.MAX_HOST_ACCEL, K.MAX_HOST_ACCEL)
    local hA = min(1.0, dt / K.HOST_ACCEL_TAU)
    hostAX = hostAX + (rax - hostAX) * hA
    hostAY = hostAY + (ray - hostAY) * hA
    hostAZ = hostAZ + (raz - hostAZ) * hA
  else
    hostAX, hostAY, hostAZ = 0, 0, 0
  end
  prevVX, prevVY, prevVZ = vel.x, vel.y, vel.z

  -- Horizontal speed (vehicle state, not input)
  local hx = vel.x - bUx * (vel.x * bUx + vel.y * bUy + vel.z * bUz)
  local hy = vel.y - bUy * (vel.x * bUx + vel.y * bUy + vel.z * bUz)
  local hz = vel.z - bUz * (vel.x * bUx + vel.y * bUy + vel.z * bUz)
  horizSpeed = sqrt(hx * hx + hy * hy)
  return lx, ly, lz
end

local function updateImpl(dt)
  if not dt or dt <= 0 or dt > 0.05 then return end
  if nCount == 0 then cacheNodes() end
  if nCount == 0 then return end
  if not scratch then scratch = vec3(0, 0, 0) end
  if not react then react = vec3(0, 0, 0) end

  local vel = obj:getVelocity()
  local fwd = obj:getDirectionVector()
  local up = obj:getDirectionVectorUp()
  if not (vel and fwd and up) then return end
  fwd = fwd:normalized()
  up = up:normalized()

  local lx, ly, lz = updateBasisAndHost(dt, fwd, up, vel)
  local bx, by, bz = -bFx, -bFy, -bFz   -- back = -forward
  updateDrive(dt)

  -- Reference node position (world). Node positions from getNodePosition are
  -- relative to the reference node, in world axes.
  local refX, refY, refZ = 0, 0, 0
  if refCid ~= nil and obj.getAbsNodePosition then
    local rp = obj:getAbsNodePosition(refCid)
    if rp then refX, refY, refZ = rp.x, rp.y, rp.z end
  end

  ffGain = ffGain + (1.0 / max(dt, 0.004) - ffGain) * min(1.0, dt / 0.012)
  local vx, vy, vz = vel.x, vel.y, vel.z
  local s = cfg.scale
  local getNodeVel = obj.getNodeVelocityVector

  -- Reaction accumulators (contact cage only)
  local sumX, sumY, sumZ = 0, 0, 0

  for i = 1, nCount do
    local cid = nCid[i]
    local m = nMass[i]
    local rp = obj:getNodePosition(cid)
    if rp then
      local nRelX, nRelY, nRelZ = rp.x, rp.y, rp.z

      local tx, ty, tz = computeTargetLocal(nUx[i], nUy[i], nUz[i], morph, activeBlend, s)
      local tRelX = lx * tx + bx * ty + bUx * tz
      local tRelY = ly * tx + by * ty + bUy * tz
      local tRelZ = lz * tx + bz * ty + bUz * tz

      local errX, errY, errZ = tRelX - nRelX, tRelY - nRelY, tRelZ - nRelZ

      -- Relative node velocity without differentiating the error
      local rvX, rvY, rvZ
      if getNodeVel then
        local nv = getNodeVel(obj, cid)
        if nv then rvX, rvY, rvZ = nv.x - vx, nv.y - vy, nv.z - vz end
      end
      do
        local fvX, fvY, fvZ = fbVX[i], fbVY[i], fbVZ[i]
        if hasPrev[i] then
          local dnx, dny, dnz = nRelX - prevNX[i], nRelY - prevNY[i], nRelZ - prevNZ[i]
          if abs(dnx) < K.TELEPORT_DIST and abs(dny) < K.TELEPORT_DIST and abs(dnz) < K.TELEPORT_DIST then
            local vA = min(1.0, dt / K.VEL_TAU)
            fvX = fvX + (dnx / dt - fvX) * vA
            fvY = fvY + (dny / dt - fvY) * vA
            fvZ = fvZ + (dnz / dt - fvZ) * vA
          else
            fvX, fvY, fvZ = 0, 0, 0
          end
        end
        prevNX[i], prevNY[i], prevNZ[i] = nRelX, nRelY, nRelZ
        fbVX[i], fbVY[i], fbVZ[i] = fvX, fvY, fvZ
        hasPrev[i] = true
        if rvX == nil then rvX, rvY, rvZ = fvX, fvY, fvZ end
      end

      -- Target-velocity feed-forward
      local tvX, tvY, tvZ = 0, 0, 0
      if hasPrevT[i] then
        tvX = (tRelX - prevTX[i]) * ffGain
        tvY = (tRelY - prevTY[i]) * ffGain
        tvZ = (tRelZ - prevTZ[i]) * ffGain
        local tvl = sqrt(tvX * tvX + tvY * tvY + tvZ * tvZ)
        if tvl > K.FF_MAX_SPEED then
          local sc = K.FF_MAX_SPEED / tvl
          tvX, tvY, tvZ = tvX * sc, tvY * sc, tvZ * sc
        end
      end
      prevTX[i], prevTY[i], prevTZ[i] = tRelX, tRelY, tRelZ
      hasPrevT[i] = true

      -- Remove rigid rotation of the host about its reference node
      rvX = rvX - (omY * nRelZ - omZ * nRelY)
      rvY = rvY - (omZ * nRelX - omX * nRelZ)
      rvZ = rvZ - (omX * nRelY - omY * nRelX)

      -- Clamped integral
      local ix = intX[i] + errX * dt
      local iy = intY[i] + errY * dt
      local iz = intZ[i] + errZ * dt
      local iMag = K.KI * sqrt(ix * ix + iy * iy + iz * iz)
      if iMag > K.MAX_I_ACCEL then
        local sc = K.MAX_I_ACCEL / iMag
        ix, iy, iz = ix * sc, iy * sc, iz * sc
      end
      intX[i], intY[i], intZ[i] = ix, iy, iz

      -- Clamp only P + I
      local pAx = clamp(K.KP * errX + K.KI * ix, -K.MAX_P_ACCEL, K.MAX_P_ACCEL)
      local pAy = clamp(K.KP * errY + K.KI * iy, -K.MAX_P_ACCEL, K.MAX_P_ACCEL)
      local pAz = clamp(K.KP * errZ + K.KI * iz, -K.MAX_P_ACCEL, K.MAX_P_ACCEL)
      local aX = pAx - K.KD * (rvX - tvX) + hostAX
      local aY = pAy - K.KD * (rvY - tvY) + hostAY
      local aZ = pAz - K.KD * (rvZ - tvZ) + hostAZ + K.G

      local aMag = sqrt(aX * aX + aY * aY + aZ * aZ)
      if aMag > K.MAX_ACCEL then
        local sc = K.MAX_ACCEL / aMag
        aX, aY, aZ = aX * sc, aY * sc, aZ * sc
      end

      local fx, fy, fz = aX * m, aY * m, aZ * m
      scratch:set(fx, fy, fz)
      obj:applyForceVector(cid, scratch)

      if cfg.contact then
        -- Servo force without the gravity-compensation part
        sumX = sumX + fx
        sumY = sumY + fy
        sumZ = sumZ + (aZ - K.G) * m
      end
    end
  end

  -- Contact cage: return the opposite of the servo force to host anchors,
  -- while the shape is exposed. Soft tethers alone transmit little.
  if cfg.contact and #anchorCids > 0 then
    local e = smoothstep(activeBlend)
    local k = #anchorCids
    local rx = clamp(-sumX * e / k, -K.REACTION_CLAMP, K.REACTION_CLAMP)
    local ry = clamp(-sumY * e / k, -K.REACTION_CLAMP, K.REACTION_CLAMP)
    local rz = clamp(-sumZ * e / k, -K.REACTION_CLAMP, K.REACTION_CLAMP)
    react:set(rx, ry, rz)
    for j = 1, k do
      obj:applyForceVector(anchorCids[j], react)
    end
  end
end

local function update(dt)
  local ok, err = pcall(updateImpl, dt)
  if not ok and not loggedErr then
    loggedErr = true
    if log then log("E", "cageServo", "update error: " .. tostring(err)) end
  end
end

local function notify(msg)
  if guihooks and guihooks.message then pcall(guihooks.message, msg, 2.0, "cageServo") end
end

local function toggleEnabled()
  enabled = not enabled
  notify(enabled and "Sculpted shape: shown" or "Sculpted shape: collapsed")
end

local function setEnabled(en) enabled = (en == true) end

local function cycleMode()
  if mode == "demo" then mode = "speed"
  elseif mode == "speed" then mode = "manual"
  else mode = "demo" end
  notify("Sculpt mode: " .. mode)
end

local function setMode(m)
  if m == "demo" or m == "speed" or m == "manual" then mode = m end
end

local function setManualMorph(x)
  manualMorph = clamp(tonumber(x) or 0, 0.0, 1.0)
end

local function reset()
  cacheNodes()
  morph = 0.0
  demoTime = 0.0
  activeBlend = enabled and 1.0 or 0.0
  ffGain = 0.0
  prevVX, prevVY, prevVZ = nil, nil, nil
  hostAX, hostAY, hostAZ = 0, 0, 0
  bInit = false
  bFx, bFy, bFz = 0, -1, 0
  bUx, bUy, bUz = 0, 0, 1
  pvFx, pvFy, pvFz, pvUx, pvUy, pvUz, pvLx, pvLy, pvLz = nil, nil, nil, nil, nil, nil, nil, nil, nil
  omX, omY, omZ = 0, 0, 0
end

local function num(x, def)
  local n = tonumber(x)
  if n == nil then return def end
  return n
end

local function init(jbeamData)
  if type(jbeamData) == "table" then
    if type(jbeamData.cageGroup) == "string" then cfg.cageGroup = jbeamData.cageGroup end
    if type(jbeamData.nodePrefix) == "string" then cfg.nodePrefix = jbeamData.nodePrefix end
    if type(jbeamData.refNode) == "string" then cfg.refNode = jbeamData.refNode end
    cfg.contact = (jbeamData.contact == true)
    cfg.stretch = clamp(num(jbeamData.stretch, 100), 0, 200) / 100
    cfg.period = clamp(num(jbeamData.period, 6), 0.5, 60)
    cfg.scale = clamp(num(jbeamData.scale, 1.0), 0.05, 20)
    if type(jbeamData.anchors) == "table" then cfg.anchors = jbeamData.anchors end
  end
  enabled = true
  mode = "demo"
  reset()
end

local function getState()
  return {
    nodeCount = nCount,
    mode = mode,
    morph = morph,
    enabled = enabled,
    activeBlend = activeBlend,
    horizSpeed = horizSpeed,
    contact = cfg.contact,
    scale = cfg.scale,
    cageGroup = cfg.cageGroup,
  }
end

-- Local-space centroid of the cage, relative to the reference node (for tests)
local function getCageCentroidLocal()
  if nCount == 0 then return nil end
  local sx, sy, sz = 0, 0, 0
  for i = 1, nCount do
    local p = obj:getAbsNodePosition(nCid[i])
    sx, sy, sz = sx + p.x, sy + p.y, sz + p.z
  end
  return sx / nCount, sy / nCount, sz / nCount
end

M.init = init
M.reset = reset
M.update = update
M.toggleEnabled = toggleEnabled
M.setEnabled = setEnabled
M.cycleMode = cycleMode
M.setMode = setMode
M.setManualMorph = setManualMorph
M.getState = getState
M.isCageNode = isCageNode
M.computeTargetLocal = computeTargetLocal
M.getCageCentroidLocal = getCageCentroidLocal

return M
