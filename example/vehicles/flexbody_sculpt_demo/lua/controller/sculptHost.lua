-- sculptHost.lua
-- Minimal host controller for the sculpting demo.
--
-- Its only job is to show the exclusion rule from the v2 guide: every
-- controller that sums mass, centre of mass, forces, aerodynamics or damage
-- over nodes must skip the auxiliary cage. Here the host caches the
-- structural nodes (everything that is not a cage node) and reports their
-- mass and centre of mass. It applies no forces.
--
-- The demo body is a passive prop, so nothing else depends on this.

local M = {}
M.type = "auxiliary"
M.defaultOrder = 50

local hostCount = 0
local hostMass = 0.0
local hostCom = { x = 0.0, y = 0.0, z = 0.0 }
local cageCount = 0
local cageMass = 0.0

local function isCageNode(n)
  local c = controller and controller.getController and controller.getController("cageServo")
  if c and c.isCageNode then return c.isCageNode(n) end
  -- Fallback if the cage controller is not loaded: name prefix and groups
  if type(n) ~= "table" then return false end
  if type(n.name) == "string" and string.sub(n.name, 1, 3) == "cg_" then return true end
  local g = n.group
  if g == "cage_nodes" or g == "cage_contact_nodes" then return true end
  if type(g) == "table" then
    for k, val in pairs(g) do
      if val == "cage_nodes" or val == "cage_contact_nodes" or k == "cage_nodes" or k == "cage_contact_nodes" then
        return true
      end
    end
  end
  return false
end

local function cacheNodes()
  hostCount, hostMass, cageCount, cageMass = 0, 0.0, 0, 0.0
  local sx, sy, sz = 0.0, 0.0, 0.0
  if not (v and v.data and v.data.nodes) then return end
  for cid, n in pairs(v.data.nodes) do
    local id = cid
    if type(id) ~= "number" and type(n) == "table" and type(n.cid) == "number" then id = n.cid end
    if type(id) == "number" and type(n) == "table" then
      local m = (obj and obj.getNodeMass) and (obj:getNodeMass(id) or 0) or 0
      if isCageNode(n) then
        cageCount = cageCount + 1
        cageMass = cageMass + m
      else
        hostCount = hostCount + 1
        hostMass = hostMass + m
        local p = n.pos
        if p then sx, sy, sz = sx + p.x * m, sy + p.y * m, sz + p.z * m end
      end
    end
  end
  if hostMass > 0 then
    hostCom.x, hostCom.y, hostCom.z = sx / hostMass, sy / hostMass, sz / hostMass
  end
end

local function init() cacheNodes() end
local function reset() cacheNodes() end

local function getState()
  return {
    hostNodeCount = hostCount,
    hostMass = hostMass,
    hostCom = { x = hostCom.x, y = hostCom.y, z = hostCom.z },
    excludedCageNodeCount = cageCount,
    excludedCageMass = cageMass,
  }
end

M.init = init
M.reset = reset
M.getState = getState
M.isCageNode = isCageNode

return M
