-- Offline tests of the footwear recognition of utpp_body (M.StepSoles): form of the generated table shoe_soles.lua, which
-- component decides, when the angle is sent to UTPP.dll and when nothing is read or sent.
-- Globals set by the runner: UTPP_BODY_PATH (init.lua), UTPP_BODY_SOLES_PATH (shoe_soles.lua).
local results = { pass = 0, fail = 0 }
local function check(name, ok, detail)
  if ok then results.pass = results.pass + 1 else results.fail = results.fail + 1 end
  print(string.format("[%s] shoe soles: %s%s", ok and "PASS" or "FAIL", name, detail and (" -- " .. tostring(detail)) or ""))
end

local savedRegister, savedPath, savedGame = registerForEvent, UTPP_BODY_SOLES_PATH, Game
local function load(path)
  registerForEvent, UTPP_BODY_SOLES_PATH = nil, path -- no CET wiring in the offline test
  local mod = dofile(UTPP_BODY_PATH)
  registerForEvent, UTPP_BODY_SOLES_PATH = savedRegister, savedPath
  return mod
end

-- ---------------------------------------------------------------- the generated table
local M = load(savedPath)
local T = dofile(savedPath)
local rows, bad, kinds, top = 0, {}, {}, 0
for hash, r in pairs(T.soles) do
  rows = rows + 1
  if not (type(hash) == "string" and string.find(hash, "^%d+$") and M.NormHash(hash) == hash
      and (r.body == "male" or r.body == "female") and type(r.angle) == "number" and r.angle >= 0 and r.angle <= 20
      and type(r.flat) == "number" and r.flat >= r.angle and r.flat <= 20 and type(r.tip) == "number" and (r.tip > 0) == (r.angle > 0)
      and M.SOLE_RANK[r.kind] ~= nil) then bad[#bad + 1] = tostring(hash) end
  kinds[r.kind], top = (kinds[r.kind] or 0) + 1, math.max(top, r.angle)
end
check("table: version 1, 66 meshes, every row has a body, an angle 0..20, a flat one not below it, a tip height and a kind", T.version == 1 and rows == 66 and #bad == 0,
  rows .. " rows, bad: " .. table.concat(bad, " "))
check("table: outfits, shoes and feet, some of them turned", (kinds.outfit or 0) > 0 and (kinds.shoe or 0) > 0 and (kinds.foot or 0) > 0 and top > 0)
check("table: loaded by the module", M.solesError == nil and M.soles ~= nil and M.soles.male["6432505443445988078"].angle == 14.00
  and M.soles.female["6432505443445988078"] == nil)
check("a table with a broken row is refused, the loaded one stays", M.LoadSoles({ soles = { ["1"] = { body = "male", angle = "9", kind = "shoe" } } }) == false
  and M.LoadSoles({ soles = { ["1"] = { body = "cat", angle = 9, kind = "shoe" } } }) == false and M.LoadSoles(nil) == false
  and M.LoadSoles({ soles = { ["1"] = { body = "male", angle = 9, flat = "10", kind = "shoe" } } }) == false
  and M.LoadSoles({ soles = { ["1"] = { body = "male", angle = 9, tip = true, kind = "shoe" } } }) == false
  and M.soles.male["6432505443445988078"] ~= nil)

-- ---------------------------------------------------------------- mock game; own small table so that the numbers are plain
local SOLES = { soles = {
  ["101"] = { body = "male", angle = 14, kind = "shoe" }, ["102"] = { body = "male", angle = 9, kind = "shoe" },
  ["103"] = { body = "male", angle = 0, kind = "foot" }, ["104"] = { body = "male", angle = 6, kind = "outfit" },
  ["105"] = { body = "male", angle = 0, kind = "shoe" }, ["201"] = { body = "female", angle = 12, kind = "shoe" },
  ["203"] = { body = "female", angle = 2, kind = "foot" },
  ["106"] = { body = "male", angle = 12, flat = 16, tip = 1.9, kind = "shoe" }, ["107"] = { body = "male", angle = 12, flat = 16, tip = 1.4, kind = "shoe" },
  ["108"] = { body = "male", angle = 12, flat = 14, tip = 1.4, kind = "shoe" },
} }
local BODY = { name = "t0_000_pma_base__full", hash = "103", enabled = true } -- the man's body mesh with his bare feet
local function shoe(hash, name, enabled) return { name = name or ("s1_shoe_" .. hash), hash = hash, enabled = enabled ~= false } end

local function setup(gender, comps)
  local mod = load(savedPath)
  mod.LoadSoles(SOLES)
  local g = { gender = gender, comps = comps, key = "p1", reads = 0, sent = {}, logs = {}, now = 0,
              cfg = { enabled = false, hideFpp = true, showTpp = true, garments = false, garmentOffsets = false } }
  local api = {
    gender = function() return g.gender end,
    playerKey = function() return g.key end,
    frozen = function() return g.frozen end,
    components = function() g.reads = g.reads + 1; if g.noList then error("no list") end; return g.comps end,
    soleAngle = function(body, angle, flat, tip)
      g.whole = (g.whole or "") .. string.format("%d:%.2f:%.2f:%.2f ", body, angle, flat, tip)
      if g.missing then error("attempt to call a nil value") end
      if g.fail then g.fails = (g.fails or 0) + 1; error(g.fail) end
      g.sent[#g.sent + 1] = body .. ":" .. angle
      return g.answer == nil or g.answer
    end,
    repState = function() return "tpp" end,
    log = function(line) g.logs[#g.logs + 1] = line end,
  }
  mod.Config = function() return g.cfg end
  g.b = mod.Attach(api)
  g.b.footIntent = true -- third person on foot reported by the camera, the body implementation off
  g.run = function(seconds, before)
    for _ = 1, math.floor(seconds * 20 + 0.5) do
      g.now = g.now + 0.05
      g.b:Step(g.now)
      if before then before() end
      mod.StepSoles(g.now)
    end
    return table.concat(g.sent, " ")
  end
  g.count = function(needle)
    local n = 0
    for _, l in ipairs(g.logs) do if string.find(l, needle, 1, true) then n = n + 1 end end
    return n
  end
  g.mod = mod
  return g
end

-- ---------------------------------------------------------------- sending
local g = setup("male", { BODY, shoe("101") })
check("the shoe drawn on the man -> its angle, once in 10 s", g.run(10) == "1:14" and g.count("sole: s1_shoe_101 angle 14.00 (shoe)") == 1,
  table.concat(g.sent, " "))
check("own look at the components twice a second, not every frame", g.reads >= 19 and g.reads <= 21, g.reads .. " reads in 10 s")
g.comps = { BODY, shoe("102") }
check("another shoe -> one more value", g.run(5) == "1:14 1:9" and g.count("sole: ") == 2)
g.comps = { BODY, shoe("105") }
check("a known shoe with nothing to turn -> 0", g.run(5) == "1:14 1:9 1:0" and g.count("unknown") == 0)
g.key = "p2"
check("a new player entity -> sent again", g.run(2) == "1:14 1:9 1:0 1:0")
g.gender, g.comps, g.key = "female", { shoe("201") }, "p3"
check("the other body -> body 0 and her angle", g.run(2) == "1:14 1:9 1:0 1:0 0:12")

g = setup("male", { BODY, shoe("106") })
g.run(2)
g.comps = { BODY, shoe("107") }
g.run(2)
g.comps = { BODY, shoe("108") }
g.run(2)
g.comps = { BODY, shoe("101") }
g.run(2)
g.comps = { BODY }
check("flat angle and tip height go along, a change of one of them alone is sent; a row without them: the angle and 0, no shoe: 0",
  g.run(5) == "1:12 1:12 1:12 1:14 1:0" and g.whole == "1:12.00:16.00:1.90 1:12.00:16.00:1.40 1:12.00:14.00:1.40 1:14.00:14.00:0.00 1:0.00:0.00:0.00 "
  and g.count("sole: s1_shoe_106 angle 12.00, flat 16.00 (shoe)") == 1, g.whole)

g = setup("male", { BODY, shoe("101") })
g.b.footIntent = false
check("first person: nothing read, nothing sent", g.run(5) == "" and g.reads == 0)
g.b.footIntent = true
check("back in third person: found at the first look", g.run(0.05) == "1:14")
g.b.footIntent, g.comps = false, { BODY, shoe("102") }
check("... and first person keeps the last angle", g.run(5) == "1:14")

-- ---------------------------------------------------------------- which component decides
local function first(gender, comps) return setup(gender, comps).run(1) end
check("bare feet: the foot of the body mesh", first("female", { shoe("203", "l0_000_pwa_base__cs_flat") }) == "0:2")
check("shoe before the foot of the body mesh, in both orders", first("female", { shoe("203", "l0_x"), shoe("201") }) == "0:12"
  and first("female", { shoe("201"), shoe("203", "l0_x") }) == "0:12")
check("a suit with its own boots before shoes", first("male", { shoe("101"), shoe("104", "t2_suit"), BODY }) == "1:6")
check("two shoes: the larger angle", first("male", { shoe("102"), shoe("101") }) == "1:14" and first("male", { shoe("101"), shoe("102") }) == "1:14")
check("a hidden shoe does not count", first("male", { BODY, shoe("101", nil, false) }) == "1:0")
check("a hash as the game hands it over (ULL text)", first("male", { shoe("101ULL") }) == "1:14")
g = setup("male", { BODY, shoe("201") })
check("the shoe of the other body is no known shoe", g.run(1) == "1:0" and g.count("sole: unknown shoe s1_shoe_201 hash=201, no turn") == 1)

g = setup("female", { shoe("203", "l0_x"), shoe("999", "s1_modded_boot"), shoe("998", "s1_modded_boot_shadow") })
check("unknown shoe -> 0 (not the angle of the bare foot), one line for the shoe, none for its shadow mesh",
  g.run(10) == "0:0" and g.count("sole: unknown shoe s1_modded_boot hash=999, no turn") == 1 and g.count("unknown") == 1, table.concat(g.logs, " | "))
g.comps = { shoe("201") }
g.run(2)
g.comps = { shoe("999", "s1_modded_boot") }
check("... at once after a known shoe, no second line for the same mesh", g.run(0.6) == "0:0 0:12 0:0" and g.count("unknown") == 1)
g = setup("male", { shoe("101"), shoe("997", "s1_laces"), shoe("996", "s1_shoe_shadow") })
check("further parts of a known shoe: no line, its angle", g.run(2) == "1:14" and g.count("unknown") == 0)
g = setup("male", { BODY, shoe("996", "s1_shoe_shadow") })
check("only the shadow mesh of a shoe there: it counts as unknown and is named", g.run(1) == "1:0" and g.count("hash=996") == 1)

-- ---------------------------------------------------------------- footwear of other mods, bare feet that are not drawn (generated table)
check("part mask: single bits of 64-bit numbers", M.MaskBit("18446744073709551615ULL", 14) and M.MaskBit("18446744073709551615", 0)
  and M.MaskBit("18446744073709551360", 8) and not M.MaskBit("18446744073709551360", 7) and not M.MaskBit("18446744073709551360", 2)
  and M.MaskBit("18446744073709551611", 2) == false and not M.MaskBit("9223372036854775808ULL", 14) and M.MaskBit(4, 2) and not M.MaskBit(3, 2)
  and M.MaskBit(0, 0) == false and M.MaskBit(nil, 2) == nil and M.MaskBit("x", 2) == nil)
do
  local missing, feet = {}, 0
  for hash, r in pairs(T.soles) do
    if r.kind == "foot" then feet = feet + 1; if M.FOOT_CHUNK[hash] == nil then missing[#missing + 1] = hash end end
  end
  check("table: every bare foot has the number of its part", feet >= 3 and #missing == 0, table.concat(missing, " "))
  local parts = dofile(string.gsub(UTPP_BODY_PATH, "init%.lua$", "body_parts.lua"))
  local listed, unlisted = {}, {}
  for _, row in ipairs(parts.parts) do listed[row[1] .. row[4]] = true end
  for hash, r in pairs(T.soles) do if r.kind == "foot" and not listed[r.body .. hash] then unlisted[#unlisted + 1] = r.body .. " " .. hash end end
  check("table: every bare foot is a mesh of the body parts of V", #parts.parts > 500 and #unlisted == 0, table.concat(unlisted, " "))
end
local ALL, BARE = "18446744073709551615ULL", string.format("0:%g", T.soles["4386203188796562796"].angle)
local function part(name, hash, mask, path) return { name = name, hash = hash, enabled = true, mask = mask or ALL, path = path } end
local FULL = part("t0_000_pwa_base__full", "10998646327038800579", "18446744073709551391ULL") -- lower legs and feet off
local FOOT = part("l0_000_pwa_base__cs_flat", "4386203188796562796")
local FOOT_HIDDEN = part("l0_000_pwa_base__cs_flat", "4386203188796562796", "18446744073709551611ULL")
local FOOT_IN_SHOE = part("l0_000_pwa_base__flat_shoes", "4386203188796562796", "18446744073709551360ULL")
local FOOT_IN_HEEL = part("l0_000_pwa_base__high_heels", "15467513564352523783")
local function woman(comps, worn)
  local w = setup("female", comps)
  w.mod.LoadSoles(T)
  w.b.api.chunkMask = function(c) w.masks = (w.masks or 0) + 1; if w.noMask then error("no mask") end; return c.mask end
  w.b.api.feetItem = function() w.asked = (w.asked or 0) + 1; return worn end
  return w
end
g = woman({ FULL, FOOT })
check("woman, bare feet: the angle of her foot", BARE ~= "0:0" and g.run(3) == BARE, table.concat(g.sent, " "))
g = woman({ FULL, FOOT_IN_SHOE, FOOT_IN_HEEL })
check("the foot a body mod draws inside shoes is no bare foot", g.run(3) == "0:0", table.concat(g.sent, " "))
FOOT_IN_SHOE.mask = ALL
g = woman({ FULL, FOOT_IN_SHOE })
check("... neither when all its parts are drawn", g.run(3) == "0:0", table.concat(g.sent, " "))
FOOT_IN_SHOE.mask = "18446744073709551360ULL"
g = woman({ FULL, FOOT_HIDDEN, part("suit_with_heels", "77") })
check("a suit with its own heels hides the foot: 0", g.run(3) == "0:0", table.concat(g.sent, " "))
do
  local wrong = {}
  for _, name in ipairs({ "boots", "3_boots", "outfit_boots", "Army_Boots", "style_shoes", "1_sneakers_w", "s1_shoe", "summer_sandals", "feet_part" }) do
    for _, foot in ipairs({ FOOT, FOOT_IN_SHOE }) do -- the author of the shoe did not hide the foot | a body mod did
      local w = woman({ FULL, foot, FOOT_IN_HEEL, part(name, "4455292121319255690") })
      if w.run(3) ~= "0:0" or w.count("sole: unknown shoe " .. name .. " hash=4455292121319255690, no turn") ~= 1 then wrong[#wrong + 1] = name .. "=" .. table.concat(w.sent, ",") end
    end
  end
  check("footwear of a mod under any of the usual names: 0 at the first look, named once", #wrong == 0, table.concat(wrong, " "))
end
g = woman({ FULL, FOOT, part("MorphTargetSkinnedMesh1", "88", ALL, "mod\\meshes\\long_boots.mesh") })
check("... or named only by its mesh file", g.run(1) == "0:0" and g.count("unknown shoe") == 1, table.concat(g.sent, " "))
g = woman({ FULL, FOOT, part("l1_pants", "89", ALL, "mod\\boots_and_pants\\pants.mesh"), part("t0_000_pwa_base__full_seamfix", "3463289818367355967"),
  part("feet", "10038523019994770821") })
check("... the folder does not count, nor do parts of the player entity", g.run(1) == BARE, table.concat(g.sent, " "))
g = woman({ FULL, FOOT, part("wrap", "90") }, "Items.wrap")
check("no name says so, but something is worn in a feet slot: 0 after two looks", g.run(1) == "" and g.run(1) == "0:0" and g.count("no known footwear for Items.wrap") == 1,
  table.concat(g.sent, " "))
g = woman({ FULL, FOOT_IN_SHOE, FOOT_IN_HEEL, part("s1_079_pwa_shoe__hanako3883", "17250379739507007132") }, "Items.x")
check("heels of the game next to the parts of a body mod: their own 0, slot not asked", g.run(3) == "0:0" and g.count("s1_079_pwa_shoe__hanako3883 angle 0.00 (shoe)") == 1
  and g.asked == nil, table.concat(g.logs, " | "))
g = woman({ FULL, FOOT })
g.noMask = true
check("part mask unreadable: bare feet stay as modelled, one line", g.run(5) == "0:0" and g.count("unreadable") == 1, table.concat(g.sent, " "))
g = setup("male", { BODY, shoe("101") })
g.run(2)
g.comps = { BODY, shoe("995", "army_boots") }
check("man: another mod's boots after a known shoe: 0 at the next look, named", g.run(0.55) == "1:14 1:0" and g.count("unknown shoe army_boots hash=995") == 1)

-- ---------------------------------------------------------------- gaps
g = setup("male", { BODY, shoe("101") })
g.run(2)
g.comps = { BODY }
check("the shoe gone for two looks: the angle stays", g.run(1.0) == "1:14")
g.comps = { BODY, shoe("101") }
check("... and nothing is sent when it is back", g.run(2) == "1:14")
g.comps = { BODY }
check("the shoe taken off: bare feet at the third look", g.run(1.6) == "1:14 1:0" and g.count("sole: t0_000_pma_base__full angle 0.00 (foot)") == 1)
g.comps = { BODY, shoe("101") }
check("a shoe put on counts at once", g.run(0.55) == "1:14 1:0 1:14")

g = setup("male", {})
check("a new entity without any footwear: nothing for 10 s", g.run(9.5) == "")
check("... then 0", g.run(1.5) == "1:0" and g.count("no footwear found") == 1)
g = setup("male", { shoe("994", "t2_jacket") })
check("a new entity whose parts are there but no footwear: 0 after two looks, not after 10 s", g.run(1) == "" and g.run(0.6) == "1:0")
g = setup("male", {})
g.run(3)
g.comps = { shoe("101") }
check("the shoe arrives after the body: its angle, no 0 before", g.run(1) == "1:14")
g = setup("male", { shoe("101") })
g.run(12)
g.comps = {}
check("later: nothing found -> 0 after two looks", g.run(1.0) == "1:14" and g.run(0.6) == "1:14 1:0")

-- ---------------------------------------------------------------- when nothing is read
g = setup("male", { shoe("101") })
g.frozen = "photomode"
check("photo mode: nothing read, nothing sent", g.run(3) == "" and g.reads == 0)
g.frozen = nil
g.b.cc = { active = true, since = 0, handed = true }
g.b.StepCustomization = function() return true end
check("character customization: nothing read, nothing sent", g.run(3) == "" and g.reads == 0)
g = setup(nil, { shoe("101") })
check("body unknown: nothing sent", g.run(3) == "")
g = setup("male", { shoe("101") })
g.noList = true
check("component list fails: nothing sent, one line", g.run(3) == "" and g.count("sole: component list unavailable") == 1)

g = setup("male", { shoe("101") })
g.b.footIntent, g.vehicle = false, "vehicleTPP"
g.b.api.gameOwnedReason = function() g.asked = (g.asked or 0) + 1; return g.vehicle end
check("third-person view of a vehicle without a report of the camera: read and sent", g.run(1) == "1:14")
g.vehicle, g.comps, g.key, g.asked, g.reads = nil, { shoe("102") }, "p2", 0, 0
check("... first person in it: nothing", g.run(5) == "1:14" and g.reads == 0)
do
  local w, n = setup("male", { shoe("101") }), 0
  w.b.footIntent = false
  local config = w.mod.Config
  w.run(1)
  w.mod.Config = function() n = n + 1; return config() end
  w.mod.body.cfgFn = config
  for i = 1, 200 do w.mod.StepSoles(1 + i / 200) end -- one second at 200 frames per second
  check("first person: the settings are asked about ten times a second, not every frame", n >= 5 and n <= 11, n)
end

-- list of the part check: used while younger than 0.6 s, no read of its own
g = setup("male", { shoe("101") })
check("a recent list of the part check is used", g.run(5, function() g.b.comps, g.b.compsAt = { shoe("102") }, g.now - 0.5 end) == "1:9" and g.reads == 0)
g = setup("male", { shoe("101") })
check("... an old one is not", g.run(5, function() g.b.comps, g.b.compsAt = { shoe("102") }, g.now - 0.65 end) == "1:14" and g.reads > 0)
g = setup("male", { shoe("101") })
g.b.now = 7.5
g.b:ApplyL2(g.cfg)
check("the part check keeps its list and the time", g.b.comps == g.comps and g.b.compsAt == 7.5)
g.b.compsAt, g.b.footIntent = 0, false
g.mod.StepSoles(20)
check("... a list too old to be used is let go in first person", g.b.comps == nil)
g.b:ApplyL2(g.cfg)
g.b:ResetEntity()
check("... a new entity drops them", g.b.comps == nil and g.b.compsAt == nil)

-- ---------------------------------------------------------------- older UTPP.dll, refused value, missing table
g = setup("male", { shoe("101") })
g.missing = true
g.run(5)
g.comps, g.key = { shoe("102") }, "p2"
check("UTPP.dll without the function: one line, no further tries or reads", g.run(5) == "" and g.count("cannot be sent") == 1 and g.reads == 1, g.reads)
g = setup("male", { shoe("101") })
g.answer = false
check("a refused value: one line, not repeated", g.run(5) == "1:14" and g.count("sole: angle refused by UTPP.dll") == 1)

g = setup("male", { shoe("101") })
g.fail = "the call did not go through"
check("a call that fails for another reason: tried again, one line", g.run(1.2) == "" and g.count("trying again") == 1 and g.count("cannot be sent") == 0)
g.fail = nil
check("... and the angle arrives", g.run(0.5) == "1:14")
g = setup("male", { shoe("101") })
g.fail = "the call did not go through"
g.run(20)
check("... five times in a row, then this player entity is left alone", g.fails == 5 and g.reads == 5 and g.count("trying again") == 1, g.fails .. " calls, " .. g.reads .. " reads")
g.fail, g.key = nil, "p2"
check("... the next one gets its angle", g.run(0.5) == "1:14")

local savedRequire = require
require = function(name) error("module '" .. tostring(name) .. "' not found") end
local okLoad, noTable = pcall(load, "no_such_folder/shoe_soles.lua")
require = savedRequire
check("missing table: the module loads", okLoad and noTable.soles == nil and noTable.solesError ~= nil and noTable.data ~= nil, tostring(noTable))
do
  local logs, reads = {}, 0
  noTable.Config = function() return { enabled = false } end
  local b = noTable.Attach({ gender = function() return "male" end, playerKey = function() return "p1" end,
    components = function() reads = reads + 1; return { shoe("101") } end, soleAngle = function() reads = reads + 100 end,
    repState = function() return "tpp" end, log = function(l) logs[#logs + 1] = l end })
  b.footIntent = true
  for i = 1, 60 do b:Step(i / 20); noTable.StepSoles(i / 20) end
  local n = 0
  for _, l in ipairs(logs) do if string.find(l, "shoe_soles.lua not loaded", 1, true) then n = n + 1 end end
  check("... one line, nothing read, nothing sent", n == 1 and reads == 0, table.concat(logs, " | "))
end

-- ---------------------------------------------------------------- in-game adapter
Game = { UTPPSetSoleAngle = function(body, angle, flat, tip, more) return body == 1 and angle == 14.0 and flat == 15.0 and tip == 1.5 and more == nil end }
check("adapter: hands body, both angles and the tip height to the native", M.GameApi().soleAngle(1, 14.0, 15.0, 1.5) == true and M.GameApi().soleAngle(0, 14.0, 15.0, 1.5) == false)
Game = { UTPPSetSoleAngle = function(body, angle, flat, tip) return flat == angle and tip == 0.0 end }
check("adapter: the native always gets all four numbers", M.GameApi().soleAngle(1, 14.0) == true)
check("adapter: the part mask of the component", M.GameApi().chunkMask({ ref = { chunkMask = 255 } }) == 255)
do
  local savedT, savedI, savedR, savedN, slots = TweakDBID, ItemID, RegisterGameObject, TDBID, {}
  local ts = { GetItemInSlot = function(_, _, slot) return slots[slot] and { GetItemID = function() return slot end } or nil end,
               GetItemAppearance = function(_, _, id) return { value = slots[id] } end }
  Game = { GetTransactionSystem = function() return ts end, GetPlayer = function() return {} end }
  TweakDBID, ItemID, TDBID = { new = function(n) return n end }, { GetTDBID = function(id) return id end }, { ToStringDEBUG = function(id) return "Items.in_" .. id end }
  local api = M.GameApi()
  local function worn(list) slots = list; return tostring(api.feetItem()) end
  local a, b, c, d = worn({}), worn({ ["AttachmentSlots.Feet"] = "boots_01" }), worn({ ["AttachmentSlots.Feet"] = "empty_appearance_default" }), worn({ ["OutfitSlots.Feet"] = "x" })
  check("adapter: item in a feet slot, one whose look is switched off does not count", a == "nil" and string.find(b, "AttachmentSlots.Feet", 1, true) ~= nil and c == "nil"
    and string.find(d, "OutfitSlots.Feet", 1, true) ~= nil, table.concat({ a, b, c, d }, " | "))
  TweakDBID, ItemID, RegisterGameObject, TDBID = savedT, savedI, savedR, savedN
end
Game = {}
check("adapter: without the native the call fails (caught by the step)", pcall(M.GameApi().soleAngle, 1, 14.0) == false)
Game = savedGame

-- ---------------------------------------------------------------- the wiring: one step per frame with the clock of the module
do
  local savedPrint, savedGetMod, handlers, calls, last = print, GetMod, {}, 0, nil
  print, GetMod = function() end, nil
  registerForEvent, UTPP_BODY_SOLES_PATH = function(ev, fn) handlers[ev] = fn end, savedPath
  Game = setmetatable({}, { __index = function() return function() return nil end end })
  local ok, mod = pcall(dofile, UTPP_BODY_PATH)
  if ok then
    mod.StepSoles = function(now) calls, last = calls + 1, now; error("reported, stops nothing") end
    pcall(handlers.onInit)
    for _ = 1, 8 do ok = pcall(handlers.onUpdate, 0.25) and ok end
    pcall(handlers.onShutdown)
  end
  print, GetMod, registerForEvent, Game = savedPrint, savedGetMod, savedRegister, savedGame
  check("onUpdate calls the step once per frame, an error in it stops nothing", ok and calls == 8 and last == 2.0, calls .. " calls, clock " .. tostring(last))
end

print(string.format("utpp_body shoe soles: %d passed, %d failed", results.pass, results.fail))
if results.fail > 0 then error("test_utpp_shoe_soles failed") end
