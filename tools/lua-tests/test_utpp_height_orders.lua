-- The stored heights against the game's height (body.heightFemale / body.heightMale) and the sliders with their new zero (body.statureFemale /
-- body.statureMale) over several starts of the game: the settings file, the sync file and the store of Mod Settings (field -> text, kept for
-- fields no class declares any more) live between the starts. In every order of events the drawn height is the stored one (limited to the
-- range of the slider) or the last choice of the player, the conversion happens once, and the page shows what the registry holds.
-- Globals: UTPP_CORE_PATH, UTPP_MOTION_PATH (run_lua_tests.py sets them). Mutations of the shipped files must be caught.
local passed, failed = 0, 0
local function check(name, ok, detail)
  if ok then passed = passed + 1; print("[PASS] utpp_height_orders: " .. name)
  else failed = failed + 1; print("[FAIL] utpp_height_orders: " .. name .. (detail ~= nil and (" -- " .. tostring(detail)) or "")) end
end

local SAVED = { registerForEvent = registerForEvent, registerInput = registerInput, Game = Game, GetMod = GetMod, print = print, open = io.open }
local FILE, SYNC = os.tmpname(), os.tmpname()
local function read(p)
  local f = SAVED.open(p, "rb")
  if f == nil then return nil end
  local s = f:read("*a")
  f:close()
  return s
end
local function write(p, text)
  local f = assert(SAVED.open(p, "wb"))
  f:write(text)
  f:close()
end
-- one text replaced everywhere; n = how often it must be there
local function replaced(s, from, to, n)
  local parts, at, count = {}, 1, 0
  while true do
    local a, b = string.find(s, from, at, true)
    if a == nil then break end
    parts[#parts + 1], at, count = string.sub(s, at, a - 1) .. to, b + 1, count + 1
  end
  assert(n == nil and count > 0 or n == count, "found " .. count .. " times: " .. from)
  return table.concat(parts) .. string.sub(s, at)
end
local FEMALE = '  ["body.heightFemale"] = { key = "body.statureFemale", convert = fromGameHeight(7.5) },\n'
local MALE = '  ["body.heightMale"] = { key = "body.statureMale", convert = fromGameHeight(10) },\n'
local NOW = { core = assert(read(UTPP_CORE_PATH)), motion = assert(read(UTPP_MOTION_PATH)) }
-- the build before: the old keys, no conversion, the sliders count from the game's height
local BEFORE = {
  core = replaced(replaced(replaced(NOW.core, FEMALE, "", 1), MALE, "", 1), "body.stature", "body.height"),
  motion = replaced(replaced(replaced(NOW.motion, "{ female = 7.5, male = 10 }", "{ female = 0, male = 0 }", 1), '"stature", ', '"height", ', 1),
    "body.stature", "body.height"),
}
local KEYS = { [BEFORE] = { female = "body.heightFemale", male = "body.heightMale" } }
local ZERO = { female = 7.5, male = 10 }

local store     -- what Mod Settings keeps between the starts
local readOnly  -- the settings file cannot be written

-- one start of the game with a build; returns the running game
local function start(src, opt)
  opt = opt or {}
  registerForEvent, registerInput, GetMod = nil, nil, nil
  Game = setmetatable({}, { __index = function() return function() return true end end })
  print = function() end
  io.open = function(p, m)
    if readOnly and p == FILE and string.find(m or "r", "w", 1, true) then return nil end
    return SAVED.open(p, m)
  end
  local core = assert(loadstring(src.core, "=utpp_core"))()
  local motion = assert(loadstring(src.motion, "=utpp_motion"))()
  print = SAVED.print
  core.sink, motion.sink = function() end, function() end
  core.SETTINGS_FILE, core.MS_BASE_FILE = FILE, SYNC
  local keys = KEYS[src] or { female = "body.statureFemale", male = "body.statureMale" }
  local g = { core = core, held = { female = 0, male = 0 }, fields = {}, earlier = src == BEFORE }
  core.Load(FILE)
  if opt.twice == "before" then core.Load(FILE) end
  local glue = { on = false }
  function glue:IsEnabled() return self.on end
  function glue:SetEnabled(on) self.on = on end
  motion.api = setmetatable({ glue = function() return glue end, havePlayer = function() return true end, cameraModule = function() return nil end,
    setBodyHeight = function(f, m) g.held.female, g.held.male = f, m return true end }, { __index = function() return function() return true end end })
  motion.RegisterSettings(core)
  if opt.twice == "after" then core.Load(FILE) end
  -- the page: a field the store does not hold shows its class default
  for _, key in ipairs(core.settings.order) do
    local def, f = core.settings.defs[key], core.ModSettingsField(key)
    if string.find(key, "^body%.") then g.fields[f] = store[f] or core.ModSettingsEncode(def, core.ModSettingsClassDefault(def)) end
  end
  local session, open, revision = false, false, 0
  local function accept() for f, v in pairs(g.fields) do store[f] = v end end
  core.msync.api = {
    variant = function() return "modsettings" end, info = function() return "" end, available = function() return true end,
    menuOpen = function() return open end, revision = function() return session and revision or -1 end,
    snapshot = function()
      local t = {}
      for f, v in pairs(g.fields) do t[#t + 1] = f .. "=" .. v end
      return table.concat(t, "\n") .. "\n"
    end,
    push = function(data)
      if open or opt.unconfirmed then return -2 end
      local n = 0
      for f, v in string.gmatch(data, "([%w_]+)=([^\n]*)\n") do
        if g.fields[f] and g.fields[f] ~= v then g.fields[f] = v; n = n + 1 end
      end
      accept()
      return n
    end }
  local function settle()
    motion.Sync(motion.api)
    for _ = 1, 8 do core.ModSettingsTick(0.3) end
    motion.Sync(motion.api)
  end
  function g.play() session = true; motion.SetEnabled(true); settle() end
  -- a visit of the page: the changes ("female" / "male" or a field), accepted, the page closed
  function g.menu(changes)
    open = true
    if session then core.ModSettingsTick(0.3) end
    for body, v in pairs(changes) do
      g.fields[keys[body] and core.ModSettingsField(keys[body]) or body] = type(v) == "number" and string.format("%.6f", v) or v
    end
    accept()
    revision, open = revision + 1, false
    if session then settle() end
  end
  -- nil = sliders at f / m, the DLL holds the zero plus them and the page shows them
  function g.wrong(f, m)
    local a, b = core.Get(keys.female), core.Get(keys.male)
    local pf, pm = tonumber(g.fields[core.ModSettingsField(keys.female)]), tonumber(g.fields[core.ModSettingsField(keys.male)])
    local zf, zm = g.earlier and 0 or ZERO.female, g.earlier and 0 or ZERO.male
    local ok = a == f and b == m and (not session or g.held.female == zf + f and g.held.male == zm + m)
      and (not session or opt.unconfirmed or pf == f and pm == m)
    return not ok and string.format("%s / %s, sent %s / %s, page %s / %s, want %s / %s", tostring(a), tostring(b), g.held.female, g.held.male,
      tostring(pf), tostring(pm), f, m) or nil
  end
  return g
end

-- the three stores as the build before left them
local function stores(revision, female, male, level)
  local heights = female and "body.heightMale=" .. male .. "\nbody.heightFemale=" .. female .. "\n" or ""
  write(FILE, "# UTPP settings\ncore.defaultsRevision=" .. revision .. "\ncore.settingsReset=" .. (level or 2) .. "\nbody.shoulderWidthFemale=0\n" .. heights)
  write(SYNC, "# UTPP\nbody.kneeGuard=true\n" .. heights)
  store, readOnly = { body_kneeGuard = "true" }, false
  if tonumber(female) then store.body_heightFemale = string.format("%.6f", female) end
  if tonumber(male) then store.body_heightMale = string.format("%.6f", male) end
end

-- every order of events with one build; returns the list of wrong ones and their number
local function orders(new)
  local bad, n = {}, 0
  local g
  local function run(opt) g = start(new, opt); g.play() end
  local function row(name, f, m)
    n = n + 1
    local why = g.wrong(f, m)
    if why then bad[#bad + 1] = name .. ": " .. why end
  end
  local function starts(name, f, m, count) for i = 1, count do run(); row(name .. ", start " .. i, f, m) end end

  for _, revision in ipairs({ 12, 13, 14 }) do
    stores(revision, "7.5", "10")
    starts("7.5 / 10, defaults revision " .. revision, 0, 0, 3)
  end
  for _, c in ipairs({ { "0", "0", 0, 0 }, { "3", "-3", -4.5, -10 }, { "10", "7.5", 2.5, -2.5 }, { "-10", "-10", -10, -10 }, { "0.5", "0.5", -7, -9.5 },
                       { "99", "99", 2.5, 0 }, { "-0", "0.000", 0, 0 }, { "abc", "nan", 0, 0 }, { "1.25", "9.5", -6.25, -0.5 } }) do
    stores(14, c[1], c[2])
    starts("stored " .. c[1] .. " / " .. c[2], c[3], c[4], 2)
  end

  -- stores that are missing or incomplete
  stores(14, "3", "4"); os.remove(FILE); os.remove(SYNC); store = {}
  starts("nothing stored anywhere", 0, 0, 2)
  stores(14, "3", "4"); os.remove(FILE); run(); row("the settings file is gone", 0, 0)
  stores(14, "3", "4"); os.remove(FILE); os.remove(SYNC); run(); row("the settings file and the sync file are gone", 0, 0)
  stores(14, "3", "4"); os.remove(SYNC); run(); row("the sync file is gone", -4.5, -6)
  stores(14, "3", "4"); store = {}; run(); row("the store of Mod Settings is gone", -4.5, -6)
  stores(12); run(); row("a file without the two lines", 0, 0)
  stores(12, "3", "4", 1); run(); row("a file from before the last settings reset", 0, 0)
  stores(14, "7.5", "10"); write(FILE, read(FILE) .. "body.heightFemale=3\nbody.heightMale=6\n"); run(); row("a height stands twice in the file, the last line counts", -4.5, -4)

  -- read twice, closed early, not writable, the page not confirmed
  for _, when in ipairs({ "before", "after" }) do
    stores(14, "10", "3"); run({ twice = when }); row("the file is read twice, " .. when .. " the options register", 2.5, -7)
    run(); row("the start after that", 2.5, -7)
  end
  stores(12, "10", "3"); start(new); start(new); run(); row("two starts without a session, then one", 2.5, -7)
  stores(12, "10", "3"); readOnly = true; starts("the settings file cannot be written", 2.5, -7, 2)
  readOnly = false; run(); row("it can be written again", 2.5, -7)
  stores(12, "10", "3"); run({ unconfirmed = true }); row("the page holds unconfirmed changes", 2.5, -7)
  run(); row("the start after that", 2.5, -7)

  -- moved in the first session; the old numbers chosen on purpose stay the player's choice
  stores(12, "7.5", "10"); run(); g.menu({ female = 3, male = -5 }); row("moved in the first session", 3, -5)
  run(); row("the start after that", 3, -5)
  stores(12, "7.5", "10"); run(); g.menu({ female = 7.5, male = 10 }); row("moved to 7.5 / 10 in the first session", 7.5, 10)
  run(); row("the start after that", 7.5, 10)

  -- the page opened in the main menu before the first session
  stores(12, "7.5", "10"); g = start(new); g.menu({}); g.play(); row("7.5 / 10, the page only looked at", 0, 0)
  stores(12, "3", "4"); g = start(new); g.menu({}); g.play(); row("3 / 4, the page only looked at", -4.5, -6)
  stores(12, "7.5", "10"); g = start(new); g.menu({ female = 2, male = 4 }); g.play(); row("moved before the first session", 2, 4)
  stores(12, "7.5", "10"); g = start(new); g.menu({ female = 2, male = 4 }); run(); row("moved, closed, started again", 2, 4)
  stores(12, "7.5", "10"); g = start(new); g.menu({ body_kneeGuard = "false" }); g.play(); row("another option changed", 0, 0)

  -- the build before and the new one in turn
  stores(14, "7.5", "10"); g = start(BEFORE); g.menu({ female = 5, male = 6 }); run(); row("moved with the build before, no session, then the new one", 0, 0)
  stores(14, "7.5", "10"); run(); g = start(BEFORE); g.play(); row("the build before after the new one", 7.5, 10)
  run(); row("the new one again", 0, 0)
  stores(14, "7.5", "10"); run(); g.menu({ female = 1 }); g = start(BEFORE); g.play(); g.menu({ female = 7.5, male = 10 })
  row("7.5 / 10 chosen with the build before", 7.5, 10)
  run(); row("the new one again keeps its own values", 1, 0)

  -- an old settings file put back; the reset switches
  stores(12, "7.5", "10"); local kept = read(FILE); run(); g.menu({ female = 3, male = 4 }); write(FILE, kept)
  starts("the old settings file is put back", 0, 0, 2)
  stores(12, "3", "4"); run(); g.menu({ body_resetFemale = "true", body_resetMale = "true" }); row("reset body of both", 0, 0)
  run(); row("the start after that", 0, 0)
  io.open = SAVED.open
  return bad, n
end

do
  local bad, n = orders(NOW)
  check("the height on the screen or the player's last choice in every order of events (" .. n .. " of 64)", #bad == 0 and n == 64,
    #bad .. " wrong; " .. table.concat(bad, "; "))
end
for _, m in ipairs({
  { "her height is not converted", "core", FEMALE, "", "stored 3 / -3, start 1: 0 /" },
  { "his height is not converted", "core", MALE, "", "stored 10 / 7.5, start 1: 2.5 / 0," },
  { "a stored 0 is converted", "core", "if n == nil or n == 0 then return n and 0 end", "if n == nil then return nil end", "stored 0 / 0, start 1: -7.5 / -10," },
  { "the result is not limited", "core", "return clamp(clamp(n, -10, 10) - zero, -10, 10)", "return n - zero", "stored 99 / 99, start 1: 10 / 10," },
  { "the first of two lines of a key counts", "core", "if migrated[i].from == k then table.remove(migrated, i) end", "", "the last line counts: 0 / 0," },
  { "the sliders count from the game's height", "motion", "{ female = 7.5, male = 10 }", "{ female = 0, male = 0 }", "start 1: 0 / 0, sent 0 / 0," },
}) do
  local src = { core = NOW.core, motion = NOW.motion }
  src[m[2]] = replaced(src[m[2]], m[3], m[4], 1)
  local list = table.concat((orders(src)), "; ")
  check("mutation [" .. m[1] .. "] is caught", string.find(list, m[5], 1, true) ~= nil, list)
end
-- the same keys with the new zero (the value is not converted by its name): the build before writes its number into the new unit
do
  local same = { core = BEFORE.core, motion = replaced(BEFORE.motion, "{ female = 0, male = 0 }", "{ female = 7.5, male = 10 }", 1) }
  KEYS[same] = KEYS[BEFORE]
  local list = table.concat((orders(same)), "; ")
  check("mutation [the new zero under the old keys] is caught", string.find(list, "the new one again: 7.5 / 10, sent 15 / 20,", 1, true) ~= nil, list)
end

io.open, print = SAVED.open, SAVED.print
registerForEvent, registerInput, Game, GetMod = SAVED.registerForEvent, SAVED.registerInput, SAVED.Game, SAVED.GetMod
os.remove(FILE)
os.remove(SYNC)
print(string.format("utpp_height_orders test: %d passed, %d failed", passed, failed))
assert(failed == 0, "utpp_height_orders: " .. failed .. " check(s) failed")
