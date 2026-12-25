-- The body pages of the menu ("Natural body proportions", Body: female V, Body: male V) from the stored value to the native call:
-- every body.* option of utpp_motion acts in every branch of the session sync, carries the animation pack note and is pinned by the
-- in-game harness; one native call per change; the values of the replaced shoulder keys; the reset switch of one body; the script side of
-- the arm cyberware report; the order of the values inside the native functions; the numbers in the texts of width, depth and waist; the room
-- for the status text.
-- Globals: UTPP_CORE_PATH, UTPP_MOTION_PATH (run_lua_tests.py sets them). Mutations of the shipped files must be caught.
local passed, failed = 0, 0
local function check(name, ok, detail)
  if ok then passed = passed + 1; print("[PASS] utpp_body_settings: " .. name)
  else failed = failed + 1; print("[FAIL] utpp_body_settings: " .. name .. (detail ~= nil and (" -- " .. tostring(detail)) or "")) end
end

local SAVED = { registerForEvent = registerForEvent, registerInput = registerInput, Game = Game, GetMod = GetMod, print = print }
local settingsFile, baseFile = os.tmpname(), os.tmpname()
local function readFile(p)
  local f = assert(io.open(p, "rb"), p)
  local s = f:read("*a")
  f:close()
  return s
end
local function writeFile(p, text)
  local f = assert(io.open(p, "wb"))
  f:write(text)
  f:close()
end
local ROOT = string.gsub(UTPP_CORE_PATH, "[/\\]plugin[/\\]UTPP[/\\]cet[/\\]utpp_core[/\\]init%.lua$", "")
local SRC = { core = readFile(UTPP_CORE_PATH), motion = readFile(UTPP_MOTION_PATH), pins = readFile(ROOT .. "/tools/gametest/gt_settings.py"),
              reds = readFile(ROOT .. "/plugin/UTPP/scripts/utpp.reds"), glue = readFile(ROOT .. "/plugin/UTPP/scripts/utpp_motion.reds"),
              dll = (string.gsub(readFile(ROOT .. "/plugin/UTPP/src/Main.cpp"), "\r", "")), scale = readFile(ROOT .. "/plugin/UTPP/src/mm/BodyScale.hpp"),
              shape = readFile(ROOT .. "/plugin/UTPP/src/mm/BodyShape.hpp") }

-- the native side: the values the DLL holds, by setting key ("narrow" = the older shoulder narrowing), and the calls it got
local GIRTH = { "width", "depth", "waist", "length" }
-- what the DLL holds at 0 of a slider: the height counts from 7.5 / 10 cm above the game's
local ZERO = { ["body.statureFemale"] = 7.5, ["body.statureMale"] = 10 }
local function drawn(key, v) return type(v) == "number" and (ZERO[key] or 0) + v or v end
local function newDll()
  local dll = { refuse = false, calls = 0, log = {}, held = { ["body.ownProportions"] = false, ["mm.feminineFigure"] = true, narrow = 2.5 } }
  local function take(name, keys)
    return function(...)
      dll.calls = dll.calls + 1
      dll.log[#dll.log + 1] = name
      if dll.refuse then return false end
      for i, key in ipairs(keys) do dll.held[key] = (select(i, ...)) end
      return true
    end
  end
  local girth = {}
  for _, body in ipairs({ "Female", "Male" }) do for _, row in ipairs(GIRTH) do girth[#girth + 1] = "body." .. row .. body end end
  local figure = { "body.shoulderWidthFemale", "body.shoulderWidthMale", "body.armDistanceFemale", "body.armDistanceMale" }
  local height = { "body.statureFemale", "body.statureMale" }
  for _, list in ipairs({ girth, figure, height }) do for _, key in ipairs(list) do dll.held[key] = 0 end end
  dll.natives = { setBodyHeight = take("height", height), setBodyGirth = take("girth", girth), setBodyFigure = take("figure", figure),
                  setOwnProportions = take("own", { "body.ownProportions" }), setFeminineFigure = take("feminine", { "mm.feminineFigure" }),
                  setShoulderNarrow = take("narrow", { "narrow" }) }
  return dll
end

-- the registry and the motion module as the game starts them: the settings file is read first, the options register afterwards; early =
-- the DLL refuses the calls of the registration (it is not ready yet); running = the DLL of an earlier start (the scripts are loaded again)
local function boot(lines, src, early, running)
  src = src or SRC
  registerForEvent, registerInput, GetMod = nil, nil, nil
  Game = setmetatable({}, { __index = function() return function() return true end end })
  print = function() end
  local core = assert(loadstring(src.core, "=utpp_core"))()
  local motion = assert(loadstring(src.motion, "=utpp_motion"))()
  print = SAVED.print
  core.sink = function() end
  motion.sink = function() end
  core.SETTINGS_FILE, core.MS_BASE_FILE = settingsFile, baseFile
  os.remove(baseFile)
  writeFile(settingsFile, "# test\n" .. core.SETTINGS_RESET_KEY .. "=" .. core.SETTINGS_RESET .. "\n" .. core.DEFAULTS_REVISION_KEY .. "="
    .. core.DEFAULTS_REVISION .. "\n" .. table.concat(lines or {}, "\n") .. "\n")
  core.Load(settingsFile)
  local dll = running or newDll()
  local glue = { on = false }
  function glue:IsEnabled() return self.on end
  function glue:SetEnabled(on) self.on = on end
  local api = { glue = function() return glue end, havePlayer = function() return true end, cameraModule = function() return nil end }
  for name, fn in pairs(dll.natives) do api[name] = fn end
  -- everything else the module sends is accepted and ignored
  motion.api = setmetatable(api, { __index = function() return function() return true end end })
  dll.refuse = early == true
  motion.RegisterSettings(core)
  dll.refuse = false
  motion.SetEnabled(true)
  return { core = core, motion = motion, dll = dll, sync = function() return motion.Sync(motion.api) end }
end

-- body.* options that act on every pose, whatever animates V: sent by their own callback, and they come from other pages
local OTHER_PAGES = { ["body.rigLengthGuard"] = true, ["body.kneeGuard"] = true }
-- a reset switch only changes the sliders of its page: nothing of its own to send or to pin, and it works with every animation pack
local function isReset(key) return string.find(key, "^body%.reset") ~= nil end

-- every body.* option of the module, checked on the given sources; returns the list of problems and the number of options
local function walk(src)
  local problems, n = {}, 0
  local function note(key, what) problems[#problems + 1] = key .. ": " .. what end
  local probe = boot(nil, src)
  for _, key in ipairs(probe.core.settings.order) do
    local def = probe.core.settings.defs[key]
    if (string.find(key, "^body%.") or key == "mm.feminineFigure") and not OTHER_PAGES[key] then
      n = n + 1
      local level, group = probe.core.MenuPlacement(key)
      local page = key == "body.ownProportions" and "start" or string.find(key, "Male$") and "bodym" or "bodyf"
      if level ~= "player" or group ~= page then note(key, "is not on its page (" .. tostring(level) .. "/" .. tostring(group) .. ")") end
      if #def.label > 45 or #def.desc > 255 or string.find(def.label .. def.desc, "[^\32-\126]") then note(key, "text too long or not plain") end
      local hasNote = string.sub(def.desc, -#probe.core.PACK_NOTE) == probe.core.PACK_NOTE
      if hasNote ~= not isReset(key) then note(key, "animation pack note") end
      if string.find(key, "^body%.") and not isReset(key) then
        local pin = "('" .. key .. "', " .. (def.type == "bool" and (def.default and "True" or "False") or string.format("%g", def.default)) .. ")"
        if not string.find(src.pins, pin, 1, true) then note(key, "no harness pin " .. pin) end
        -- the three branches: motion comes on, a session that is already on, motion off
        local a, b, off = true, false, false
        if def.type == "float" then a, b, off = def.max, def.min, 0 end
        local s = boot({ key .. "=" .. tostring(a) }, src, true)
        if s.dll.held[key] == drawn(key, a) or s.sync() ~= "enabled" or s.dll.held[key] ~= drawn(key, a) then note(key, "not sent when motion comes on") end
        s.dll.refuse = true
        s.core.Set(key, b)
        s.dll.refuse = false
        if s.dll.held[key] ~= drawn(key, a) or s.sync() ~= "same" or s.dll.held[key] ~= drawn(key, b) then note(key, "a refused call is not sent again while motion is on") end
        s.core.Set(key, a)
        s.motion.SetEnabled(false)
        if s.sync() ~= "disabled" or s.dll.held[key] ~= off then note(key, "motion off does not send the game's body") end
      end
    end
  end
  return problems, n
end

-- a copy of the sources with one change
local function changed(which, from, to)
  local a, b = string.find(SRC[which], from, 1, true)
  assert(a and not string.find(SRC[which], from, b + 1, true), "not found once: " .. from)
  local src = {}
  for k, v in pairs(SRC) do src[k] = v end
  src[which] = string.sub(src[which], 1, a - 1) .. to .. string.sub(src[which], b + 1)
  return src
end

do
  local problems, n = walk(SRC)
  check("every option of the body pages: page, texts, pack note, harness pin, sent in every branch of the sync (18 options)",
    #problems == 0 and n == 18, n .. " options; " .. table.concat(problems, "; "))
  -- the same walk must see each of the mistakes
  for _, m in ipairs({
    { "an option missing in the pack note list", "core", '"body.depthMale", "body.waistMale",', '"body.depthMale",', "body.waistMale: animation pack note" },
    { "no body call when motion comes on", "motion", "    M.ApplyFeminineFigure(api)\n    M.ApplyBodySettings(api)\n", "    M.ApplyFeminineFigure(api)\n",
      "body.widthMale: not sent when motion comes on" },
    { "no body call while motion is on", "motion", "  M.ApplyBodySettings(api)\n  M.ApplyWalkSpeed(api)\n", "  M.ApplyWalkSpeed(api)\n",
      "body.statureFemale: a refused call is not sent again while motion is on" },
    { "no body call with motion off", "motion", "    M.ApplyBodySettings(api) -- the game's height and body\n", "",
      "body.ownProportions: motion off does not send the game's body" },
    { "an option without a harness pin", "pins", "('body.widthMale', 0), ", "", "body.widthMale: no harness pin ('body.widthMale', 0)" },
  }) do
    local list = table.concat((walk(changed(m[2], m[3], m[4]))), "; ")
    check("mutation [" .. m[1] .. "] is caught", string.find(list, m[5], 1, true) ~= nil, list)
  end
end

-- the natives behind the groups: declared for the scripts with these parameters in this order
do
  local want = {
    UTPPSetBodyGirth = "widthF,depthF,waistF,lengthF,widthM,depthM,waistM,lengthM",
    UTPPSetBodyFigure = "femaleShoulderCm,maleShoulderCm,femaleArmDeg,maleArmDeg",
    UTPPSetBodyHeight = "femaleCm,maleCm", UTPPSetOwnProportions = "on",
  }
  local s = boot()
  local sent = {}
  Game = setmetatable({}, { __index = function(_, name) return function(...) sent[name] = table.concat({ tostring((...)), select(2, ...) }, ",") return true end end })
  s.motion.rt.ownProportionsApplied = false
  local n = 0
  for _, body in ipairs({ "Female", "Male" }) do
    for _, row in ipairs({ "width", "depth", "waist", "length", "shoulderWidth", "armDistance" }) do
      n = n + 1
      s.motion.SetBodyValue(row .. body, n / 2, {})
    end
  end
  s.motion.SetBodyHeight("female", 1, {})
  s.motion.SetBodyHeight("male", 2, {})
  s.motion.SetOwnProportions(true, {})
  for name, params in pairs(want) do
    local decl = string.match(SRC.reds, "public native func " .. name .. "%(([^%)]*)%) %-> Bool\n")
    local names = {}
    for p in string.gmatch(decl or "", "(%w+): %w+") do names[#names + 1] = p end
    check(name .. " is declared as it is called", table.concat(names, ",") == params, decl)
  end
  check("values reach their parameter: shape, figure, height, natural proportions", sent.UTPPSetBodyGirth == "0.5,1,1.5,2,3.5,4,4.5,5"
    and sent.UTPPSetBodyFigure == "2.5,5.5,3,6" and sent.UTPPSetBodyHeight == "8.5,12" and sent.UTPPSetOwnProportions == "true",
    table.concat({ tostring(sent.UTPPSetBodyGirth), tostring(sent.UTPPSetBodyFigure), tostring(sent.UTPPSetBodyHeight), tostring(sent.UTPPSetOwnProportions) }, " | "))
end

-- which V a value reaches inside the native functions is C++ that nothing here can run: the calls that hand the values on are read
do
  local CALLS = {
    { "sh::SetSliders({v[0], v[1], v[2], v[3]}, {v[4], v[5], v[6], v[7]});", "sh::SetSliders({v[4], v[5], v[6], v[7]}, {v[0], v[1], v[2], v[3]});", "shape" },
    { "bodyfigure::SetFigure(v[0], v[1], v[2], v[3]);", "bodyfigure::SetFigure(v[2], v[3], v[0], v[1]);", "shoulder width and arm distance" },
    { "bs::SetHeights(female, male);", "bs::SetHeights(male, female);", "height" },
    { "RED4ext::GetParameter(aFrame, &female);\n    RED4ext::GetParameter(aFrame, &male);",
      "RED4ext::GetParameter(aFrame, &male);\n    RED4ext::GetParameter(aFrame, &female);", "height as it is read" },
    { "float v[8] = {}; // width, depth, waist, length: female, then male\n    for (float& x : v)\n        RED4ext::GetParameter(aFrame, &x);",
      "float v[8] = {};\n    for (int i = 7; i >= 0; --i)\n        RED4ext::GetParameter(aFrame, &v[i]);", "shape as it is read" },
    { "float v[4] = {}; // shoulder width female, male; arm distance female, male\n    for (float& x : v)\n        RED4ext::GetParameter(aFrame, &x);",
      "float v[4] = {};\n    for (int i = 3; i >= 0; --i)\n        RED4ext::GetParameter(aFrame, &v[i]);", "shoulder width and arm distance as they are read" },
  }
  local function wrong(src)
    local list = {}
    for _, c in ipairs(CALLS) do
      local _, n = string.gsub(src.dll, string.gsub(c[1], "%p", "%%%0"), "")
      if n ~= 1 then list[#list + 1] = c[3] end
    end
    return table.concat(list, "; ")
  end
  check("the native functions hand the values of the female V on as hers and those of the male V as his", wrong(SRC) == "", wrong(SRC))
  for _, c in ipairs(CALLS) do
    check("mutation [" .. c[3] .. " in the wrong order] is caught", wrong(changed("dll", c[1], c[2])) == c[3])
  end
end

-- the texts of width, depth and waist name the value of the game's body with the natural proportions on and off, and where the sliders end
-- without them: the numbers of the DLL (base figure and largest totals)
do
  local function wrong(src)
    local list, base, most = {}, {}, {}
    base.width, base.depth, base.waist = string.match(src.shape, "constexpr Sliders kBaseFigure{(%-?[%d%.]+)f, (%-?[%d%.]+)f, (%-?[%d%.]+)f,")
    most.width, most.depth, most.waist = string.match(src.shape,
      "constexpr Ranges kTotals{{%-?[%d%.]+f, ([%d%.]+)f}, {%-?[%d%.]+f, ([%d%.]+)f}, {%-?[%d%.]+f, ([%d%.]+)f},")
    local s = boot(nil, src)
    for _, body in ipairs({ "Female", "Male" }) do
      for _, row in ipairs({ "width", "depth", "waist" }) do
        -- the waist slider works on top of width and depth
        local also = row == "waist" and string.format(" if width and depth are at %g", -tonumber(base.width)) or ""
        local want = string.format("0 = default, %g = the game's %s%s; with Natural body proportions off, 0 is the game's %s and above %g changes nothing.",
          -tonumber(base[row]), row, also, row, tonumber(most[row]))
        if not string.find(s.core.settings.defs["body." .. row .. body].desc, want, 1, true) then list[#list + 1] = row .. body end
      end
    end
    return table.concat(list, "; ")
  end
  check("width, depth and waist: the text is right with the natural proportions on and off", wrong(SRC) == "", wrong(SRC))
  check("mutation [another base figure] is caught", wrong(changed("shape", "kBaseFigure{-6.0f, -6.0f, -8.0f,", "kBaseFigure{-6.0f, -6.0f, -7.0f,")) == "waistFemale; waistMale")
end

-- one native call per change, nothing while the DLL holds the values, 0 / off with motion off. The first call of a group is sent whatever
-- its values are: the DLL may hold those of an earlier start of the scripts
do
  local s = boot()
  check("defaults: motion on sends the natural proportions and each group once", s.sync() == "enabled" and #s.dll.log == 4 and s.dll.calls == 4
    and string.find(table.concat(s.dll.log, ","), "own", 1, true) and string.find(table.concat(s.dll.log, ","), "girth", 1, true)
    and string.find(table.concat(s.dll.log, ","), "figure", 1, true) and s.dll.held["body.ownProportions"] == true
    and s.dll.held["body.widthFemale"] == 0 and s.dll.held["body.armDistanceMale"] == 0, table.concat(s.dll.log, ","))
  check("a second sync sends nothing", s.sync() == "same" and s.sync() == "same" and s.dll.calls == 4)
  local off = boot({ "mm.motionDriver=false", "body.widthFemale=-3" })
  off.core.Set("mm.motionDriver", false)
  check("motion never on: no call", off.sync() == "off" and off.sync() == "off" and off.dll.calls == 0, table.concat(off.dll.log, ","))
  local first = boot({ "body.widthFemale=-3", "body.shoulderWidthMale=-2", "body.waistMale=2" })
  first.sync()
  local held = first.dll.held["body.widthFemale"] == -3 and first.dll.held["body.shoulderWidthMale"] == -2 and first.dll.held["body.ownProportions"] == true
  local again = boot({ "body.ownProportions=false" }, nil, nil, first.dll)
  again.sync()
  check("the scripts are loaded again with the lines taken out of the file: the DLL gets the defaults", held and again.dll.held["body.widthFemale"] == 0
    and again.dll.held["body.shoulderWidthMale"] == 0 and again.dll.held["body.waistMale"] == 0 and again.dll.held["body.ownProportions"] == false,
    tostring(again.dll.held["body.widthFemale"]) .. " " .. tostring(again.dll.held["body.shoulderWidthMale"]) .. " " .. tostring(again.dll.held["body.ownProportions"]))
  s.dll.log = {}
  s.core.Set("body.widthFemale", -3)
  s.core.Set("body.waistMale", 2)
  s.core.Set("body.armDistanceMale", 1.5)
  s.core.Set("body.statureMale", 4)
  s.core.Set("body.shoulderWidthMale", -2)
  check("one call per changed slider, the other values of the group unchanged", table.concat(s.dll.log, ",") == "girth,girth,figure,height,figure"
    and s.dll.held["body.widthFemale"] == -3 and s.dll.held["body.waistMale"] == 2 and s.dll.held["body.armDistanceMale"] == 1.5
    and s.dll.held["body.shoulderWidthMale"] == -2 and s.dll.held["body.widthMale"] == 0, table.concat(s.dll.log, ","))
  s.dll.log = {}
  s.core.Set("body.shoulderWidthFemale", 1)
  check("the female shoulder width also sets the older narrowing (2.5 - width / 2)", table.concat(s.dll.log, ",") == "figure,narrow"
    and s.dll.held.narrow == 2, table.concat(s.dll.log, ","))
  s.dll.log = {}
  s.core.Set("body.widthFemale", -3)
  check("the same value again and another sync send nothing", s.sync() == "same" and #s.dll.log == 0, table.concat(s.dll.log, ","))
  s.core.Set("mm.motionDriver", false)
  check("motion off: one call per group with 0 / off", s.sync() == "disabled" and s.dll.held["body.widthFemale"] == 0 and s.dll.held["body.waistMale"] == 0
    and s.dll.held["body.armDistanceMale"] == 0 and s.dll.held["body.statureMale"] == 0 and s.dll.held["body.ownProportions"] == false
    and #s.dll.log == 4, table.concat(s.dll.log, ","))
  s.dll.log = {}
  check("motion still off: nothing more", s.sync() == "off" and #s.dll.log == 0)
  s.core.Set("body.depthFemale", 6)
  check("a slider moved with motion off waits", #s.dll.log == 0 and s.dll.held["body.depthFemale"] == 0)
  s.core.Set("mm.motionDriver", true)
  check("motion on again: the wanted values, one call per group", s.sync() == "enabled" and s.dll.held["body.depthFemale"] == 6
    and s.dll.held["body.widthFemale"] == -3 and s.dll.held["body.ownProportions"] == true and #s.dll.log == 4, table.concat(s.dll.log, ","))
  check("broken values are 0", s.motion.SetBodyValue("widthMale", 0 / 0) == 0 and s.motion.SetBodyValue("widthMale", "abc") == 0
    and s.motion.SetBodyValue("widthMale", math.huge) == 0 and s.motion.SetBodyValue("widthMale", 1e306) == 0
    and s.motion.SetBodyValue("widthMale", -1e306) == 0 and s.motion.SetBodyValue("noSuchSlider", 1) == nil)
end

-- replaced keys: a wider choice is kept, a narrower one becomes 0; the newer of the two old keys wins; a stored new key wins over both
do
  for _, c in ipairs({
    { "mm.shoulderWidth=-5", 0 }, { "mm.shoulderWidth=-3", 0 }, { "mm.shoulderWidth=0", 0 }, { "mm.shoulderWidth=2", 2 }, { "mm.shoulderWidth=5", 5 },
    { "mm.shoulderWidth=0.5", 0.5 }, { "mm.shoulderWidth=9", 5 }, { "mm.shoulderWidth=abc", 0 }, { "mm.shoulderWidth=nan", 0 },
    { "mm.shoulderNarrow=1.5", 2 }, { "mm.shoulderNarrow=4", 0 }, { "mm.shoulderNarrow=0", 5 }, { "mm.shoulderNarrow=2.5", 0 },
    { "mm.shoulderNarrow=0\nmm.shoulderWidth=2", 2 }, { "mm.shoulderWidth=2\nmm.shoulderNarrow=0", 2 },
    { "mm.shoulderNarrow=1.5\nmm.shoulderWidth=-4", 0 }, { "mm.shoulderWidth=abc\nmm.shoulderNarrow=1.5", 2 },
    { "body.shoulderWidthFemale=-2\nmm.shoulderWidth=3\nmm.shoulderNarrow=0", -2 }, { "mm.shoulderWidth=3\nbody.shoulderWidthFemale=0", 0 },
  }) do
    local s = boot({ c[1], "body.statureMale=10", "body.statureFemale=7.5", "mm.feminineFigure=false" })
    local got = s.core.Get("body.shoulderWidthFemale")
    s.core.Save()
    local text = readFile(settingsFile)
    check("stored " .. string.gsub(c[1], "\n", " + ") .. " -> " .. c[2] .. ", old keys gone, the other body options as stored", got == c[2]
      and not string.find(text, "mm.shoulder", 1, true) and tonumber(string.match(text, "\nbody%.shoulderWidthFemale=([^\r\n]*)")) == c[2]
      and s.core.Get("body.statureMale") == 10 and s.core.Get("body.statureFemale") == 7.5 and s.core.Get("mm.feminineFigure") == false, got)
  end
end

-- the height against the game's height (body.heightFemale / body.heightMale) becomes the height against the zero of the sliders: the same
-- height on the screen, limited to the range; 0 stays 0; whatever revision the file has, as often as it is read
do
  local function pair(s) return s.core.Get("body.statureFemale"), s.core.Get("body.statureMale") end
  for _, c in ipairs({
    { "7.5", "10", 0, 0 }, { "0", "0", 0, 0 }, { "-0", "0.000", 0, 0 }, { "10", "7.5", 2.5, -2.5 }, { "3", "3", -4.5, -7 }, { "0.5", "0.5", -7, -9.5 },
    { "-2.5", "-0.5", -10, -10 }, { "-10", "-10", -10, -10 }, { "99", "99", 2.5, 0 }, { "abc", "nan", 0, 0 },
  }) do
    for _, revision in ipairs({ "", "core.defaultsRevision=12\n", "core.defaultsRevision=13\n", "core.defaultsRevision=99\n" }) do
      local s = boot({ revision .. "body.heightMale=" .. c[2], "body.heightFemale=" .. c[1] })
      s.sync()
      local f, m = pair(s)
      local label = "stored height " .. c[1] .. " / " .. c[2] .. " " .. string.gsub(revision, "%c", "")
      check(label .. " -> " .. c[3] .. " / " .. c[4], f == c[3] and m == c[4] and s.dll.held["body.statureFemale"] == 7.5 + c[3]
        and s.dll.held["body.statureMale"] == 10 + c[4], tostring(f) .. " / " .. tostring(m))
      s.core.Load(settingsFile)
      s.core.Save()
      local text = readFile(settingsFile)
      local lines = {}
      for line in string.gmatch(text, "body%.stature[^\r\n]*") do lines[#lines + 1] = line end
      local again = boot(lines)
      f, m = pair(again)
      check(label .. ": read twice, saved and read again: unchanged, old keys gone", f == c[3] and m == c[4] and #lines == 2
        and not string.find(text, "body.height", 1, true), text)
    end
  end
  local both = boot({ "body.heightFemale=7.5", "body.statureFemale=3", "body.statureMale=-1", "body.heightMale=10" })
  local f, m = pair(both)
  check("old and new height keys in one file: the new ones win", f == 3 and m == -1, tostring(f) .. " / " .. tostring(m))
end

-- the DLL limits the height silently: both ends of both sliders on their zero have to lie within its range
do
  local function range(src)
    local s = boot(nil, src)
    local limit = tonumber(string.match(src.scale, "constexpr float kMaxCm = ([%d%.]+)f;"))
    local problems = {}
    for _, body in ipairs({ "Female", "Male" }) do
      local def = s.core.settings.defs["body.stature" .. body]
      for _, v in ipairs({ def.min, def.max }) do
        s.core.Set("body.stature" .. body, v)
        s.motion.Sync(s.motion.api)
        local sent = s.dll.held["body.stature" .. body]
        if sent ~= ZERO["body.stature" .. body] + v or limit == nil or math.abs(sent) > limit then
          problems[#problems + 1] = body .. " " .. v .. ": " .. tostring(sent) .. " cm sent, limit " .. tostring(limit)
        end
      end
    end
    return table.concat(problems, "; ")
  end
  check("every height of the sliders is within the range of the DLL", range(SRC) == "", range(SRC))
  local list = range(changed("scale", "constexpr float kMaxCm = 20.0f;", "constexpr float kMaxCm = 10.0f;"))
  check("mutation [the DLL accepts 10 cm] is caught", list == "Female 10: 17.5 cm sent, limit 10; Male 10: 20 cm sent, limit 10", list)
end

-- the reset switch of one body
do
  local ROWS = { stature = 4, length = 1, shoulderWidth = 1.5, width = 2, depth = -2, waist = -1, armDistance = 3 }
  local function start()
    local lines = { "body.ownProportions=false", "mm.feminineFigure=false" }
    for row, v in pairs(ROWS) do for _, body in ipairs({ "Female", "Male" }) do lines[#lines + 1] = "body." .. row .. body .. "=" .. v end end
    local s = boot(lines)
    s.sync()
    s.saves = 0
    local save = s.core.Save
    s.core.Save = function(...) s.saves = s.saves + 1; return save(...) end
    return s
  end
  local function page(s, body, zero)
    for row, v in pairs(ROWS) do
      local want = zero and 0 or v
      if s.core.Get("body." .. row .. body) ~= want or s.dll.held["body." .. row .. body] ~= drawn("body." .. row .. body, want) then return false, row end
    end
    return s.core.Get("body.reset" .. body) == false and s.core.Get("body.ownProportions") == false and s.core.Get("mm.feminineFigure") == false
  end
  for _, c in ipairs({ { "Female", "Male" }, { "Male", "Female" } }) do
    local s = start()
    s.core.Set("body.reset" .. c[1], true)
    check(c[1] .. " V: reset body puts her or his sliders back to 0, turns itself off, saves once, leaves the rest",
      page(s, c[1], true) and page(s, c[2], false) and s.saves == 1, s.saves)
    local text = readFile(settingsFile)
    check(c[1] .. " V: the file holds the result", string.find(text, "\nbody.reset" .. c[1] .. "=false", 1, true) ~= nil
      and string.find(text, "\nbody.width" .. c[1] .. "=0", 1, true) ~= nil and string.find(text, "\nbody.width" .. c[2] .. "=2", 1, true) ~= nil)
  end
  local s = start()
  s.core.Set("body.resetFemale", false)
  check("switching it off does nothing", page(s, "Female", false) and s.saves == 0)
  s.core.Set("body.resetFemale", true, { noSave = true })
  check("a call that must not save does not save", page(s, "Female", true) and s.saves == 0)

  -- from the Mod Settings page: the switch is on and a slider was moved in the same visit; the push has to wait, and the player moves a
  -- slider again before Mod Settings shows the switch as off
  s = start()
  local core = s.core
  local fields = {}
  for _, key in ipairs(core.settings.order) do
    local def = core.settings.defs[key]
    if string.find(key, "^body%.") then fields[core.ModSettingsField(key)] = core.ModSettingsEncode(def, core.Get(key)) end
  end
  core.ModSettingsSync(fields, "test")
  fields.body_resetFemale, fields.body_statureFemale = "true", "8.000000"
  local imported, toPush = core.ModSettingsSync(fields, "test")
  check("Mod Settings: switch and slider changed together -> the page is reset, saved once, 8 rows to write back",
    page(s, "Female", true) and page(s, "Male", false) and imported == 2 and toPush == 8 and s.saves == 1, tostring(imported) .. " " .. tostring(toPush) .. " " .. s.saves)
  fields.body_widthFemale = "5.000000"
  core.ModSettingsSync(fields, "test")
  check("Mod Settings: a slider moved while the switch still shows on is kept", core.Get("body.widthFemale") == 5 and core.Get("body.statureFemale") == 0
    and core.Get("body.resetFemale") == false, core.Get("body.widthFemale"))
  for key in pairs(core.msync.dirty) do fields[core.ModSettingsField(key)] = core.ModSettingsEncode(core.settings.defs[key], core.Get(key)) end
  core.ModSettingsSync(fields, "test")
  fields.body_resetFemale = "true"
  core.ModSettingsSync(fields, "test")
  check("Mod Settings: after the write-back the switch works again", core.Get("body.widthFemale") == 0 and core.Get("body.resetFemale") == false)
end

-- the report of drawn arm cyberware is script code, which nothing here can run: its conditions and its four callers are read
do
  local function longArms(src)
    local problems = {}
    local function body(name)
      return string.match(src.glue, "\n  [%a ]*func " .. name .. "%([^\n]*%{\r?\n(.-)\r?\n  %}\r?\n") or ""
    end
    local function need(name, text)
      if not string.find(body(name), text, 1, true) then problems[#problems + 1] = name .. ": " .. text end
    end
    need("AreLongArmsDrawn", "PlayerStateMachine.LeftHandCyberware")
    need("AreLongArmsDrawn", "if launcher > 0 && launcher != 12 {")
    for _, kind in ipairs({ "Cyb_MantisBlades", "Cyb_StrongArms", "Cyb_NanoWires" }) do need("AreLongArmsDrawn", "Equals(kind, gamedataItemType." .. kind .. ")") end
    need("SendLongArms", "if NotEquals(on, this.m_sentLongArms) && UTPPSetBodyLongArms(on) {")
    need("SendLongArms", "this.m_sentLongArms = on;")
    need("OnDetach", "this.SendLongArms(false);")
    need("OnPlayerAttach", "this.SendLongArms(false);")
    need("Refresh", "this.SendLongArms(this.AreLongArmsDrawn());")
    need("SetEnabled", "if !on { this.ResetRecoilWeapon(); this.ResetReloadGrip(); this.SendLongArms(false); }")
    return table.concat(problems, "; ")
  end
  check("arm cyberware: launcher, blades, strong arms and wire count, sent on every refresh, off with the session and with motion", longArms(SRC) == "", longArms(SRC))
  for _, m in ipairs({
    { "the launcher stays drawn after its use", "launcher > 0 && launcher != 12", "launcher > 0", "AreLongArmsDrawn: if launcher" },
    { "no report on a refresh", "    this.SendLongArms(this.AreLongArmsDrawn());\n", "", "Refresh: this.SendLongArms" },
    { "motion off keeps the long arms", "this.ResetReloadGrip(); this.SendLongArms(false); }", "this.ResetReloadGrip(); }", "SetEnabled: if !on" },
    { "the wire is forgotten", "Equals(kind, gamedataItemType.Cyb_NanoWires)", "Equals(kind, gamedataItemType.Cyb_MantisBlades)", "Cyb_NanoWires" },
  }) do
    local list = longArms(changed("glue", m[2], m[3]))
    check("mutation [" .. m[1] .. "] is caught", string.find(list, m[4], 1, true) ~= nil, list)
  end
end

-- the text of the bone length stage has 273 characters while nothing is drawn and about 300 on foot; a buffer cuts the rest silently
do
  local n, small = 0, 0
  for size, name in string.gmatch(SRC.dll, "char (%w+%[%d+%]) = {};%s*utpp::bodylengthsruntime::Describe%((%w+), sizeof") do
    local buffer, chars = string.match(size, "(%w+)%[(%d+)%]")
    n = n + 1
    if buffer ~= name or tonumber(chars) < 384 then small = small + 1 end
  end
  check("both callers have room for the whole status text of the bone length stage", n == 2 and small == 0, n .. " callers, " .. small .. " too small")
end

registerForEvent, registerInput, Game, GetMod = SAVED.registerForEvent, SAVED.registerInput, SAVED.Game, SAVED.GetMod
os.remove(settingsFile)
os.remove(baseFile)
print(string.format("utpp_body_settings test: %d passed, %d failed", passed, failed))
assert(failed == 0, "utpp_body_settings: " .. failed .. " check(s) failed")
