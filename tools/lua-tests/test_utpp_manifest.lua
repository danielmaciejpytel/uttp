-- utpp_core compatibility manifest: the ids of UTPP.dll, the redscript files and the CET modules are compared once after
-- init, one log line either way, one screen message on a mismatch; a missing native or script function counts as a mismatch
-- and nothing raises. Global: UTPP_CORE_PATH.
local passed, failed = 0, 0
local function check(name, ok, detail)
  if ok then passed = passed + 1; print("[PASS] utpp_manifest: " .. name)
  else failed = failed + 1; print("[FAIL] utpp_manifest: " .. name .. (detail ~= nil and (" -- " .. tostring(detail)) or "")) end
end

local realOpen, realPrint = io.open, print
local settingsFile, baseFile = os.tmpname(), os.tmpname()
os.remove(settingsFile)
os.remove(baseFile)
local logs = {}

local function loadCore()
  io.open = function(p, m)
    if p == "utpp_settings.txt" then p = settingsFile elseif p == "utpp_modsettings_sync.txt" then p = baseFile end
    return realOpen(p, m)
  end
  print = function(line) logs[#logs + 1] = tostring(line) end
  local ok, core = pcall(dofile, UTPP_CORE_PATH)
  print, io.open = realPrint, realOpen
  assert(ok, core)
  logs = {}
  core.sink = function(line) logs[#logs + 1] = line end
  core.SETTINGS_FILE, core.MS_BASE_FILE = settingsFile, baseFile
  return core
end

local function count(needle)
  local n = 0
  for _, l in ipairs(logs) do if string.find(l, needle, 1, true) then n = n + 1 end end
  return n
end
local function run(core, seconds, playing)
  for _ = 1, math.floor(seconds / 0.1 + 0.5) do core.ManifestTick(0.1, playing ~= false) end
end

registerForEvent, Game = nil, nil
local core = loadCore()
local ID = core.manifest.cet
check("the generated CET table is loaded", type(ID) == "string" and string.match(ID, "^%x+$") ~= nil and #ID == 16, ID)

local sent, calls
local function api(dll, scripts, notify)
  sent, calls = {}, 0
  local function value(v) return function() calls = calls + 1; if v == nil then error("no such function") end return v end end
  return { dll = value(dll), scripts = value(scripts),
           notify = notify or function(text, seconds) sent[#sent + 1] = { text, seconds }; return true end }
end
local function fresh(a, cet)
  logs = {}
  core.ManifestReset(a, cet)
  core.ResetNoticeScreen(false)
  core.ResetNoticeScreen(true)
end

-- match
fresh(api(ID, ID), ID)
core.ManifestCheck(false)
run(core, 40)
check("match: one compatible line, no message, compared once",
  count("manifest compatible id=" .. ID) == 1 and count("manifest") == 1 and #sent == 0 and calls == 2, calls)

-- mismatch of the DLL
fresh(api("0000000000000000", ID), ID)
core.ManifestCheck(false)
check("DLL mismatch: one MISMATCH line with both ids",
  count("manifest MISMATCH dll=0000000000000000 cet=" .. ID .. " scripts=" .. ID) == 1 and count("manifest") == 1)
run(core, 1)
check("the message waits for the screen", #sent == 0)
run(core, 40)
check("one plain reinstall message", #sent == 1 and sent[1][1] == core.MANIFEST_TEXT
  and string.find(sent[1][1], "reinstall", 1, true) ~= nil and count("manifest") == 1, #sent)

check("the messages do not name a game version", string.find(core.MANIFEST_TEXT .. core.MANIFEST_SCRIPTS_TEXT, "2.5", 1, true) == nil
  and string.sub(core.MANIFEST_TEXT, -#"Please reinstall the whole mod.") == "Please reinstall the whole mod."
  and string.find(core.MANIFEST_SCRIPTS_TEXT, "up to date for your game version; another script mod can also cause it.", 1, true) ~= nil)

-- mismatch of the script files only
fresh(api(ID, "1111111111111111"), ID)
run(core, 30)
check("script mismatch is a mismatch", count("manifest MISMATCH dll=" .. ID .. " cet=" .. ID .. " scripts=1111111111111111") == 1
  and #sent == 1 and sent[1][1] == core.MANIFEST_TEXT)

-- only the redscript id is missing: old script files or a failed script compilation
fresh(api(ID, nil), ID)
run(core, 30)
check("missing scripts only: the message names the script compilation and the requirements", #sent == 1
  and sent[1][1] == core.MANIFEST_SCRIPTS_TEXT and string.find(sent[1][1], "reinstall", 1, true) ~= nil
  and string.find(sent[1][1], "compilation", 1, true) ~= nil and string.find(sent[1][1], "Codeware", 1, true) ~= nil
  and count("check the redscript compilation") == 1 and count("manifest") == 1, #sent)

-- missing native (older DLL)
fresh(api(nil, ID), ID)
check("a failing call at init does not decide", core.ManifestCheck(false) == nil and count("manifest") == 0)
run(core, 30)
check("missing native: mismatch dll=missing, one line, one message", count("manifest MISMATCH dll=missing cet=" .. ID) == 1
  and count("manifest") == 1 and #sent == 1 and sent[1][1] == core.MANIFEST_TEXT and calls < 24, calls)

-- calls that answer a little later
local ready = false
local a = api(ID, ID)
a.dll = function() if not ready then error("not yet") end return ID end
fresh(a, ID)
core.ManifestCheck(false)
run(core, 1)
ready = true
run(core, 20)
check("a late answer within the wait is compatible", count("manifest compatible") == 1 and count("manifest") == 1 and #sent == 0)

-- no CET table (partial install)
fresh(api(ID, ID), nil)
run(core, 30)
check("missing CET table: mismatch cet=missing", count("manifest MISMATCH dll=" .. ID .. " cet=missing") == 1 and #sent == 1)

-- no message widget signal, no session at first, menu
local tries = 0
fresh(api("2222222222222222", ID, function(text) tries = tries + 1; if tries < 3 then return false end sent[#sent + 1] = text; return true end), ID)
core.ResetNoticeScreen(false)
run(core, 30, false)
check("nothing is sent in a menu", tries == 0)
run(core, 15)
check("without the widget signal the time rule applies", tries == 0)
run(core, 15)
check("a refused call is repeated until it is accepted, then never again", tries == 3 and #sent == 1, tries)

-- a message call that fails
tries = 0
fresh(api("3333333333333333", ID, function() tries = tries + 1; error("broken") end), ID)
run(core, 40)
check("a failing message call: one try, one line", tries == 1 and count("the message could not be shown") == 1, tries)

-- no game at all
fresh(nil, ID)
local ok = pcall(function() core.ManifestCheck(false); run(core, 40) end)
check("without the game nothing raises", ok and count("manifest MISMATCH dll=missing") == 1
  and count("the message could not be shown") == 1)

-- the settings reset message uses the same screen message: it goes first
fresh(api("4444444444444444", ID), ID)
local order = {}
core.diag.api = { notify = function() order[#order + 1] = "reset"; return true end }
core.manifest.api.notify = function() order[#order + 1] = "manifest"; return true end
assert(realOpen(settingsFile, "wb")):close()
local f = assert(realOpen(settingsFile, "wb")); f:write("headLook.impl=false\n"); f:close()
core.Load(settingsFile)
local early
for i = 1, 600 do
  core.ResetNoticeTick(0.1, true)
  core.ManifestTick(0.1, true)
  if i == 60 then early = #order end
end
check("reset message first, the manifest message after its display time", order[1] == "reset" and order[2] == "manifest"
  and #order == 2 and early == 1, table.concat(order, ",") .. " early=" .. tostring(early))
core.diag.api = nil

-- game wiring: onInit + onUpdate, redscript files without the UTPP script functions (the game's own warning message)
local events, shown = {}, {}
registerForEvent = function(name, fn) events[name] = fn end
local board = { SetVariant = function(_, key, value) shown[#shown + 1] = { key, value.message } end }
SimpleScreenMessage = { new = function() return {} end }
ToVariant = function(v) return v end
Game = { UTPPGetManifestId = function() return "5555555555555555" end,
         GetPlayer = function() return {} end,
         GetAllBlackboardDefs = function() return { UI_Notifications = { WarningMessage = "warning" } } end,
         GetBlackboardSystem = function() return { Get = function() return board end } end }
os.remove(settingsFile)
local wired = loadCore()
local okRun, err = pcall(function()
  events.onInit()
  for _ = 1, 400 do events.onUpdate(0.1) end
end)
check("game wiring: one MISMATCH line and one message through the game's warning message", okRun
  and count("manifest MISMATCH dll=5555555555555555") == 1 and count("scripts=missing") == 1 and #shown == 1
  and shown[1][1] == "warning" and shown[1][2] == wired.MANIFEST_TEXT, tostring(err) .. " shown=" .. #shown)

logs, events, shown = {}, {}, {}
Game.UTPPGetManifestId = function() return ID end
os.remove(settingsFile)
wired = loadCore()
okRun, err = pcall(function()
  events.onInit()
  for _ = 1, 400 do events.onUpdate(0.1) end
end)
check("game wiring: matching DLL without the script function shows the scripts message", okRun
  and count("manifest MISMATCH dll=" .. ID .. " cet=" .. ID .. " scripts=missing") == 1 and #shown == 1
  and shown[1][2] == wired.MANIFEST_SCRIPTS_TEXT, tostring(err) .. " shown=" .. #shown)

registerForEvent, Game, SimpleScreenMessage, ToVariant = nil, nil, nil, nil
os.remove(settingsFile)
os.remove(baseFile)
print(string.format("utpp_manifest: %d passed, %d failed", passed, failed))
if failed > 0 then error("utpp_manifest tests failed: " .. failed) end
