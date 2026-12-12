-- utpp_core game support: Game.UTPPGetGameSupport() is read and offered as M.GameSupport() / M.NativeOff(); one log line at onInit;
-- one screen message per reason (unsupported, failed, absent, Codeware missing, scripts missing) and for a compatible build with
-- parts of the native side off, sent like the manifest message (after the settings reset message and after the manifest message;
-- the manifest mismatch message is not sent while the native part is off). A native that does not answer: an answering manifest id
-- means an older DLL (supported), otherwise the state is absent: read at most 5 times, once per second. Every shipped CET module
-- idles (strict Game mock: unknown names raise, every access counted) while the native part is off and works again when it answers;
-- utpp_camera behaves as switched off while the native part is off (the stored setting stays). Globals: UTPP_CORE_PATH,
-- UTPP_CAMERA_PATH, UTPP_CAMERA_DIR, UTPP_BODYTURN_PATH, UTPP_VEHICLECAM_PATH, UTPP_MOTION_PATH, UTPP_PERSPECTIVE_PATH,
-- UTPP_BODY_PATH, UTPP_BODY_DATA_PATH, UTPP_LOOTHEAD_PATH, UTPP_RELOAD_GATE_DIR.
local passed, failed = 0, 0
local function check(name, ok, detail)
  if ok then passed = passed + 1; print("[PASS] utpp_game_support: " .. name)
  else failed = failed + 1; print("[FAIL] utpp_game_support: " .. name .. (detail ~= nil and (" -- " .. tostring(detail)) or "")) end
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

local UNSUPPORTED = "Ultimate Third Person Project: game version %s is not supported by this version of the mod. "
  .. "The mod is switched off. Please update the mod."
local PARTIAL = "Ultimate Third Person Project: game version %s is only partly supported by this version of the mod. "
  .. "Some features are switched off. Please update the mod."

-- the answer function of the offline api: counts its calls
local reads
local function answer(value)
  reads = 0
  return function() reads = reads + 1; if value == "RAISE" then error("no such native") end return value end
end
local function offList(info) return table.concat(info.off, ",") end

-- the three states, the off list
core.GameSupportReset(answer("supported 3.0.88.46235 L250"))
local info = core.GameSupport()
check("supported: state, file version, layout, no off list", info.state == "supported" and info.version == "3.0.88.46235"
  and info.layout == "L250" and #info.off == 0)
check("supported: no message", core.GameSupportText() == nil)
check("the native is read once", core.GameSupport() == info and core.GameSupportText() == nil and reads == 1, reads)

core.GameSupportReset(answer("compatible 3.0.99.7 L251"))
info = core.GameSupport()
check("compatible: state, file version, layout", info.state == "compatible" and info.version == "3.0.99.7"
  and info.layout == "L251" and #info.off == 0)
check("compatible without parts off: no message", core.GameSupportText() == nil)

core.GameSupportReset(answer("compatible 3.0.99.7 L251 off=Traversal,Ragdoll"))
info = core.GameSupport()
check("compatible: the off list", info.state == "compatible" and #info.off == 2 and info.off[1] == "Traversal"
  and info.off[2] == "Ragdoll" and info.layout == "L251", offList(info))
check("compatible with parts off: the partly supported message", core.GameSupportText() == string.format(PARTIAL, "3.0.99.7"),
  core.GameSupportText())

core.GameSupportReset(answer("supported 3.0.88.65183 L251 off=Camera"))
info = core.GameSupport()
check("supported with a part off: listed, no message (a build the mod was checked against)", info.state == "supported"
  and offList(info) == "Camera" and core.GameSupportText() == nil)

core.GameSupportReset(answer("unsupported 3.0.100.1"))
info = core.GameSupport()
check("unsupported: state and file version, no layout", info.state == "unsupported" and info.version == "3.0.100.1"
  and info.layout == nil and #info.off == 0)
check("unsupported: the message", core.GameSupportText() == string.format(UNSUPPORTED, "3.0.100.1"), core.GameSupportText())

-- an answer that is a string with an unknown state: supported, cached, no message, no raise
for _, case in ipairs({ { "", "empty answer" }, { "garbled 1 2", "unknown state" } }) do
  core.GameSupportReset(answer(case[1]))
  local ok, got = pcall(core.GameSupport)
  check(case[2] .. ": counted as supported, no message", ok and got.state == "supported" and #got.off == 0
    and core.GameSupportText() == nil and reads == 1, tostring(got))
end
-- no answer (the native raises or returns no string) while Game.UTPPGetManifestId() answers: an older DLL, counted as supported
local oldApi = { dll = function() return ID end }
for _, case in ipairs({ { "RAISE", "raising native" }, { true, "boolean answer" }, { 7, "number answer" } }) do
  core.ManifestReset(oldApi, ID)
  core.GameSupportReset(answer(case[1]))
  local ok, got = pcall(core.GameSupport)
  check(case[2] .. " with an answering manifest id (older DLL): counted as supported, no message", ok and got.state == "supported"
    and #got.off == 0 and core.GameSupportText() == nil and reads == 1 and select(1, core.NativeOff()) == false, tostring(got))
end
-- no answer and no manifest id either: the native part is absent (provisional until the last read)
core.ManifestReset(nil, ID)
core.GameSupportReset(nil) -- no api, no Game
local okNo, gotNo = pcall(core.GameSupport)
local offNo, whyNo = core.NativeOff()
check("no Game at all: absent, provisional, off", okNo and gotNo.state == "absent" and gotNo.provisional == true and offNo == true
  and whyNo == "absent" and core.GameSupportText() == nil)

-- the log line
core.GameSupportReset(answer("compatible 3.0.99.7 L251 off=Traversal"))
check("log line: state, version, layout, off", core.GameSupportLine() == "game support: compatible version=3.0.99.7 layout=L251 off=Traversal",
  core.GameSupportLine())
core.ManifestReset(oldApi, ID)
core.GameSupportReset(answer("RAISE"))
check("log line: a missing native is named", string.find(core.GameSupportLine(), "native not available", 1, true) ~= nil
  and string.find(core.GameSupportLine(), "counted as supported", 1, true) ~= nil)

-- the message through ManifestTick
local sent
local function api(dll, scripts, notify)
  sent = {}
  return { dll = function() return dll end, scripts = function() return scripts end,
           notify = notify or function(text, seconds) sent[#sent + 1] = { text, seconds }; return true end }
end
local function fresh(manifestApi, support)
  logs = {}
  core.ManifestReset(manifestApi, ID)
  core.GameSupportReset(answer(support))
  core.ResetNoticeScreen(false)
  core.ResetNoticeScreen(true)
end

fresh(api(ID, ID), "unsupported 3.0.100.1")
core.ManifestCheck(false)
run(core, 1)
check("unsupported: the message waits for the screen", #sent == 0)
run(core, 60)
check("unsupported: one message with the file version, sent once", #sent == 1
  and sent[1][1] == string.format(UNSUPPORTED, "3.0.100.1") and sent[1][2] == core.RESET_NOTICE_SECONDS, #sent)

fresh(api(ID, ID), "compatible 3.0.99.7 L251 off=Traversal")
core.ManifestCheck(false)
run(core, 60)
check("compatible with parts off: one partly supported message", #sent == 1 and sent[1][1] == string.format(PARTIAL, "3.0.99.7"), #sent)

for _, support in ipairs({ "supported 3.0.88.46235 L250", "supported 3.0.88.65183 L251", "compatible 3.0.99.7 L251", "RAISE" }) do
  fresh(api(ID, ID), support)
  core.ManifestCheck(false)
  run(core, 60)
  check("no message for: " .. tostring(support), #sent == 0, #sent)
end

-- not before the manifest verdict (a missing native counts as mismatch only after the wait)
fresh(api(nil, nil), "unsupported 3.0.100.1")
run(core, 2.5)
check("no game support message before the manifest verdict", #sent == 0, #sent)

-- a manifest message first, then the game support message after its display time
fresh(api("0000000000000000", ID), "compatible 3.0.99.7 L251 off=Traversal")
core.ManifestCheck(false)
local early
for i = 1, 600 do
  core.ManifestTick(0.1, true)
  if i == 80 then early = #sent end
end
check("manifest message first, the game support message after its display time", #sent == 2 and sent[1][1] == core.MANIFEST_TEXT
  and sent[2][1] == string.format(PARTIAL, "3.0.99.7") and early == 1, #sent .. " early=" .. tostring(early))

-- while the native part is off the manifest mismatch is not sent (its log line stays): the support message says what is wrong
fresh(api("0000000000000000", ID), "unsupported 3.0.100.1")
core.ManifestCheck(false)
run(core, 60)
check("native part off: the manifest mismatch message is not sent, one support message, the mismatch line stays", #sent == 1
  and sent[1][1] == string.format(UNSUPPORTED, "3.0.100.1") and count("manifest MISMATCH") == 1, #sent)

-- the settings reset message goes first
fresh(api(ID, ID), "unsupported 3.0.100.1")
local order = {}
core.diag.api = { notify = function() order[#order + 1] = "reset"; return true end }
core.manifest.api.notify = function(text) order[#order + 1] = text == string.format(UNSUPPORTED, "3.0.100.1") and "support" or "other"; return true end
local f = assert(realOpen(settingsFile, "wb")); f:write("headLook.impl=false\n"); f:close()
core.Load(settingsFile)
core.ManifestCheck(false)
for _ = 1, 600 do
  core.ResetNoticeTick(0.1, true)
  core.ManifestTick(0.1, true)
end
check("reset message first, then the game support message", #order == 2 and order[1] == "reset" and order[2] == "support",
  table.concat(order, ","))
core.diag.api = nil

-- nothing is sent in a menu; a refused call is repeated; a failing call ends the attempts and is logged
local tries = 0
fresh(api(ID, ID, function(text) tries = tries + 1; if tries < 3 then return false end sent[#sent + 1] = { text }; return true end),
  "unsupported 3.0.100.1")
core.ManifestCheck(false)
run(core, 30, false)
check("nothing is sent in a menu", tries == 0)
run(core, 30)
check("a refused call is repeated until accepted, then never again", tries == 3 and #sent == 1, tries)
tries = 0
fresh(api(ID, ID, function() tries = tries + 1; error("broken") end), "unsupported 3.0.100.1")
core.ManifestCheck(false)
run(core, 60)
check("a failing message call: one try, one line", tries == 1 and count("game support: the message could not be shown") == 1, tries)

-- game wiring: onInit logs one line, the message goes through Game.UTPPShowMessage
local events, shown = {}, {}
registerForEvent = function(name, fn) events[name] = fn end
local function wiredGame(supportAnswer, supportCalls)
  return { UTPPGetManifestId = function() return ID end, UTPPScriptsManifestId = function() return ID end,
           UTPPGetGameSupport = function() supportCalls[1] = supportCalls[1] + 1; return supportAnswer end,
           UTPPShowMessage = function(text, seconds) shown[#shown + 1] = text; return true end,
           GetPlayer = function() return {} end }
end
local calls = { 0 }
Game = wiredGame("unsupported 3.0.100.1", calls)
os.remove(settingsFile)
local wired = loadCore()
local okRun, err = pcall(function()
  events.onInit()
  for _ = 1, 600 do events.onUpdate(0.1) end
end)
check("game wiring: one log line, one message, one read of the native", okRun and count("game support: unsupported version=3.0.100.1") == 1
  and #shown == 1 and shown[1] == string.format(UNSUPPORTED, "3.0.100.1") and calls[1] == 1,
  tostring(err) .. " shown=" .. #shown .. " reads=" .. calls[1])
check("game wiring: M.GameSupport() for the other modules", wired.GameSupport().state == "unsupported")

logs, events, shown, calls = {}, {}, {}, { 0 }
Game = wiredGame("supported 3.0.88.65183 L251", calls)
os.remove(settingsFile)
wired = loadCore()
okRun, err = pcall(function()
  events.onInit()
  for _ = 1, 600 do events.onUpdate(0.1) end
end)
check("game wiring: a supported build logs one line and shows nothing", okRun
  and count("game support: supported version=3.0.88.65183 layout=L251 off=-") == 1 and #shown == 0 and calls[1] == 1, tostring(err))

logs, events, shown = {}, {}, {}
Game = wiredGame(nil, { 0 })
Game.UTPPGetGameSupport = function() error("older DLL") end
os.remove(settingsFile)
wired = loadCore()
okRun, err = pcall(function()
  events.onInit()
  for _ = 1, 600 do events.onUpdate(0.1) end
end)
check("game wiring: a native that raises is counted as supported, one line, no message", okRun
  and count("game support: native not available") == 1 and #shown == 0 and wired.GameSupport().state == "supported", tostring(err))

-- ================================================================ failed / scripts word / NativeOff / the messages
local FAILED_TEXT = "Ultimate Third Person Project is switched off: its native part could not start. See red4ext\\logs\\utpp-*.log."
local ABSENT_TEXT = "Ultimate Third Person Project is switched off: UTPP.dll did not start. After a game update install the "
  .. "versions of RED4ext, Codeware and of this mod that were made for it."
local NOCODEWARE_TEXT = "Ultimate Third Person Project is switched off: Codeware is not loaded. Install Codeware in a version "
  .. "made for your game version."
local NOSCRIPTS_TEXT = "Ultimate Third Person Project is switched off: its scripts (red4ext\\plugins\\UTPP\\scripts) are missing. "
  .. "Please reinstall the mod."
check("the message texts of the module", core.GAME_FAILED_TEXT == FAILED_TEXT and core.GAME_ABSENT_TEXT == ABSENT_TEXT
  and core.GAME_NOCODEWARE_TEXT == NOCODEWARE_TEXT and core.GAME_NOSCRIPTS_TEXT == NOSCRIPTS_TEXT)

core.ManifestReset(oldApi, ID)
core.GameSupportReset(answer("failed 3.0.88.65183 L251 scripts=off"))
info = core.GameSupport()
check("failed: state, version, layout, scripts word", info.state == "failed" and info.version == "3.0.88.65183"
  and info.layout == "L251" and info.scripts == "off")
core.GameSupportReset(answer("supported 3.0.88.65183 L251"))
check("no scripts word means added", core.GameSupport().scripts == "added")
core.GameSupportReset(answer("compatible 3.0.99.7 L251 off=Traversal scripts=old"))
info = core.GameSupport()
check("scripts=old with an off list: both read", info.state == "compatible" and info.scripts == "old" and offList(info) == "Traversal"
  and info.layout == "L251")
core.GameSupportReset(answer("unsupported 3.0.100.1 scripts=off"))
info = core.GameSupport()
check("unsupported with scripts=off: file version only, no layout", info.state == "unsupported" and info.version == "3.0.100.1"
  and info.layout == nil and info.scripts == "off")
core.GameSupportReset(answer("supported 3.0.88.65183 L251 scripts=whatever"))
check("an unknown scripts value counts as added", core.GameSupport().scripts == "added")
core.GameSupportReset(answer("supported 3.0.88.65183 L251 scripts=missing"))
check("the log line names a scripts state that is not added", core.GameSupportLine()
  == "game support: supported version=3.0.88.65183 layout=L251 off=- scripts=missing", core.GameSupportLine())

-- M.NativeOff(): the state and the scripts word give one reason
for _, case in ipairs({
  { "supported 3.0.88.46235 L250", false, nil }, { "compatible 3.0.99.7 L251", false, nil },
  { "compatible 3.0.99.7 L251 off=Traversal", false, nil }, { "supported 3.0.88.65183 L251 scripts=added", false, nil },
  { "supported 3.0.88.65183 L251 scripts=old", false, nil },
  { "unsupported 3.0.100.1 scripts=off", true, "unsupported" }, { "failed 3.0.88.65183 L251 scripts=off", true, "failed" },
  { "failed 3.0.88.65183 L251", true, "failed" }, { "supported 3.0.88.65183 L251 scripts=off", true, "failed" },
  { "supported 3.0.88.65183 L251 scripts=missing", true, "noscripts" },
  { "supported 3.0.88.65183 L251 scripts=nocodeware", true, "nocodeware" },
  { "compatible 3.0.99.7 L251 off=Traversal scripts=nocodeware", true, "nocodeware" },
}) do
  core.GameSupportReset(answer(case[1]))
  local off, why = core.NativeOff()
  check("NativeOff for '" .. case[1] .. "'", off == case[2] and why == case[3] and reads == 1, tostring(off) .. "/" .. tostring(why))
end

-- every reason: one message with its text, the manifest mismatch message is not sent, its log line stays
for _, case in ipairs({
  { "unsupported 3.0.100.1 scripts=off", string.format(UNSUPPORTED, "3.0.100.1") }, { "failed 3.0.88.65183 L251 scripts=off", FAILED_TEXT },
  { "supported 3.0.88.65183 L251 scripts=nocodeware", NOCODEWARE_TEXT }, { "supported 3.0.88.65183 L251 scripts=missing", NOSCRIPTS_TEXT },
}) do
  fresh(api("0000000000000000", "1111111111111111"), case[1])
  core.ManifestCheck(false)
  run(core, 1)
  local before = #sent
  run(core, 60)
  check("message for '" .. case[1] .. "': once, its own text, no manifest message", before == 0 and #sent == 1 and sent[1][1] == case[2]
    and sent[1][2] == core.RESET_NOTICE_SECONDS and count("manifest MISMATCH") == 1, #sent .. " " .. tostring(sent[1] and sent[1][1]))
end
fresh(api(ID, ID), "supported 3.0.88.65183 L251 scripts=old")
core.ManifestCheck(false)
run(core, 60)
check("scripts=old: no support message (the manifest check reports old script files)", #sent == 0)

-- the native does not answer and the manifest id does not either: absent. Read at most once per second, at most 5 times; the
-- message only once the state is final
fresh(api(nil, nil), nil)
local absentReads = {}
core.GameSupportReset(function() reads = reads + 1; absentReads[#absentReads + 1] = core.gameSupport.time; error("no such native") end)
reads = 0
local off0, why0 = core.NativeOff()
check("absent: off at once (provisional), no message yet", off0 == true and why0 == "absent" and core.GameSupportText() == nil
  and core.GameSupport().provisional == true and reads == 1)
for _ = 1, 200 do core.NativeOff() end
check("absent: no read without time passing", reads == 1, reads)
run(core, 3.5)
check("absent: reads are at least a second apart, still provisional after four reads, no message", reads == 4 and #sent == 0
  and core.GameSupport().provisional == true and core.GameSupportText() == nil, reads .. " " .. #sent)
for i = 2, #absentReads do
  if absentReads[i] - absentReads[i - 1] < 0.999 then check("absent: reads at least a second apart", false, absentReads[i] - absentReads[i - 1]) end
end
run(core, 60)
check("absent: five reads in all, then none; final; one message with the absent text; the manifest message is not sent", reads == 5
  and not core.GameSupport().provisional and #sent == 1 and sent[1][1] == ABSENT_TEXT and count("manifest MISMATCH") == 1
  and select(2, core.NativeOff()) == "absent", reads .. " " .. #sent)
check("absent: the log line says so", string.find(core.GameSupportLine(), "native part off (absent)", 1, true) ~= nil, core.GameSupportLine())

-- a native that starts to answer during the retries: cached at once, the module comes back
fresh(api(nil, nil), nil)
local lateReads = 0
core.GameSupportReset(function() lateReads = lateReads + 1; if lateReads < 3 then error("no such native") end return "supported 3.0.88.65183 L251" end)
run(core, 2.5)
check("a late answer: off while provisional, then the state is known", lateReads == 3 and select(1, core.NativeOff()) == false
  and core.GameSupport().state == "supported", lateReads)
run(core, 30)
check("a late answer: cached, never read again; the manifest mismatch is sent once the native part is back", lateReads == 3
  and #sent == 1 and sent[1][1] == core.MANIFEST_TEXT, #sent)

-- ================================================================ strict Game: the native part is absent
-- CET raises an error for every Game member that does not exist: the mock raises for unknown names and counts every access
local function strictGame(members, accessed)
  return setmetatable({}, { __index = function(_, name)
    accessed[name] = (accessed[name] or 0) + 1
    local v = members[name]
    if v == nil then error("Function " .. tostring(name) .. " is not a GameInstance member and is not a global.", 2) end
    return v
  end })
end
local function diffCounts(before, after)
  local d = {}
  for name, n in pairs(after) do if n ~= (before[name] or 0) then d[name] = n - (before[name] or 0) end end
  return d
end
local function copyCounts(t) local c = {}; for k, v in pairs(t) do c[k] = v end return c end
local function names(t) local l = {}; for k in pairs(t) do l[#l + 1] = k end table.sort(l); return table.concat(l, ",") end

do
  local events, shown, accessed = {}, {}, {}
  registerForEvent = function(name, fn) events[name] = fn end
  local board = { SetVariant = function(_, key, value) shown[#shown + 1] = { key, value.message } end }
  SimpleScreenMessage = { new = function() return {} end }
  ToVariant = function(v) return v end
  GetAllBlackboardDefs = function() return { UI_Notifications = { WarningMessage = "warning" }, UI_System = { IsInMenu = "IsInMenu" } } end
  local members = {
    GetPlayer = function() return {} end,
    UTPPLogLine = function() end,
    GetAllBlackboardDefs = function() return { UI_Notifications = { WarningMessage = "warning" } } end,
    GetBlackboardSystem = function() return { Get = function() return board end } end,
    GetSystemRequestsHandler = function() return { IsGamePaused = function() return false end } end,
  }
  Game = strictGame(members, accessed)
  os.remove(settingsFile)
  local absentCore = loadCore()
  local okInit, errInit = pcall(events.onInit)
  check("strict Game, native part absent: onInit does not raise", okInit, tostring(errInit))
  local afterInit = copyCounts(accessed)
  local okRun, err = pcall(function() for _ = 1, 600 do events.onUpdate(0.1) end end)
  check("strict Game, native part absent: 600 frames, no error escapes the handler", okRun, tostring(err))
  local frameNames = diffCounts(afterInit, accessed)
  local allowed = { UTPPGetGameSupport = true, UTPPGetManifestId = true, UTPPScriptsManifestId = true, UTPPShowMessage = true,
                    UTPPLogLine = true, GetPlayer = true, GetAllBlackboardDefs = true, GetBlackboardSystem = true,
                    GetSystemRequestsHandler = true }
  local extra = {}
  for name in pairs(frameNames) do if not allowed[name] then extra[name] = true end end
  check("strict Game, native part absent: the frames touch only the support and manifest reads, the message and the player",
    next(extra) == nil, names(extra))
  check("strict Game, native part absent: five reads of the support native in all, then none", (accessed.UTPPGetGameSupport or 0) == 5,
    tostring(accessed.UTPPGetGameSupport))
  check("strict Game, native part absent: one message through the game's own warning message, with the absent text",
    #shown == 1 and shown[1][1] == "warning" and shown[1][2] == ABSENT_TEXT and (accessed.UTPPShowMessage or 0) == 1, #shown)
  check("strict Game, native part absent: one idle line, the mismatch line stays, no mismatch message", count("native part of the mod is off (absent) - idle") == 1
    and count("manifest MISMATCH") == 1 and count("game support: native not available - native part off") == 1, count("manifest MISMATCH"))
  local playerBefore = accessed.GetPlayer or 0
  local supportBefore, manifestBefore = accessed.UTPPGetGameSupport or 0, accessed.UTPPGetManifestId or 0
  for _ = 1, 300 do events.onUpdate(0.1) end
  check("strict Game, native part absent: a settled state costs no read of the natives", (accessed.UTPPGetGameSupport or 0) == supportBefore
    and (accessed.UTPPGetManifestId or 0) == manifestBefore and (accessed.GetPlayer or 0) > playerBefore)

  -- the same with the scripts folder missing: the DLL answers, the message is sent through the DLL's own message call
  logs, events, shown, accessed = {}, {}, {}, {}
  local sentByDll = {}
  members.UTPPGetGameSupport = function() return "supported 3.0.88.65183 L251 scripts=missing" end
  members.UTPPGetManifestId = function() return ID end
  members.UTPPShowMessage = function(text) sentByDll[#sentByDll + 1] = text; return true end
  Game = strictGame(members, accessed)
  os.remove(settingsFile)
  absentCore = loadCore()
  okRun, err = pcall(function()
    events.onInit()
    for _ = 1, 600 do events.onUpdate(0.1) end
  end)
  check("strict Game, scripts missing: no error, one message with the scripts text, one support read", okRun and #sentByDll == 1
    and sentByDll[1] == NOSCRIPTS_TEXT and accessed.UTPPGetGameSupport == 1 and (accessed.UTPPScriptsManifestId or 0) <= 8,
    tostring(err) .. " " .. #sentByDll .. " " .. tostring(accessed.UTPPGetGameSupport))
  check("strict Game, scripts missing: the manifest mismatch message is not sent", count("manifest MISMATCH") == 1 and #shown == 0)

  -- a settings reset message is still pending (a game update reset the stored values): it cannot be shown while the native part is
  -- off, so it must not hold back the support message
  logs, events, shown, accessed = {}, {}, {}, {}
  members.UTPPGetGameSupport, members.UTPPGetManifestId, members.UTPPShowMessage, members.UTPPScriptsManifestId = nil, nil, nil, nil
  Game = strictGame(members, accessed)
  local fw = assert(realOpen(settingsFile, "wb"))
  fw:write("headLook.impl=false\n")
  fw:close()
  absentCore = loadCore()
  okRun, err = pcall(function()
    events.onInit()
    for _ = 1, 600 do events.onUpdate(0.1) end
  end)
  check("strict Game, native part absent, settings reset pending: the support message is shown once", okRun
    and count("reset to the defaults") == 1 and #shown == 1 and shown[1][2] == ABSENT_TEXT, tostring(err) .. " " .. #shown)

  -- no player (a menu, a loading screen): the time still runs, so the reads become final / the late answer is found
  logs, events, shown, accessed = {}, {}, {}, {}
  members.GetPlayer = function() return nil end
  Game = strictGame(members, accessed)
  os.remove(settingsFile)
  absentCore = loadCore()
  okRun, err = pcall(function()
    events.onInit()
    for _ = 1, 100 do events.onUpdate(0.1) end
  end)
  check("strict Game, no player, native part absent: five reads in all, one idle line, no message", okRun
    and accessed.UTPPGetGameSupport == 5 and count("(absent) - idle") == 1 and #shown == 0, tostring(err) .. " " .. tostring(accessed.UTPPGetGameSupport))
  logs, events, shown, accessed = {}, {}, {}, {}
  local lateCalls = 0
  members.UTPPGetGameSupport = function()
    lateCalls = lateCalls + 1
    if lateCalls < 3 then error("not yet") end
    return "supported 3.0.88.65183 L251"
  end
  Game = strictGame(members, accessed)
  absentCore = loadCore()
  okRun, err = pcall(function()
    events.onInit()
    for _ = 1, 100 do events.onUpdate(0.1) end
  end)
  check("strict Game, no player, a late answer: read until it comes, then cached; the core logs idle once and back once", okRun
    and lateCalls == 3 and count("(absent) - idle") == 1 and count("native part of the mod is back - working") == 1
    and absentCore.NativeOff() == false, tostring(err) .. " " .. lateCalls)
  registerForEvent, Game, SimpleScreenMessage, ToVariant, GetAllBlackboardDefs = nil, nil, nil, nil, nil
end

registerForEvent, Game = nil, nil

-- utpp_camera: forced off only while the state is "unsupported"; the stored setting is not touched
Game = {}
UTPP_CAMERA_MATH_PATH = UTPP_CAMERA_DIR .. "/camera_math.lua"
package.path = UTPP_CAMERA_DIR .. "\\?.lua;" .. UTPP_CAMERA_DIR .. "/?.lua;" .. package.path
os.remove(settingsFile)
local c = loadCore()
local cam = dofile(UTPP_CAMERA_PATH)
check("camera without utpp_core wiring: enabled", cam.Enabled() == true)
cam.RegisterSettings(c)
c.ManifestReset({ dll = function() return ID end }, ID) -- a DLL that answers the manifest id: a raising support native = older DLL
local function state(support)
  c.GameSupportReset(answer(support))
  return cam.Enabled(), c.Effective("camera.impl")
end
local on, stored = state("supported 3.0.88.46235 L250")
check("camera: supported -> on", on == true and stored == true)
on, stored = state("unsupported 3.0.100.1")
check("camera: unsupported -> off, the stored setting is still on", on == false and stored == true and c.Get("camera.impl") == true)
on, stored = state("compatible 3.0.99.7 L251 off=Traversal")
check("camera: compatible with parts off -> on", on == true and stored == true)
on, stored = state("RAISE")
check("camera: a raising native with an answering manifest id (older DLL) -> on", on == true and stored == true)
on, stored = state("failed 3.0.88.65183 L251 scripts=off")
check("camera: failed -> off, the stored setting is still on", on == false and stored == true)
on, stored = state("supported 3.0.88.65183 L251 scripts=nocodeware")
check("camera: Codeware missing (scripts not added) -> off", on == false and stored == true)
on, stored = state("supported 3.0.88.65183 L251 scripts=missing")
check("camera: scripts folder missing -> off", on == false and stored == true)
on, stored = state("supported 3.0.88.65183 L251 scripts=old")
check("camera: old script files compiled -> on (the manifest check reports it)", on == true and stored == true)
c.ManifestReset(nil, ID)
c.GameSupportReset(nil)
check("camera: no support answer and no manifest id (absent, also provisional) -> off", cam.Enabled() == false)
c.ManifestReset({ dll = function() return ID end }, ID)
on, stored = state("unsupported 3.0.100.1")
check("camera: unsupported again -> off", on == false)
on, stored = state("supported 3.0.88.65183 L251")
check("camera: back to supported -> on again", on == true and stored == true)
c.Set("camera.impl", "off")
on = state("supported 3.0.88.65183 L251")
check("camera: the setting off still switches it off on a supported build", on == false and c.Effective("camera.impl") == false)
c.Set("camera.impl", "on")
c.GameSupportReset(answer("unsupported 3.0.100.1"))
cam.SetEnabled(true)
check("camera: the debug override still wins", cam.Enabled() == true)
cam.SetEnabled(nil)
check("camera: without the override unsupported is off again", cam.Enabled() == false)
c.GameSupport = function() error("broken") end
check("camera: a failing GameSupport counts as supported", cam.Enabled() == true)

-- ================================================================ every shipped CET module idles while the native part is off
-- Strict Game (unknown names raise, every access counted), utpp_core in the absent state: a few hundred frames of each module
-- raise nothing and touch no Game member (the reads of utpp_core aside); one idle line each; one line when the state is known.
do
  local lines = {}
  local realPrintM = print
  -- the checks of this block are reported at its end (print is replaced while a module runs)
  local outerCheck, queued = check, {}
  local function check(name, ok, detail) queued[#queued + 1] = { name, ok, detail } end
  local accessed, members = {}, {}
  local function strict()
    return setmetatable({}, { __index = function(_, name)
      accessed[name] = (accessed[name] or 0) + 1
      local v = members[name]
      if v == nil then error("Function " .. tostring(name) .. " is not a GameInstance member and is not a global.", 2) end
      return v
    end })
  end
  local function lineCount(needle)
    local n = 0
    for _, l in ipairs(lines) do if string.find(l, needle, 1, true) then n = n + 1 end end
    return n
  end
  local savedGM = GetMod
  local offCore
  local function newCore()
    local r = registerForEvent
    registerForEvent = nil
    os.remove(settingsFile)
    local c = loadCore()
    registerForEvent = r
    c.sink = function(line) lines[#lines + 1] = line end
    c.ManifestReset(nil, ID)
    c.GameSupportReset(nil)
    return c
  end
  local ALLOWED = { UTPPLogLine = true, UTPPGetGameSupport = true, UTPPGetManifestId = true }
  local PREFIX = { camera = "[utpp_camera]", body = "[utpp_body]", bodyturn = "[utpp_bodyturn]", motion = "[utpp_motion]",
                   perspective = "[utpp_perspective]", vehiclecam = "[utpp_vehiclecam]", loothead = "[utpp_loothead]",
                   reload_gate = "[utpp_reload_gate]" }
  local observers, listenerCalls = {}, 0
  local function loadMod(key, path)
    local handlers = {}
    registerForEvent = function(ev, fn) handlers[ev] = fn end
    local function obs(cls, method, fn) observers[key .. ":" .. cls .. "." .. method] = fn end
    Observe, ObserveAfter, ObserveBefore = obs, obs, obs
    local ok, mod = pcall(dofile, path)
    registerForEvent = nil
    return ok, mod, handlers
  end
  local function frames(handlers, n, withDraw)
    for _ = 1, n do
      if handlers.onUpdate then handlers.onUpdate(1 / 60) end
      if withDraw and handlers.onDraw then handlers.onDraw() end
    end
  end
  local function run(key, path, drive, setupGame, afterBack, extraAllowed)
    lines = {}
    accessed, members = {}, { UTPPLogLine = function() end }
    if setupGame then setupGame(members) end
    Game = strict()
    offCore = newCore()
    print = function(...)
      local parts = {}
      for i = 1, select("#", ...) do parts[#parts + 1] = tostring(select(i, ...)) end
      lines[#lines + 1] = table.concat(parts, " ")
    end
    GetMod = function(name) if name == "utpp_core" then return offCore end return nil end
    local ok, mod, handlers = loadMod(key, path)
    local tag = "utpp_" .. key .. ": "
    if not ok then
      print = realPrintM
      check(tag .. "loads", false, tostring(mod))
      return
    end
    if handlers.onInit then
      local okI, errI = pcall(handlers.onInit)
      check(tag .. "onInit does not raise with the native part absent", okI, tostring(errI))
    end
    local before = copyCounts(accessed)
    local okF, errF = pcall(drive, mod, handlers)
    local touched = diffCounts(before, accessed)
    local extra = {}
    for name in pairs(touched) do if not ALLOWED[name] and not (extraAllowed and extraAllowed[name]) then extra[name] = true end end
    check(tag .. "frames with the native part absent: no error escapes, no Game member of the mod is touched", okF and next(extra) == nil,
      tostring(errF) .. " " .. names(extra))
    check(tag .. "at most 5 state reads, at most one idle line", (accessed.UTPPGetGameSupport or 0) <= 5
      and lineCount(PREFIX[key] .. " native part of the mod is off (absent) - idle") == 1, tostring(accessed.UTPPGetGameSupport) .. " "
      .. lineCount(PREFIX[key] .. " native part of the mod is off (absent) - idle"))
    -- the state becomes known: supported, one line, the module works again
    members.UTPPGetGameSupport = function() return "supported 3.0.88.65183 L251" end
    offCore.GameSupportAdvance(1.5)
    pcall(drive, mod, handlers, true)
    check(tag .. "state known: one line that the module is back", lineCount(PREFIX[key] .. " native part of the mod is back - working") == 1,
      table.concat(lines, " | "))
    if afterBack then afterBack() end
    -- a core without NativeOff (or without a core): the module behaves as it did, no idle line
    lines = {}
    GetMod = function(name) if name == "utpp_core" then return {} end return nil end
    local mod2, handlers2
    ok, mod2, handlers2 = loadMod(key, path)
    pcall(drive, mod2, handlers2)
    check(tag .. "a core without NativeOff: no idle line", ok and lineCount("native part of the mod is off") == 0, table.concat(lines, " | "))
    print = realPrintM
    GetMod = savedGM
  end
  local function tick(mod, handlers, back) frames(handlers, 300, true) end

  -- utpp_bodyturn
  run("bodyturn", UTPP_BODYTURN_PATH, tick)
  -- utpp_vehiclecam
  run("vehiclecam", UTPP_VEHICLECAM_PATH, tick)
  -- utpp_motion (onUpdate and onDraw): the debug window is open, so the draw handler would call ImGui if it were not idle
  do
    local imguiCalls = 0
    ImGui = setmetatable({}, { __index = function() return function() imguiCalls = imguiCalls + 1; return true end end })
    run("motion", UTPP_MOTION_PATH, function(mod, handlers, back)
      handlers.onOverlayOpen()
      mod.want.debug = true
      local before = imguiCalls
      frames(handlers, 300, true)
      if not back then assert(imguiCalls == before, "the draw handler works while the native part is off") end
    end)
    ImGui = nil
  end
  -- utpp_perspective
  run("perspective", UTPP_PERSPECTIVE_PATH, tick)
  -- utpp_body
  run("body", UTPP_BODY_PATH, tick)

  -- utpp_camera: update handler and the input observer
  do
    local listener
    ListenerAction = { GetName = function() listenerCalls = listenerCalls + 1; return "CameraMouseX" end,
                       GetValue = function() return 1 end }
    -- the first frames have no player, the later ones a player (a table that has no method): the idle camera touches nothing
    local camMod, havePlayer = nil, false
    run("camera", UTPP_CAMERA_PATH, function(mod, handlers, back)
      camMod = mod
      mod.rt.startTpp = true
      if not back then frames(handlers, 150, false) end -- (when it answers the player stays: no new session)
      havePlayer = true
      frames(handlers, 150, false)
      havePlayer = back
      local fn = observers["camera:PlayerPuppet.OnAction"]
      local before = listenerCalls
      if fn then fn(nil, {}) end
      if not back then
        assert(listenerCalls == before, "the input observer works while the native part is off")
      else
        assert(listenerCalls > before, "the input observer does not work again")
      end
    end, function(m) m.GetPlayer = function() if havePlayer then return {} end return nil end end, function()
      check("utpp_camera: the start in third person asked for while the native part was off is requested when it answers",
        camMod ~= nil and camMod.T.want == true, camMod and tostring(camMod.T.want))
    end, { GetPlayer = true }) -- (the game's own player lookup is the one call)
    ListenerAction = nil
  end

  -- utpp_loothead: the wanted state is pushed when the native part answers; no native is called before
  do
    local pushed = {}
    run("loothead", UTPP_LOOTHEAD_PATH, function(mod, handlers, back)
      if not back then
        mod.SetLootRange(true)
        mod.SetHeadGuard(true)
        mod.SetInteractRange(true)
        assert(mod.Status() ~= nil)
        mod.SetVehicleMode(1)
        mod.Probe(4.0)
      end
      frames(handlers, 300, false)
    end, function(m)
      m.UTPPLootRangeSetEnabled = function(on) pushed[#pushed + 1] = "loot=" .. tostring(on); return true end
      m.UTPPHeadGuardSetEnabled = function(on) pushed[#pushed + 1] = "head=" .. tostring(on); return true end
      m.UTPPInteractRangeSetEnabled = function(on) pushed[#pushed + 1] = "interact=" .. tostring(on); return true end
    end, function()
      check("utpp_loothead: the state wanted while the native part was off is pushed once, after it answers", #pushed == 3
        and pushed[1] == "loot=true" and pushed[2] == "head=true" and pushed[3] == "interact=true", table.concat(pushed, ","))
    end)
  end

  -- utpp_reload_gate: update handler and the reload observers
  do
    package.path = UTPP_RELOAD_GATE_DIR .. "/?.lua;" .. package.path
    package.loaded.policy = nil
    run("reload_gate", UTPP_RELOAD_GATE_DIR .. "/init.lua", function(mod, handlers, back)
      if not back then mod.pendingClear = true end -- a clear that waits: the tick would publish it through a native
      frames(handlers, 300, false)
      for _, stage in ipairs({ "OnEnter", "OnUpdate", "OnExit", "OnForcedExit" }) do
        local fn = observers["reload_gate:ReloadEvents." .. stage]
        if fn then fn({}, nil, {}, {}) end
      end
      if not back then
        local n = 0
        for _ in pairs(mod.observed) do n = n + 1 end
        assert(n == 0, "the reload observers worked while the native part is off")
      end
    end)
  end
  print = realPrintM
  Game, GetMod, Observe, ObserveAfter, ObserveBefore, registerForEvent = nil, savedGM, nil, nil, nil, nil
  for _, q in ipairs(queued) do outerCheck(q[1], q[2], q[3]) end
end

Game = nil
os.remove(settingsFile)
os.remove(baseFile)
print(string.format("utpp_game_support: %d passed, %d failed", passed, failed))
if failed > 0 then error("utpp_game_support tests failed: " .. failed) end
