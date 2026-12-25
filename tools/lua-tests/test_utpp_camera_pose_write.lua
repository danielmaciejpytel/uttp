-- Targeted strict TPP write permission contract; no simulated gameplay suite.
UTPP_CAMERA_MATH_PATH = UTPP_CAMERA_DIR .. "/camera_math.lua"
local calls = {}
Game = { UTPPSetPoseWriteTpp = function(on) calls[#calls + 1] = on; return true end }
local M = dofile(UTPP_CAMERA_PATH)
assert(#calls == 0, "load must not grant permission")
assert(M.PoseWriteTpp(true) and calls[1] == true)
M.tppSender = function() return true, "stub" end
M.SignalTpp(false, "fpp", 0)
assert(calls[#calls] == false)
local count = #calls
M.SignalTpp(false, "already false", 1)
assert(#calls == count + 1 and calls[#calls] == false, "cached script signal must not suppress native veto")
M.RequestFppHandoff(true, "zoom")
assert(calls[#calls] == false)
local T = {state = "tpp", want = true}
assert(M.PoseWriteTppWanted(T, false, true, {}, false, {}))
for _, command in ipairs({"fpp_on", "cam_off", "rep_off"}) do
  local allowed = M.PoseWriteTppWanted(T, false, true, {}, false, {command})
  assert(not allowed, "command veto must win even while state remains tpp: " .. command)
  M.PoseWriteTpp(allowed and true) -- simulate a successful camera write after execute
  assert(calls[#calls] == false, "successful write must not reopen a command-vetoed frame")
end
assert(not M.PoseWriteTppWanted(T, false, true, nil, false, {}), "missing pose veto")
assert(not M.PoseWriteTppWanted(nil, false, true, {}, false, {}), "missing transition veto")
assert(not M.PoseWriteTppWanted(T, true, true, {}, false, {}), "menu/photo veto")
assert(not M.PoseWriteTppWanted(T, false, true, {}, true, {}), "vehicle hold veto")
-- exit: after the unmount the hold must not veto the MM write (the live vanilla exit pose = squat, hands at the face)
assert(not M.PoseWriteTppWanted(T, false, true, {}, true, {}, false), "mounted hold still vetoes")
assert(M.PoseWriteTppWanted(T, false, true, {}, true, {}, true), "unmounted hold does not veto")
assert(M.PoseWriteTppWanted(T, false, true, {}, false, {}, true), "onFoot without a hold: unchanged")
assert(not M.PoseWriteTppWanted(T, false, true, {}, true, {"fpp_on"}, true), "command veto still wins on foot")
assert(not M.PoseWriteTppWanted(T, false, true, nil, true, {}, true), "missing pose veto still wins on foot")
assert(not M.PoseWriteTppWanted(T, true, true, {}, true, {}, true), "menu/photo veto still wins on foot")
assert(not M.PoseWriteTppWanted(T, false, false, {}, true, {}, true), "camera unavailable veto still wins on foot")
assert(not M.PoseWriteTppWanted({state="leaving",want=false}, false, true, {}, true, {}, true), "state veto still wins on foot")
-- an entry to third person: allowed with the first written camera frame, with the same vetoes; not before and not on the way out
local E = {state = "entering", want = true}
assert(M.PoseWriteTppWanted(E, false, true, {}, false, {}), "the pull-back of an entry shows V's pose")
assert(not M.PoseWriteTppWanted({state = "entering", want = false}, false, true, {}, false, {}), "entry given up")
assert(not M.PoseWriteTppWanted(E, true, true, {}, false, {}) and not M.PoseWriteTppWanted(E, false, false, {}, false, {})
  and not M.PoseWriteTppWanted(E, false, true, nil, false, {}) and not M.PoseWriteTppWanted(E, false, true, {}, true, {}), "entry: the other vetoes")
for _, command in ipairs({"fpp_on", "cam_off", "rep_off"}) do
  assert(not M.PoseWriteTppWanted(E, false, true, {}, false, {command}), "entry: command veto " .. command)
end
for _, state in ipairs({"rep_wait", "leaving", "settle", "fpp"}) do
  assert(not M.PoseWriteTppWanted({state = state, want = true}, false, true, {}, false, {}), "no write in " .. state)
end
assert(M.PoseWriteDeniedReason(E, false, true, {}, false, true) == nil)
-- diagnostic: which clause vetoed
assert(M.PoseWriteDeniedReason(T, false, true, {}, false, true) == nil and M.PoseWriteDeniedReason(T, false, true, {}, true, true) == nil)
assert(M.PoseWriteDeniedReason(T, false, true, {}, true, false) == "held(mounted)")
assert(M.PoseWriteDeniedReason(T, true, true, {}, true, true) == "freeze")
assert(M.PoseWriteDeniedReason(T, false, false, {}, false) == "camNotOK")
assert(M.PoseWriteDeniedReason(T, false, true, nil, false) == "res=nil")
assert(M.PoseWriteDeniedReason({state="fpp",want=true}, false, true, {}, false) == "state=fpp")
assert(M.PoseWriteDeniedReason({state="tpp",want=false}, false, true, {}, false) == "want=false")
assert(M.PoseWriteDeniedReason(nil, false, true, {}, false) == "noT")
-- VehicleOnFoot API: only while held; cleared by a new hold / the release
assert(M.vh.onFoot == false)
local okF, whyF = M.VehicleOnFoot(true, "test")
assert(okF == true and whyF == "not held" and M.vh.onFoot == false, "VehicleOnFoot without a hold is a no-op")
M.vh.held = true
assert(M.VehicleOnFoot(true, "test") and M.vh.onFoot == true, "VehicleOnFoot sets the flag while held")
assert(M.HoldForVehicle(true, "remount") and M.vh.onFoot == false, "a new mount clears the flag (hold still running)")
assert(M.VehicleOnFoot(true, "test") and M.vh.onFoot == true)
assert(M.HoldForVehicle(false, "test") and M.vh.held == false and M.vh.onFoot == false, "release clears the flag")
assert(not M.PoseWriteTppWanted(T, false, false, {}, false, {}), "camera unavailable veto")
assert(not M.PoseWriteTppWanted({state="leaving",want=false}, false, true, {}, false, {}))
-- load pose heartbeat value (UTPPSetBootPose): 0 off foot, 1 standing, 2 crouching
assert(M.BootPoseMode({}, false) == 1, "nothing written by the PSM yet after a load: standing")
assert(M.BootPoseMode(nil, false) == 1)
assert(M.BootPoseMode({ loco = 1 }, false) == 1 and M.BootPoseMode({ loco = 3 }, false) == 2, "stand / crouch")
assert(M.BootPoseMode({ loco = 1 }, true) == 0, "mounted vehicle")
assert(M.BootPoseMode({ vehicle = 2 }, false) == 0 and M.BootPoseMode({ workspot = 1 }, false) == 0, "PSM vehicle / workspot")
assert(M.BootPoseMode({ high = 3 }, false) == 0 and M.BootPoseMode({ high = 6 }, false) == 0, "scene / swimming")
assert(M.BootPoseMode({ high = 1 }, false) == 1 and M.BootPoseMode({ high = 2 }, false) == 1, "scene tiers 1-2 move freely")
assert(M.BootPoseMode({ device = true, loco = 3 }, false) == 0, "controlling a device")
do -- the script behind the signal: the permission goes first (it could open the view again), then V's own size and figure end
  local file = assert(io.open(UTPP_CAMERA_DIR .. "/../../scripts/utpp.reds", "rb"))
  local source = file:read("*a"):gsub("\r", ""):gsub("//[^\n]*", "")
  file:close()
  local off = source:match("public func SetTppOverride%(active: Bool%) %-> Bool {%s*if !active {(.-)}")
  local revoke = off and off:find("UTPPSetPoseWriteTpp(false);", 1, true)
  local ended = off and off:find("UTPPThirdPersonEnded();", 1, true)
  assert(revoke and ended and revoke < ended, "end of third person: revoke the permission, then end the own size and figure")
end
Game.UTPPSetPoseWriteTpp = function() error("native unavailable") end
assert(not M.PoseWriteTpp(true), "missing native fails closed")
print("strict TPP camera targeted stub PASS")
