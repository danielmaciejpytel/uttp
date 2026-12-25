-- Isolated CET v2 state/acknowledgement regression tests (Lua 5.1).
local passed, failed = 0, 0
local function check(name, value)
  if value then passed = passed + 1; print("[PASS] utpp_motion: " .. name)
  else failed = failed + 1; print("[FAIL] utpp_motion: " .. name) end
end
local function fresh()
  local v = dofile(UTPP_MOTION_PATH)
  v.sink = function() end
  return v
end
local function mock()
  local t = { enabled = false, calls = {}, mode = "ok", aim = {}, slide = {}, orient = {}, guards = {}, lean = {}, leanHead = {}, leanParams = {}, trim = {}, shoulder = {}, 
    stride = {}, firm = {}, turnExit = {}, yawLock = {}, turnPin = {}, walk = {}, minWalk = {}, pace = {}, stick = {}, motionStick = {}, barrel = {}, camCalls = {}, camOn = false }
  -- utpp_camera stand-in: SetAimPoint drives CM.AIM_POINT.enabled (t.camOn)
  local cam = { SetAimPoint = function(on)
    t.camCalls[#t.camCalls + 1] = on
    if t.camError then error("camera failure") end
    t.camOn = on == true
    return t.camOn
  end }
  local glue = {}
  function glue:IsEnabled() return t.enabled end
  function glue:SetPistolOneHand(on) t.pistol = on end
  function glue:SetPistolAuto(on)
    t.autoCalls = (t.autoCalls or 0) + 1
    if t.autoError then error("auto failure") end
    if t.autoReject then return false end
    t.auto = on
  end
  function glue:SetEnabled(on)
    t.calls[#t.calls + 1] = on
    if t.mode == "error" then error("glue failure") end
    if t.mode == "false" then return false end
    t.enabled = on
  end
  t.api = {
    glue = function() if t.glueMissing then return nil end; return glue end,
    havePlayer = function() return true end,
    setEnabledGlobal = function(on) t.global = (t.global or 0) + 1; return t.globalResult end,
    setAimGameUpper = function(on)
      t.aim[#t.aim + 1] = on
      if t.aimError then error("aim native failure") end
      return not t.aimReject
    end,
    setSlide = function(on)
      t.slide[#t.slide + 1] = on
      if t.slideError then error("slide native failure") end
      return not t.slideReject
    end,
    setLean = function(on)
      t.lean[#t.lean + 1] = on
      if t.leanError then error("lean native failure") end
      return not t.leanReject
    end,
    setLeanHead = function(on)
      t.leanHead[#t.leanHead + 1] = on
      return not t.leanHeadReject
    end,
    setLeanParams = function(scale, headScale)
      t.leanParams[#t.leanParams + 1] = { scale, headScale }
      return not t.leanParamsReject
    end,
    setSelectionGuards = function(on)
      t.guards[#t.guards + 1] = on
      if t.guardsError then error("selectionGuards native failure") end
      return not t.guardsReject
    end,
    setOrientWarp = function(on)
      t.orient[#t.orient + 1] = on
      if t.orientError then error("orientWarp native failure") end
      return not t.orientReject
    end,
    setShoulderNarrow = function(cm)
      t.shoulder[#t.shoulder + 1] = cm
      if t.shoulderError then error("shoulder narrow native failure") end
      return not t.shoulderReject
    end,
    setOwnProportions = function(on) t.own = t.own or {}; t.own[#t.own + 1] = on return true end,
    setBodyGirth = function() return true end,
    setBodyHeight = function() return true end,
    setBodyFigure = function() return true end,
    setPelvisYawTrim = function(deg)
      t.trim[#t.trim + 1] = deg
      if t.trimError then error("pelvis trim native failure") end
      return not t.trimReject
    end,
    setStrideWarp = function(on)
      t.stride[#t.stride + 1] = on
      if t.strideError then error("stride warp native failure") end
      return not t.strideReject
    end,
    setTravJumpStartGround = function(on)
      t.travJump = t.travJump or {}
      t.travJump[#t.travJump + 1] = on
      return true
    end,
    setTravRejectedFallback = function(on)
      t.travFallback = t.travFallback or {}
      t.travFallback[#t.travFallback + 1] = on
      return true
    end,
    setTravFinishClip = function(on)
      t.travFinish = t.travFinish or {}
      t.travFinish[#t.travFinish + 1] = on
      return true
    end,
    setTravObstacleContact = function(on)
      t.travContact = t.travContact or {}
      t.travContact[#t.travContact + 1] = on
      return true
    end,
    setTravTrueDepthVault = function(on)
      t.travTrueDepth = t.travTrueDepth or {}
      t.travTrueDepth[#t.travTrueDepth + 1] = on
      return true
    end,
    setTravDropVaultFinish = function(on)
      t.travDropFinish = t.travDropFinish or {}
      t.travDropFinish[#t.travDropFinish + 1] = on
      return true
    end,
    setTravNoClipVault = function(on)
      t.travNoClip = t.travNoClip or {}
      t.travNoClip[#t.travNoClip + 1] = on
      return true
    end,
    setTravHoodSlide = function(on)
      t.travHood = t.travHood or {}
      t.travHood[#t.travHood + 1] = on
      return true
    end,
    setTravObstacleReach = function(on)
      t.travReach = t.travReach or {}
      t.travReach[#t.travReach + 1] = on
      return not t.travScriptReject
    end,
    setTravDropVault = function(on)
      t.travDrop = t.travDrop or {}
      t.travDrop[#t.travDrop + 1] = on
      return not t.travScriptReject
    end,
    setSteadyAirPicks = function(on)
      t.steadyAir = t.steadyAir or {}
      t.steadyAir[#t.steadyAir + 1] = on
      return true
    end,
    setUprightPosture = function(on)
      t.upright = t.upright or {}
      t.upright[#t.upright + 1] = on
      return true
    end,
    setNaturalStance = function(on)
      t.naturalStance = t.naturalStance or {}
      t.naturalStance[#t.naturalStance + 1] = on
      return true
    end,
    setKeepStanceOnDraw = function(on)
      t.keepStance = t.keepStance or {}
      t.keepStance[#t.keepStance + 1] = on
      return true
    end,
    setFastTurnExit = function(on)
      t.turnExit[#t.turnExit + 1] = on
      return not t.turnExitReject
    end,
    setFirmFeet = function(on)
      t.firm[#t.firm + 1] = on
      return not t.firmReject
    end,
    setFootYawLock = function(on)
      t.yawLock[#t.yawLock + 1] = on
      return not t.yawLockReject
    end,
    setTurnFootPin = function(on)
      t.turnPin[#t.turnPin + 1] = on
      return true
    end,
    setWalkSpeed = function(ms)
      t.walk[#t.walk + 1] = ms
      if t.walkError then error("walk speed native failure") end
      return not t.walkReject
    end,
    setMinAnalogWalk = function(ms)
      t.minWalk[#t.minWalk + 1] = ms
      if t.minWalkError then error("minimum walk speed native failure") end
      return not t.minWalkReject
    end,
    setDefaultPace = function(mode)
      t.pace[#t.pace + 1] = mode
      if t.paceError then error("default pace native failure") end
      return not t.paceReject
    end,
    setStickSpeed = function(mode)
      t.stick[#t.stick + 1] = mode
      if t.stickError then error("stick speed script failure") end
      return not t.stickReject
    end,
    setMotionStickSpeed = function(mode)
      t.motionStick[#t.motionStick + 1] = mode
      if t.motionStickError then error("stick speed native missing") end
      return true
    end,
    setBarrelLoop = function(on)
      t.barrel[#t.barrel + 1] = on
      if t.barrelError then error("barrel loop native missing") end
      return not t.barrelReject
    end,
    cameraModule = function() if t.camMissing then return nil end; return cam end,
    setWeaponPoseOverride = function(record, ready, aim)
      t.overrideCalls = (t.overrideCalls or 0) + 1
      if t.overrideError then error("override failure") end
      if t.overrideNil then return nil end
      if t.overrideReject then return false end
      t.lastOverride = {record, ready, aim}
      return true
    end,
  }
  return t
end

do
  local v, t = fresh(), mock()
  check("default OFF does not touch native or glue", v.Sync(t.api) == "off" and #t.calls == 0 and t.global == nil)
  v.SetEnabled(true)
  check("enable through Glue", v.Sync(t.api) == "enabled" and v.rt.applied == true and t.enabled)
  check("already enabled never calls setter again", v.Sync(t.api) == "same" and #t.calls == 1)
  v.SetEnabled(false)
  check("disable through Glue", v.Sync(t.api) == "disabled" and v.rt.applied == false and not t.enabled)
end
do
  local v, t = fresh(), mock()
  t.mode = "false"
  v.SetEnabled(true)
  check("explicit false SetEnabled keeps enabled unacknowledged", v.Sync(t.api) == "enable-failed" and v.rt.applied ~= true)
  t.mode = "error"
  check("thrown SetEnabled keeps enabled unacknowledged", v.Sync(t.api) == "enable-failed" and v.rt.applied ~= true)
  t.mode = "ok"
  check("failed enable retries and recovers", v.Sync(t.api) == "enabled" and v.rt.applied == true)
  t.mode = "false"
  v.SetEnabled(false)
  t.globalResult = false
  check("failed disable retains last enabled acknowledgement", v.Sync(t.api) == "disable-failed" and v.rt.applied == true)
  t.mode = "ok"
  check("failed disable retries and recovers", v.Sync(t.api) == "disabled" and v.rt.applied == false)
end
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  t.glueMissing = true
  t.globalResult = false
  check("native-only REDscript false does not claim full Glue ownership", v.Sync(t.api) == "noglue" and v.rt.applied ~= true)
  t.globalResult = true
  check("confirmed global fallback is native-only, not Glue acknowledged",
    v.Sync(t.api) == "enabled-global" and v.rt.applied ~= true and v.rt.nativeOnly == true)
  t.glueMissing = false
  check("fresh Glue after native-only fallback reenables with inputs", v.Sync(t.api) == "enabled" and t.enabled)
  t.enabled = false
  check("fresh game session re-enables Glue", v.Sync(t.api) == "enabled" and t.enabled)
end
do
  local v, t = fresh(), mock()
  local aimLog = {}
  v.sink = function(line) aimLog[#aimLog + 1] = line end
  check("aim default false and no native call while motion never enabled", v.want.aimGameUpper == false and
    v.SetAimGameUpper(false, t.api) == false and #t.aim == 0)
  v.SetEnabled(true)
  check("saved aim false reaches native when motion starts", v.Sync(t.api) == "enabled" and
    #t.aim == 1 and t.aim[1] == false and v.rt.aimApplied == false)
  check("accepted aim choice is logged", table.concat(aimLog, "|"):find("mm.aimGameUpper %-> false %(native call accepted%)") ~= nil)
  t.aimReject = true
  v.SetAimGameUpper(true, t.api)
  check("aim native false rejection preserves unacknowledged true", #t.aim == 2 and v.rt.aimApplied == false)
  check("rejected aim choice is not logged as accepted", not table.concat(aimLog, "|"):find("mm.aimGameUpper %-> true %(native call accepted%)"))
  t.aimReject = false
  v.Sync(t.api)
  check("aim native false rejection retried", #t.aim == 3 and t.aim[3] == true and v.rt.aimApplied == true)
  t.aimError = true
  v.SetAimGameUpper(false, t.api)
  check("aim thrown error not acknowledged", #t.aim == 4 and v.rt.aimApplied == true)
  t.aimError = false
  v.Sync(t.api)
  check("aim thrown error retried", #t.aim == 5 and v.rt.aimApplied == false)
  v.SetAimGameUpper(true, t.api)
  check("aim reset true restores native", v.rt.aimApplied == true and t.aim[#t.aim] == true)
end
do
  local v = fresh()
  local defs = {}
  v.RegisterSettings({ RegisterSection = function() end,
    Register = function(d) defs[d.key] = d end })
  check("registered mm.motionDriver on, aimGameUpper off defaults (user defaults 2026-10-20)", defs["mm.motionDriver"].default == true
    and defs["mm.aimGameUpper"].default == false)
  check("registered mm.slide on by default", defs["mm.slide"] ~= nil and defs["mm.slide"].default == true)
  local pt = defs["mm.pelvisYawTrim"]
  check("registered mm.pelvisYawTrim: float -10..10 step 0.5, default 2, animation section, label <= 38 chars",
    pt ~= nil and pt.type == "float" and pt.default == 2 and pt.min == -10 and pt.max == 10 and pt.step == 0.5
    and pt.section == "animation" and #pt.label <= 38, pt and pt.label)
  local ws = defs["mm.walkToggleSpeed"]
  check("registered mm.walkToggleSpeed: float 0..3.5 step 0.1, default 1.9, animation section, label <= 38 chars, desc names the walk toggle",
    ws ~= nil and ws.type == "float" and ws.default == 1.9 and ws.min == 0 and ws.max == 3.5 and ws.step == 0.1
    and ws.section == "animation" and #ws.label <= 38 and type(ws.desc) == "string" and ws.desc:find("(G)", 1, true) ~= nil, ws and ws.label)
  local wd = defs["mm.walkByDefault"]
  check("registered mm.walkByDefault: bool, on by default, animation section, label <= 38 chars, desc names the sprint key and the gamepad",
    wd ~= nil and wd.type == "bool" and wd.default == true and wd.section == "animation" and #wd.label <= 38
    and wd.desc:find("sprint key", 1, true) ~= nil and wd.desc:find("gamepad", 1, true) ~= nil, wd and wd.label)
  local mw = defs["mm.minAnalogWalkSpeed"]
  check("registered mm.minAnalogWalkSpeed: float 0..1.6 step 0.01, default 0.82, animation section, label <= 38 chars",
    mw ~= nil and mw.type == "float" and mw.default == 0.82 and mw.min == 0 and mw.max == 1.6 and mw.step == 0.01
    and mw.section == "animation" and #mw.label <= 38 and type(mw.desc) == "string", mw and mw.label)
  local ss = defs["mm.stickSpeed"]
  check("registered mm.stickSpeed: choice fixed / analog, default fixed, animation section, label <= 38 chars",
    ss ~= nil and ss.type == "choice" and ss.default == "fixed" and type(ss.choices) == "table" and #ss.choices == 2
    and ss.choices[1][1] == "fixed" and ss.choices[2][1] == "analog" and ss.section == "animation" and #ss.label <= 38
    and type(ss.desc) == "string", ss and ss.label)
  check("no body yaw offset option is registered (removed)",
    defs["mm.bodyYawOffset"] == nil and defs["mm.bodyYawOffsetFemale"] == nil and defs["mm.bodyYawOffsetMale"] == nil)
  check("the renamed keys mm.walkSpeed / mm.minWalkSpeed are no longer registered",
    defs["mm.walkSpeed"] == nil and defs["mm.minWalkSpeed"] == nil)
  local sw = defs["mm.strideWarp"]
  check("registered mm.strideWarp: bool, on by default, animation section, label 'Stride matching'",
    sw ~= nil and sw.type == "bool" and sw.default == true and sw.section == "animation" and sw.label == "Stride matching"
    and type(sw.desc) == "string" and sw.desc:find("slide less", 1, true) ~= nil)
  local fx = defs["mm.fastTurnExit"]
  check("registered mm.fastTurnExit: bool, on by default, animation section, label 'Quick straighten after turns'",
    fx ~= nil and fx.type == "bool" and fx.default == true and fx.section == "animation" and fx.label == "Quick straighten after turns"
    and type(fx.desc) == "string" and fx.desc:find("runs straight", 1, true) ~= nil)
  local ff = defs["mm.firmFeet"]
  check("registered mm.firmFeet: bool, on by default, animation section, label 'Firm feet in turns and stops'",
    ff ~= nil and ff.type == "bool" and ff.default == true and ff.section == "animation"
    and ff.label == "Firm feet in turns and stops" and type(ff.desc) == "string" and ff.desc:find("slide less", 1, true) ~= nil)
  local yl = defs["mm.footYawLock"]
  check("registered mm.footYawLock: bool, on by default, animation section, label 'Planted feet keep their direction'",
    yl ~= nil and yl.type == "bool" and yl.default == true and yl.section == "animation"
    and yl.label == "Planted feet keep their direction" and type(yl.desc) == "string"
    and yl.desc:find("does not twist", 1, true) ~= nil)
  local st = defs["mm.stairSteps"]
  check("registered mm.stairSteps: bool, off by default, motion section, label 'Fit steps to stairs', native in M.OPTIONS",
    st ~= nil and st.type == "bool" and st.default == false and st.section == "motion" and st.label == "Fit steps to stairs"
    and type(st.desc) == "string" and st.desc:find("speed stays the same", 1, true) ~= nil and v.want.stairSteps == false
    and (function() for _, o in ipairs(v.OPTIONS) do if o.want == "stairSteps" then return o.native == "UTPPSetMMStairSteps" end end return false end)())
  local tp = defs["mm.turnFootPin"]
  check("registered mm.turnFootPin: bool, on by default, animation section, label 'Firm pivot foot in turns on the spot'",
    tp ~= nil and tp.type == "bool" and tp.default == true and tp.section == "animation"
    and tp.label == "Firm pivot foot in turns on the spot" and type(tp.desc) == "string"
    and tp.desc:find("stays fixed", 1, true) ~= nil)
  check("registered mm.orientWarp on by default, bool, animation section",
    defs["mm.orientWarp"] ~= nil and defs["mm.orientWarp"].default == true and defs["mm.orientWarp"].type == "bool"
    and defs["mm.orientWarp"].section == "animation")
  check("registered mm.selectionGuards on by default, bool, motion section",
    defs["mm.selectionGuards"] ~= nil and defs["mm.selectionGuards"].default == true and defs["mm.selectionGuards"].type == "bool"
    and defs["mm.selectionGuards"].section == "motion")
  check("registered mm.lean on by default, bool, motion section",
    defs["mm.lean"] ~= nil and defs["mm.lean"].default == true and defs["mm.lean"].type == "bool"
    and defs["mm.lean"].section == "motion")
  check("registered mm.leanHead on by default, bool",
    defs["mm.leanHead"] ~= nil and defs["mm.leanHead"].default == true and defs["mm.leanHead"].type == "bool")
  check("registered mm.leanScale float 0.2 in 0..1 (the lean layer is at full strength at 1)",
    defs["mm.leanScale"] ~= nil and defs["mm.leanScale"].type == "float" and defs["mm.leanScale"].default == 0.2
    and defs["mm.leanScale"].min == 0 and defs["mm.leanScale"].max == 1)
  check("registered mm.leanHeadScale float 0.2 in 0..1 step 0.05, motion section",
    defs["mm.leanHeadScale"] ~= nil and defs["mm.leanHeadScale"].type == "float" and defs["mm.leanHeadScale"].default == 0.2
    and defs["mm.leanHeadScale"].min == 0 and defs["mm.leanHeadScale"].max == 1 and defs["mm.leanHeadScale"].step == 0.05
    and defs["mm.leanHeadScale"].section == "motion")
end
do
  local v, t = fresh(), mock()
  v.SetAimGameUpper(false, t.api)
  v.SetEnabled(true)
  check("session-A starts with aim false", v.Sync(t.api) == "enabled" and
    v.rt.aimApplied == false and #t.aim == 1 and t.aim[1] == false)
  -- Session B has a fresh disabled Glue and a native reset to its true default.
  t.enabled = false
  t.nativeAim = true
  t.api.setAimGameUpper = function(on)
    t.aim[#t.aim + 1] = on
    t.nativeAim = on
    return true
  end
  check("fresh session reapplies stored false after Glue activation",
    v.Sync(t.api) == "enabled" and #t.aim == 2 and t.aim[2] == false
    and t.nativeAim == false and v.rt.aimApplied == false)
  check("steady fresh session does not resend aim false",
    v.Sync(t.api) == "same" and #t.aim == 2)
end

-- mm.pelvisYawTrim (2026-10-30): DLL default 2 (= the setting); the cache starts unknown, so the first enable sends the wanted value
-- once, then only a change; clamped to -10..10, NaN -> 0
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("pelvisYawTrim default 2: enabling motion sends it once", v.Sync(t.api) == "enabled" and #t.trim == 1 and t.trim[1] == 2
    and v.rt.pelvisYawTrimApplied == 2)
  check("pelvisYawTrim default: steady sync makes no call", v.Sync(t.api) == "same" and #t.trim == 1)
  v.SetPelvisYawTrim(5, t.api)
  check("pelvisYawTrim 5 is sent once", #t.trim == 2 and t.trim[2] == 5 and v.rt.pelvisYawTrimApplied == 5)
  check("steady pelvisYawTrim is not resent", v.Sync(t.api) == "same" and #t.trim == 2)
  v.SetPelvisYawTrim(25, t.api)
  check("pelvisYawTrim clamped to 10", #t.trim == 3 and t.trim[3] == 10)
  v.SetPelvisYawTrim(0 / 0, t.api)
  check("pelvisYawTrim NaN -> 0 (sent)", #t.trim == 4 and t.trim[4] == 0 and v.want.pelvisYawTrim == 0)
  t.trimReject = true
  v.SetPelvisYawTrim(-3, t.api)
  check("rejected pelvisYawTrim is never acknowledged", v.rt.pelvisYawTrimApplied == 0 and #t.trim == 5)
  t.trimReject = false
  v.Sync(t.api)
  check("rejected pelvisYawTrim retries", v.rt.pelvisYawTrimApplied == -3 and #t.trim == 6 and t.trim[6] == -3)
end
do
  local v, t = fresh(), mock()
  v.SetPelvisYawTrim(4.5, t.api)
  check("pelvisYawTrim while motion is off makes no native call", #t.trim == 0 and v.want.pelvisYawTrim == 4.5)
  v.SetEnabled(true)
  check("pelvisYawTrim is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.trim == 1 and t.trim[1] == 4.5)
end

-- mm.feminineFigure: on by default like the DLL -> no native call until it is switched off; a rejected call is retried
do
  local v, calls, reject = fresh(), {}, false
  local api = { setFeminineFigure = function(on) calls[#calls + 1] = on; return not reject end }
  v.want.enabled = true
  check("feminineFigure default on: no native call", v.ApplyFeminineFigure(api) == true and #calls == 0 and v.want.feminineFigure == true)
  check("feminineFigure off is sent once", v.SetFeminineFigure(false, api) == false and #calls == 1 and calls[1] == false
    and v.rt.feminineFigureApplied == false and v.ApplyFeminineFigure(api) == true and #calls == 1)
  reject = true
  v.SetFeminineFigure(true, api)
  check("a rejected feminineFigure call is not acknowledged and is retried", v.rt.feminineFigureApplied == false and #calls == 2
    and v.ApplyFeminineFigure(api) == false and #calls == 3)
  reject = false
  check("feminineFigure on again is acknowledged", v.ApplyFeminineFigure(api) == true and calls[#calls] == true and v.rt.feminineFigureApplied == true)
  v.want.enabled = false
  v.SetFeminineFigure(false, api)
  local n = #calls
  check("feminineFigure while motion is off makes no native call", #calls == n and v.want.feminineFigure == false)
end

-- mm.shoulderNarrow (2026-11-02, console per side since 2026-11-09): DLL default 2.5 cm -> no native call until the value
-- differs; clamped to 0..5 (2026-11-09: was 0..4), NaN -> 2.5
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("shoulderNarrow default 2.5: enabling motion makes no call", v.Sync(t.api) == "enabled" and #t.shoulder == 0)
  check("shoulderNarrow default 2.5: steady sync makes no call", v.Sync(t.api) == "same" and #t.shoulder == 0)
  v.SetShoulderNarrow(3, t.api)
  check("shoulderNarrow 3 is sent once", #t.shoulder == 1 and t.shoulder[1] == 3 and v.rt.shoulderNarrowApplied == 3)
  check("steady shoulderNarrow is not resent", v.Sync(t.api) == "same" and #t.shoulder == 1)
  v.SetShoulderNarrow(9, t.api)
  check("shoulderNarrow clamped to 5", #t.shoulder == 2 and t.shoulder[2] == 5)
  v.SetShoulderNarrow(-1, t.api)
  check("shoulderNarrow clamped to 0 (off)", #t.shoulder == 3 and t.shoulder[3] == 0)
  v.SetShoulderNarrow(0 / 0, t.api)
  check("shoulderNarrow NaN -> 2.5 (back to the DLL default, sent)", #t.shoulder == 4 and t.shoulder[4] == 2.5 and v.want.shoulderNarrow == 2.5)
  t.shoulderReject = true
  v.SetShoulderNarrow(2, t.api)
  check("rejected shoulderNarrow is never acknowledged", v.rt.shoulderNarrowApplied == 2.5 and #t.shoulder == 5)
  t.shoulderReject = false
  v.Sync(t.api)
  check("rejected shoulderNarrow retries", v.rt.shoulderNarrowApplied == 2 and #t.shoulder == 6 and t.shoulder[6] == 2)
end
do
  local v, t = fresh(), mock()
  v.SetShoulderNarrow(1.5, t.api)
  check("shoulderNarrow while motion is off makes no native call", #t.shoulder == 0 and v.want.shoulderNarrow == 1.5)
  v.SetEnabled(true)
  check("shoulderNarrow is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.shoulder == 1 and t.shoulder[1] == 1.5)
end

-- body.shoulderWidthFemale: cm against her own shoulders, both together, -3..5 step 0.5, default 0; the older narrowing follows it:
-- narrowing per side = 2.5 - width / 2 (0 -> 2.5 = the DLL default: no native call, the pose stays byte-identical)
do
  local v = fresh()
  local f = v.ShoulderNarrowFromWidth
  check("shoulderWidth map: 0 -> 2.5, -5 -> 5, +5 -> 0, 1 -> 2, -1.5 -> 3.25, 0.5 -> 2.25",
    f(0) == 2.5 and f(-5) == 5 and f(5) == 0 and f(1) == 2 and f(-1.5) == 3.25 and f(0.5) == 2.25)
  check("shoulderWidth map: every 0.5 step of -5..5 lands on the 0.25 cm per side grid, inside 0..5", (function()
    for i = -10, 10 do
      local n = f(i * 0.5)
      if n ~= 2.5 - i * 0.25 or n < 0 or n > 5 then return false end
    end
    return true
  end)())
  check("shoulderWidth map: out of range clamped (99 -> 0, -99 -> 5)", f(99) == 0 and f(-99) == 5)
  check("shoulderWidth map: NaN / nil / text -> 2.5 (the default look)", f(0 / 0) == 2.5 and f(nil) == 2.5 and f("abc") == 2.5)
  check("shoulderWidth map: a float step away from 0 (+-1e-7, -0) -> exactly 2.5", f(1e-7) == 2.5 and f(-1e-7) == 2.5 and f(-0.0) == 2.5)
end
do
  local v, t = fresh(), mock()
  local defs = {}
  v.RegisterSettings({ RegisterSection = function() end, Register = function(d) defs[d.key] = d end })
  local figure = {}
  t.api.setBodyFigure = function(...) figure[#figure + 1] = table.concat({ ... }, " ") return true end
  local sw = defs["body.shoulderWidthFemale"]
  check("registered body.shoulderWidthFemale: float -3..5 step 0.5, default 0, animation section, label 'Female V: shoulder width (cm)'",
    sw ~= nil and sw.type == "float" and sw.default == 0 and sw.min == -3 and sw.max == 5 and sw.step == 0.5
    and sw.section == "animation" and sw.label == "Female V: shoulder width (cm)" and #sw.label <= 38 and type(sw.apply) == "function")
  check("shoulderWidth description: says what 0 is, ASCII only",
    type(sw.desc) == "string" and sw.desc:find("0 = her own shoulders", 1, true) ~= nil
    and not sw.desc:find("[\128-\255]") and not sw.label:find("[\128-\255]"))
  check("the replaced keys mm.shoulderWidth and mm.shoulderNarrow are no longer registered",
    defs["mm.shoulderWidth"] == nil and defs["mm.shoulderNarrow"] == nil)
  v.api = t.api
  sw.apply(sw.default) -- the core applies the shipped default
  v.SetEnabled(true)
  check("shoulderWidth default 0: motion on makes no shoulder call (DLL default kept, pose byte-identical)",
    v.Sync(t.api) == "enabled" and #t.shoulder == 0 and v.want.shoulderNarrow == 2.5)
  check("the figure is sent once at the start, also at its default", #figure == 1 and figure[1] == "0 0 0 0", table.concat(figure, "; "))
  figure = {}
  sw.apply(-3)
  check("shoulderWidth -3 sends the figure once and 4 cm per side", #t.shoulder == 1 and t.shoulder[1] == 4 and #figure == 1 and figure[1] == "-3 0 0 0")
  sw.apply(5)
  check("shoulderWidth +5 sends the figure once and 0 (no narrowing)", #t.shoulder == 2 and t.shoulder[2] == 0 and #figure == 2 and figure[2] == "5 0 0 0")
  sw.apply(0)
  check("shoulderWidth back to 0 sends exactly 2.5 (the DLL default)", #t.shoulder == 3 and t.shoulder[3] == 2.5 and #figure == 3 and figure[3] == "0 0 0 0")
  check("steady shoulderWidth is not resent", v.Sync(t.api) == "same" and #t.shoulder == 3 and #figure == 3)
end

-- migration (utpp_core MIGRATED_KEYS): a stored mm.shoulderNarrow becomes body.shoulderWidthFemale = 5 - 2 * narrow, never below 0,
-- the old key is dropped from the file; a stored new key wins
do
  local tmp = UTPP_MOTION_PATH .. ".shoulder-migration-test.tmp"
  local function run(lines)
    local v, t, core = fresh(), mock(), dofile(UTPP_CORE_PATH)
    core.sink = function() end
    core.SETTINGS_FILE = tmp
    local fh = assert(io.open(tmp, "w"))
    -- a file of the current reset level (a file without that line is not read: it is reset to the defaults)
    fh:write("# test\n" .. core.SETTINGS_RESET_KEY .. "=" .. core.SETTINGS_RESET .. "\n")
    for _, l in ipairs(lines) do fh:write(l .. "\n") end
    fh:close()
    core.Load(tmp)
    v.api = t.api
    v.RegisterSettings(core)
    v.SetEnabled(true); v.Sync(t.api)
    core.Save(tmp)
    local fh2 = assert(io.open(tmp, "r"))
    local text = fh2:read("*a")
    fh2:close()
    os.remove(tmp)
    return core.Get("body.shoulderWidthFemale"), t, text
  end
  local w, t, text = run({ "mm.shoulderNarrow=2" })
  check("migration 2.0 cm per side -> width 1, 2.0 sent, file has width=1 and no old key",
    w == 1 and #t.shoulder == 1 and t.shoulder[1] == 2 and text:find("\nbody.shoulderWidthFemale=1\n", 1, true) ~= nil
    and text:find("shoulderNarrow", 1, true) == nil)
  w, t = run({ "mm.shoulderNarrow=4" })
  check("migration 4 (narrower) -> width 0, no shoulder call", w == 0 and #t.shoulder == 0)
  w, t = run({ "mm.shoulderNarrow=0" })
  check("migration 0 (off) -> width 5 (0 sent)", w == 5 and #t.shoulder == 1 and t.shoulder[1] == 0)
  w, t = run({ "mm.shoulderNarrow=2.5" })
  check("migration 2.5 (old default) -> width 0, no shoulder call", w == 0 and #t.shoulder == 0)
  w, t = run({ "mm.shoulderNarrow=2.25" })
  check("migration 2.25 -> width 0.5 (2.25 sent)", w == 0.5 and #t.shoulder == 1 and t.shoulder[1] == 2.25)
  w, t = run({ "mm.shoulderNarrow=3", "body.shoulderWidthFemale=2" })
  check("both keys stored: the new key wins (2 -> 1.5 cm per side)", w == 2 and #t.shoulder == 1 and t.shoulder[1] == 1.5)
  w, t = run({ "body.shoulderWidthFemale=-1", "mm.shoulderNarrow=0" })
  check("both keys stored, old key last: the new key still wins", w == -1 and #t.shoulder == 1 and t.shoulder[1] == 3)
  w, t, text = run({ "mm.shoulderNarrow=abc" })
  check("migration of an invalid value: default 0, no call, old key dropped", w == 0 and #t.shoulder == 0
    and text:find("shoulderNarrow", 1, true) == nil)
  w, t = run({ "mm.shoulderNarrow=10" })
  check("migration out of range (10 -> -15) -> width 0, no call", w == 0 and #t.shoulder == 0)
  w, t = run({})
  check("no stored value: width 0, no call", w == 0 and #t.shoulder == 0)
end

-- migration (utpp_core MIGRATED_KEYS): mm.walkSpeed -> mm.walkToggleSpeed and mm.minWalkSpeed -> mm.minAnalogWalkSpeed keep
-- the stored value, the old keys are dropped from the file; a stored new key wins
do
  local tmp = UTPP_MOTION_PATH .. ".walk-rename-migration-test.tmp"
  local function run(lines)
    local v, t, core = fresh(), mock(), dofile(UTPP_CORE_PATH)
    core.sink = function() end
    core.SETTINGS_FILE = tmp
    local fh = assert(io.open(tmp, "w"))
    fh:write("# test\n" .. core.SETTINGS_RESET_KEY .. "=" .. core.SETTINGS_RESET .. "\n"
      .. core.DEFAULTS_REVISION_KEY .. "=" .. core.DEFAULTS_REVISION .. "\n")
    for _, l in ipairs(lines) do fh:write(l .. "\n") end
    fh:close()
    core.Load(tmp)
    v.api = t.api
    v.RegisterSettings(core)
    v.SetEnabled(true); v.Sync(t.api)
    core.Save(tmp)
    local fh2 = assert(io.open(tmp, "r"))
    local text = fh2:read("*a")
    fh2:close()
    os.remove(tmp)
    return core, t, text
  end
  local core, t, text = run({ "mm.walkSpeed=2.3", "mm.minWalkSpeed=0.5" })
  check("rename migration: old keys -> walkToggleSpeed 2.3 / minAnalogWalkSpeed 0.5, both sent, old keys gone from the file",
    core.Get("mm.walkToggleSpeed") == 2.3 and core.Get("mm.minAnalogWalkSpeed") == 0.5
    and t.walk[#t.walk] == 2.3 and t.minWalk[#t.minWalk] == 0.5
    and text:find("\nmm.walkToggleSpeed=2.3\n", 1, true) ~= nil and text:find("\nmm.minAnalogWalkSpeed=0.5\n", 1, true) ~= nil
    and text:find("mm.walkSpeed", 1, true) == nil and text:find("mm.minWalkSpeed", 1, true) == nil, text)
  core, t, text = run({ "mm.walkSpeed=2.3", "mm.walkToggleSpeed=1.5", "mm.minAnalogWalkSpeed=0.6", "mm.minWalkSpeed=0.4" })
  check("rename migration: a stored new key wins whatever the line order, old keys dropped",
    core.Get("mm.walkToggleSpeed") == 1.5 and core.Get("mm.minAnalogWalkSpeed") == 0.6
    and text:find("mm.walkSpeed", 1, true) == nil and text:find("mm.minWalkSpeed", 1, true) == nil, text)
  core, t, text = run({ "mm.walkSpeed=abc" })
  check("rename migration: an invalid old value is dropped, the new key keeps its default 1.9",
    core.Get("mm.walkToggleSpeed") == 1.9 and text:find("mm.walkSpeed", 1, true) == nil, text)
  core, t = run({})
  check("rename migration: no stored value -> defaults 1.9 / 0.82",
    core.Get("mm.walkToggleSpeed") == 1.9 and core.Get("mm.minAnalogWalkSpeed") == 0.82)
end

-- mm.walkToggleSpeed (2026-10-31): DLL default 1.9 since 2026-11-22 (= the setting; 0 = off); the cache starts unknown, so the first enable sends the
-- wanted value once, then only a change; clamped to 0..3.5, NaN -> 0
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("walkSpeed default (DLL 1.9): enabling motion sends it once", v.Sync(t.api) == "enabled" and #t.walk == 1
    and t.walk[1] == 1.9 and v.rt.walkSpeedApplied == 1.9)
  check("walkSpeed default: steady sync makes no call", v.Sync(t.api) == "same" and #t.walk == 1)
  v.SetWalkSpeed(2.0, t.api)
  check("walkSpeed 2.0 is sent once", #t.walk == 2 and t.walk[2] == 2.0 and v.rt.walkSpeedApplied == 2.0)
  check("steady walkSpeed is not resent", v.Sync(t.api) == "same" and #t.walk == 2)
  v.SetWalkSpeed(9, t.api)
  check("walkSpeed clamped to 3.5", #t.walk == 3 and t.walk[3] == 3.5)
  v.SetWalkSpeed(-1, t.api)
  check("walkSpeed below 0 -> 0 (off, sent)", #t.walk == 4 and t.walk[4] == 0 and v.want.walkSpeed == 0)
  v.SetWalkSpeed(0 / 0, t.api)
  check("walkSpeed NaN -> 0, already applied, not resent", #t.walk == 4 and v.want.walkSpeed == 0)
  t.walkReject = true
  v.SetWalkSpeed(1.5, t.api)
  check("rejected walkSpeed is never acknowledged", v.rt.walkSpeedApplied == 0 and #t.walk == 5)
  t.walkReject = false
  v.Sync(t.api)
  check("rejected walkSpeed retries", v.rt.walkSpeedApplied == 1.5 and #t.walk == 6 and t.walk[6] == 1.5)
  t.walkError = true
  v.SetWalkSpeed(2.5, t.api)
  check("thrown walkSpeed native is never acknowledged", v.rt.walkSpeedApplied == 1.5 and v.rt.errors >= 1)
end
do
  local v, t = fresh(), mock()
  v.SetWalkSpeed(2.0, t.api)
  check("walkSpeed while motion is off makes no native call", #t.walk == 0 and v.want.walkSpeed == 2.0)
  v.SetEnabled(true)
  check("walkSpeed is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.walk == 1 and t.walk[1] == 2.0)
  -- a fresh game session does not reset the DLL value (process lifetime), so a new glue session resends nothing
  t.enabled = false
  check("walkSpeed is not resent for a fresh glue session", v.Sync(t.api) == "enabled" and #t.walk == 1)
end

-- mm.minAnalogWalkSpeed (2026-10-31): DLL default 0.82 (= the setting; 0 = off); the cache starts unknown, so the first enable sends the
-- wanted value once, then only a change; clamped to 0..1.6, NaN -> 0
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("minAnalogWalk default (DLL 0.82): enabling motion sends it once", v.Sync(t.api) == "enabled" and #t.minWalk == 1
    and t.minWalk[1] == 0.82)
  v.SetMinAnalogWalk(0.82, t.api)
  check("minAnalogWalk 0.82 again is not resent", #t.minWalk == 1 and t.minWalk[1] == 0.82 and v.rt.minAnalogWalkApplied == 0.82)
  check("steady minAnalogWalk is not resent", v.Sync(t.api) == "same" and #t.minWalk == 1)
  v.SetMinAnalogWalk(9, t.api)
  check("minAnalogWalk clamped to 1.6", #t.minWalk == 2 and t.minWalk[2] == 1.6)
  v.SetMinAnalogWalk(-1, t.api)
  check("minAnalogWalk below 0 -> 0 (off, sent)", #t.minWalk == 3 and t.minWalk[3] == 0 and v.want.minAnalogWalk == 0)
  v.SetMinAnalogWalk(0 / 0, t.api)
  check("minAnalogWalk NaN -> 0, already applied, not resent", #t.minWalk == 3 and v.want.minAnalogWalk == 0)
  t.minWalkReject = true
  v.SetMinAnalogWalk(1.0, t.api)
  check("rejected minAnalogWalk is never acknowledged", v.rt.minAnalogWalkApplied == 0 and #t.minWalk == 4)
  t.minWalkReject = false
  v.Sync(t.api)
  check("rejected minAnalogWalk retries", v.rt.minAnalogWalkApplied == 1.0 and #t.minWalk == 5 and t.minWalk[5] == 1.0)
  t.minWalkError = true
  v.SetMinAnalogWalk(0.5, t.api)
  check("thrown minAnalogWalk native is never acknowledged", v.rt.minAnalogWalkApplied == 1.0 and v.rt.errors >= 1)
end
do
  local v, t = fresh(), mock()
  v.SetMinAnalogWalk(0.82, t.api)
  check("minAnalogWalk while motion is off makes no native call", #t.minWalk == 0 and v.want.minAnalogWalk == 0.82)
  v.SetEnabled(true)
  check("minAnalogWalk is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.minWalk == 1 and t.minWalk[1] == 0.82)
end

-- mm.walkByDefault: sent once per session (it resets the key state and the base pace in the DLL), then only when the value changes
do
  local v, t = fresh(), mock()
  v.SetWalkByDefault(true, t.api)
  check("walkByDefault while motion is off makes no native call", #t.pace == 0 and v.want.walkByDefault == true)
  v.SetEnabled(true)
  check("walkByDefault is sent when motion comes on", v.Sync(t.api) == "enabled" and #t.pace == 1 and t.pace[1] == 1)
  check("steady walkByDefault is not resent", v.Sync(t.api) == "same" and #t.pace == 1)
  t.enabled = false
  check("walkByDefault is resent for a fresh glue session", v.Sync(t.api) == "enabled" and #t.pace == 2 and t.pace[2] == 1)
  v.SetWalkByDefault(false, t.api)
  check("walkByDefault off is sent as 0", #t.pace == 3 and t.pace[3] == 0 and v.rt.walkByDefaultApplied == false)
  t.paceReject = true
  v.SetWalkByDefault(true, t.api)
  check("rejected walkByDefault is never acknowledged", v.rt.walkByDefaultApplied == false and #t.pace == 4)
  t.paceReject = false
  v.Sync(t.api)
  check("rejected walkByDefault retries", v.rt.walkByDefaultApplied == true and #t.pace == 5 and t.pace[5] == 1)
  v.SetEnabled(false)
  v.Sync(t.api)
  check("motion off takes walkByDefault back once", #t.pace == 6 and t.pace[6] == 0)
  v.Sync(t.api)
  check("motion off: nothing more is sent", #t.pace == 6)
  v.SetEnabled(true)
  v.Sync(t.api)
  check("motion on again sends walkByDefault again", #t.pace == 7 and t.pace[7] == 1)
end

-- mm.stickSpeed: the mode is sent to the script system and the motion driver for every fresh session (the script starts in its own
-- mode, the DLL in its default), then only when the wanted mode changes; fixed = 1; a rejected call (no session yet) is retried,
-- a thrown one counted
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("stickSpeed before registration (fixed, the DLL default): enabling motion sends it once to the script and the motion driver",
    v.Sync(t.api) == "enabled" and #t.stick == 1 and t.stick[1] == 1 and #t.motionStick == 1 and t.motionStick[1] == 1
    and v.rt.stickSpeedApplied == "fixed")
  check("steady stickSpeed is not resent", v.Sync(t.api) == "same" and #t.stick == 1)
  v.SetStickSpeed("analog", t.api)
  check("stickSpeed analog is sent as 0", #t.stick == 2 and t.stick[2] == 0 and v.want.stickSpeed == "analog"
    and #t.motionStick == 2 and t.motionStick[2] == 0)
  t.enabled = false
  check("analog is resent for a fresh glue session (the script starts in its own mode)", v.Sync(t.api) == "enabled"
    and #t.stick == 3 and t.stick[3] == 0 and #t.motionStick == 3 and t.motionStick[3] == 0)
  v.SetStickSpeed("fixed", t.api)
  check("stickSpeed fixed is sent once as 1", #t.stick == 4 and t.stick[4] == 1 and v.rt.stickSpeedApplied == "fixed")
  t.enabled = false
  check("stickSpeed is resent for a fresh glue session", v.Sync(t.api) == "enabled" and #t.stick == 5 and t.stick[5] == 1)
  v.SetStickSpeed("analog", t.api)
  v.SetStickSpeed("bogus", t.api)
  check("unknown stickSpeed value -> fixed", #t.stick == 7 and t.stick[7] == 1 and v.want.stickSpeed == "fixed")
  t.stickReject = true
  v.SetStickSpeed("analog", t.api)
  local errors0 = v.rt.errors
  check("rejected stickSpeed is never acknowledged and not counted", v.rt.stickSpeedApplied == "fixed" and #t.stick == 8 and v.rt.errors == errors0)
  t.stickReject = false
  v.Sync(t.api)
  check("rejected stickSpeed retries", v.rt.stickSpeedApplied == "analog" and #t.stick == 9 and t.stick[9] == 0)
  t.stickError = true
  v.SetStickSpeed("fixed", t.api)
  check("thrown stickSpeed call is never acknowledged and is counted", v.rt.stickSpeedApplied == "analog" and v.rt.errors == errors0 + 1)
end
do
  local v, t = fresh(), mock()
  v.SetStickSpeed("fixed", t.api)
  check("stickSpeed while motion is off makes no call", #t.stick == 0 and v.want.stickSpeed == "fixed")
  v.SetEnabled(true)
  check("stickSpeed is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.stick == 1 and t.stick[1] == 1)
-- the motion driver gets the same mode right after the script accepted it (native UTPPSetMotionStickSpeedMode); a rejected script call
-- sends nothing to the driver; a missing native (older DLL) keeps the script mode acknowledged and is not counted as an error
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  v.Sync(t.api)
  check("the first sync sends fixed to the motion driver as 1 with the script", #t.motionStick == 1 and t.motionStick[1] == 1 and #t.stick == 1)
  v.SetStickSpeed("analog", t.api)
  check("stickSpeed analog goes to the motion driver as 0", #t.motionStick == 2 and t.motionStick[2] == 0)
  v.SetStickSpeed("fixed", t.api)
  check("stickSpeed fixed goes to the motion driver as 1 with the script", #t.motionStick == 3 and t.motionStick[3] == 1 and #t.stick == 3)
  t.stickReject = true
  v.SetStickSpeed("analog", t.api)
  check("a rejected script call sends nothing to the motion driver", #t.motionStick == 3 and v.rt.stickSpeedApplied == "fixed")
  t.stickReject = false
  t.motionStickError = true
  local errors0 = v.rt.errors
  v.Sync(t.api)
  check("a missing stick speed native keeps the script mode acknowledged, not counted",
    v.rt.stickSpeedApplied == "analog" and #t.motionStick == 4 and v.rt.errors == errors0)
end
end

-- mm.strideWarp (one of M.OPTIONS; DLL default off): the value goes to the DLL before the glue is enabled, then only on a change
do
  local v, t = fresh(), mock()
  v.SetOption("strideWarp", true, t.api)
  check("strideWarp while motion is off makes no native call", #t.stride == 0 and v.want.strideWarp == true)
  v.SetEnabled(true)
  check("strideWarp is sent when motion comes on",
    v.Sync(t.api) == "enabled" and #t.stride == 1 and t.stride[1] == true and #t.calls == 1 and v.rt.optionsApplied.strideWarp == true)
  check("steady strideWarp is not resent", v.Sync(t.api) == "same" and #t.stride == 1)
  v.SetOption("strideWarp", false, t.api)
  check("strideWarp switched off is sent once", #t.stride == 2 and t.stride[2] == false and v.rt.optionsApplied.strideWarp == false)
  t.strideReject = true
  v.SetOption("strideWarp", true, t.api)
  check("rejected strideWarp is never acknowledged", #t.stride == 3 and v.rt.optionsApplied.strideWarp == false)
  t.strideReject = false
  v.Sync(t.api)
  check("rejected strideWarp retries", #t.stride == 4 and t.stride[4] == true and v.rt.optionsApplied.strideWarp == true)
end

-- mm.fastTurnExit (one of M.OPTIONS; menu default on, DLL default off): on is sent once when motion comes on, then only on a change
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("fastTurnExit starts on and is sent when motion comes on",
    v.want.fastTurnExit == true and v.Sync(t.api) == "enabled" and #t.turnExit == 1 and t.turnExit[1] == true)
  v.SetOption("fastTurnExit", false, t.api)
  check("fastTurnExit switched off is sent once", #t.turnExit == 2 and t.turnExit[2] == false and v.Sync(t.api) == "same" and #t.turnExit == 2)
end

-- traversal.jumpStartGround / traversal.rejectedFallback (M.OPTIONS; DLL default on): on is sent once when motion comes on,
-- switching one off is sent once and does not resend the other
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("traversal route options start on and are sent when motion comes on",
    v.want.travJumpStartGround == true and v.want.travRejectedFallback == true and v.Sync(t.api) == "enabled"
    and #t.travJump == 1 and t.travJump[1] == true and #t.travFallback == 1 and t.travFallback[1] == true)
  v.SetOption("travJumpStartGround", false, t.api)
  check("traversal jump start switched off is sent once",
    #t.travJump == 2 and t.travJump[2] == false and #t.travFallback == 1 and v.Sync(t.api) == "same" and #t.travJump == 2)
  v.SetOption("travRejectedFallback", false, t.api)
  check("traversal rejected fallback switched off is sent once",
    #t.travFallback == 2 and t.travFallback[2] == false and v.Sync(t.api) == "same" and #t.travFallback == 2 and #t.travJump == 2)
  check("finishing traversal animations starts on and is sent when motion comes on",
    v.want.travFinishClip == true and #t.travFinish == 1 and t.travFinish[1] == true)
  v.SetOption("travFinishClip", false, t.api)
  check("finishing traversal animations switched off is sent once",
    #t.travFinish == 2 and t.travFinish[2] == false and v.Sync(t.api) == "same" and #t.travFinish == 2 and #t.travFallback == 2)
  check("obstacle contact starts on and is sent when motion comes on",
    v.want.travObstacleContact == true and #t.travContact == 1 and t.travContact[1] == true)
  v.SetOption("travObstacleContact", false, t.api)
  check("obstacle contact switched off is sent once",
    #t.travContact == 2 and t.travContact[2] == false and v.Sync(t.api) == "same" and #t.travContact == 2 and #t.travFinish == 2)
end

-- traversal.trueDepthVault / traversal.dropVaultFinish (M.OPTIONS, default on, DLL default on): sent when motion comes on, a
-- change is sent once and does not resend the other one
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("true depth vault and drop vault finish start on and are sent when motion comes on",
    v.want.travTrueDepthVault == true and v.want.travDropVaultFinish == true and v.Sync(t.api) == "enabled"
    and #t.travTrueDepth == 1 and t.travTrueDepth[1] == true and #t.travDropFinish == 1 and t.travDropFinish[1] == true)
  v.SetOption("travTrueDepthVault", false, t.api)
  check("true depth vault switched off is sent once",
    #t.travTrueDepth == 2 and t.travTrueDepth[2] == false and v.Sync(t.api) == "same" and #t.travTrueDepth == 2
    and #t.travDropFinish == 1)
  v.SetOption("travDropVaultFinish", false, t.api)
  check("drop vault finish switched off is sent once",
    #t.travDropFinish == 2 and t.travDropFinish[2] == false and v.Sync(t.api) == "same" and #t.travDropFinish == 2
    and #t.travTrueDepth == 2)
end

-- traversal.noClipVault (M.OPTIONS, default on, DLL default on): sent when motion comes on, a change is sent once and does not
-- resend the other traversal options
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("climb instead of passing through starts on and is sent when motion comes on",
    v.want.travNoClipVault == true and v.Sync(t.api) == "enabled" and #t.travNoClip == 1 and t.travNoClip[1] == true)
  v.SetOption("travNoClipVault", false, t.api)
  check("climb instead of passing through switched off is sent once",
    #t.travNoClip == 2 and t.travNoClip[2] == false and v.Sync(t.api) == "same" and #t.travNoClip == 2
    and #t.travTrueDepth == 1 and #t.travDropFinish == 1)
end

-- traversal.hoodSlide (M.OPTIONS, default on, DLL default on): sent when motion comes on, a change is sent once and does not
-- resend climb instead of passing through
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("hood slide by UTPP starts on and is sent when motion comes on",
    v.want.travHoodSlide == true and v.Sync(t.api) == "enabled" and #t.travHood == 1 and t.travHood[1] == true)
  v.SetOption("travHoodSlide", false, t.api)
  check("hood slide by UTPP switched off is sent once",
    #t.travHood == 2 and t.travHood[2] == false and v.Sync(t.api) == "same" and #t.travHood == 2 and #t.travNoClip == 1)
end

-- body.statureMale / body.statureFemale: one native call with both values, only when the pair changes. The DLL gets centimetres against the
-- game's height, the sliders count from 7.5 (female) and 10 cm (male) above it; motion off = the game's height
do
  local v, t = fresh(), mock()
  local sent = {}
  t.api.setBodyHeight = function(f, m) sent[#sent + 1] = { f, m } return true end
  local lines = {}
  v.sink = function(l) if string.find(l, "body height", 1, true) then lines[#lines + 1] = l end end
  v.SetEnabled(true)
  check("body height at 0 of the sliders: 7.5 / 10 cm above the game's height, sent once", v.Sync(t.api) == "enabled" and #sent == 1
    and sent[1][1] == 7.5 and sent[1][2] == 10 and v.Sync(t.api) == "same" and #sent == 1)
  check("the log line of the height names the reference and the sliders", string.find(lines[#lines] or "",
    "body height against the game's: female 7.5 cm, male 10 cm (sliders 0 / 0, native call accepted)", 1, true) ~= nil and #lines == 1)
  v.SetBodyHeight("male", 10, t.api)
  check("male height is sent with the female one unchanged", #sent == 2 and sent[2][1] == 7.5 and sent[2][2] == 20)
  v.SetBodyHeight("female", -10, t.api)
  check("female height keeps the male one", #sent == 3 and sent[3][1] == -2.5 and sent[3][2] == 20)
  check("a steady height is not sent again", v.Sync(t.api) == "same" and #sent == 3)
  -- the native tests run at the heights the sliders send (plugin/UTPP/tests/BodyHeightSliders.hpp)
  do
    local path, n = string.gsub(UTPP_MOTION_PATH, "cet[/\\]utpp_motion[/\\]init%.lua$", "tests/BodyHeightSliders.hpp")
    local file = assert(n == 1 and io.open(path, "rb"), path)
    local text = file:read("*a")
    file:close()
    local got = {}
    for x in string.gmatch(string.match(text, "kSentCm%[2%]%[3%] = (%b{})") or "", "%-?[%d.]+") do got[#got + 1] = tonumber((string.gsub(x, "%.$", ""))) end
    local want = {}
    for _, body in ipairs({ "female", "male" }) do
      for _, at in ipairs({ -10, 0, 10 }) do
        v.SetBodyHeight(body, at, t.api)
        want[#want + 1] = sent[#sent][body == "female" and 1 or 2]
      end
    end
    check("the native tests use the heights the sliders send: " .. table.concat(want, " "), table.concat(got, " ") == table.concat(want, " ") and #got == 6)
    v.SetBodyHeight("female", -10, t.api)
    for i = #sent, 4, -1 do sent[i] = nil end
  end
  v.SetEnabled(false)
  check("motion off sends the game's height", v.Sync(t.api) == "disabled" and #sent == 4 and sent[4][1] == 0 and sent[4][2] == 0)
  v.SetEnabled(true)
  check("motion on sends the wanted height again", v.Sync(t.api) == "enabled" and #sent == 5 and sent[5][1] == -2.5 and sent[5][2] == 20)
  check("height is clamped to 10 cm, broken values are 0", v.SetBodyHeight("male", 99, t.api) == 10 and v.SetBodyHeight("male", -99, t.api) == -10
    and v.SetBodyHeight("male", 0 / 0, t.api) == 0 and v.SetBodyHeight("male", "abc", t.api) == 0)
  t.api.setBodyHeight = function() return false end
  check("a refused call is not recorded", (function() v.SetBodyHeight("male", 5, t.api) return v.rt.heightMaleApplied ~= 15 end)())
end

-- mm.uprightPosture (M.OPTIONS, default on): sent when motion comes on, a change is sent once
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("straighter posture with a gun starts on and is sent when motion comes on",
    v.want.uprightPosture == true and v.Sync(t.api) == "enabled" and #t.upright == 1 and t.upright[1] == true)
  v.SetOption("uprightPosture", false, t.api)
  check("straighter posture with a gun switched off is sent once",
    #t.upright == 2 and t.upright[2] == false and v.Sync(t.api) == "same" and #t.upright == 2)
end

-- mm.naturalStance (M.OPTIONS, default on): sent when motion comes on, a change is sent once
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("natural standing posture starts on and is sent when motion comes on",
    v.want.naturalStance == true and v.Sync(t.api) == "enabled" and #t.naturalStance == 1 and t.naturalStance[1] == true)
  v.SetOption("naturalStance", false, t.api)
  check("natural standing posture switched off is sent once",
    #t.naturalStance == 2 and t.naturalStance[2] == false and v.Sync(t.api) == "same" and #t.naturalStance == 2)
end

-- mm.keepStanceOnDraw (M.OPTIONS, default on, DLL default off): sent when motion comes on, a change is sent once
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("keep leg stance on draw starts on and is sent when motion comes on",
    v.want.keepStanceOnDraw == true and v.Sync(t.api) == "enabled" and #t.keepStance == 1 and t.keepStance[1] == true)
  v.SetOption("keepStanceOnDraw", false, t.api)
  check("keep leg stance on draw switched off is sent once",
    #t.keepStance == 2 and t.keepStance[2] == false and v.Sync(t.api) == "same" and #t.keepStance == 2)
end

-- traversal.obstacleReach / traversal.dropVault (script switches) and mm.steadyAirPicks (M.OPTIONS, all default on): refused
-- before a game session exists and sent again, sent to every new session, the script switches off with the motion driver
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("optional traversal and air picks start on and are sent when motion comes on",
    v.want.travObstacleReach == true and v.want.travDropVault == true and v.want.steadyAirPicks == true
    and v.Sync(t.api) == "enabled" and #t.travReach == 1 and t.travReach[1] == true and #t.travDrop == 1
    and t.travDrop[1] == true and #t.steadyAir == 1 and t.steadyAir[1] == true)
  v.SetOption("travObstacleReach", false, t.api)
  v.SetOption("travDropVault", false, t.api)
  v.SetOption("steadyAirPicks", false, t.api)
  t.travScriptReject = true -- the script system is not there yet
  v.SetOption("travObstacleReach", true, t.api)
  v.SetOption("travDropVault", true, t.api)
  check("refused script switches are not acknowledged",
    v.rt.optionsApplied.travObstacleReach == false and v.rt.optionsApplied.travDropVault == false)
  t.travScriptReject = false
  v.Sync(t.api)
  check("refused script switches are sent again",
    t.travReach[#t.travReach] == true and t.travDrop[#t.travDrop] == true and v.rt.optionsApplied.travObstacleReach == true
    and v.rt.optionsApplied.travDropVault == true)
  local reach, drop = #t.travReach, #t.travDrop
  check("accepted script switches are not resent", v.Sync(t.api) == "same" and #t.travReach == reach and #t.travDrop == drop)
  v.SetOption("steadyAirPicks", true, t.api)
  check("steadyAirPicks switched on is sent once", #t.steadyAir == 3 and t.steadyAir[3] == true and v.Sync(t.api) == "same"
    and #t.steadyAir == 3)
  t.enabled = false -- load / respawn: a new session, its script switches start off
  check("a new session gets the switched-on options again",
    v.Sync(t.api) == "enabled" and #t.travReach == reach + 1 and t.travReach[reach + 1] == true and #t.travDrop == drop + 1
    and t.travDrop[drop + 1] == true and t.steadyAir[#t.steadyAir] == true)
  reach, drop = #t.travReach, #t.travDrop
  local steady = #t.steadyAir
  v.SetEnabled(false)
  check("motion driver off switches the two script switches off once and leaves the DLL option alone",
    v.Sync(t.api) == "disabled" and #t.travReach == reach + 1 and t.travReach[reach + 1] == false and #t.travDrop == drop + 1
    and t.travDrop[drop + 1] == false and v.Sync(t.api) == "off" and #t.travReach == reach + 1 and #t.travDrop == drop + 1
    and #t.steadyAir == steady)
  v.SetEnabled(true)
  check("motion driver on again sends the wanted values", v.Sync(t.api) == "enabled" and t.travReach[#t.travReach] == true
    and t.travDrop[#t.travDrop] == true)
end

-- mm.firmFeet (one of M.OPTIONS; DLL default on): on is sent once when motion comes on, then only on a change
do
  local v, t = fresh(), mock()
  check("firmFeet starts on", v.want.firmFeet == true)
  v.SetEnabled(true)
  check("firmFeet on is sent when motion comes on",
    v.Sync(t.api) == "enabled" and #t.firm == 1 and t.firm[1] == true and v.rt.optionsApplied.firmFeet == true)
  check("steady firmFeet is not resent", v.Sync(t.api) == "same" and #t.firm == 1)
  v.SetOption("firmFeet", false, t.api)
  check("firmFeet switched off is sent once", #t.firm == 2 and t.firm[2] == false and v.rt.optionsApplied.firmFeet == false)
  t.firmReject = true
  v.SetOption("firmFeet", true, t.api)
  check("rejected firmFeet is never acknowledged", #t.firm == 3 and v.rt.optionsApplied.firmFeet == false)
  t.firmReject = false
  v.Sync(t.api)
  check("rejected firmFeet retries", #t.firm == 4 and t.firm[4] == true and v.rt.optionsApplied.firmFeet == true)
end

-- mm.footYawLock (one of M.OPTIONS; DLL default on): on is sent once when motion comes on, then only on a change
do
  local v, t = fresh(), mock()
  check("footYawLock starts on", v.want.footYawLock == true)
  v.SetEnabled(true)
  check("footYawLock on is sent when motion comes on",
    v.Sync(t.api) == "enabled" and #t.yawLock == 1 and t.yawLock[1] == true and v.rt.optionsApplied.footYawLock == true)
  check("steady footYawLock is not resent", v.Sync(t.api) == "same" and #t.yawLock == 1)
  v.SetOption("footYawLock", false, t.api)
  check("footYawLock switched off is sent once",
    #t.yawLock == 2 and t.yawLock[2] == false and v.rt.optionsApplied.footYawLock == false)
  t.yawLockReject = true
  v.SetOption("footYawLock", true, t.api)
  check("rejected footYawLock is never acknowledged", #t.yawLock == 3 and v.rt.optionsApplied.footYawLock == false)
  t.yawLockReject = false
  v.Sync(t.api)
  check("rejected footYawLock retries", #t.yawLock == 4 and t.yawLock[4] == true and v.rt.optionsApplied.footYawLock == true)
end

-- mm.turnFootPin (one of M.OPTIONS; DLL default off, menu default on): on is sent once when motion comes on, then only on a change
do
  local v, t = fresh(), mock()
  check("turnFootPin starts on", v.want.turnFootPin == true)
  v.SetEnabled(true)
  check("turnFootPin on is sent when motion comes on",
    v.Sync(t.api) == "enabled" and #t.turnPin == 1 and t.turnPin[1] == true and v.rt.optionsApplied.turnFootPin == true)
  v.SetOption("turnFootPin", false, t.api)
  check("turnFootPin switched off is sent once", #t.turnPin == 2 and t.turnPin[2] == false and v.rt.optionsApplied.turnFootPin == false)
end

-- turn steering is one fixed behaviour of the DLL: no option is registered, and the stored keys of the earlier choice
-- (mm.turnSteering, mm.steerActiveOnly) are retired keys (utpp_core RETIRED_KEYS): dropped on load, not written again
do
  local tmp = UTPP_MOTION_PATH .. ".steer-retired-test.tmp"
  local v, t, core = fresh(), mock(), dofile(UTPP_CORE_PATH)
  local lines = {}
  core.sink = function(l) lines[#lines + 1] = tostring(l) end
  core.SETTINGS_FILE = tmp
  local fh = assert(io.open(tmp, "w"))
  fh:write("# test\n" .. core.SETTINGS_RESET_KEY .. "=" .. core.SETTINGS_RESET .. "\n"
    .. "mm.turnSteering=carried\nmm.steerActiveOnly=true\nmm.strideWarp=false\n")
  fh:close()
  check("retired turn steering keys: the file loads", core.Load(tmp))
  v.api = t.api
  v.RegisterSettings(core)
  v.SetEnabled(true); v.Sync(t.api)
  check("retired turn steering keys: no turn steering option is registered",
    core.settings.defs["mm.turnSteering"] == nil and core.settings.defs["mm.steerActiveOnly"] == nil and v.want.turnSteering == nil)
  check("retired turn steering keys: not kept in the stored settings, the other keys are read",
    core.settings.stored["mm.turnSteering"] == nil and core.settings.stored["mm.steerActiveOnly"] == nil
    and core.Get("mm.strideWarp") == false)
  core.Save(tmp)
  local fh2 = assert(io.open(tmp, "r"))
  local text = fh2:read("*a")
  fh2:close()
  os.remove(tmp)
  check("retired turn steering keys: the saved file has neither key",
    text:find("turnSteering", 1, true) == nil and text:find("steerActiveOnly", 1, true) == nil
    and text:find("\nmm.strideWarp=false\n", 1, true) ~= nil, text)
end

-- mm.aimAtCrosshair (aim pitch plan 2026-10-30): DLL loop (default on, cache unknown at start) + utpp_camera crosshair point, P only
-- with an ACKNOWLEDGED loop
do
  local v, t = fresh(), mock()
  local defs = {}
  v.RegisterSettings({ RegisterSection = function() end, Register = function(d) defs[d.key] = d end })
  local bl = defs["mm.aimAtCrosshair"]
  check("registered mm.aimAtCrosshair: bool, default true (in-game step 0 2026-10-31), label 'Weapon aims at crosshair point'",
    bl ~= nil and bl.type == "bool" and bl.default == true and bl.label == "Weapon aims at crosshair point" and type(bl.desc) == "string"
    and type(bl.apply) == "function")
  v.api = t.api
  bl.apply(true) -- the user switches it on (default off); v2 is still off
  check("barrelLoop while motion is off: no native call, crosshair point off", #t.barrel == 0 and t.camOn == false
    and v.want.barrelLoop == true)
  v.SetEnabled(true)
  check("motion on: the loop is sent once, then the crosshair point goes on", v.Sync(t.api) == "enabled" and #t.barrel == 1
    and t.barrel[1] == true and v.rt.barrelLoopApplied == true and t.camOn == true and t.camCalls[#t.camCalls] == true)
  local nCam = #t.camCalls
  check("steady sync: no resend, the point stays on, no camera call", v.Sync(t.api) == "same" and #t.barrel == 1
    and t.camOn == true and #t.camCalls == nCam)
  v.SetBarrelLoop(false, t.api)
  check("setting off: the loop off is sent and the point goes off together", #t.barrel == 2 and t.barrel[2] == false
    and v.rt.barrelLoopApplied == false and t.camOn == false)
  t.barrelReject = true
  v.SetBarrelLoop(true, t.api)
  check("rejected loop: never acknowledged, the point stays off", #t.barrel == 3 and v.rt.barrelLoopApplied == false
    and t.camOn == false)
  t.barrelReject = false
  v.Sync(t.api)
  check("rejected loop retries; acknowledged -> the point goes on", #t.barrel == 4 and v.rt.barrelLoopApplied == true
    and t.camOn == true)
  v.SetEnabled(false)
  check("motion off: the point goes off (the DLL loop is idle without motion)", v.Sync(t.api) == "disabled" and t.camOn == false)
  v.SetEnabled(true)
  check("motion back on: the acknowledged loop is not resent, the point goes on again", v.Sync(t.api) == "enabled"
    and #t.barrel == 4 and t.camOn == true)
end
do
  local v, t = fresh(), mock()
  local defs = {}
  v.RegisterSettings({ RegisterSection = function() end, Register = function(d) defs[d.key] = d end })
  v.api = t.api
  defs["mm.aimAtCrosshair"].apply(defs["mm.aimAtCrosshair"].default) -- the core applies the shipped default
  v.SetEnabled(true)
  check("shipped default (on): motion on sends the loop once, the crosshair point goes on", v.Sync(t.api) == "enabled"
    and #t.barrel == 1 and t.barrel[1] == true and v.rt.barrelLoopApplied == true and t.camOn == true)
end
do
  local v, t = fresh(), mock()
  t.barrelError = true -- an older DLL without UTPPSetMotionBarrelLoop
  v.SetBarrelLoop(true, t.api)
  v.SetEnabled(true)
  local okS, res = pcall(v.Sync, t.api)
  check("older DLL (native missing): Sync never raises, the point stays off", okS and res == "enabled" and t.camOn == false
    and v.rt.barrelLoopApplied == nil)
end
do
  local v, t = fresh(), mock()
  t.camMissing = true -- utpp_camera not loaded yet (CET load order) / not installed
  v.SetBarrelLoop(true, t.api)
  v.SetEnabled(true)
  check("camera module missing: the loop is sent, no point, no error", v.Sync(t.api) == "enabled" and #t.barrel == 1
    and v.rt.aimPointApplied == nil and t.camOn == false)
  t.camMissing = false
  check("camera module appears: the next Sync switches the point on", v.Sync(t.api) == "same" and t.camOn == true
    and #t.barrel == 1)
  t.camError = true
  v.SetBarrelLoop(false, t.api)
  check("camera error: counted, the point is not acknowledged off and is retried", v.rt.aimPointApplied == true and #t.barrel == 2)
  t.camError = false
  v.Sync(t.api)
  check("camera retry: the point goes off", t.camOn == false and v.rt.aimPointApplied == false)
end

-- mm.orientWarp: same contract as the slide - the DLL value is unknown at start (DLL default on), so the wanted value (on before
-- registration) is sent once after v2 is on, then only when it changes
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("orientWarp unknown DLL value: enabling motion sends on once", v.Sync(t.api) == "enabled" and #t.orient == 1
    and t.orient[1] == true and v.rt.orientWarpApplied == true)
  check("steady orientWarp on is not resent", v.Sync(t.api) == "same" and #t.orient == 1)
  v.SetOrientWarp(false, t.api)
  check("orientWarp off is sent when it differs from the DLL", #t.orient == 2 and t.orient[2] == false and v.rt.orientWarpApplied == false)
  check("steady orientWarp off is not resent", v.Sync(t.api) == "same" and #t.orient == 2)
  v.SetOrientWarp(true, t.api)
  check("orientWarp on is sent again when it differs", #t.orient == 3 and t.orient[3] == true and v.rt.orientWarpApplied == true)
end
do
  local v, t = fresh(), mock()
  v.SetOrientWarp(true, t.api)
  check("orientWarp on while motion is off makes no native call", #t.orient == 0 and v.want.orientWarp == true)
  v.SetEnabled(true)
  check("orientWarp on is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.orient == 1 and t.orient[1] == true)
  t.orientReject = true
  v.SetOrientWarp(false, t.api)
  check("rejected orientWarp call is never acknowledged", v.rt.orientWarpApplied == true and #t.orient == 2)
  t.orientReject = false
  v.Sync(t.api)
  check("rejected orientWarp call retries", v.rt.orientWarpApplied == false and #t.orient == 3 and t.orient[3] == false)
  t.orientError = true
  v.SetOrientWarp(true, t.api)
  check("thrown orientWarp call is never acknowledged", v.rt.orientWarpApplied == false)
  t.orientError = false
  v.Sync(t.api)
  check("thrown orientWarp call retries", v.rt.orientWarpApplied == true)
  local before = #t.orient
  v.SetEnabled(false)
  v.Sync(t.api)
  check("orientWarp setting alone never calls the native while motion is off", #t.orient == before)
end

-- mm.selectionGuards: the DLL default is ON - the default makes no native call; off is sent once after v2 is on, on again when it differs
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("selectionGuards default on: enabling motion makes no call", v.Sync(t.api) == "enabled" and #t.guards == 0)
  check("selectionGuards default on: steady sync makes no call", v.Sync(t.api) == "same" and #t.guards == 0)
  v.SetSelectionGuards(false, t.api)
  check("selectionGuards off is sent once", #t.guards == 1 and t.guards[1] == false and v.rt.selectionGuardsApplied == false)
  check("steady selectionGuards off is not resent", v.Sync(t.api) == "same" and #t.guards == 1)
  v.SetSelectionGuards(true, t.api)
  check("selectionGuards on is sent when it differs from the DLL", #t.guards == 2 and t.guards[2] == true and v.rt.selectionGuardsApplied == true)
end
do
  local v, t = fresh(), mock()
  v.SetSelectionGuards(false, t.api)
  check("selectionGuards off while motion is off makes no native call", #t.guards == 0 and v.want.selectionGuards == false)
  v.SetEnabled(true)
  check("selectionGuards off is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.guards == 1 and t.guards[1] == false)
  t.guardsReject = true
  v.SetSelectionGuards(true, t.api)
  check("rejected selectionGuards call is never acknowledged", v.rt.selectionGuardsApplied == false and #t.guards == 2)
  t.guardsReject = false
  t.guardsError = true
  v.Sync(t.api)
  check("thrown selectionGuards call is never acknowledged", v.rt.selectionGuardsApplied == false and #t.guards == 3)
  t.guardsError = false
  v.Sync(t.api)
  check("selectionGuards call retries until accepted", v.rt.selectionGuardsApplied == true and #t.guards == 4 and t.guards[4] == true)
end

-- mm.lean / leanHead / leanScale: same contract as the slide - lean, head lean and the scales are unknown at start (DLL defaults on /
-- on / 0.2 / 0.2) and the wanted values are sent once, then only when they change
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("lean unknown DLL value: enabling motion sends lean and head lean on and the params (0.2, 0.2) once",
    v.Sync(t.api) == "enabled" and #t.lean == 1 and t.lean[1] == true and #t.leanHead == 1 and t.leanHead[1] == true
    and #t.leanParams == 1 and t.leanParams[1][1] == 0.2 and t.leanParams[1][2] == 0.2 and v.rt.leanApplied == true
    and v.rt.leanHeadApplied == true)
  check("lean: steady sync makes no call", v.Sync(t.api) == "same" and #t.lean == 1 and #t.leanHead == 1 and #t.leanParams == 1)
  v.SetLean(false, t.api)
  check("lean off is sent once", #t.lean == 2 and t.lean[2] == false and v.rt.leanApplied == false)
  check("steady lean off is not resent", v.Sync(t.api) == "same" and #t.lean == 2)
  v.SetLeanHead(false, t.api)
  check("leanHead off is sent once", #t.leanHead == 2 and t.leanHead[2] == false and v.rt.leanHeadApplied == false)
  v.SetLeanScale(0.6, t.api)
  check("leanScale 0.6 sends (0.6, 0.2) once (head amount is independent)", #t.leanParams == 2 and t.leanParams[2][1] == 0.6 and t.leanParams[2][2] == 0.2)
  check("steady leanScale is not resent", v.Sync(t.api) == "same" and #t.leanParams == 2)
  v.SetLeanScale(0 / 0, t.api)
  check("NaN leanScale falls back to 1.0 (resent)", v.want.leanScale == 1.0 and #t.leanParams == 3 and t.leanParams[3][1] == 1.0 and t.leanParams[3][2] == 0.2)
  v.SetLeanScale(nil, t.api)
  check("nil leanScale stays 1.0 without a resend", v.want.leanScale == 1.0 and #t.leanParams == 3)
  v.SetLeanScale(7, t.api)
  check("leanScale 7 clamps to 2.0", v.want.leanScale == 2.0 and #t.leanParams == 4 and t.leanParams[4][1] == 2.0 and t.leanParams[4][2] == 0.2)
  v.SetLeanScale(-1, t.api)
  check("leanScale -1 clamps to 0", v.want.leanScale == 0 and #t.leanParams == 5 and t.leanParams[5][1] == 0 and t.leanParams[5][2] == 0.2)
  v.SetLean(false, t.api)
  v.SetLean(true, t.api)
  check("lean on is sent when it differs from the DLL", #t.lean == 3 and t.lean[3] == true and v.rt.leanApplied == true)
end
-- mm.leanHeadScale: second argument of the single UTPPSetMotionLeanParams(scale, headScale) call; never inherits leanScale
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  v.Sync(t.api)
  check("leanHeadScale defaults: one params call (0.2, 0.2)", #t.leanParams == 1 and t.leanParams[1][1] == 0.2
    and t.leanParams[1][2] == 0.2 and v.want.leanHeadScale == 0.2 and v.rt.leanHeadScaleApplied == 0.2)
  v.SetLeanHeadScale(0.5, t.api)
  check("leanHeadScale 0.5 sends (0.2, 0.5) once", #t.leanParams == 2 and t.leanParams[2][1] == 0.2 and t.leanParams[2][2] == 0.5 and v.rt.leanHeadScaleApplied == 0.5)
  check("steady leanHeadScale is not resent", v.Sync(t.api) == "same" and #t.leanParams == 2)
  v.SetLeanScale(0.6, t.api)
  check("leanScale 0.6 after head 0.5 sends (0.6, 0.5) in one call", #t.leanParams == 3 and t.leanParams[3][1] == 0.6 and t.leanParams[3][2] == 0.5)
  v.SetLeanHeadScale(3, t.api)
  check("leanHeadScale 3 clamps to 2.0 and keeps the torso scale", v.want.leanHeadScale == 2.0 and #t.leanParams == 4 and t.leanParams[4][1] == 0.6 and t.leanParams[4][2] == 2.0)
  v.SetLeanHeadScale(-1, t.api)
  check("leanHeadScale -1 clamps to 0", v.want.leanHeadScale == 0 and #t.leanParams == 5 and t.leanParams[5][2] == 0)
  v.SetLeanHeadScale(0 / 0, t.api)
  check("NaN leanHeadScale falls back to 1.0", v.want.leanHeadScale == 1.0 and #t.leanParams == 6 and t.leanParams[6][1] == 0.6 and t.leanParams[6][2] == 1.0)
  v.SetLeanHeadScale(nil, t.api)
  check("nil leanHeadScale stays 1.0 without a resend", v.want.leanHeadScale == 1.0 and #t.leanParams == 6)
  -- native range survives a re-arm: values wanted while v2 is off are applied when it comes on; applied values are not resent
  v.SetEnabled(false)
  v.Sync(t.api)
  v.SetLeanHeadScale(0.4, t.api)
  check("leanHeadScale while motion is off makes no native call", #t.leanParams == 6 and v.want.leanHeadScale == 0.4)
  v.SetEnabled(true)
  check("re-arm applies the pending leanHeadScale (0.6, 0.4)", v.Sync(t.api) ~= nil and #t.leanParams == 7 and t.leanParams[7][1] == 0.6 and t.leanParams[7][2] == 0.4)
  v.SetEnabled(false)
  v.SetEnabled(true)
  v.Sync(t.api)
  check("re-arm without a change does not resend the params", #t.leanParams == 7)
  t.leanParamsReject = true
  v.SetLeanHeadScale(0.9, t.api)
  check("rejected leanHeadScale is never acknowledged", v.rt.leanHeadScaleApplied == 0.4 and v.rt.leanScaleApplied == 0.6)
  t.leanParamsReject = false
  v.Sync(t.api)
  check("rejected leanHeadScale retries with both values", v.rt.leanHeadScaleApplied == 0.9 and v.rt.leanScaleApplied == 0.6 and t.leanParams[#t.leanParams][1] == 0.6 and t.leanParams[#t.leanParams][2] == 0.9)
end
do
  local v, t = fresh(), mock()
  v.SetLean(true, t.api)
  check("lean on while motion is off makes no native call", #t.lean == 0 and v.want.lean == true)
  v.SetEnabled(true)
  check("lean on is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.lean == 1 and t.lean[1] == true)
  t.leanReject = true
  v.SetLean(false, t.api)
  check("rejected lean call is never acknowledged", v.rt.leanApplied == true and #t.lean == 2)
  t.leanReject = false
  v.Sync(t.api)
  check("rejected lean call retries", v.rt.leanApplied == false and #t.lean == 3 and t.lean[3] == false)
  t.leanError = true
  v.SetLean(true, t.api)
  check("thrown lean call is never acknowledged", v.rt.leanApplied == false)
  t.leanError = false
  v.Sync(t.api)
  check("thrown lean call retries", v.rt.leanApplied == true)
  t.leanParamsReject = true
  v.SetLeanScale(0.5, t.api)
  check("rejected leanScale is never acknowledged", v.rt.leanScaleApplied == 0.2)
  t.leanParamsReject = false
  v.Sync(t.api)
  check("rejected leanScale retries", v.rt.leanScaleApplied == 0.5)
  local before = #t.lean
  v.SetEnabled(false)
  v.Sync(t.api)
  check("lean setting alone never calls the native while motion is off", #t.lean == before)
end

-- mm.slide: the DLL value is unknown at start (DLL default on): the wanted value (on before registration) is sent once after v2 is on,
-- then only when it changes
do
  local v, t = fresh(), mock()
  v.SetEnabled(true)
  check("slide unknown DLL value: enabling motion sends on once", v.Sync(t.api) == "enabled" and #t.slide == 1
    and t.slide[1] == true and v.rt.slideApplied == true)
  check("steady slide on is not resent", v.Sync(t.api) == "same" and #t.slide == 1)
  v.SetSlide(false, t.api)
  check("slide off is sent when it differs from the DLL", #t.slide == 2 and t.slide[2] == false and v.rt.slideApplied == false)
  check("steady slide off is not resent", v.Sync(t.api) == "same" and #t.slide == 2)
  v.SetSlide(true, t.api)
  check("slide on is sent again when it differs", #t.slide == 3 and t.slide[3] == true and v.rt.slideApplied == true)
end
do
  local v, t = fresh(), mock()
  v.SetSlide(true, t.api)
  check("slide on while motion is off makes no native call", #t.slide == 0 and v.want.slide == true)
  v.SetEnabled(true)
  check("slide on is applied when motion comes on", v.Sync(t.api) == "enabled" and #t.slide == 1 and t.slide[1] == true)
  t.slideReject = true
  v.SetSlide(false, t.api)
  check("rejected slide call is never acknowledged", v.rt.slideApplied == true and #t.slide == 2)
  t.slideReject = false
  v.Sync(t.api)
  check("rejected slide call retries", v.rt.slideApplied == false and #t.slide == 3 and t.slide[3] == false)
  t.slideError = true
  v.SetSlide(true, t.api)
  check("thrown slide call is never acknowledged", v.rt.slideApplied == false)
  t.slideError = false
  v.Sync(t.api)
  check("thrown slide call retries", v.rt.slideApplied == true)
end

do
  local v, t = fresh(), mock()
  v.SetPistolAuto(false, t.api)
  check("auto preference while off makes no Glue call", t.autoCalls == nil)
  v.SetEnabled(true)
  check("manual preference applied on enable", v.Sync(t.api) == "enabled" and t.auto == false and v.rt.pistolAutoApplied == false)
  local calls = t.autoCalls
  v.Sync(t.api)
  check("steady auto policy is not resent", t.autoCalls == calls)
  t.enabled = false
  v.Sync(t.api)
  check("fresh session reapplies manual preference", t.autoCalls == calls + 1 and t.auto == false)
  t.autoReject = true
  v.SetPistolAuto(true, t.api)
  check("rejected policy never acknowledged", v.rt.pistolAutoApplied == false)
  t.autoReject = false; t.autoError = true
  v.Sync(t.api)
  check("policy exception never acknowledged", v.rt.pistolAutoApplied == false)
  t.autoError = false
  v.Sync(t.api)
  check("failed policy retries successfully", v.rt.pistolAutoApplied == true and t.auto == true)
end

do
  local v, t = fresh(), mock()
  local core = dofile(UTPP_CORE_PATH)
  core.sink = function() end
  local tmp = UTPP_MOTION_PATH .. ".override-test.tmp"
  core.SETTINGS_FILE = tmp
  v.api = t.api
  v.RegisterSettings(core)
  core.Set("mm.motionDriver", false) -- mm.motionDriver is ON by default (user defaults 2026-10-20); this block tests the disabled path
  local record = "Items.Preset_Overture_Kerry"
  check("override invalid pose rejected before persistence", not v.SetWeaponPoseOverride(record, "wrong", "2h"))
  check("override unsafe record rejected", not v.SetWeaponPoseOverride("Items.bad\nrecord", "1h", "2h"))
  check("override setting saves while disabled without game call", v.SetWeaponPoseOverride(record, "1h", "2h") and not t.overrideCalls)
  v.SetEnabled(true); v.Sync(t.api)
  check("override transports distinct Ready/Aim codes", t.lastOverride[1] == record and t.lastOverride[2] == 2 and t.lastOverride[3] == 3)
  local calls = t.overrideCalls
  v.Sync(t.api)
  check("override acknowledgement prevents repeated calls", t.overrideCalls == calls)
  t.enabled = false; v.Sync(t.api)
  check("override restored to fresh Glue", t.overrideCalls == calls + 1)
  t.overrideReject = true
  v.SetWeaponPoseOverride(record, "2h", "1h")
  check("override rejected result does not update acknowledgement", v.overrideApplied[record] == "1h/2h")
  t.overrideReject = false; t.overrideNil = true; v.Sync(t.api)
  check("override nil result is not acknowledgement", v.overrideApplied[record] == "1h/2h")
  t.overrideNil = false; t.overrideError = true; v.Sync(t.api)
  check("override exception preserves previous acknowledgement", v.overrideApplied[record] == "1h/2h")
  t.overrideError = false; v.Sync(t.api)
  check("override retry succeeds", v.overrideApplied[record] == "2h/1h")
  local restored, core2 = fresh(), dofile(UTPP_CORE_PATH)
  core2.sink = function() end; core2.SETTINGS_FILE = tmp
  core2.Load(tmp); restored.RegisterSettings(core2)
  check("override real Core save/load restores both choices", restored.weaponOverrides[record].ready == "2h" and restored.weaponOverrides[record].aim == "1h")
  v.SetWeaponPoseOverride(record, "auto", "auto")
  check("override clear transports zero/zero", t.lastOverride[2] == 0 and t.lastOverride[3] == 0)
  os.remove(tmp)
end

do
  local v, core = fresh(), dofile(UTPP_CORE_PATH)
  core.sink = function() end; core.Save = function() return true end
  v.RegisterSettings(core)
  local filled = true
  for i = 1, 64 do filled = v.SetWeaponPoseOverride("Items.Test_" .. i, "1h", "2h") and filled end
  check("64 active record overrides allowed", filled)
  check("65th active record refused", not v.SetWeaponPoseOverride("Items.Test_65", "1h", "2h"))
  check("existing record can clear at capacity", v.SetWeaponPoseOverride("Items.Test_1", "auto", "auto"))
  check("cleared record releases capacity", v.SetWeaponPoseOverride("Items.Test_65", "1h", "2h"))
  check("reactivating existing cleared record cannot exceed capacity", not v.SetWeaponPoseOverride("Items.Test_1", "1h", "2h"))
  check("refused reactivation preserves cleared choices", v.weaponOverrides["Items.Test_1"].ready == "auto" and v.weaponOverrides["Items.Test_1"].aim == "auto")
end

do
  local v, t = fresh(), mock()
  local sent = {}
  t.api.setWeaponPoseOverride = function(record, ready, aim)
    sent[#sent + 1] = record
    return true
  end
  v.weaponOverrides = { ["Items.ZClear"] = {ready="auto",aim="auto"}, ["Items.ANew"] = {ready="1h",aim="2h"} }
  v.SetEnabled(true); v.Sync(t.api)
  check("pending clears precede additions regardless of record name", sent[1] == "Items.ZClear" and sent[2] == "Items.ANew")
end

-- "Diagnostic logs" (utpp_core core.diagnosticLogs): the session diagnostics are re-armed for every fresh session
do
  local v, t = fresh(), mock()
  local core = dofile(UTPP_CORE_PATH)
  core.sink = function() end; core.Save = function() return true end
  local nat = {}
  core.diag.api = {}
  for _, f in ipairs({ "setReloadDiag", "setVaultLog", "setFeetDiag" }) do
    core.diag.api[f] = function(on) nat[#nat + 1] = f .. "=" .. tostring(on) end
  end
  local reload, vault, feet = {}, {}, {}
  local jump = {}
  t.api.setJumpProbeLog = function(on) jump[#jump + 1] = on; return true end
  local g = t.api.glue()
  function g:SetReloadDiag(on) reload[#reload + 1] = on end
  t.api.setVehicleVaultLog = function(on) vault[#vault + 1] = on; return true end
  t.api.setFeetDiag = function(on) feet[#feet + 1] = on end
  v.api = t.api
  v.RegisterSettings(core)
  v.SetEnabled(true)
  check("diagnostic logs off: fresh session enabled", v.Sync(t.api) == "enabled")
  check("diagnostic logs off: fresh session arms no session diagnostic",
    #reload == 0 and #vault == 0 and #feet == 0 and #nat == 0 and #jump == 0)
  core.Set("core.diagnosticLogs", "until")
  check("diagnostic logs on: core switches the natives on at once", table.concat(nat, ",") == "setReloadDiag=true,setVaultLog=true,setFeetDiag=true")
  check("diagnostic logs on: mm.debug NOT held (no UTPP motion window)", core.Get("mm.debug") == false and v.want.debug ~= true)
  check("diagnostic logs on: same session does not re-arm", v.Sync(t.api) == "same" and #reload == 0 and #vault == 0 and #feet == 0)
  t.enabled = false -- new player entity: a fresh glue starts disabled
  local errors0 = v.rt.errors
  check("diagnostic logs on: fresh session enabled", v.Sync(t.api) == "enabled")
  check("diagnostic logs on: fresh session re-arms reload diagnostic, vehicle vault log and feet diagnostic",
    reload[1] == true and vault[1] == true and feet[1] == true and #reload == 1 and #vault == 1 and #feet == 1
    and jump[1] == true and #jump == 1)
  t.api.setVehicleVaultLog, t.api.setFeetDiag = nil, nil
  t.enabled = false
  check("diagnostic logs on: missing session natives are skipped", v.Sync(t.api) == "enabled" and #reload == 2 and #vault == 1)
  t.api.setVehicleVaultLog = function() error("vault native missing") end
  t.api.setFeetDiag = function() error("feet native missing") end
  t.enabled = false
  local okS, res = pcall(v.Sync, t.api)
  check("diagnostic logs on: failing session natives never raise", okS and res == "enabled" and #reload == 3 and v.rt.errors == errors0)
  for i = #nat, 1, -1 do nat[i] = nil end
  core.Set("core.diagnosticLogs", "off")
  check("diagnostic logs off: natives off, reload diagnostic follows mm.trace (off)",
    table.concat(nat, ",") == "setReloadDiag=false,setVaultLog=false,setFeetDiag=false")
  check("diagnostic logs off: mm.debug still at its default", core.Get("mm.debug") == false and v.want.debug ~= true)
  t.api.setVehicleVaultLog = function(on) vault[#vault + 1] = on; return true end
  t.api.setFeetDiag = function(on) feet[#feet + 1] = on end
  t.enabled = false
  check("diagnostic logs off: fresh session re-arms nothing", v.Sync(t.api) == "enabled" and #reload == 3 and #vault == 1 and #feet == 1)
end


-- "Diagnostic logs" do not start the continuous helper-bone capture (UTPPBodyPoseTraceContinuous, about 250 MB per minute): neither core
-- nor a fresh v2 session calls an injected setBodyTrace, on or off
do
  local v, t = fresh(), mock()
  local core = dofile(UTPP_CORE_PATH)
  core.sink = function() end; core.Save = function() return true end
  local nat, body = {}, {}
  core.diag.api = {}
  for _, f in ipairs({ "setReloadDiag", "setVaultLog", "setFeetDiag" }) do
    core.diag.api[f] = function(on) nat[#nat + 1] = f .. "=" .. tostring(on) end
  end
  core.diag.api.setBodyTrace = function(on) body[#body + 1] = on end
  t.api.setBodyTrace = function(on) body[#body + 1] = on; return true end
  v.api = t.api
  v.RegisterSettings(core)
  v.SetEnabled(true)
  check("body trace: diagnostic logs off: fresh session does not touch the native", v.Sync(t.api) == "enabled" and #body == 0 and #nat == 0)
  core.Set("core.diagnosticLogs", "until")
  check("body trace: diagnostic logs on: core switches on the three session diagnostics, not the body trace",
    table.concat(nat, ",") == "setReloadDiag=true,setVaultLog=true,setFeetDiag=true" and #body == 0)
  t.enabled = false -- new player entity
  check("body trace: diagnostic logs on: fresh session does not arm the body trace", v.Sync(t.api) == "enabled" and #body == 0)
  core.Set("core.diagnosticLogs", "off")
  check("body trace: diagnostic logs off: the body trace native is not called", #body == 0, table.concat(nat, ","))
end
-- mm.idleBreaksWeapon "holster": the menu value maps to weapon mode 2; OnUpdate takes the DLL's request and queues one unequip request,
-- none without a request, none in combat / a vehicle / a scene, none in the other weapon modes or with the idle animations off
do
  local v = fresh()
  local mode
  for _, o in ipairs(v.OPTIONS) do if o.want == "idleBreaksWeapon" then mode = o.arg end end
  check("idle holster: menu values map to the weapon modes 0 / 1 / 2",
    mode("always") == 0 and mode("unarmed") == 1 and mode("holster") == 2)
  local takes, queued, blocked = {}, 0, false
  local api = { takeIdleHolster = function() return table.remove(takes, 1) == true end,
                idleHolsterBlocked = function() return blocked end,
                queueHolster = function() queued = queued + 1; return true end }
  v.want.enabled = true
  v.want.idleBreaks = "neutral"
  v.want.idleBreaksWeapon = "holster"
  v.rt.sinceSync = -1e9 -- no Sync in these frames
  v.OnUpdate(0.016, api)
  check("idle holster: no request, no unequip", queued == 0)
  takes = { true }
  v.OnUpdate(0.016, api)
  v.OnUpdate(0.016, api)
  check("idle holster: one request, one unequip request queued", queued == 1)
  blocked, takes = true, { true }
  v.OnUpdate(0.016, api)
  check("idle holster: combat / vehicle / scene blocks the unequip", queued == 1)
  takes = { true, true }
  v.OnUpdate(0.016, api)
  blocked = false
  v.OnUpdate(0.016, api)
  check("idle holster: the repeated request goes through once the block is gone", queued == 2)
  queued = 1
  for _, m in ipairs({ "always", "unarmed" }) do
    v.want.idleBreaksWeapon, takes = m, { true }
    v.OnUpdate(0.016, api)
  end
  v.want.idleBreaksWeapon, v.want.idleBreaks, takes = "holster", "off", { true }
  v.OnUpdate(0.016, api)
  check("idle holster: other weapon modes and idle animations off never holster", queued == 1)
  v.want.idleBreaks = "neutral"
  api.takeIdleHolster = function() error("native missing") end
  local ok = pcall(v.OnUpdate, 0.016, api)
  check("idle holster: a failing native does not raise out of OnUpdate", ok and queued == 1)
end
print(string.format("utpp_motion CET test: %d passed, %d failed", passed, failed))
assert(failed == 0, "utpp_motion CET regression")
