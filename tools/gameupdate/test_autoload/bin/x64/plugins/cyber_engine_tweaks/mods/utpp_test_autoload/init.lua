-- Test copy of the game only (never shipped): loads the newest save once the main menu has listed the saves,
-- so the in-game test runner reaches gameplay without input. Pair with the launch argument -skipStartScreen.
-- Also prints whether the game sees the expansion (a save made with it cannot start without it).
-- Every line also goes to autoload.txt in this folder, written at once: the CET log is written to disk in blocks, so a
-- quiet session can hold a line back for minutes; a start check watching for these lines reads the text file.
local loaded = false
local inWorld = false

local function note(text)
    local line = "[utpp_test_autoload] " .. text
    print(line)
    local f = io.open("autoload.txt", "a")
    if f then
        f:write(os.date("%Y-%m-%d %H:%M:%S") .. " " .. line .. "\n")
        f:close()
    end
end

local function contentState(handler, id)
    local ok1, owned = pcall(function() return handler:IsAdditionalContentOwned(CName.new(id)) end)
    local ok2, enabled = pcall(function() return handler:IsAdditionalContentEnabled(CName.new(id)) end)
    local ok3, released = pcall(function() return handler:IsAdditionalContentReleased(CName.new(id)) end)
    return string.format("%s owned=%s enabled=%s released=%s", id,
        ok1 and tostring(owned) or "error", ok2 and tostring(enabled) or "error", ok3 and tostring(released) or "error")
end

registerForEvent("onInit", function()
    local f = io.open("autoload.txt", "w")
    if f then f:close() end
    ObserveAfter("SingleplayerMenuGameController", "OnSavesForLoadReady", function(self)
        local handler = self:GetSystemRequestsHandler()
        note("content: " .. contentState(handler, "EP1"))
        if loaded then return end
        local count = self.savesCount or 0
        if count > 0 then
            loaded = true
            note("loading the newest save (" .. tostring(count) .. " saves listed)")
            handler:LoadLastCheckpoint(false)
        else
            note("no saves listed")
        end
    end)
    note("ready")
end)

registerForEvent("onUpdate", function()
    if inWorld or not loaded then return end
    local ok, player = pcall(function() return Game.GetPlayer() end)
    if ok and player then
        inWorld = true
        note("player in the world")
    end
end)
