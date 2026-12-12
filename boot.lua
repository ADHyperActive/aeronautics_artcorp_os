-- ArtCorp Flight OS launcher. Installed as the ship computer's `startup`.
--
-- The ship computer sits in a server room the pilot cannot reach in
-- flight, so this never waits for terminal input (only the one-time
-- peripheral setup wizard does, on the ground, before the first start: see
-- v2/lib/wizard.lua). It starts the OS, and if
-- the OS ever stops on an error it shows the error on the cockpit monitor
-- and starts it again 2 s later. If the ship is in the air at that point the
-- OS takes control straight away (no splash, engines kept running). Ctrl+T on the ship computer
-- itself (maintenance only) stops it for good.
local RESTART_DELAY = 2 -- short: in flight the props hold their last outputs meanwhile

package.path = "/v2/lib/?.lua;/v2/lib/ui/?.lua;" .. package.path

-- Show a message on the cockpit monitor in plain text (works even when the
-- graphics layer is what failed).
local function showOnMonitor(lines, color)
    pcall(function()
        local mon = peripheral.find("monitor")
        if not mon then return end
        pcall(mon.setGraphicsMode, 0)
        pcall(mon.setTextScale, 1)
        mon.setBackgroundColor(colors.black)
        mon.clear()
        for i, l in ipairs(lines) do
            mon.setCursorPos(2, i + 1)
            mon.setTextColor(i == 1 and (color or colors.red) or colors.white)
            mon.write(l)
        end
    end)
end

local function wrap(text, width)
    local out = {}
    text = tostring(text)
    while #text > width do
        out[#out + 1] = text:sub(1, width)
        text = text:sub(width + 1)
    end
    out[#out + 1] = text
    return out
end

-- Live link to the pilot's PC relay (the ComputerCraft MCP bridge): keeps a
-- websocket open so tooling on the PC can inspect/drive this computer in real
-- time. Runs alongside the OS below and reconnects forever; LAN-local only.
local BRIDGE_URL = "ws://127.0.0.1:8765/ws"
local BRIDGE_TOKEN = "dxf--F3orBgiIck5jdohgO6Bftg2FdS_"
local function bridgeLoop()
    local lastErr = nil
    while true do
        if shell and shell.resolve and shell.resolve("bridge") then
            local ok, err = pcall(shell.run, "bridge", BRIDGE_URL, BRIDGE_TOKEN)
            if not ok and tostring(err) ~= lastErr then
                lastErr = tostring(err)
                printError("bridge: " .. lastErr)
            end
        elseif lastErr ~= "missing" then
            lastErr = "missing"
            printError("bridge: program not found, waiting...")
        end
        sleep(5)
    end
end

local runs = 0
local last_err = nil
while true do
    -- an update staged by the OS UPDATE button: apply it now (auto mode =
    -- no prompt on this unreachable terminal), then start the new OS below
    if fs and fs.exists("v2/data/update_pending") then
        local ref = ""
        local f = fs.open("v2/data/update_pending", "r")
        if f then ref = f.readAll() or "" f.close() end
        fs.delete("v2/data/update_pending")
        print("Applying downloaded update (" .. ref:sub(1, 12) .. ")...")
        showOnMonitor({ "ARTCORP FLIGHT OS - APPLYING UPDATE", "DO NOT POWER OFF" })
        local okUp, errUp = pcall(shell.run, "v2/data/update_install.lua", "auto")
        if not okUp then
            printError("update failed: " .. tostring(errUp))
            showOnMonitor({ "UPDATE FAILED - RUNNING OLD OS", tostring(errUp) })
        end
        pcall(fs.delete, "v2/data/update_install.lua")
        -- the installer may have replaced startup (this file); the running
        -- copy continues in memory and starts the new OS below
    end
    runs = runs + 1
    -- reload the OS fresh on every start (only its own modules)
    for _, m in ipairs({ "main", "util", "config", "hw", "est", "atmos", "ctl", "flight", "ap", "shipdisk", "remote", "wizard",
        "nav", "link", "rec", "draw", "font", "ui", "version" }) do
        package.loaded[m] = nil
    end
    local osResult
    local function runOS()
        osResult = require("main").run({ recovered = last_err, runs = runs })
        return osResult
    end
    local ok, result
    if parallel and parallel.waitForAny then
        -- OS + bridge side by side; the bridge loop never returns, so this
        -- comes back only when the OS stops (or errors, propagated by pcall)
        ok, result = pcall(function() return parallel.waitForAny(runOS, bridgeLoop) end)
        if ok then result = osResult end -- on error, result already holds the message
    else
        ok, result = pcall(runOS)
    end
    if ok and result ~= "restart" then
        return -- stopped on purpose (Ctrl+T on the ship computer)
    end
    local err = ok and "restart requested" or tostring(result)
    last_err = err
    printError("OS stopped: " .. err)
    pcall(function() require("draw").shutdown() end) -- stock colours back
    local okv, V = pcall(require, "version")
    local lines = { "FLIGHT OS ERROR - restarting in " .. RESTART_DELAY .. " s" }
    if okv and type(V) == "table" then lines[#lines + 1] = "build " .. tostring(V.label) end
    for _, l in ipairs(wrap(err, 48)) do lines[#lines + 1] = l end
    lines[#lines + 1] = ""
    lines[#lines + 1] = "Restart #" .. runs .. ". If this repeats, tell your engineer."
    showOnMonitor(lines)
    sleep(RESTART_DELAY)
end
