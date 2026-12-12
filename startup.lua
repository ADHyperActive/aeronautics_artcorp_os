-- ArtCorpOS startup: the live PC relay bridge and the flight OS, side by side.
--
-- aeronautics_artcorp_os.lua is the repo's boot.lua, installed under that name:
-- it runs the flight OS and restarts it after errors. bridge.lua is the relay
-- program on this computer; it reconnects forever, so a dropped websocket
-- (or the relay not being up yet) never takes the OS down with it. When the
-- OS program stops on purpose (Ctrl+T), this startup ends and so does the
-- bridge -- the computer drops to its shell as before.

parallel.waitForAny(
    function()
        local lastErr = nil
        while true do
            local ok, err = pcall(shell.run, "bridge.lua")
            if not ok and tostring(err) ~= lastErr then
                lastErr = tostring(err)
                printError("bridge: " .. lastErr)
            end
            sleep(5)
        end
    end,
    function()
        shell.run("aeronautics_artcorp_os.lua")
    end
)
