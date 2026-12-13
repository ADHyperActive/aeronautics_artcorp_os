-- v2 main loop: power/boot sequence, 20 Hz control, UI, touch, network.
local U = require("util")
local Config = require("config")
local HW = require("hw")
local Flight = require("flight")
local AP = require("ap")
local Nav = require("nav")
local Link = require("link")
local Rec = require("rec")
local D = require("draw")
local UI = require("ui")
local V = require("version")
local ShipDisk = require("shipdisk")
local Remote = require("remote")
local Wizard = require("wizard")

local Main = {}

local ROOT = "v2"
local DT = 0.05

local app = {
    power = "off", boot_t = 0, msg = nil, msg_t = 0, msg_color = nil,
    confirm = nil, confirm_t = 0, loop = { ms = nil, worst = 0 },
    errors = {}, missing = {}, last_ap = nil, keys = {}, prev = {},
}

local function say(text, color)
    app.msg, app.msg_t, app.msg_color = text, os.clock(), color
    print("[" .. string.format("%6.1f", os.clock()) .. "] " .. text)
end

-- ------------------------------------------------------------ air/ground state
-- Written whenever it changes, so a restart knows whether the OS was flying
-- (take control at once) or the ship was on the ground (start screen).
local STATE_PATH = ROOT .. "/data/state"

local function readState()
    local t = U.loadTable(STATE_PATH)
    return t or { where = "ground", gear = true }
end

local function writeState(where, gear)
    if app.state_where == where and app.state_gear == gear then return end
    app.state_where, app.state_gear = where, gear
    U.saveTable(STATE_PATH, { where = where, gear = gear })
end

-- ------------------------------------------------------------ learned values

local LEARN_PATH = ROOT .. "/data/learned.lua"
local LEARN_KEYS = { "hover", "pi_", "ri", "yi", "rear_pk", "rear_rk", "rear_yk", "yaw_brake",
    "roll_sign", "pitch_sign", "roll_known", "pitch_known", "calibrated" }

-- Bumped when what the stabiliser learns changes meaning. Values saved by
-- an older format keep only what is plain physics (hover throttle, yaw
-- braking); trims, feedforwards and the direction check start over.
-- 2 (v3.0): trims learned under the v2.9 roll swing were wound up to the
-- limit, its direction check measured mid-swing, and the rear feedforwards
-- now follow the thrust direction (reverse = negative).
-- 3 (v2.22): yaw direction flipped: the yaw integrators were learned
-- backwards.
local LEARN_FMT = 3
local LEARN_KEEP = { hover = true, yaw_brake = true }

local function loadLearned(ctl)
    local t = U.loadTable(LEARN_PATH)
    if not t then return end
    local old = t.fmt ~= LEARN_FMT
    if old then U.log("learned values from an older version: kept hover and yaw braking, the rest starts over") end
    for _, k in ipairs(LEARN_KEYS) do
        if type(t[k]) == "number" and (not old or LEARN_KEEP[k]) then ctl[k] = t[k] end
    end
    -- A poisoned learned hover (v2.45 saved 0.66, from ground-rest samples --
    -- see Ctl:learnHover) would otherwise survive every restart, and is also
    -- copied into the air model's baseline at startup. Clamp it into the
    -- same plausible band the learner itself clamps to.
    local base = ctl.t and ctl.t.ship and ctl.t.ship.hover_throttle
    if base and type(ctl.hover) == "number" then
        ctl.hover = U.clamp(ctl.hover, base * 0.6, base * 1.5)
    end
end

-- The air the ship has measured (atmos.lua), its own file: it belongs to
-- this world/server, not to the stabiliser.
local ATMOS_PATH = ROOT .. "/data/atmos.lua"

local function loadAtmos(atmos)
    local t = U.loadTable(ATMOS_PATH)
    if t and atmos:fromTable(t) then U.log("air: %s", atmos:summary()) end
end

local function saveAtmos(atmos)
    if not atmos then return end
    U.saveTable(ATMOS_PATH, atmos:toTable())
    atmos.dirty = false
end

local function saveLearned(ctl)
    if app.fl then pcall(saveAtmos, app.fl.atmos) end
    local t = { fmt = LEARN_FMT }
    for _, k in ipairs(LEARN_KEYS) do t[k] = ctl[k] end
    U.saveTable(LEARN_PATH, t)
end

-- ------------------------------------------------------------ power

local function engineTimes()
    local e = app.cfg.ship.engine or {}
    local start = HW.feature("engine_auto_start") and (e.start_seconds or 3) or 0
    -- With an engine-running sense link, the clutch point is when the
    -- spool wait ends and the link gets checked; without one, the old
    -- fixed clutch_delay after the starter.
    local clutch = e.sense_side and (start + (e.sense_wait or 5)) or (start + (e.clutch_delay or 1))
    return start, clutch, math.max(e.boot_seconds or 5, clutch + 0.5)
end

local function beginBoot()
    if app.power ~= "off" then return end
    app.power, app.boot_t = "booting", 0
    app.boot_sense_checked, app.boot_sense_ok, app.boot_sense_warned = nil, nil, nil
    say("STARTING ENGINES")
    U.log("engine start")
end

local function powerOff(why)
    local fl = app.fl
    app.pending_goto = nil -- switched off before a dispatch got going: drop it
    app.calibrate_on_boot = nil -- switched off before calibration started: drop it
    if fl.ap then fl.ap:cancel("POWER OFF") fl.ap = nil end
    -- a summon survives a power cut: the engines start again and it carries on
    if app.lock and app.lock.mode == "summon" then app.pending_summon = { x = app.lock.x, z = app.lock.z } end
    HW.cutAll()
    HW.setClutch(false)
    HW.setStarter(false)
    app.power = "off"
    fl.phase = "parked"
    writeState("ground", fl.gear_down)
    saveLearned(fl.ctl)
    app.ui:invalidate()
    say("POWER OFF" .. (why and (" (" .. why .. ")") or ""))
    U.log("power off: %s", tostring(why))
end

local function bootTick(dt)
    app.boot_t = app.boot_t + dt
    local e = app.cfg.ship.engine or {}
    local start, clutch, total = engineTimes()
    if e.sense_side and not app.boot_sense_checked then
        app.boot_sense_checked = true
        if HW.engineRunning() then
            -- Already turning (power-off cuts the props, not the steam
            -- engine): skip the starter and the spool wait, go to clutch.
            app.boot_t = math.max(app.boot_t, clutch)
            U.log("engine sense: already running, starter skipped")
        end
    end
    if e.sense_side and not app.boot_sense_ok and app.boot_t >= clutch then
        if HW.engineRunning() then
            app.boot_sense_ok = true
            app.boot_failed = nil
            U.log("engine sense: on, engaging clutch")
        elseif start > 0 then
            app.boot_failed = true
            U.log("engine sense: off after spool wait, retrying starter")
            say("ENGINE NOT RUNNING: RETRYING STARTER", D.C.warn)
            app.boot_t = 0
        elseif not app.boot_sense_warned then
            app.boot_sense_warned = true
            app.boot_failed = true
            U.log("engine sense: off, waiting for the engine (no auto starter)")
            say("WAITING FOR ENGINE", D.C.warn)
        end
    end
    -- engine-start alarm: rings on the alarm loop until the sense link comes on
    HW.setAlarm(app.boot_failed and not app.boot_sense_ok and "urgent" or nil)
    HW.cutAll()
    HW.setStarter(app.boot_t < start)
    HW.setClutch(app.boot_t >= clutch and (not e.sense_side or app.boot_sense_ok))
    if app.boot_t < start then app.boot_step = "STARTER"
    elseif app.boot_t < clutch then app.boot_step = "SPINNING UP"
    else app.boot_step = "CLUTCH IN" end
    app.boot_frac = app.boot_t / total
    if app.boot_t >= total then
        HW.setStarter(false)
        app.power = "on"
        app.fl:boot("ground")
        app.ui:invalidate()
        if app.calibrate_on_boot then
            -- START CALIBRATION on the splash: take off hands-off into the
            -- trim calibration (the fullscreen cal screen takes over)
            app.calibrate_on_boot = nil
            app.fl:takeoff()
            say("CALIBRATION: KEEP HANDS OFF", D.C.accent)
            U.log("calibration: auto takeoff after boot")
        else
            say("ENGINES RUNNING: TAKE OFF WHEN READY", D.C.good)
            U.log("engines running, parked")
        end
    end
end

-- OFF button / LAND+OFF: airborne ships land first; a second press within
-- 3 s means "off now" (the ship will fall).
local function offRequest()
    local fl = app.fl
    if app.power ~= "on" then return end
    if app.lock and app.lock.mode == "summon" then return say("LOCKED BY ARTCORP", D.C.bad) end
    if fl.phase == "parked" or fl.phase == "estop" then return powerOff("button") end
    if app.off_armed and os.clock() - app.off_armed < 3 then
        app.off_armed = nil
        return powerOff("forced in flight")
    end
    app.off_armed = os.clock()
    fl:beginLanding({ shutdown = true })
    say("LANDING, THEN OFF (PRESS AGAIN = OFF NOW)", D.C.warn)
end

-- Software update, run in the EVENT loop (never the control loop: its timer
-- must not be eaten by http waits). Resolves the target commit (blank =
-- latest master), downloads install.lua at that commit to
-- v2/data/update_install.lua, drops the update_pending flag, and reboots:
-- boot.lua sees the flag and runs the installer in auto mode before the OS,
-- so the pilot never has to reach the ship computer to apply an update.
local UPDATE_REPO = "ADHyperActive/aeronautics_artcorp_os"
local function doUpdate(code)
    if app.updating then return end
    app.updating = true
    app.update_stage, app.update_frac = "RESOLVING COMMIT", 0.15
    local function fail(why)
        app.updating = false
        app.update_stage, app.update_frac = nil, nil
        pcall(fs.delete, "v2/data/update_install.lua")
        pcall(fs.delete, "v2/data/update_pending")
        say("UPDATE FAILED: " .. tostring(why), D.C.bad)
        U.log("update failed: %s", tostring(why))
    end
    local http = rawget(_G, "http")
    if type(http) ~= "table" or type(http.get) ~= "function" then
        return fail("HTTP API not available (enable http in CC config)")
    end
    code = tostring(code or ""):gsub("%s", ""):lower()
    if code ~= "" and (not code:match("^%x+$") or #code < 4) then
        return fail("bad commit code '" .. code .. "'")
    end
    say("UPDATE: FETCHING " .. (code ~= "" and code or "LATEST") .. "...", D.C.accent)
    local function get(url, headers)
        local resp, err, failResp = http.get(url, headers)
        if failResp then pcall(failResp.close) end
        if not resp then return nil, err end
        local body = resp.readAll()
        pcall(resp.close)
        return body
    end
    -- resolve via the API: raw branch URLs can serve a stale cached tree
    local body, err = get("https://api.github.com/repos/" .. UPDATE_REPO
        .. "/commits/" .. (code ~= "" and code or "master"),
        { ["User-Agent"] = "ArtCorpOS", Accept = "application/vnd.github+json" })
    if not body then return fail("resolve: " .. tostring(err)) end
    local sha = body:match('"sha"%s*:%s*"(%x+)"')
    if not sha then return fail("could not resolve commit") end
    app.update_stage, app.update_frac = "DOWNLOADING INSTALLER", 0.45
    local inst, err2 = get("https://raw.githubusercontent.com/" .. UPDATE_REPO .. "/" .. sha .. "/install.lua")
    if not inst then return fail("installer download: " .. tostring(err2)) end
    if not inst:find('local REF = "', 1, true) or not load(inst, "=update_install", "t", {}) then
        return fail("installer download corrupt")
    end
    app.update_stage, app.update_frac = "WRITING FILES", 0.8
    if not fs.exists("v2/data") then fs.makeDir("v2/data") end
    local f = fs.open("v2/data/update_install.lua", "w")
    if not f then return fail("cannot write installer") end
    f.write(inst) f.close()
    local g = fs.open("v2/data/update_pending", "w")
    if g then g.write(sha) g.close() end
    pcall(saveLearned, app.fl.ctl)
    app.update_stage, app.update_frac = "RESTARTING", 1
    U.log("update: installer at %s staged, restarting to apply", sha:sub(1, 12))
    say("UPDATE READY (" .. sha:sub(1, 8) .. ") - RESTARTING", D.C.good)
    app.reboot_at = os.clock() + 2 -- let the screen show it, then restart into boot.lua
end

-- ------------------------------------------------------------ tour
-- The feature walkthrough (ui.lua UI.TOUR): shown once, the first time the
-- normal screen comes up on the ground, then remembered in TOUR_PATH. The
-- "?" in the top bar replays it. It covers the controls, so it never opens
-- in the air and closes itself if the ship lifts off under it (the keys
-- still fly the ship).
local TOUR_PATH = ROOT .. "/data/tour_done"

local function inAir() return app.power == "on" and app.fl.phase ~= "parked" end

local function tourDone()
    app.tour_pending = false
    if not fs.exists(ROOT .. "/data") then fs.makeDir(ROOT .. "/data") end
    local f = fs.open(TOUR_PATH, "w")
    if f then f.write("1") f.close() end
end

local function tourTick()
    local ui = app.ui
    if ui.tour and inAir() then
        ui:tourEnd()
        app.tour_pending = not fs.exists(TOUR_PATH) -- not seen to the end: again on the ground
    end
    if app.tour_pending and not ui.tour and not inAir() then
        app.tour_pending = false
        ui:tourStart()
        U.log("tour shown")
    end
end

local function tourAct(a)
    local ui = app.ui
    if a == "tour:start" then
        if inAir() then return say("LAND FIRST: THE TOUR COVERS THE CONTROLS", D.C.warn) end
        return ui:tourStart()
    end
    if not ui.tour then return end
    if a == "tour:skip" then
        ui:tourEnd()
        tourDone()
        return say("TOUR CLOSED: TAP ? TO SEE IT AGAIN")
    end
    if a == "tour:next" and ui:tourNext() then
        tourDone()
        return say("TOUR DONE: HAPPY FLYING", D.C.good)
    end
end

-- ------------------------------------------------------------ actions

local ZOOMS = { false, 100, 500, 2500, 10000 }

local function confirmed(id)
    if app.confirm == id and os.clock() - app.confirm_t < 4 then
        app.confirm = nil
        return true
    end
    app.confirm, app.confirm_t = id, os.clock()
    return false
end

local function saveHere(name)
    local s = app.fl.est.s
    if not s.valid then return say("NO TELEMETRY", D.C.bad) end
    local ok, w = Nav.add(name, s.x, s.z, s.heading)
    if ok then
        say("SAVED " .. w.name, D.C.good)
        app.ui.sel = #Nav.list
    else
        say("SAVE FAILED: " .. tostring(w), D.C.bad)
    end
end

-- ------------------------------------------------------------ manual PID tuning
-- The SHIP tab's TUNE PID panel: +/- steps a gain by 15% per tap, applied
-- LIVE (the controllers read the shared tune table every tick). Tuned keys
-- persist to v2/data/tune_local.lua, which Config.load merges over
-- tune.lua at boot; DEFAULTS puts every tuned gain back and removes it.
local TUNE_LOCAL = ROOT .. "/data/tune_local.lua"
local TUNE_DEFS = {
    -- HOVER is special (see tuneStep): it steps the learned hover thrust
    -- itself, not a tune.lua number, and persists as manual_hover.
    { id = "hv", label = "HOVER", sec = "ship", key = "hover_throttle" },
    { id = "pk", label = "PITCH KP", sec = "attitude", key = "kp" },
    { id = "pd", label = "PITCH KD", sec = "attitude", key = "kd" },
    { id = "rk", label = "ROLL KP", sec = "attitude.roll", key = "kp" },
    { id = "rd", label = "ROLL KD", sec = "attitude.roll", key = "kd" },
    { id = "ki", label = "TRIM KI", sec = "attitude", key = "ki" },
    { id = "ag", label = "ALT GAIN", sec = "vertical", key = "alt_gain" },
    { id = "rp", label = "RATE P", sec = "vertical", key = "rate_gain" },
    { id = "ri", label = "RATE INT", sec = "vertical", key = "rate_int" },
}
Main.TUNE_DEFS = TUNE_DEFS

local function gainGet(tune, d)
    local s = tune
    for part in d.sec:gmatch("[^.]+") do s = s and s[part] end
    return s and s[d.key]
end

local function gainSet(tune, d, v)
    local s = tune
    for part in d.sec:gmatch("[^.]+") do
        if type(s[part]) ~= "table" then s[part] = {} end
        s = s[part]
    end
    s[d.key] = v
end

local function tuneDefaults()
    if not app.tune_defaults then
        local ok, t = pcall(dofile, ROOT .. "/tune.lua")
        app.tune_defaults = (ok and type(t) == "table") and t or {}
    end
    return app.tune_defaults
end

local function hoverDefault()
    local t = app.cfg and app.cfg.tune
    return t and t.ship and t.ship.hover_throttle or 3.25
end

local function tunedList()
    if not (app.cfg and app.cfg.tune) then return nil end
    local defs, out = tuneDefaults(), {}
    for _, d in ipairs(TUNE_DEFS) do
        if d.id == "hv" then
            out[#out + 1] = { id = d.id, label = d.label,
                value = app.fl and app.fl.ctl.hover, def = hoverDefault() }
        else
            out[#out + 1] = { id = d.id, label = d.label,
                value = gainGet(app.cfg.tune, d), def = gainGet(defs, d) }
        end
    end
    return out
end

local function saveTunedGains()
    local loc = {}
    for _, d in ipairs(TUNE_DEFS) do
        if d.id ~= "hv" then
            local v, dv = gainGet(app.cfg.tune, d), gainGet(tuneDefaults(), d)
            if v and dv and math.abs(v - dv) > 1e-12 then gainSet(loc, d, v) end
        end
    end
    -- Manual hover persists under its own key: tune_local's ship section is
    -- rebuilt from the ship config limits at boot (Config.build), so a
    -- tuned hover_throttle there would be overwritten. manual_hover is
    -- re-applied after the learned values load (see Main.run).
    local hv, hvDef = app.fl and app.fl.ctl.hover, hoverDefault()
    if hv and math.abs(hv - hvDef) > 1e-12 then loc.manual_hover = hv end
    if next(loc) == nil then pcall(fs.delete, TUNE_LOCAL)
    else U.saveTable(TUNE_LOCAL, loc) end
end

local function tuneStep(id, dir)
    local d
    for _, x in ipairs(TUNE_DEFS) do if x.id == id then d = x break end end
    if not d then return end
    if d.id == "hv" then
        -- step the LIVE learned hover (and the air model's baseline with
        -- it): this is the number holdLift/rate-lane actually fly on
        local def, cur = hoverDefault(), app.fl.ctl.hover
        local v = U.clamp(cur * (dir > 0 and 1.15 or 1 / 1.15), def * 0.25, def * 4)
        if v == cur then return say("HOVER" .. (dir > 0 and " AT MAX" or " AT MIN"), D.C.warn) end
        app.fl.ctl.hover = v
        app.fl.atmos.base_hover = v
        saveTunedGains()
        U.log("tune: HOVER = %.4g (default %.4g)", v, def)
        app.ui:invalidate()
        return say(string.format("HOVER %.3g (DEF %.3g)", v, def), D.C.accent)
    end
    local tune, def = app.cfg.tune, gainGet(tuneDefaults(), d)
    local cur = gainGet(tune, d)
    if not (cur and def) then return end
    local v = U.clamp(cur * (dir > 0 and 1.15 or 1 / 1.15), def * 0.25, def * 4)
    if v == cur then return say(d.label .. (dir > 0 and " AT MAX" or " AT MIN"), D.C.warn) end
    gainSet(tune, d, v)
    saveTunedGains()
    U.log("tune: %s = %.4g (default %.4g)", d.label, v, def)
    app.ui:invalidate()
    return say(string.format("%s %.3g (DEF %.3g)", d.label, v, def), D.C.accent)
end

-- ------------------------------------------------------------ numpad entry
-- Tapping a gain row in the tune panel opens its numpad subpage (one
-- numpad, reused for every gain; navbar taps exit it via UI:setTab).
-- HOVER enters RPM directly (0..256, converted to thrust at the ENTER
-- key); the other gains enter their plain value and clamp to
-- [default*0.25, default*4], the same band the +/- steppers enforce.
local function closePad()
    if app.ui then app.ui.numpadId = nil app.ui.numpadText = nil app.ui:invalidate() end
end

local function openPad(id)
    local list = tunedList()
    if not list then return end
    for _, g in ipairs(list) do
        if g.id == id then
            local text
            if id == "hv" then
                text = string.format("%d", U.clamp(math.floor((g.value or 0) / 15 * 256 + 0.5), 0, 256))
            else
                text = string.format("%.6g", g.value or 0)
            end
            app.ui.numpadId, app.ui.numpadText = id, text
            app.ui:invalidate()
            return
        end
    end
end

local function padEnter()
    local id, text = app.ui.numpadId, app.ui.numpadText or ""
    local v = tonumber(text)
    if not id or not v then return say("BAD VALUE", D.C.bad) end
    if id == "hv" then
        local rpm = U.clamp(math.floor(v + 0.5), 0, 256)
        local thrust = rpm / 256 * 15
        app.fl.ctl.hover = thrust
        app.fl.atmos.base_hover = thrust
        saveTunedGains()
        U.log("tune: HOVER = %d RPM (%.4g thrust, default %.4g)", rpm, thrust, hoverDefault())
        closePad()
        return say(string.format("HOVER %d RPM", rpm), D.C.accent)
    end
    local d
    for _, x in ipairs(TUNE_DEFS) do if x.id == id then d = x break end end
    if not d then return closePad() end
    local def = gainGet(tuneDefaults(), d)
    if not def then return closePad() end
    local cv = U.clamp(v, def * 0.25, def * 4)
    gainSet(app.cfg.tune, d, cv)
    saveTunedGains()
    U.log("tune: %s = %.4g (default %.4g)", d.label, cv, def)
    closePad()
    return say(string.format("%s %.3g (DEF %.3g)", d.label, cv, def), D.C.accent)
end

local function padAction(a)
    local ui = app.ui
    if not ui or not ui.numpadId then return end
    local key = a:sub(5)
    local text = ui.numpadText or ""
    if key == "cancel" then return closePad() end
    if key == "clear" then ui.numpadText = "" ui:invalidate() return end
    if key == "bs" then ui.numpadText = text:sub(1, -2) ui:invalidate() return end
    if key == "enter" then return padEnter() end
    if key == "." then
        if ui.numpadId ~= "hv" and text ~= "" and not text:find(".", 1, true) and #text < 8 then
            ui.numpadText = text .. "."
            ui:invalidate()
        end
        return
    end
    if key:match("^%d$") then
        local maxlen = ui.numpadId == "hv" and 3 or 8
        if #text < maxlen then ui.numpadText = text .. key ui:invalidate() end
    end
end

local function tuneReset()
    for _, d in ipairs(TUNE_DEFS) do
        if d.id == "hv" then
            local hvDef = hoverDefault()
            if app.fl then app.fl.ctl.hover = hvDef app.fl.atmos.base_hover = hvDef end
        else
            local dv = gainGet(tuneDefaults(), d)
            if dv then gainSet(app.cfg.tune, d, dv) end
        end
    end
    pcall(fs.delete, TUNE_LOCAL)
    U.log("tune: reset to defaults")
    app.ui:invalidate()
    return say("TUNING RESET TO DEFAULTS", D.C.good)
end

-- Pilot controls that would end, replace or land an ArtCorp summon.
local SUMMON_BLOCKED = { ["ap:cancel"] = true, ["ap:discovery"] = true, ["ctl:land"] = true, ["upd:open"] = true,
    ["ctl:estop"] = true, ["ctl:power"] = true, ["wp:fly"] = true }

local function act(a)
    if not a then return end
    local fl, ui = app.fl, app.ui
    if a == "bootcal" then app.calibrate_on_boot = true return beginBoot() end
    if a == "boot" then return beginBoot() end
    if a:match("^tour:") then return tourAct(a) end -- engines on or off
    if app.power ~= "on" then return end
    -- ArtCorp lock: a summoned ship can't be cancelled, landed, E-STOPped,
    -- switched off or sent elsewhere by the pilot; a grounded ship's E-STOP
    -- can't be cleared (only an ArtCorp remote RELEASE does that)
    if app.lock and app.lock.mode == "summon" and SUMMON_BLOCKED[a] then
        return say("LOCKED BY ARTCORP", D.C.bad)
    end
    if app.lock and app.lock.mode == "grounded" and a == "ctl:estop" and fl.phase == "estop" then
        return say("LOCKED BY ARTCORP", D.C.bad)
    end
    local tab = a:match("^tab:(.+)")
    if tab then return ui:setTab(tab) end

    local row = a:match("^wp:row:(%d+)")
    if row then
        local i = ui.scroll + tonumber(row) + 1
        if Nav.list[i] then ui.sel = i end
        return
    end
    if a == "wp:up" then ui.scroll = math.max(0, ui.scroll - 1) return end
    if a == "wp:down" then ui.scroll = math.min(math.max(#Nav.list - 6, 0), ui.scroll + 1) return end
    if a == "map:zoom" then
        local i = 1
        for k, z in ipairs(ZOOMS) do if (ui.zoom or false) == z then i = k end end
        ui.zoom = ZOOMS[i % #ZOOMS + 1] or nil
        return
    end
    if a == "wp:fly" then
        local w = Nav.list[ui.sel]
        if not w then return end
        if fl.lock and fl.lock.mode == "grounded" then return say("LOCKED BY ARTCORP", D.C.bad) end
        if fl.phase == "estop" or fl.phase == "unflip" then return say("NOT NOW: " .. fl.phase:upper(), D.C.bad) end
        if fl.phase == "landing" then fl:cancelLanding("") end
        fl.ap = AP.new(fl, w)
        ui:setTab("auto")
        return say("A/P TO " .. w.name, D.C.ap)
    end
    if a == "wp:del" then
        local w = Nav.list[ui.sel]
        if not w then return end
        if not confirmed("wp:del") then return say("TAP DELETE AGAIN FOR " .. w.name, D.C.warn) end
        if Nav.remove(ui.sel) then say("DELETED " .. w.name) else say("DELETE FAILED", D.C.bad) end
        return
    end
    if a == "wp:save" then
        if Link.online() then
            local ok, why = Link.ask({ { "NAME", "name" } }, function(v, err)
                if v then saveHere(v[1]) else say("KEYBOARD: " .. tostring(err), D.C.warn) end
            end)
            if not ok then saveHere("WP" .. (#Nav.list + 1)) end
        else
            saveHere("WP" .. (#Nav.list + 1))
        end
        return
    end
    if a == "wp:new" then
        if Link.pending then Link.cancel("CANCELLED") return say("KEYBOARD CANCELLED") end
        local ok, why = Link.ask({ { "X", "number" }, { "Z", "number" }, { "HEADING", "number" }, { "NAME", "name" } },
            function(v, err)
                if not v then return say("KEYBOARD: " .. tostring(err), D.C.warn) end
                local okw, w = Nav.add(v[4], tonumber(v[1]), tonumber(v[2]), tonumber(v[3]))
                say(okw and ("ADDED " .. w.name) or ("ADD FAILED: " .. tostring(w)), okw and D.C.good or D.C.bad)
            end)
        if ok then say("TYPE ON THE KEYBOARD COMPUTER") else say(why, D.C.bad) end
        return
    end
    if a == "ap:discovery" then
        fl.discovery = not fl.discovery
        if fl.ap then fl.ap.discovery = fl.discovery end
        say("CHUNK DISCOVERY " .. (fl.discovery and "ON (SLOW FOR CHUNK LOADING)" or "OFF"))
        app.ui:invalidate()
        return
    end
    if a == "ap:cancel" then
        if fl.ap then fl.ap:cancel("CANCELLED") fl.ap = nil fl:holdHere() say("A/P CANCELLED") end
        if fl.phase == "landing" and fl.land and fl.land.from_ap then fl:cancelLanding("A/P CANCELLED") end
        return
    end
    if a == "ctl:land" then
        if fl.phase == "parked" then fl:takeoff() return end
        if fl.phase == "landing" then return fl:cancelLanding() end
        if fl.takeoff_guard then return say("TAKING OFF") end
        if fl.ap then fl.ap:cancel("AUTO-LAND") fl.ap = nil end
        local ok, why = fl:beginLanding({})
        if not ok then say(why, D.C.warn) end
        return
    end
    if a == "ctl:gear" then
        if (fl.prox or 0) > 0 and fl.gear_down then return say("GROUND CLOSE: GEAR STAYS DOWN", D.C.warn) end
        fl:setGear(not fl.gear_down)
        return say("GEAR " .. (fl.gear_down and "DOWN" or "UP"))
    end
    if a == "ctl:mode" then local ok, m = fl:toggleMode() return say(ok and ("MODE " .. m) or m) end
    if a == "ctl:estop" then
        fl:setEstop(fl.phase ~= "estop")
        return
    end
    if a == "ctl:hold" then
        fl.t.hover.brake = not fl.t.hover.brake
        return say("AUTO BRAKE " .. (fl.t.hover.brake and "ON" or "OFF"))
    end
    if a == "ctl:rec" then return say(Rec.toggle(os.clock()) and "RECORDING" or "RECORDING STOPPED") end
    if a == "ctl:print" then
        local ok, why = Rec.print(app.cfg.name)
        return say(ok and "PRINTED" or ("PRINT: " .. tostring(why)), ok and D.C.good or D.C.warn)
    end
    if a == "upd:open" then
        if fl.phase ~= "parked" then return say("LAND FIRST: UPDATE RESTARTS THE OS", D.C.bad) end
        if app.updating or app.update_stage then return say("UPDATE ALREADY RUNNING", D.C.warn) end
        if Link.pending then return say("KEYBOARD BUSY", D.C.warn) end
        app.update_code = ""
        if Link.online() then
            app.update_stage, app.update_frac = "WAITING FOR COMMIT CODE", 0
            local ok, why = Link.ask({ { "COMMIT", "text" } }, function(v, err)
                if not v then
                    app.update_stage, app.update_frac = nil, nil
                    return say("KEYBOARD: " .. tostring(err), D.C.warn)
                end
                app.update_code = v[1] or ""
                os.queueEvent("art_update")
            end)
            if ok then return say("TYPE COMMIT ON KEYBOARD (ENTER = LATEST)") end
            say("KEYBOARD: " .. tostring(why) .. " - USING LATEST", D.C.warn)
        end
        os.queueEvent("art_update") -- the fetch itself runs in the event loop
        return
    end
    if a == "ctl:power" then
        if fl.phase ~= "parked" and fl.phase ~= "estop" then
            if not confirmed("ctl:power") then return say("AIRBORNE: TAP AGAIN TO CUT POWER", D.C.bad) end
        end
        return powerOff("button")
    end
    if a == "ship:reset" then
        local c = fl.ctl
        c:clearTrims() -- calibration needed again (hover hands-off)
        -- the measured air is KEPT: it belongs to the world, not the trims
        -- (wiping it left the ship ~11 % short of lift until relearned)
        saveLearned(c)
        return say("RESET: HOVER HANDS-OFF TO CALIBRATE")
    end
    if a == "ship:tune" then
        ui.tuneView = not ui.tuneView
        ui.numpadId = nil
        ui:invalidate()
        return
    end
    local open_id = a:match("^tune:open:(%w+)$")
    if open_id then openPad(open_id) return end
    if a:match("^pad:") then padAction(a) return end
    if a == "tune:default" then return tuneReset() end
    local tune_id, tune_dir = a:match("^tune:(%w+):([+-])$")
    if tune_id then return tuneStep(tune_id, tune_dir == "+" and 1 or -1) end
    -- world backup on a floppy in any disk drive on the network: waypoints,
    -- measured air, learned trims + hover (never the wiring: that is the
    -- repo's config and this computer's own peripheral names)
    if a == "ship:disksave" then
        saveLearned(fl.ctl) -- what was learned this flight goes on the disk too
        local n, why = ShipDisk.save({ ship = app.cfg.name, os = V.label })
        if not n then return say(why, D.C.bad) end
        return say(string.format("SAVED WORLD DATA TO DISK (%d FILES)", n), D.C.good)
    end
    if a == "ship:diskload" then
        if app.power == "on" and fl.phase ~= "parked" and fl.phase ~= "estop" then
            return say("LAND FIRST: LOADING RESTARTS THE OS", D.C.bad)
        end
        local m, why = ShipDisk.peek()
        if not m then return say(why, D.C.bad) end
        if not confirmed("ship:diskload") then
            return say("TAP AGAIN TO LOAD WORLD DATA FROM DISK", D.C.warn)
        end
        local ok, why2 = ShipDisk.load()
        if not ok then return say(why2, D.C.bad) end
        say(string.format("LOADED WORLD DATA (%d FILES): RESTARTING", #ok.files), D.C.good)
        app.reboot_at = os.clock() + 1.5 -- let the screen show it, then restart on it
        return
    end
end

-- ------------------------------------------------------------ ArtCorp remote

-- The ArtCorp lock, on disk so a shut-down ship stays shut down across a
-- reboot. mode = "grounded" (won't take off) or "summon" (flying to the CEO).
local LOCK_PATH = ROOT .. "/data/artcorp_lock.lua"

local function saveLock()
    if app.lock then U.saveTable(LOCK_PATH, app.lock) else pcall(fs.delete, LOCK_PATH) end
end

local function setLock(mode, reason, x, z, by)
    app.lock = { mode = mode, reason = reason, x = x, z = z, by = by, day = os.day and os.day() or 0 }
    app.fl.lock = app.lock
    saveLock()
end

local function clearLock()
    app.lock, app.fl.lock, app.pending_summon = nil, nil, nil
    saveLock()
end

-- Carry out one remote command. Returns the ship name on success (so the
-- remote's ack can show which ship obeyed), or false to refuse.
local function doRemote(cmd)
    local fl = app.fl
    if cmd.cmd == "unlock" then
        if fl.ap and fl.ap.locked then fl.ap:cancel("RELEASED") fl.ap = nil fl:holdHere() end
        clearLock()
        say("ARTCORP LOCK RELEASED", D.C.good)
        U.log("artcorp: unlocked by remote %s", tostring(cmd.by))
    elseif cmd.cmd == "estop" then
        if app.power == "on" and fl.phase ~= "parked" and fl.phase ~= "estop" then fl:setEstop(true) end
        setLock("grounded", "estop", nil, nil, cmd.by)
        say("ARTCORP OVERRIDE: E-STOP", D.C.bad)
        U.log("artcorp: E-STOP by remote %s", tostring(cmd.by))
    elseif cmd.cmd == "land" then
        setLock("grounded", "land", nil, nil, cmd.by)
        if app.power == "on" and fl.phase ~= "parked" and fl.phase ~= "estop" then
            fl:beginLanding({ shutdown = true, from_ap = true })
        end
        say("ARTCORP OVERRIDE: FORCED LANDING", D.C.bad)
        U.log("artcorp: force-land by remote %s", tostring(cmd.by))
    elseif cmd.cmd == "goto" then
        -- dispatch: a normal, cancelable trip to one of this ship's own
        -- waypoints (the pilot keeps full control)
        local w = Nav.list[tonumber(cmd.idx) or 0]
        if not w then return false, "NO SUCH WAYPOINT" end
        if app.lock then return false, "SHIP IS LOCKED" end
        if app.power ~= "on" then
            -- engines off: start them (the same sequence as the START
            -- button), then fly once they run (controlTick, pending_goto)
            app.pending_goto = w
            if app.power == "off" then beginBoot() end
            say("ARTCORP DISPATCH: STARTING ENGINES FOR " .. tostring(w.name), D.C.ap)
            U.log("artcorp: dispatched to %s by remote %s (starting engines)", tostring(w.name), tostring(cmd.by))
            app.ui:invalidate()
            return app.cfg.name
        end
        if fl.phase == "estop" or fl.phase == "unflip" then return false, "SHIP IN " .. fl.phase:upper() end
        if fl.phase == "landing" then fl:cancelLanding("") end
        fl.ap = AP.new(fl, w)
        say("ARTCORP DISPATCH: A/P TO " .. tostring(w.name), D.C.ap)
        U.log("artcorp: dispatched to %s by remote %s", tostring(w.name), tostring(cmd.by))
    elseif cmd.cmd == "summon" then
        if not (cmd.x and cmd.z) then return false, "NO COORDINATES" end
        setLock("summon", "summon", cmd.x, cmd.z, cmd.by)
        if app.power == "on" and fl.phase ~= "parked" then
            fl:remoteSummon(cmd.x, cmd.z)
        else
            app.pending_summon = { x = cmd.x, z = cmd.z } -- auto-boot and fly (below)
        end
        say(string.format("ARTCORP SUMMON: EN ROUTE TO %d, %d", cmd.x, cmd.z), D.C.bad)
        U.log("artcorp: summon to %s,%s by remote %s", tostring(cmd.x), tostring(cmd.z), tostring(cmd.by))
    else
        return false, "UNKNOWN COMMAND"
    end
    app.ui:invalidate()
    return app.cfg.name
end

local function initRemote()
    Remote.init({
        snapshot = function()
            local fl = app.fl
            local s = fl.est.s
            local wps = {}
            for i, w in ipairs(Nav.list) do
                if i > 16 then break end
                wps[i] = tostring(w.name)
            end
            local ap = fl.ap
            return {
                name = app.cfg.name, slot = app.cfg.slot, os = V.label,
                phase = (app.power == "on") and fl.phase or app.power,
                locked = app.lock and app.lock.reason or false,
                x = s and s.x, y = s and s.alt, z = s and s.z,
                heading = s and s.heading, speed = s and s.hspeed, gear = fl.gear_down,
                ap = ap and { name = ap.name, phase = ap.phase, dist = ap.dist, locked = ap.locked } or nil,
                wps = wps, nwps = #Nav.list,
            }
        end,
        onCommand = doRemote,
        waypoints = function() return Nav.list end,
    })
end

-- ------------------------------------------------------------ alerts

local function alerts()
    local fl, s, out, bad = app.fl, app.fl.est.s, {}, false
    local function add(level, text, hint)
        out[#out + 1] = { level = level, text = text, hint = hint }
        if level == "bad" then bad = true end
    end
    if (fl.ctl.calibrated or 0) == 0 and fl.phase == "flying" then
        add("info", fl.cal and "CALIBRATING: KEEP HANDS OFF" or "NOT CALIBRATED: HOVER HANDS-OFF",
            fl.cal and string.format("%d%%", math.floor((fl.cal.progress or 0) * 100)) or nil)
    end
    if app.lock then add("bad", "LOCKED BY ARTCORP", (tostring(app.lock.reason)):upper() .. " / REMOTE") end
    if fl.phase == "estop" then add("bad", "E-STOP: ALL LIFT CUT", "SPACE RESETS") end
    if fl.phase == "unflip" then add("bad", "UPSIDE DOWN: AUTO-UNFLIP", "HANDS OFF") end
    if not s.valid then add("bad", "NO SHIP TELEMETRY (CC:SABLE)", s.err and s.err:sub(1, 20)) end
    if #app.missing > 0 then add("bad", "MISSING: " .. table.concat(app.missing, " "):upper()) end
    if s.valid and (fl.prox or 0) > 0 and s.vs < -4 and fl.phase ~= "parked" then add("bad", "FAST DESCENT NEAR GROUND") end
    if fl.phase ~= "parked" and fl.ctl.margin < 1.5 then add("warn", "LOW LIFT MARGIN", string.format("%.1f/15", fl.ctl.margin)) end
    if (fl.rear_cap or 15) < 12 then add("warn", "REAR LIMITED: PITCH AUTHORITY", string.format("CAP %.0f", fl.rear_cap)) end
    if app.loop.ms and app.loop.ms > 65 then add("warn", "CONTROL LOOP SLOW", string.format("%.0f MS", app.loop.ms)) end
    if (app.disk or 1e9) < 50000 then add("warn", "DISK NEARLY FULL", string.format("%.0f KB", app.disk / 1024)) end
    if #app.errors > 0 then add("warn", "CODE ERROR: " .. app.errors[#app.errors]:sub(1, 34), "SHIP COMPUTER LOG") end
    if not Link.online() then add("info", "KEYBOARD COMPUTER OFFLINE", "OPTIONAL") end
    return out, bad
end

-- ------------------------------------------------------------ frame

local function model()
    local fl = app.fl
    if app.msg and os.clock() - app.msg_t > 6 then app.msg = nil end
    if app.confirm and os.clock() - app.confirm_t > 4 then app.confirm = nil end
    local list, bad = alerts()
    local ap
    if fl.ap then
        ap = fl.ap:status()
        ap.x, ap.z = fl.ap.wp.x, fl.ap.wp.z
    end
    return {
        power = app.power, boot_frac = app.boot_frac, boot_step = app.boot_step,
        name = app.cfg.name, fl = fl, s = fl.est.s, ap = ap,
        msg = app.msg, msg_color = app.msg_color, alerts = list, alerts_bad = bad,
        wps = Nav.list, kbd = Link.online(), kbd_prompt = Link.prompt(),
        rec = Rec.on, rec_t = Rec.duration(), rec_n = #Rec.samples,
        loop = app.loop, disk = app.disk, missing = app.missing,
        confirm = app.confirm, clutch = app.power == "on" and HW.feature("clutch"),
        last_ap = app.last_ap, tuned = tunedList(),
        update = app.update_stage and { stage = app.update_stage, frac = app.update_frac or 0 } or nil,
        hasSecond = app.second_mon ~= nil, alarm = HW.alarmKind(),
    }
end

-- ------------------------------------------------------------ loop

local function edge(k) return (app.keys[k] or 0) > 0 and not ((app.prev[k] or 0) > 0) end

-- Black box columns (v2/data/bb.txt, one line per control tick in flight).
-- t: clock s, dt: real tick s | alt vs | p r: pitch/roll deg, pr rr yr:
-- rates deg/s | hdg | u w: fwd/right speed | pP pD pI rP rD rI: pitch/roll
-- correction terms (prop units), dp dr: corrections sent | ysp: yaw rate
-- wanted (- = free), yu: yaw tilt demand | L*: prop levels written to the
-- relays | tilt | rear | ms: tick length, pose/vel/in/out: ms spent in those
-- calls (n = count) | ph/mode/ap/cal: phases | keys held
local BB_HEADER = "t dt ph mode ap cal alt vs p r pr rr hdg yr u w pP pD pI rP rD rI dp dr ysp yu"
    .. " LFL LFR LRL LRR tilt rear tick_ms pose_ms vel_ms in_ms/n out_ms/n keys"

local function f1(v) return v and string.format("%.1f", v) or "-" end
local function f2(v) return v and string.format("%.2f", v) or "-" end

local function blackBox(tick_ms)
    local fl = app.fl
    local s, c, o, st = fl.est.s, fl.ctl, fl.out or {}, HW.stats
    local a = c.dbg_att or {}
    local y = c.dbg_yaw
    local lv = fl.levels or {}
    local tl = o.tilt or {}
    local held = {}
    for k, v in pairs(app.keys or {}) do if (v or 0) > 0 and k ~= "PROX" then held[#held + 1] = k end end
    table.sort(held)
    U.bbHeader(BB_HEADER)
    U.bb(table.concat({
        string.format("%.2f", os.clock()), f2(app.dt), fl.phase, fl.mode,
        fl.ap and fl.ap.phase or "-", fl.calib and tostring(fl.calib.stage) or "-",
        f1(s.alt), f2(s.vs), f2(s.pitch), f2(s.roll), f1(s.pitch_rate), f1(s.roll_rate),
        f1(s.heading), f1(s.yaw_rate), f2(s.u), f2(s.w),
        f2(a.pP), f2(a.pD), f2(a.pI), f2(a.rP), f2(a.rD), f2(a.rI), f2(fl.last_dp), f2(fl.last_dr),
        y and f1(y.sp) or "-", y and f2(y.u) or "-",
        tostring(lv.FL or "-"), tostring(lv.FR or "-"), tostring(lv.RL or "-"), tostring(lv.RR or "-"),
        string.format("%d%d%d%d", tl.FL or 0, tl.FR or 0, tl.RL or 0, tl.RR or 0),
        string.format("%.0f%s", o.rear or 0, o.rear_rev and "R" or ""),
        string.format("%.0f", tick_ms), string.format("%.0f", st.pose_ms), string.format("%.0f", st.vel_ms),
        string.format("%.0f/%d", st.in_ms, st.in_n), string.format("%.0f/%d", st.out_ms, st.out_n),
        #held > 0 and table.concat(held, "+") or "-",
    }, " "), os.clock())
end

-- Every 10 s in flight: where the control loop's time goes (log.txt).
local function timingSummary(tick_ms)
    local tm = app.timing or { n = 0, dt = 0, dt_max = 0, tick = 0, pose = 0, vel = 0, inp = 0, out = 0, t0 = os.clock() }
    app.timing = tm
    local st = HW.stats
    tm.n = tm.n + 1
    tm.dt = tm.dt + (app.dt or DT)
    tm.dt_max = math.max(tm.dt_max, app.dt or DT)
    tm.tick, tm.pose, tm.vel = tm.tick + tick_ms, tm.pose + st.pose_ms, tm.vel + st.vel_ms
    tm.inp, tm.out = tm.inp + st.in_ms, tm.out + st.out_ms
    if os.clock() - tm.t0 >= 10 then
        local n = tm.n
        U.log("loop timing (%d ticks): tick every %.0f ms (max %.0f); per tick: %.0f ms working, of which pose and velocity calls %.0f/%.0f (fetched concurrently, so they overlap), relay reads %.0f, relay writes %.0f",
            n, tm.dt / n * 1000, tm.dt_max * 1000, tm.tick / n, tm.pose / n, tm.vel / n, tm.inp / n, tm.out / n)
        app.timing = nil
    end
end

local function controlTick()
    if app.reboot_at and os.clock() >= app.reboot_at then
        -- world data was loaded from disk: start again on it (learned values are
        -- NOT saved first, that would overwrite what was just loaded)
        U.log("restarting on the world data loaded from disk")
        U.bbFlush(os.clock())
        os.reboot()
    end
    tourTick()
    -- ArtCorp summon in progress: start the engine and fly to the CEO on our
    -- own, even straight out of a reboot. Nothing the pilot can do stops it.
    if app.pending_summon then
        if app.power == "off" then
            beginBoot()
        elseif app.power == "on" and app.fl.phase ~= "unflip" and not (app.fl.ap and app.fl.ap.locked) then
            app.fl:remoteSummon(app.pending_summon.x, app.pending_summon.z)
            app.pending_summon = nil
        end
    end
    -- a dispatch that arrived with the engines off: fly once they run
    if app.pending_goto and app.power == "on" then
        local w, fl = app.pending_goto, app.fl
        app.pending_goto = nil
        if app.lock then
            say("DISPATCH CANCELLED: SHIP IS LOCKED", D.C.bad)
        elseif fl.phase == "estop" or fl.phase == "unflip" then
            say("DISPATCH CANCELLED: " .. fl.phase:upper(), D.C.bad)
        else
            fl.ap = AP.new(fl, w)
            say("ARTCORP DISPATCH: A/P TO " .. tostring(w.name), D.C.ap)
        end
    end
    local tick_t0 = HW.now_ms()
    HW.resetStats()
    app.prev, app.keys = app.keys, HW.inputs()
    if edge("UP") then app.ui:cycleTab(-1) end
    if edge("DOWN") then app.ui:cycleTab(1) end
    if edge("OFF") then offRequest() end

    if app.power == "off" then
        HW.cutAll()
        HW.setClutch(false)
        if edge("SPACE") then beginBoot() end
        return
    elseif app.power == "booting" then
        bootTick(app.dt or DT)
        return
    end

    HW.setClutch(true) -- held while the OS is on: this is what couples the props
    HW.setStarter(false)
    app.fl:update(app.dt or DT, app.keys)
    if app.fl.save_learned then app.fl.save_learned = false saveLearned(app.fl.ctl) end
    local ph = app.fl.phase
    writeState((ph == "flying" or ph == "landing" or ph == "unflip") and "air" or "ground", app.fl.gear_down)
    for _, e in ipairs(app.fl.events) do
        if e.kind == "landed" then
            if e.ap then app.last_ap = "LAST ROUTE: ARRIVED AT " .. e.ap end
            if app.lock and app.lock.mode == "summon" then
                app.lock.mode = "grounded"
                saveLock()
                say("ARTCORP: SHIP DELIVERED AND LOCKED", D.C.bad)
            end
            if e.shutdown then powerOff("landed") end
        end
    end
    app.fl.events = {}
    if app.fl.ap and app.fl.ap.done then
        app.last_ap = "LAST ROUTE: " .. app.fl.ap.done
        app.fl.ap = nil
    end
    -- ArtCorp watchdog: while summoned, if the summon autopilot is not
    -- running (anything at all dropped it), start it again. Not during an
    -- unflip -- righting the ship comes first, the summon resumes after.
    if app.lock and app.lock.mode == "summon" and not app.pending_summon
        and not (app.fl.ap and app.fl.ap.locked) and app.fl.phase ~= "unflip" then
        U.log("artcorp: summon interrupted (phase %s): resuming", app.fl.phase)
        app.pending_summon = { x = app.lock.x, z = app.lock.z }
    end
    if app.fl.msg then
        say(app.fl.msg.text)
        app.fl.msg = nil
    end
    Rec.tick(os.clock(), app.fl.est.s)
    if app.fl.phase == "parked" then U.bbFlush(os.clock()) end
    -- measured air: to disk once a minute while it changes, summary to the log
    if app.fl.atmos.dirty and os.clock() - (app.atmos_t or 0) >= 60 then
        app.atmos_t = os.clock()
        pcall(saveAtmos, app.fl.atmos)
        U.log("air: %s", app.fl.atmos:summary())
    end
    if app.fl.phase ~= "parked" then
        local tick_ms = HW.now_ms() - tick_t0
        pcall(blackBox, tick_ms)
        timingSummary(tick_ms)
    end
    -- flight data, once a second while not parked: what the stabiliser saw
    -- and did (dp/dr = pitch/roll correction, prop units)
    local fl = app.fl
    if fl.phase ~= "parked" then
        local now = os.clock()
        if not app.fdr_t or now - app.fdr_t >= 1 then
            app.fdr_t = now
            local s, o, c = fl.est.s, fl.out, fl.ctl
            U.flightLog(string.format(
                "%s %s alt=%.1f vs=%.1f p=%.1f r=%.1f pr=%.1f rr=%.1f hdg=%.0f yr=%.1f u=%.1f w=%.1f "
                .. "dp=%.2f dr=%.2f FL=%.1f FR=%.1f RL=%.1f RR=%.1f tilt=%d%d%d%d rear=%.0f%s sign=%d/%d%s",
                fl.phase, fl.mode, s.alt or 0, s.vs or 0, s.pitch or 0, s.roll or 0, s.pitch_rate or 0,
                s.roll_rate or 0, s.heading or 0, s.yaw_rate or 0, s.u or 0, s.w or 0,
                fl.last_dp or 0, fl.last_dr or 0, o.FL or 0, o.FR or 0, o.RL or 0, o.RR or 0,
                o.tilt and o.tilt.FL or 0, o.tilt and o.tilt.FR or 0, o.tilt and o.tilt.RL or 0,
                o.tilt and o.tilt.RR or 0, o.rear or 0, o.rear_rev and "R" or "",
                c.pitch_sign or 1, c.roll_sign or 1, fl.calib and (" cal:" .. tostring(fl.calib.stage)) or ""))
        end
    end
end

-- The cockpit screen: the configured monitor, unless another attached
-- monitor is bigger (a monitor wall that came apart leaves the configured
-- name on one small piece). Every monitor seen is written to the log.
local function findSecondMonitor()
    local want = app.cfg.ship.peripherals.second_monitor
    app.second_name, app.second_mon = nil, nil
    if not want then return nil end
    local m = peripheral.wrap(want)
    if m and peripheral.getType(want) == "monitor" then
        app.second_name, app.second_mon = want, m
        U.log("second display %s connected", want)
        return m
    end
    U.log("second display %s: not a monitor / not connected", want)
    return nil
end

local function findMonitor()
    local want = app.cfg.ship.peripherals.main_monitor
    local best, best_name, best_area = nil, nil, -1
    for _, name in ipairs(peripheral.getNames()) do
        if peripheral.getType(name) == "monitor" and name ~= app.second_name then
            local m = peripheral.wrap(name)
            local ok, w, h = pcall(m.getSize)
            local area = ok and (w * h) or 0
            U.log("monitor %s: %sx%s cells%s", name, tostring(w), tostring(h),
                name == want and " (configured)" or "")
            if area > best_area or (area == best_area and name == want) then
                best, best_name, best_area = m, name, area
            end
        end
    end
    if not best and want then best, best_name = peripheral.wrap(want), want end
    if best_name and best_name ~= want then
        U.log("using %s instead of configured %s (bigger)", best_name, tostring(want))
    end
    app.mon_name = best_name
    app.main_mon = best
    return best
end

local function initScreen(mon)
    local ok, why = D.init(mon, app.cfg.tune.ui.palette)
    if ok then
        U.log("screen %s: %dx%d px, graphics %s, palette %s", tostring(app.mon_name), D.W, D.H,
            tostring(D.path), D.palette_ok and "v2" or "stock")
        if D.W < 300 or D.H < 180 then
            U.log("screen too small for the layout (need ~348x216 px)")
            say("SCREEN TOO SMALL: CHECK THE MONITOR BLOCKS", D.C.bad)
        end
    else
        U.log("screen %s: %s", tostring(app.mon_name), tostring(why))
    end
    print("monitor: " .. (ok and string.format("%dx%d px, %s", D.W, D.H, D.path) or tostring(why)))
    return ok
end

local function trace(err)
    return tostring(err) .. "\n" .. (debug and debug.traceback and debug.traceback("", 2) or "")
end

function Main.run(opts)
    opts = opts or {}
    -- No (or outdated / incomplete) peripheral assignments: the original
    -- OS's setup wizard on this computer's terminal names every relay and
    -- the monitor, then the OS starts on them. "stop" = Ctrl+T in it.
    local need, why = Wizard.needed(ROOT)
    if need then
        local r = Wizard.run(ROOT, { why = why })
        if r ~= "ready" then return r end
    end
    local cfg, err = Config.load(ROOT)
    if not cfg then error(err, 0) end
    app.cfg = cfg
    if not fs.exists(ROOT .. "/data") then fs.makeDir(ROOT .. "/data") end
    app.tour_pending = not fs.exists(TOUR_PATH)
    local f = fs.open(ROOT .. "/data/slot", "w")
    if f then f.write(cfg.slot) f.close() end

    if term.setTextColor then pcall(term.setTextColor, colors.cyan) end
    print("ArtCorp Flight OS " .. V.label)
    if term.setTextColor then pcall(term.setTextColor, colors.white) end
    print("  last fix: " .. V.note)
    print("  ship " .. cfg.name .. " (slot " .. cfg.slot .. ")")
    U.log("---- start (run %s) %s [%s] ship %s slot %s", tostring(opts.runs or 1), V.label, V.note,
        cfg.name, cfg.slot)
    if opts.recovered then U.log("restarted after: %s", tostring(opts.recovered)) end
    HW.init(cfg.ship)
    app.missing = HW.connect()
    if #app.missing > 0 then
        print("missing: " .. table.concat(app.missing, ", "))
        U.log("missing peripherals: %s", table.concat(app.missing, ", "))
        for key, name in pairs(cfg.ship.peripherals) do
            for _, m in ipairs(app.missing) do
                if m == key then U.log("  %s wants '%s'", key, tostring(name)) end
            end
        end
    end
    local seen = {}
    for _, n in ipairs(peripheral.getNames()) do seen[#seen + 1] = n .. "=" .. tostring(peripheral.getType(n)) end
    table.sort(seen)
    U.log("peripherals on the network: %s", #seen > 0 and table.concat(seen, ", ") or "none")
    -- Wiring check: what each relay face is RECEIVING right now (finds the
    -- face a sensor or a pilot key actually arrives on).
    local SIDES = { "top", "bottom", "left", "right", "front", "back" }
    for key, name in pairs(cfg.ship.peripherals) do
        local dev = HW.device(key)
        if dev and type(dev.getAnalogInput) == "function" then
            local parts = {}
            for _, side in ipairs(SIDES) do
                local ok, v = pcall(dev.getAnalogInput, side)
                parts[#parts + 1] = side .. "=" .. (ok and tostring(v) or "?")
            end
            U.log("relay %s (%s) inputs: %s", key, tostring(name), table.concat(parts, " "))
        end
    end
    local pc = cfg.ship.proximity or {}
    U.log("ground sensor is read from %s face '%s'", tostring(pc.input_key), tostring(pc.side))
    app.fl = Flight.new(cfg.tune, HW, cfg.ship)
    loadLearned(app.fl.ctl)
    app.fl.atmos.base_hover = app.fl.ctl.hover
    loadAtmos(app.fl.atmos)
    -- Manual hover from the TUNE PID panel beats the learned value (it is
    -- the pilot's explicit override) and re-aims the air model's baseline.
    local mh = app.cfg.tune.manual_hover
    if type(mh) == "number" then
        local hvDef = app.fl.ctl.t.ship.hover_throttle
        local hv = U.clamp(mh, hvDef * 0.25, hvDef * 4)
        app.fl.ctl.hover = hv
        app.fl.atmos.base_hover = hv
        U.log("tune: manual hover %.4g applied (default %.4g)", hv, hvDef)
    end
    app.lock = U.loadTable(LOCK_PATH)
    app.fl.lock = app.lock
    if app.lock then
        U.log("artcorp: ship is LOCKED (%s) by remote %s", tostring(app.lock.reason), tostring(app.lock.by))
        if app.lock.mode == "summon" then app.pending_summon = { x = app.lock.x, z = app.lock.z } end
    end
    initRemote()
    Nav.init(ROOT, cfg.slot)
    Link.open()
    app.ui = UI.new()
    findSecondMonitor() -- first: the main finder must not claim the big display
    local mon = findMonitor()
    if mon then
        initScreen(mon)
    else
        print("no monitor found: running headless")
        U.log("no monitor found")
    end
    -- Already in the air (restart after an error, chunk reload, reboot):
    -- take control at once instead of sitting on the splash with the props
    -- cut. On the ground the pilot starts the engines from the screen.
    -- Was the OS flying when it last stopped (error restart, chunk reload,
    -- reboot in the air)? Then take control at once instead of sitting on the
    -- start screen with the props cut. Otherwise the pilot starts the engines.
    local raw = HW.ship()
    local last = readState()
    app.state_where, app.state_gear = last.where, last.gear
    U.log("start: telemetry %s, ground sensor %d, last state %s", raw.ok and "ok" or tostring(raw.err),
        HW.proximity(), tostring(last.where))
    if raw.ok and last.where == "air" then
        app.power = "on"
        app.fl:boot("air", last.gear)
        HW.setClutch(true)
        say("AIRBORNE START: CONTROL RESUMED", D.C.warn)
        U.log("airborne start: control resumed")
    end
    if opts.recovered then
        app.errors[#app.errors + 1] = "RESTARTED AFTER: " .. tostring(opts.recovered)
        say("OS RESTARTED AFTER AN ERROR (SEE ALERT)", D.C.bad)
    end
    print("Ctrl+T (hold) on this computer stops the OS.")

    -- Three loops, each waiting only for its own events (parallel API).
    -- Monitor/relay/telemetry calls make CC suspend the calling loop until
    -- the call completes, and events arriving meanwhile are dropped FOR THAT
    -- LOOP. With one loop, the screen's refresh timer was regularly lost
    -- during a control tick and the screen never drew again; with separate
    -- loops every loop still receives its own timers.
    local running = true
    local actions = {} -- touches queued for the control loop

    local function controlLoop()
        local timer = os.startTimer(DT)
        HW.timer_pending = false
        HW.timer_id = timer
        local last_tick = os.clock()
        while running do
            local fired
            if HW.timer_pending then
                -- The timer armed before the last tick's work fired DURING
                -- that work (inside the telemetry fetch, which notes it in
                -- HW.timer_pending -- see hw.lua fetchParallel). The event
                -- was already consumed by the fetch's event loop, so pulling
                -- for it here would wait forever.
                HW.timer_pending = false
                fired = true
            else
                local e, id = os.pullEventRaw("timer")
                fired = e == "timer" and id == timer
            end
            if fired then
                local now = os.clock()
                local period = now - last_tick
                last_tick = now
                app.loop.ms = U.lowpass(app.loop.ms, period * 1000, period, 1)
                -- The REAL time since the last tick. Every peripheral call can
                -- make this loop wait for the game, so a tick takes 0.2 s or
                -- more on the ship, not the 0.05 s the timer asks for. v2.9 and
                -- v2.20 assumed 0.05 s: turn rates came out ~4x too big and
                -- every time constant ran ~4x slow.
                app.dt = U.clamp(period, DT, 0.5)
                -- Arm the next timer BEFORE the work, so its 50 ms overlaps
                -- the work instead of adding to it. Arming it afterwards made
                -- every period = work + 50 ms; with the two Sable telemetry
                -- calls each costing a server tick that was 50+50+50 = ~150 ms
                -- ("every 3 ticks"). The fetch is one tick now (hw.lua) and
                -- that tick is inside this timer's window, so the period is
                -- ~50 ms. If the work ever yields anywhere else, arm-after
                -- was the safe shape -- HW.ship's fetch is the only yield in
                -- a tick, and it records a timer that fires inside it.
                timer = os.startTimer(DT)
                HW.timer_id = timer
                while #actions > 0 do
                    local a = table.remove(actions, 1)
                    local ok2, err2 = xpcall(function() act(a) end, trace)
                    if not ok2 then print("[ACTION] " .. tostring(err2)) U.log("action error: %s", err2) end
                end
                local ok, err2 = xpcall(controlTick, trace)
                if not ok then
                    local first = tostring(err2):match("^[^\n]*")
                    if app.errors[#app.errors] ~= first then
                        app.errors[#app.errors + 1] = first
                        if #app.errors > 5 then table.remove(app.errors, 1) end
                        print("[ERROR] " .. first)
                        U.log("control error: %s", err2)
                    end
                end
                -- (timer already armed: an error never stops control)
            end
        end
    end

    local function wait(secs)
        local t = os.startTimer(secs)
        repeat local e, id = os.pullEventRaw("timer") until id == t or not running
    end

    local function screenLoop()
        local frames = 0
        while running do
            app.disk = fs.getFreeSpace("/")
            pcall(Link.tick, os.clock())
            if D.ok then
                local t0 = os.clock()
                local ok, err2 = xpcall(function() app.ui:render(model()) end, trace)
                if not ok then
                    local first = tostring(err2):match("^[^\n]*")
                    print("[UI] " .. first)
                    if app.last_ui_err ~= first then
                        app.last_ui_err = first
                        U.log("screen error: %s", err2)
                    end
                    app.ui:invalidate()
                else
                    frames = frames + 1
                    if frames == 1 or frames == 50 then
                        U.log("frame %d drawn (%s) in %.2f s", frames, app.power, os.clock() - t0)
                    end
                    if app.second_mon then
                        D.init(app.second_mon, app.cfg.tune.ui.palette)
                        local m2 = model()
                        m2.second = true
                        local ok2, err3 = xpcall(function() app.ui:render(m2) end, trace)
                        if not ok2 then
                            print("[UI2] " .. tostring(err3):match("^[^\n]*"))
                            U.log("second screen error: %s", err3)
                            app.ui:invalidate()
                        end
                        if app.main_mon then D.init(app.main_mon, app.cfg.tune.ui.palette) end
                    end
                end
            end
            wait(1 / math.max(cfg.tune.ui.fps, 1))
        end
    end

    -- speaker ringing lives here, off the control thread: the control loop
    -- only sets the alarm condition (HW.setAlarm), this loop ticks the
    -- pattern and calls playSound every 50 ms
    local function alarmLoop()
        while running do
            HW.alarmTick()
            local t = os.startTimer(0.05)
            local e, id
            repeat e, id = os.pullEventRaw("timer") until id == t or not running
        end
    end

    local function eventLoop()
        while running do
            local ev = { os.pullEventRaw() }
            local e = ev[1]
            if e == "monitor_touch" then
                -- In CC:Graphics pixel mode taps arrive as PIXEL positions
                -- (the log showed 168,128 on a 57x24-cell screen); in text
                -- mode they are character cells.
                local px, py
                if D.ok then px, py = ev[3] - 1, ev[4] - 1
                else px, py = (ev[3] - 1) * 6 + 3, (ev[4] - 1) * 9 + 4 end
                local a
                local mon = ev[2] == app.mon_name and "main" or ev[2] == app.second_name and "second" or nil
                if mon and D.ok then a = app.ui:touch(px, py, mon) end
                local what = a or (not mon and ("other monitor " .. tostring(ev[2]))
                    or (D.ok and "nothing there" or "no graphics"))
                if app.ui:repeated(a, os.clock()) then
                    what = what .. " (held: repeat ignored)"
                    a = nil
                end
                print(string.format("touch %d,%d -> %s", ev[3], ev[4], what))
                U.log("touch %s %d,%d -> %s", tostring(ev[2]), ev[3], ev[4], what)
                if a then actions[#actions + 1] = a end
            elseif e == "monitor_resize" then
                -- monitors can be rebuilt (CC logs "Monitor is malformed, resetting")
                U.log("monitor_resize %s", tostring(ev[2]))
                findSecondMonitor()
                local mon2 = findMonitor()
                if mon2 and initScreen(mon2) then app.ui:invalidate() end
            elseif e == "rednet_message" then
                pcall(Link.onRednet, ev[2], ev[3])
                pcall(Remote.onRednet, ev[2], ev[3])
            elseif e == "modem_message" then
                pcall(Link.onModem, ev[3], ev[4], ev[5])
            elseif e == "peripheral" or e == "peripheral_detach" then
                app.missing = HW.connect()
                Link.opened = {}
                Link.open()
                U.log("%s %s (missing now: %s)", e, tostring(ev[2]),
                    #app.missing > 0 and table.concat(app.missing, ", ") or "none")
                if e == "peripheral" and (not D.ok or peripheral.getType(ev[2]) == "monitor") then
                    findSecondMonitor()
                    local mon2 = findMonitor()
                    if mon2 and initScreen(mon2) then app.ui:invalidate() end
                end
            elseif e == "art_update" then
                doUpdate(app.update_code)
            elseif e == "key" then
                local k = keys.getName(ev[2]) or ""
                if k == "up" then app.ui:cycleTab(-1) elseif k == "down" then app.ui:cycleTab(1) end
            elseif e == "terminate" then
                running = false
                os.queueEvent("timer", -1) -- wake the other loops so they finish
            end
        end
    end

    parallel.waitForAny(eventLoop, controlLoop, screenLoop, alarmLoop)
    saveLearned(app.fl.ctl)
    D.shutdown()
    U.bbFlush(os.clock())
    U.log("stopped (terminate)")
    print("Flight OS stopped. Outputs keep their last values; reboot to start it again.")
end

return Main
