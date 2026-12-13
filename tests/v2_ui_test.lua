-- v2 UI tests: every screen renders without drawing errors, touches land on
-- the right actions, nothing overlaps the tab bar, quiet frames are cheap.
package.path = "./tests/v2/?.lua;" .. package.path
package.loaded.scene = nil
local SC = dofile("tests/v2/scene.lua").new()
local UI = require("ui")

local passed, failed = 0, 0
local function check(name, ok, detail)
    if ok then passed = passed + 1 else
        failed = failed + 1
        print("FAIL: " .. name .. (detail and (" -- " .. tostring(detail)) or ""))
    end
end

local W, H = SC.mon.W, SC.mon.H
local TAB_Y = H - 20
local worlds = { cruise = SC.cruise(), hover = SC.hover(), parked = SC.parked() }

local function frame(world, tab, extra)
    SC.ui:setTab(tab)
    SC.ui:invalidate()
    SC.ui:render(SC.base(world, extra))
end

-- splash + boot
SC.ui:render({ power = "off", name = "Atlas", fl = worlds.parked.fl, missing = { "aux_relay" } })
check("splash: START button", SC.ui:touch(W / 2, 128) == "boot", SC.ui:touch(W / 2, 128))
SC.ui:render({ power = "booting", boot_frac = 0.4, boot_step = "STARTER", name = "Atlas", fl = worlds.parked.fl, missing = {} })
check("booting: no touch targets", SC.ui:touch(W / 2, 128) == nil)
SC.ui.screen = nil

for _, wname in ipairs({ "cruise", "hover", "parked" }) do
    for _, t in ipairs(UI.TABS) do
        SC.mon.errors = {}
        local ok, err = pcall(frame, worlds[wname], t.id, { rec = true, rec_t = 61, rec_n = 12,
            alerts = { { level = "warn", text = "LOW LIFT MARGIN", hint = "1.0/15" } } })
        check("render " .. wname .. "/" .. t.id, ok, err)
        check("no draw errors " .. wname .. "/" .. t.id, #SC.mon.errors == 0, SC.mon.errors[1])
        for _, h in ipairs(SC.ui.hits) do
            if not h.action:match("^tab:") or t.id == "auto" then
                local inside = h.x >= 0 and h.y >= 0 and h.x + h.w <= W and (h.y + h.h <= TAB_Y or h.action:match("^tab:"))
                check("hit area clear of the tab bar " .. t.id .. " " .. h.action, inside,
                    string.format("%d,%d %dx%d", h.x, h.y, h.w, h.h))
            end
        end
        -- quiet frame: nothing changed, almost nothing redrawn
        local before = SC.mon.calls
        SC.ui:render(SC.base(worlds[wname], { rec = true, rec_t = 61, rec_n = 12,
            alerts = { { level = "warn", text = "LOW LIFT MARGIN", hint = "1.0/15" } } }))
        check("retained redraw " .. wname .. "/" .. t.id, SC.mon.calls - before <= 3, SC.mon.calls - before)
    end
end

-- tab bar touches
local tw = math.floor(W / #UI.TABS)
for i, t in ipairs(UI.TABS) do
    check("tab touch " .. t.id, SC.ui:touch((i - 1) * tw + tw / 2, H - 8) == "tab:" .. t.id)
end

-- touch coordinates from monitor cells (6x9 px) reach every CTRL button
frame(worlds.hover, "ctrl")
local seen = {}
for cy = 1, math.floor(H / 9) do
    for cx = 1, math.floor(W / 6) do
        local a = SC.ui:touch((cx - 1) * 6 + 3, (cy - 1) * 9 + 4)
        if a then seen[a] = true end
    end
end
for _, a in ipairs({ "ctl:land", "ctl:gear", "ctl:mode", "ctl:estop", "ctl:hold", "ctl:rec", "ctl:print", "upd:open", "ctl:power" }) do
    check("ctrl reachable by cell touch: " .. a, seen[a])
end

-- SHIP tab bottom row: SAVE DISK, LOAD DISK, RESET LEARNED VALUES (no slots)
frame(worlds.parked, "ship")
do
    local acts = {}
    for _, h in ipairs(SC.ui.hits) do acts[h.action] = h end
    check("ship: no SLOTS button", acts["ship:slots"] == nil)
    local sv, ld, rs = acts["ship:disksave"], acts["ship:diskload"], acts["ship:reset"]
    check("ship: SAVE DISK, LOAD DISK, RESET there", sv and ld and rs)
    if sv and ld and rs then
        check("ship: one row, left to right", sv.y == ld.y and ld.y == rs.y and sv.x < ld.x and ld.x < rs.x)
        check("ship: no overlap", sv.x + sv.w <= ld.x and ld.x + ld.w <= rs.x)
        check("ship: row clear of the tab bar", rs.y + rs.h <= TAB_Y and rs.x + rs.w <= W)
        for _, h in ipairs({ sv, ld, rs }) do
            check("ship: touch " .. h.action, SC.ui:touch(h.x + h.w / 2, h.y + h.h / 2) == h.action)
        end
    end
end

-- SHIP tab TUNE PID panel: steppers for every gain, BACK / DEFAULTS, all
-- clear of the tab bar, touches land on the right actions
do
    local tuned = {}
    for _, d in ipairs({ { "hv", "HOVER", 6 }, { "pk", "PITCH KP", 0.05 }, { "pd", "PITCH KD", 0.30 },
        { "rk", "ROLL KP", 0.03 }, { "rd", "ROLL KD", 0.12 }, { "ki", "TRIM KI", 0.005 },
        { "ag", "ALT GAIN", 0.8 }, { "rp", "RATE P", 1.2 }, { "ri", "RATE INT", 0.35 } }) do
        tuned[#tuned + 1] = { id = d[1], label = d[2], value = d[3], def = d[3] }
    end
    SC.ui:setTab("ship") -- a navbar tap exits any tune subpage...
    SC.ui.tuneView = true -- ...so open the panel after it, like main.lua does
    SC.mon.errors = {}
    local ok, err = pcall(function()
        SC.ui:invalidate()
        SC.ui:render(SC.base(worlds.parked, { tuned = tuned }))
    end)
    check("tune panel: renders", ok, err)
    check("tune panel: no draw errors", #SC.mon.errors == 0, SC.mon.errors[1])
    local acts = {}
    for _, h in ipairs(SC.ui.hits) do
        acts[h.action] = h
        if not h.action:match("^tab:") then
            check("tune panel: hit clear of tab bar " .. h.action,
                h.x >= 0 and h.y >= 0 and h.x + h.w <= W and h.y + h.h <= TAB_Y,
                string.format("%d,%d %dx%d", h.x, h.y, h.w, h.h))
        end
    end
    check("tune panel: steppers for every gain", acts["tune:hv:+"] and acts["tune:hv:-"]
        and acts["tune:pk:+"] and acts["tune:pk:-"]
        and acts["tune:ki:+"] and acts["tune:ri:+"] and acts["tune:ri:-"])
    check("tune panel: BACK and DEFAULTS there", acts["ship:tune"] and acts["tune:default"])
    if acts["tune:pk:+"] then
        local h = acts["tune:pk:+"]
        check("tune panel: touch +", SC.ui:touch(h.x + h.w / 2, h.y + h.h / 2) == "tune:pk:+")
    end
    if acts["tune:open:hv"] then
        local h = acts["tune:open:hv"]
        check("tune panel: row tap opens numpad", SC.ui:touch(h.x + 30, h.y + h.h / 2) == "tune:open:hv")
    end
    -- the numpad subpage itself: keypad hits, all clear of the tab bar
    SC.ui.numpadId, SC.ui.numpadText = "hv", "102"
    SC.ui:invalidate()
    local ok2, err2 = pcall(function() SC.ui:render(SC.base(worlds.parked, { tuned = tuned })) end)
    check("numpad: renders", ok2, err2)
    local pacts = {}
    for _, h in ipairs(SC.ui.hits) do
        pacts[h.action] = h
        if not h.action:match("^tab:") then
            check("numpad: hit clear of tab bar " .. h.action,
                h.x >= 0 and h.y >= 0 and h.x + h.w <= W and h.y + h.h <= TAB_Y,
                string.format("%d,%d %dx%d", h.x, h.y, h.w, h.h))
        end
    end
    check("numpad: keys there", pacts["pad:1"] and pacts["pad:0"] and pacts["pad:5"]
        and pacts["pad:enter"] and pacts["pad:cancel"] and pacts["pad:bs"] and pacts["pad:clear"])
    check("numpad: no decimal key for HOVER RPM", pacts["pad:."] == nil)
    if pacts["pad:5"] then
        local h = pacts["pad:5"]
        check("numpad: touch digit", SC.ui:touch(h.x + h.w / 2, h.y + h.h / 2) == "pad:5")
    end
    if pacts["pad:enter"] then
        local h = pacts["pad:enter"]
        check("numpad: touch ENTER", SC.ui:touch(h.x + h.w / 2, h.y + h.h / 2) == "pad:enter")
    end
    SC.ui.numpadId = nil
    SC.ui.tuneView = false
    frame(worlds.parked, "ship")
    local back = {}
    for _, h in ipairs(SC.ui.hits) do back[h.action] = h end
    check("ship: TUNE PID button back on the normal tab", back["ship:tune"] ~= nil)
end

-- RPM display scale + prop bar colours (green forward, blue reverse,
-- red fault = full commanded but not climbing)
do
    local C = SC.D.C
    check("rpmOf: 0 / 7.5 / 15 -> 0 / 128 / 256",
        UI.rpmOf(0) == 0 and UI.rpmOf(7.5) == 128 and UI.rpmOf(15) == 256)
    check("rpmOf: clamped to the -256..256 scale", UI.rpmOf(99) == 256 and UI.rpmOf(-99) == -256)
    check("rpmOf: negative thrust shows negative RPM", UI.rpmOf(-7.5) == -128)
    check("propColor: forward is green",
        UI.propColor("FL", { FL = 6 }, { valid = true, vs = 0 }, { phase = "flying" }) == C.good)
    check("propColor: full but sinking is red fault",
        UI.propColor("FL", { FL = 15 }, { valid = true, vs = -2 }, { phase = "flying" }) == C.bad)
    check("propColor: full and climbing is green",
        UI.propColor("FL", { FL = 15 }, { valid = true, vs = 3 }, { phase = "flying" }) == C.good)
    check("propColor: unflip reverse is blue",
        UI.propColor("FL", { FL = 15 }, { valid = true, vs = -2 }, { phase = "unflip" }) == C.blue)
    check("propColor: negative demand is blue",
        UI.propColor("FL", { FL = -6 }, { valid = true, vs = 0 }, { phase = "flying" }) == C.blue)
    check("propColor: parked never faults",
        UI.propColor("FL", { FL = 15 }, { valid = true, vs = -2 }, { phase = "parked" }) == C.good)
end

-- calibration banner: live on any tab while trim cal / hover sweep runs
do
    local ui = SC.ui
    local fl = worlds.hover.fl
    local function capture(fn)
        local texts = {}
        local realText = SC.D.text
        SC.D.text = function(x, y, t, ...) texts[#texts + 1] = tostring(t) return realText(x, y, t, ...) end
        local ok, err = pcall(fn)
        SC.D.text = realText
        return ok, err, texts
    end
    local function has(texts, needle)
        for _, t in ipairs(texts) do if t:find(needle, 1, true) then return true end end
        return false
    end
    local hist = {}
    for i = 1, 20 do hist[i] = { 0.1, -0.05, 0.01, 0.5, 0.4 } end
    fl.cal = { t = 25, need = 40, cap = 120, progress = 25 / 120, eta = 15, etaMax = 95,
        hist = hist, spread = 0.02, att = 0.8 }
    local ok, err, texts = capture(function() frame(worlds.hover, "fly") end)
    check("calscreen: trim renders fullscreen", ok, err)
    check("calscreen: trim state card and ETA",
        has(texts, "TRIM") and has(texts, "ETA") and has(texts, "0:15"),
        table.concat(texts, " | "))
    check("calscreen: trim detail shows lean/spread",
        has(texts, "LEAN") and has(texts, "SPREAD 0.020/0.040"), table.concat(texts, " | "))
    check("calscreen: fly gauges replaced while calibrating",
        not has(texts, "TARGET ALT") and not has(texts, "ALTITUDE"), table.concat(texts, " | "))
    check("calscreen: tab bar removed while calibrating",
        not has(texts, "CTRL") and has(texts, "TRIM CALIBRATION"), table.concat(texts, " | "))
    fl.cal = nil
    fl.sweep = { stage = "probe", level = 40, alt0 = 150, home_rpm = 102,
        acc = -0.8, acct = 1.0, elapsed = 30, eta = 90, probes = 3,
        below = { rpm = 30, acc = -0.8 } }
    local ok3, err3, texts3 = capture(function() frame(worlds.hover, "fly") end)
    check("calscreen: sweep renders fullscreen", ok3, err3)
    check("calscreen: sweep state, probe level and bracket",
        has(texts3, "SWEEP") and has(texts3, "PROBE 40 RPM") and has(texts3, "B 30 -0.8"),
        table.concat(texts3, " | "))
    check("calscreen: sweep ETA", has(texts3, "ETA") and has(texts3, "1:30"), table.concat(texts3, " | "))
    check("calscreen: fly gauges replaced during sweep",
        not has(texts3, "TARGET ALT") and not has(texts3, "ALTITUDE"), table.concat(texts3, " | "))
    fl.sweep = nil
    fl.sweep_pending = true
    local _, _, texts5 = capture(function() frame(worlds.hover, "fly") end)
    check("calscreen: pending shows landing text", has(texts5, "LANDING - SWEEP STARTS ON GROUND"),
        table.concat(texts5, " | "))
    fl.sweep_pending = nil
    ui.calShown = nil
    ui:invalidate()
end

-- the start screen is titled with the ship's name, ATLAS, whatever the config says
do
    local ui = SC.ui
    ui.screen = nil
    local texts = {}
    local realText = SC.D.text
    SC.D.text = function(x, y, t, ...) texts[#texts + 1] = tostring(t) return realText(x, y, t, ...) end
    local ok, err = pcall(ui.render, ui, SC.base(worlds.parked, { power = "off", name = "Some Other Name" }))
    SC.D.text = realText
    check("splash: renders", ok, err)
    local atlas, other = false, false
    for _, t in ipairs(texts) do
        if t == "ATLAS" then atlas = true end
        if t:upper():find("SOME OTHER NAME", 1, true) then other = true end
    end
    check("splash: titled ATLAS", atlas and not other, table.concat(texts, " | "))
    check("splash: START still there", ui:touch(W / 2, 128) == "boot")
    ui.screen = nil
end

-- update popup: stage + progress while an update is fetched in the background
do
    local ui = SC.ui
    local texts = {}
    local realText = SC.D.text
    SC.D.text = function(x, y, t, ...) texts[#texts + 1] = tostring(t) return realText(x, y, t, ...) end
    local ok, err = pcall(ui.render, ui,
        SC.base(worlds.hover, { update = { stage = "DOWNLOADING INSTALLER", frac = 0.45 } }))
    SC.D.text = realText
    local function has(needle)
        for _, t in ipairs(texts) do if t:find(needle, 1, true) then return true end end
        return false
    end
    check("updpop: renders", ok, err)
    check("updpop: title, stage and percent",
        has("UPDATING OS") and has("DOWNLOADING INSTALLER") and has("45%"), table.concat(texts, " | "))
    ui:invalidate()
end

-- uncalibrated: the start screen offers START CALIBRATION first (with a
-- plain START ENGINES escape underneath); calibrated ships just START ENGINES
do
    local ui = SC.ui
    local ctl = worlds.parked.fl.ctl
    local function splashTexts()
        ui.screen = nil
        ui:invalidate()
        local texts = {}
        local realText = SC.D.text
        SC.D.text = function(x, y, t, ...) texts[#texts + 1] = tostring(t) return realText(x, y, t, ...) end
        local ok, err = pcall(ui.render, ui, SC.base(worlds.parked, { power = "off" }))
        SC.D.text = realText
        return ok, err, texts
    end
    local function has(texts, needle)
        for _, t in ipairs(texts) do if t:find(needle, 1, true) then return true end end
        return false
    end
    ctl.calibrated = 1
    local _, _, calTexts = splashTexts()
    check("splash cal: calibrated ship gets no START CALIBRATION", not has(calTexts, "START CALIBRATION"),
        table.concat(calTexts, " | "))
    ctl.calibrated = 0
    local ok, err, texts = splashTexts()
    check("splash cal: uncalibrated render", ok, err)
    check("splash cal: START CALIBRATION offered", has(texts, "START CALIBRATION"), table.concat(texts, " | "))
    check("splash cal: primary tap is bootcal", ui:touch(W / 2, 128) == "bootcal", ui:touch(W / 2, 128))
    check("splash cal: START ENGINES escape below", ui:touch(W / 2, 163) == "boot", ui:touch(W / 2, 163))
    ctl.calibrated = 1 -- scene worlds are calibrated (see scene.lua)
    ui.screen = nil
    ui:invalidate()
end

-- the tour's first step says to open the steam engine's water valve
check("tour: step 1 is START with the water valve", UI.TOUR[1].screen == "splash"
    and UI.TOUR[1].text:find("WATER INPUT VALVE", 1, true) ~= nil)
check("tour: no SLOTS step", (function()
    for _, st in ipairs(UI.TOUR) do if st.title == "SLOTS" then return false end end
    return true
end)())

-- the "?" in the top bar replays the tour
frame(worlds.parked, "fly")
check("top bar: ? starts the tour", SC.ui:touch(W - 6, 6) == "tour:start", SC.ui:touch(W - 6, 6))

-- the tour: every step on the engines-off ship (where it first shows)
do
    local ui = SC.ui
    local D = SC.D
    local m = SC.base(worlds.parked, { power = "off" })
    ui:setTab("nav")
    ui:tourStart()
    check("tour: no taps before it is drawn", ui:touch(W / 2, 128) == nil)
    local overlap = function(a, b)
        return a.x < b.x + b.w and b.x < a.x + a.w and a.y < b.y + b.h and b.y < a.y + a.h
    end
    for i, st in ipairs(UI.TOUR) do
        SC.mon.errors = {}
        local ok, err = pcall(ui.render, ui, m)
        check("tour " .. i .. ": renders", ok, err)
        check("tour " .. i .. ": no draw errors", #SC.mon.errors == 0, SC.mon.errors[1])
        local t = ui.tour
        local r = t and t.rect
        check("tour " .. i .. ": element found on screen", r and r.w > 0 and r.h > 0 and r.x >= 0 and r.x + r.w <= W
            and r.y >= 0 and r.y + r.h <= H and r.h < H - 40, r and string.format("%d,%d %dx%d", r.x, r.y, r.w, r.h))
        local acts, pop = {}, nil
        for _, h in ipairs(t and t.hits or {}) do
            acts[h.action] = h
            check("tour " .. i .. ": button on screen " .. h.action, h.x >= 0 and h.y >= 0 and h.x + h.w <= W and h.y + h.h <= H)
            check("tour " .. i .. ": button clear of the element " .. h.action, not overlap(h, r))
        end
        check("tour " .. i .. ": NEXT and SKIP only", acts["tour:next"] and acts["tour:skip"] and #t.hits == 2)
        -- dimmed around the element, bright inside it
        local fb = SC.mon.fb
        local inside = fb[(r.y + math.floor(r.h / 2)) * W + r.x + math.floor(r.w / 2)]
        check("tour " .. i .. ": element stays bright", inside < 16, inside)
        local dimmed, total = 0, 0
        for y = 0, H - 1, 7 do
            for x = 0, W - 1, 7 do
                local p = { x = x, y = y, w = 1, h = 1 }
                if not overlap(p, { x = r.x - 3, y = r.y - 3, w = r.w + 6, h = r.h + 6 }) then
                    local hitPop = false
                    for _, h in ipairs(t.hits) do if overlap(p, h) then hitPop = true end end
                    if not hitPop then
                        total = total + 1
                        if fb[y * W + x] >= 16 then dimmed = dimmed + 1 end
                    end
                end
            end
        end
        check("tour " .. i .. ": the rest is dimmed", dimmed / total > 0.6, string.format("%d/%d", dimmed, total))
        -- a tap on the element itself (or anywhere off the popup) does nothing
        check("tour " .. i .. ": tap on the element blocked", ui:touch(r.x + 1, r.y + 1) == nil)
        local before = SC.mon.calls
        ui:render(m)
        check("tour " .. i .. ": quiet frame cheap", SC.mon.calls - before <= 3, SC.mon.calls - before)
        local h = acts["tour:next"]
        check("tour " .. i .. ": NEXT reachable", h and ui:touch(h.x + 2, h.y + 2) == "tour:next")
        local done = ui:tourNext()
        check("tour " .. i .. ": last NEXT ends it", done == (i == #UI.TOUR))
    end
    check("tour: over, back on the tab it started from", ui.tour == nil and ui.tab == "nav", ui.tab)
    ui:invalidate()
    ui:render(SC.base(worlds.parked))
    check("tour: normal taps back", ui:touch(W - 6, 6) == "tour:start")
    -- SKIP ends it on any step; the splash comes back when the engines are off
    ui:tourStart()
    ui:render(m)
    ui:tourNext()
    ui:render(m)
    ui:tourEnd()
    ui:render(m)
    check("tour: after it the splash is back", ui:touch(W / 2, 128) == "boot", ui:touch(W / 2, 128))
    -- 16-colour monitors: dimming falls back to darker colours of the 16
    check("dim colours: every colour has a darker one", (function()
        for _, c in pairs(D.C) do if D.dim_map[c] == nil then return false end end
        return true
    end)())
end

check("wrap: lines fit", (function()
    for _, l in ipairs(UI.wrap(string.rep("ABCDEFG ", 30), 20)) do if #l > 20 then return false end end
    return #UI.wrap("A VERYVERYVERYLONGWORDINDEED", 10) == 4
end)())

-- the palette is set on init
check("palette applied", SC.mon.palette[0] ~= nil and SC.mon.palette[15] ~= nil)

-- monitor WITHOUT CC:Graphics methods: drawing must go through term.redirect
do
    local D = SC.D
    local real = SC.mon
    local plain = {
        setTextScale = function() end,
        getSize = real.getSize,
        setBackgroundColor = function() end, clear = function() end,
        setCursorPos = function() end, setTextColor = function() end, write = function() end,
    }
    local target = nil
    local savedTerm = term
    term = {
        redirect = function(t) local o = target target = t return o end,
        setGraphicsMode = function(m) assert(target == plain, "not redirected") return real.setGraphicsMode(m) end,
        drawPixels = function(...) assert(target == plain, "not redirected") return real.drawPixels(...) end,
        setFrozen = function(...) return real.setFrozen(...) end,
        setPaletteColor = function(...) return real.setPaletteColor(...) end,
        nativePaletteColour = function() return 0, 0, 0 end,
    }
    real.errors = {}
    local ok = D.init(plain, true)
    check("redirect path: init ok", ok and D.path == "redirect", tostring(D.path))
    local before = real.calls
    local rok, rerr = pcall(frame, worlds.hover, "ctrl")
    check("redirect path: renders", rok and real.calls > before, rerr)
    check("redirect path: no draw errors", #real.errors == 0, real.errors[1])
    check("redirect path: taps work", SC.ui:touch(W / 2, H - 8) ~= nil)
    check("redirect path: terminal restored", target == nil)
    -- no graphics at all: init reports failure (and v2 runs headless)
    term = { redirect = function(t) return nil end, nativePaletteColour = term.nativePaletteColour }
    _G.colors = { black = 32768, red = 16384, white = 1 }
    check("no graphics: init fails cleanly", D.init(plain, true) == false)
    term = savedTerm
    D.init(real, true)
end

-- held right-click: the same button repeating within 0.5 s counts once
do
    local u = UI.new and UI.new() or setmetatable({}, { __index = UI })
    check("touch repeat: first tap passes", not u:repeated("ctl:land", 10.0))
    check("touch repeat: held repeat dropped", u:repeated("ctl:land", 10.2))
    check("touch repeat: still held, still dropped", u:repeated("ctl:land", 10.4))
    check("touch repeat: a new tap later passes", not u:repeated("ctl:land", 11.5))
    check("touch repeat: another button passes", not u:repeated("ctl:gear", 11.6))
    check("touch repeat: empty spot never filtered", not u:repeated(nil, 11.7))
end

-- obstacle popup: renders with a terrain threat on the flight model
do
    worlds.hover.fl.terrain = { key = "sensor_fwd_left", dist = 120, block = "minecraft:stone", react = 190 }
    SC.mon.errors = {}
    local ok, err = pcall(frame, worlds.hover, "fly")
    check("terrain popup: renders", ok, err)
    check("terrain popup: no draw errors", #SC.mon.errors == 0, SC.mon.errors[1])
    -- the popup draws directly every frame (retained cards repaint over a
    -- cached part): a second frame must still render cleanly on top
    local ok2, err2 = pcall(function() SC.ui:render(SC.base(worlds.hover)) end)
    check("terrain popup: repainted over cards every frame", ok2, err2)
    worlds.hover.fl.terrain = nil
    SC.ui:invalidate()
end

-- second display pass: status strip renders, touches route by target monitor
do
    worlds.hover.fl.terrain = { key = "sensor_fwd_left", dist = 42, block = "minecraft:stone", react = 190 }
    SC.ui:setTab("fly")
    SC.ui:render(SC.base(worlds.hover))
    local m2 = SC.base(worlds.hover)
    m2.second = true
    SC.mon.errors = {}
    local okS, errS = pcall(SC.ui.render, SC.ui, m2)
    check("second display: renders with status strip", okS, errS)
    check("second display: no draw errors", #SC.mon.errors == 0, SC.mon.errors[1])
    check("second display: touches route to second hits", SC.ui:touch(W / 2, H - 8, "second") ~= nil)
    check("second display: main hits still route", SC.ui:touch(W / 2, H - 8, "main") ~= nil)
    -- splash (power off): START must route from BOTH displays (the splash
    -- branch previously discarded the second pass's hits)
    local mOff = SC.base(worlds.parked)
    mOff.power = "off"
    SC.ui:render(mOff)
    local mOff2 = SC.base(worlds.parked)
    mOff2.power = "off"
    mOff2.second = true
    local okOff, errOff = pcall(SC.ui.render, SC.ui, mOff2)
    check("second display: splash renders", okOff, errOff)
    check("second display: splash START routes (second)", SC.ui:touch(W / 2, 128, "second") == "boot",
        SC.ui:touch(W / 2, 128, "second"))
    check("second display: splash START routes (main)", SC.ui:touch(W / 2, 128, "main") == "boot",
        SC.ui:touch(W / 2, 128, "main"))
    worlds.hover.fl.terrain = nil
    SC.ui:invalidate()
end

print(string.format("v2_ui_test: %d passed, %d failed", passed, failed))
if failed > 0 then error("v2_ui_test FAILED", 0) end
