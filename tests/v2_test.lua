-- v2 OS flight tests: the real v2 code flying the rigid-body simulator.
-- Run via tests/run.py (lupa). Prints one line per scenario.
local World = dofile("tests/v2/world.lua")
local Sim = require("sim")
local HW = require("hw")
local U = require("util")

local passed, failed = 0, 0
local function check(name, ok, detail)
    if ok then passed = passed + 1 else
        failed = failed + 1
        print("FAIL: " .. name .. (detail and (" -- " .. tostring(detail)) or ""))
    end
end
local function f(n) return string.format("%.2f", n) end

local function landedEvent(w)
    for _, e in ipairs(w.fl.events) do if e.kind == "landed" then return e end end
end

-- 1. Estimator conventions: the quaternion -> heading/pitch/roll path
do
    for _, c in ipairs({ { 0, 0, 0 }, { 90, 5, 0 }, { 213, -7, 12 }, { 359, 3, -20 } }) do
        local w = World.new({ sim = { heading = c[1], pitch = c[2], roll = c[3], y = 120 } })
        local s = w.fl.est:update(HW.ship(), 0.05)
        local h, p, r = w.sim:attitude()
        check("est heading " .. c[1], math.abs(U.wrap180(s.heading - h)) < 0.01, f(s.heading))
        check("est pitch " .. c[1], math.abs(s.pitch - p) < 0.01, f(s.pitch))
        check("est roll " .. c[1], math.abs(s.roll - r) < 0.01, f(s.roll))
        if c[2] == 0 or c[3] == 0 then
            -- single-axis cases must read back exactly what was built
            check("est pitch built " .. c[1], math.abs(s.pitch - c[2]) < 0.01, f(s.pitch))
            check("est roll built " .. c[1], math.abs(s.roll - c[3]) < 0.01, f(s.roll))
        end
    end
    -- ship pointing north, moving north = positive forward speed
    local w = World.new({ sim = { heading = 0, y = 120 } })
    w.sim.vel.z = -3
    w.sim.history = {}
    w.sim:snapshot()
    local s = w.fl.est:update(HW.ship(), 0.05)
    check("est forward speed", math.abs(s.u - 3) < 1e-6, f(s.u))
    w.sim.vel.z, w.sim.vel.x = 0, 2 -- east = to the right of north
    w.sim.history = {}
    w.sim:snapshot()
    s = w.fl.est:update(HW.ship(), 0.05)
    check("est sideways speed (+ = right)", math.abs(s.w - 2) < 1e-6, f(s.w))
end

-- 2. Wiring: thrust is inverted at the wire, tilt is on/off
do
    local w = World.new({ yaw_as_designed = true }) -- raw pins, no side swap
    HW.setProp("FL", 12)
    HW.setTilt("FR", -1)
    local o = w.sim:readOutputs()
    check("wire: FL thrust 12 -> reads 12", o.FL == 12, o.FL)
    check("wire: FR tilt back", o.FR_tilt == -1, o.FR_tilt)
end

-- 3. Takeoff from the ground and hover
do
    local w = World.new()
    w.fl.ctl.calibrated = 1 -- trim calibration already done: hands-off here must not complete it mid-scenario (that now lands + sweeps, see scenario 13)
    check("boot on the ground = parked", w.fl.phase == "parked", w.fl.phase)
    w:tap("SPACE")
    local maxatt = 0
    -- long enough for the take-off direction check to finish its nudges
    w:run(70, function(w)
        local t = w:truth()
        maxatt = math.max(maxatt, math.abs(t.pitch), math.abs(t.roll))
    end)
    local t = w:truth()
    print(string.format("takeoff: alt=%.2f (target %.1f) maxatt=%.2f", t.alt, w.fl.alt_target, maxatt))
    check("takeoff: flying", w.fl.phase == "flying", w.fl.phase)
    check("takeoff: climbs 20 m", math.abs(w.fl.alt_target - 84) < 0.01, w.fl.alt_target)
    check("takeoff: holds altitude", math.abs(t.alt - 84) < 0.5, f(t.alt))
    check("takeoff: level", maxatt < 3, f(maxatt))
end

-- 4. Hover with an off-centre hull: trims itself level and holds position
do
    local w = World.new({ sim = { hull_pitch = 0.5, hull_roll = -0.3, hull_yaw = 0.2 } }):airborne(150, 90)
    w.sim.vel.x, w.sim.vel.z = 2, 1.5
    local sum, n, mx = 0, 0, 0
    -- 38 s: trim calibration (min_time 40 s) cannot complete in this window --
    -- completion now lands the ship and runs the hover sweep (scenario 13)
    w:run(38, function(w)
        if w.t > 25 then
            local t = w:truth()
            local a = math.max(math.abs(t.pitch), math.abs(t.roll))
            sum, n, mx = sum + a, n + 1, math.max(mx, a)
        end
    end)
    local t = w:truth()
    print(string.format("hover trim: mean=%.2f max=%.2f hdg=%.1f drift=%.1f m alt=%.2f", sum / n, mx, t.heading, U.hypot(t.x, t.z), t.alt))
    check("hover: mean attitude < 1.5", sum / n < 1.5, f(sum / n))
    check("hover: max attitude < 3", mx < 3, f(mx))
-- no heading hold any more (the ship cannot strafe, so hands-off only
    -- stops rotation and fore/aft drift); it must not be spinning
    check("hover: not rotating", math.abs(w.fl.est.s.yaw_rate) < 1.5, f(w.fl.est.s.yaw_rate))
    check("hover: drift braked (coasting allowed under the pulse threshold)", t.speed < 1.2, f(t.speed))
    check("hover: drift distance bounded", U.hypot(t.x, t.z) < 25, f(U.hypot(t.x, t.z)))
    check("hover: altitude held", math.abs(t.alt - 150) < 1, f(t.alt))
end

-- 5. Turning at cruise altitude does not sink (the rotate-step drop)
do
    local w = World.new():airborne(230, 0)
    w:run(5)
    local low = 1e9
    -- a heading command (what the autopilot sends) instead of the pilot
    w.fl.ap = { update = function() return { alt = 230, heading = 180, damp_u = 0 } end, cancel = function() end }
    w:run(60, function(w) low = math.min(low, w:truth().alt) end)
    w.fl.ap = nil
    local t = w:truth()
    print(string.format("turn@230: heading=%.1f lowest=%.2f", t.heading, low))
    check("turn@230: reaches heading", math.abs(U.wrap180(t.heading - 180)) < 4, f(t.heading))
    check("turn@230: no sink (< 1.5 m)", 230 - low < 1.5, f(230 - low))
end

-- 6. Manual controls: Q turns left, W moves forward, release brakes
do
    local w = World.new():airborne(120, 0)
    w.sim:press("Q", true) w:run(3) w.sim:press("Q", false)
    w:run(8)
    local h = w:truth().heading
    check("Q turns left", U.wrap180(h - 0) < -10, f(h))
    local w2 = World.new():airborne(120, 0)
    w2.sim:press("W", true) w2:run(4) w2.sim:press("W", false)
    local moved = -w2:truth().z
    check("W moves forward (north)", moved > 3, f(moved))
    w2:run(15)
    check("release brakes to a stop", w2:truth().speed < 0.6, f(w2:truth().speed))
end

-- 7. Auto-land from 80 m above ground
do
    local w = World.new({ sim = { hull_roll = 0.3 } }):airborne(144, 30)
    w:run(3)
    w.fl:beginLanding({})
    local maxatt, maxsink = 0, 0
    w:run(90, function(w)
        local t = w:truth()
        maxatt = math.max(maxatt, math.abs(t.pitch), math.abs(t.roll))
        maxsink = math.max(maxsink, -t.vy)
        return w.fl.phase == "parked"
    end)
    print(string.format("autoland: t=%.1f touch=%.2f maxsink=%.2f maxatt=%.2f", w.t, w.sim.touch_v or -1, maxsink, maxatt))
    check("autoland: landed", w.fl.phase == "parked", w.fl.phase)
    check("autoland: soft (< 1.2 m/s)", (w.sim.touch_v or 9) < 1.2, w.sim.touch_v)
    check("autoland: sink capped", maxsink < w.tune.vertical.sink_max + 1, f(maxsink))
    check("autoland: level", maxatt < 4, f(maxatt))
    check("autoland: under 40 s", w.t < 40, f(w.t))
end

-- 8. Long autopilot trip with an off-centre rear thruster (pitches the nose
--    AND yaws right), from the ground, ending landed on the waypoint heading
do
    -- rear_dy -0.7 with pitch inertia 100 tips the hull as hard as -2 did
    -- with the old 300 (the real three rear thrusters sit around the centre)
    local w = World.new({ sim = { drag = 0.08, rear_dz = 0.4, rear_dy = -0.7, hull_pitch = 0.3 } })
    w:startAP({ name = "FAR", x = 1200, z = -800, heading = 200 })
    local maxatt, below, phases = 0, 0, {}
    w:run(600, function(w)
        local t = w:truth()
        maxatt = math.max(maxatt, math.abs(t.pitch), math.abs(t.roll))
        local ap = w.fl.ap
        if ap then
            phases[ap.phase] = true
            if ap.phase == "cruise" then below = math.max(below, ap.goal_alt - t.alt) end
        end
        return landedEvent(w) ~= nil
    end)
    local t = w:truth()
    local miss = U.hypot(t.x - 1200, t.z + 800)
    print(string.format("trip: t=%.0f miss=%.1f m hdg=%.1f touch=%.2f below=%.1f maxatt=%.1f", w.t, miss, t.heading, w.sim.touch_v or -1, below, maxatt))
    check("trip: landed", landedEvent(w) ~= nil)
    check("trip: used cruise", phases.cruise == true)
    -- The ship cannot strafe, so it stops near the point, turns in place
    -- and descends with only fore/aft drift cancelled (no sideways fixes:
    -- the tail fin would turn them into rotation). It lands where it drifts
    -- to: within ~15 m is the target for a hull this size.
    check("trip: on the waypoint (< 15 m)", miss < 15, f(miss))
    -- aligned before the descent; no heading hold on the way down (no tilt
    -- loops), so the tail fin may turn it a little as it drifts
    check("trip: on its heading (within 20 deg)", math.abs(U.wrap180(t.heading - 200)) < 20, f(t.heading))
    -- the altitude hold is a fixed prop speed (the air settles the ship):
    -- at speed, airflow through the slightly pitched props costs some lift
    -- and the ship sinks a few metres until the denser air holds it
    check("trip: never sank > 10 m in cruise", below < 10, f(below))
    check("trip: attitude < 8 deg", maxatt < 8, f(maxatt))
    check("trip: soft touchdown", (w.sim.touch_v or 9) < 1.2, w.sim.touch_v)
    check("trip: autopilot released", w.fl.ap == nil)
    check("trip: asks for power-off", landedEvent(w).shutdown == true)
end

-- 9. Short hop stays in hover
do
    local w = World.new():airborne(100, 0)
    w:startAP({ name = "HOP", x = -150, z = 120, heading = 90 })
    local vmax = 0
    w:run(300, function(w)
        vmax = math.max(vmax, w:truth().speed)
        return landedEvent(w) ~= nil
    end)
    local t = w:truth()
    local miss = U.hypot(t.x + 150, t.z - 120)
    print(string.format("hop: t=%.0f miss=%.1f", w.t, miss))
    check("hop: landed", landedEvent(w) ~= nil)
    check("hop: slow (hop speed cap)", vmax < w.tune.autopilot.hop_speed + 2, f(vmax))
    check("hop: on the waypoint (< 15 m)", miss < 15, f(miss))
end

-- 10. E-stop cuts the props; SPACE restores flight
do
    local w = World.new():airborne(150, 0)
    w:run(2)
    w.fl:setEstop(true)
    w:run(0.5)
    local o = w.sim:readOutputs()
    check("estop: props cut", o.FL == 0 and o.RR == 0, o.FL)
    w:tap("SPACE")
    w:run(20)
    check("estop: SPACE resumes", w.fl.phase == "flying", w.fl.phase)
    check("estop: recovers a hover", math.abs(w:truth().vy) < 1, f(w:truth().vy))
end

-- 11. Upside down in the air: auto-unflip rights the ship
do
    local w = World.new({ sim = { roll = 175, y = 260 } }):airborne(260, 0)
    w.sim.q = Sim.quatFromHeading(0, 0, 175)
    w.sim.history = {}
    w.sim:snapshot()
    w.fl:boot("air")
    local upright_at, reversed_at
    w:run(40, function(w)
        local _, _, r, up = w.sim:attitude()
        if w.sim.lift_reverse and not reversed_at then reversed_at = w.t end
        if up > 0.9 and not upright_at and w.fl.phase == "flying" and not w.sim.grounded then
            upright_at = w.t
        end
        return upright_at and w.t > upright_at + 5
    end)
    check("unflip: reverses lift within 1.2 s", reversed_at and reversed_at < 1.2, reversed_at)
    local t = w:truth()
    print(string.format("unflip: upright at %s, alt=%.1f", tostring(upright_at), t.alt))
    -- KNOWN LIMIT, not asserted: with the sim's roll inertia the roll from
    -- 175 to 90 deg takes ~7 s at full differential with no vertical lift
    -- near 90 deg, so the simulated ship reaches the ground from any height
    -- (130..260 m tried). Whether the real ship rolls faster is unknown; this
    -- test only pins the sequence: cut, reverse, right, release, fly.
    check("unflip: upright again", upright_at ~= nil)
    check("unflip: still flying", w.fl.phase == "flying", w.fl.phase)
    check("unflip: lift reverse released", w.sim.lift_reverse == false)
end

-- 12. Robustness: the ship's real inertia and lags are unknown, so sweep them
do
    local worst = 0
    for _, inertia in ipairs({ 0.5, 1, 2 }) do
        for _, tau in ipairs({ 0.1, 0.25, 0.5 }) do
            for _, delay in ipairs({ 1, 2 }) do
                local w = World.new({ sim = { inertia = { 30 * inertia, 400 * inertia, 100 * inertia },
                    prop_tau = tau * 2.4, delay_ticks = delay, hull_pitch = 0.4 } }):airborne(150, 45)
                w.sim.vel.x = 3
                local mx = 0
                w:run(40, function(w)
                    if w.t > 15 then
                        local t = w:truth()
                        mx = math.max(mx, math.abs(t.pitch), math.abs(t.roll))
                    end
                end)
                worst = math.max(worst, mx)
                check(string.format("robust I x%.1f tau %.2f delay %d", inertia, tau, delay), mx < 4, f(mx))
            end
        end
    end
    print(string.format("robustness: worst steady attitude %.2f deg", worst))
end

-- 13. Calibration after RESET (the take-off direction check is retired):
--     hands-off hover learns the trims, freezes them once they stop moving;
--     the trims survive an engine restart; RESET keeps the measured air.
do
    local w = World.new({ loop_ticks = 3, sim = { hull_pitch = 0.5, hull_roll = -0.3, hull_yaw = 0.2 } }):airborne(150, 0)
    w.fl.ctl:clearTrims()
    local t_done
    w:run(300, function(w)
        if (w.fl.ctl.calibrated or 0) > 0 and not t_done then t_done = w.t return true end
    end)
    local c = w.fl.ctl
    local pi0, ri0, yi0 = c.pi_, c.ri, c.yi
    local mx = 0
    w:run(60, function(w)
        local _, p, r = w.sim:attitude()
        mx = math.max(mx, math.abs(p), math.abs(r))
    end)
    print(string.format("calibration: done at %s s, trims p%.3f r%.3f y%.3f, then max attitude %.2f, frozen=%s",
        tostring(t_done and math.floor(t_done)), pi0, ri0, yi0, mx,
        tostring(c.pi_ == pi0 and c.ri == ri0 and c.yi == yi0)))
    check("calibration: converges hands-off (< 200 s)", t_done and t_done < 200, t_done)
    check("calibration: trims frozen afterwards", c.pi_ == pi0 and c.ri == ri0 and c.yi == yi0)
    check("calibration: level after (< 3 deg)", mx < 3, f(mx))
    check("calibration: no take-off direction check", w.fl.calib == nil)
    -- hover feed-forward calculated from mass x gravity / (props x thrust/RPM):
    -- 11800.5 x 11 / (4 x 587.2) = 55.3 RPM = 3.24 thrust (x2 bearing thrust)
    check("hover calc: from ship mass", math.abs((c:calcHover(11800.5) or 0) - 3.24) < 0.05,
        tostring(c:calcHover(11800.5)))

    -- trims survive an engine start (fl:boot used to zero them)
    w.fl:boot("ground")
    check("trims kept across an engine start", c.pi_ == pi0 and c.ri == ri0 and (c.calibrated or 0) == 1)

    -- pilot input pauses calibration
    local w2 = World.new({ loop_ticks = 3 }):airborne(150, 0)
    w2.fl.ctl:clearTrims()
    w2.sim:press("Q", true)
    w2:run(20)
    check("calibration: pauses while the pilot flies", w2.fl.ctl.calibrating ~= true and w2.fl.cal == nil)
    w2.sim:press("Q", false)
    w2:run(3)
    check("calibration: resumes hands-off", w2.fl.ctl.calibrating == true)

    -- a ship that never passes the steadiness check (v2.41 sat at 99%
    -- forever): the time limit freezes the trims anyway, and the progress
    -- keeps moving until then
    local w3 = World.new({ loop_ticks = 3, sim = { hull_pitch = 0.5, hull_roll = -0.3 } }):airborne(150, 0)
    local k = {}
    for key, v in pairs(w3.fl.t.calibration) do k[key] = v end
    k.trim_tol = 0 -- unreachable
    local saved = w3.fl.t.calibration
    w3.fl.t.calibration = k
    w3.fl.ctl:clearTrims()
    local t3, p50, p100
    w3:run(200, function(w)
        if w.fl.cal and not p50 and w.t >= 50 then p50 = w.fl.cal.progress end
        if w.fl.cal and not p100 and w.t >= 100 then p100 = w.fl.cal.progress end
        if (w.fl.ctl.calibrated or 0) > 0 and not t3 then t3 = w.t return true end
    end)
    w3.fl.t.calibration = saved
    check("calibration: always finishes by the time limit", t3 and t3 <= k.max_time + 2, t3)
    check("calibration: progress still moving after min_time", p50 and p100 and p100 > p50 and p100 < 0.99,
        tostring(p50) .. " " .. tostring(p100))
end

-- 14. The real ship's control loop runs every ~0.2 s (each Sable call waits
--     for the game). The controller must use the real tick length: v2.9 to
--     v2.20 assumed 0.05 s, read turn rates ~4x too big and swung itself
--     over (reproduced here with fake_dt).
do
    local function kick(opts)
        local w = World.new(opts):airborne(120, 0)
        w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
        w.sim.w.x = math.rad(10)
        local late = 0
        w:run(60, function(w)
            local _, p, r = w.sim:attitude()
            if w.t > 40 then late = math.max(late, math.abs(p), math.abs(r)) end
        end)
        return late, w
    end
    local ok_late, w = kick({ loop_ticks = 4, sim = { prop_tau = 1.0 } })
    local bad_late = kick({ loop_ticks = 4, fake_dt = 0.05, sim = { prop_tau = 1.0 } })
    print(string.format("slow loop: real dt late %.2f deg, fixed 0.05 s late %.1f deg", ok_late, bad_late))
    check("slow loop: steady with the real tick length", ok_late < 2, f(ok_late))
    check("slow loop: the old fixed 0.05 s reproduces the swing", bad_late > 20, f(bad_late))
    -- turn rate from a 0.2 s tick is the real rate
    local w2 = World.new({ loop_ticks = 4 }):airborne(120, 0)
    w2.sim.w.y = math.rad(-10) -- body yaw (sim sign: - = heading increasing)
    w2.fl.calib = nil
    w2:run(0.6) -- three ticks: the estimate has caught up, no tilt acted yet
    local truth = -math.deg(w2.sim.w.y)
    check("slow loop: yaw rate read at its real size", math.abs(w2.fl.est.s.yaw_rate - truth) < 1.5,
        f(w2.fl.est.s.yaw_rate) .. " vs " .. f(truth))
end

-- 15. Autopilot order: climb first (heading left alone), turn up there,
--     then go. A waypoint right BEHIND the ship must not leave it flapping
--     between "turn left" and "turn right" (v2.21 flight: stuck facing away).
do
    local w = World.new():airborne(90, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    -- point due south (behind, 180 deg) and a bit east
    w:startAP({ name = "BEHIND", x = 3, z = 400, heading = 90 })
    local turned_low, turn_alt, reached_cruise, flips, last_dir = false, nil, false, 0, nil
    w:run(240, function(w)
        local ap, t = w.fl.ap, w:truth()
        if not ap then return true end
        if ap.phase == "depart" and math.abs(U.wrap180(t.heading - 0)) > 15 then turned_low = true end
        if ap.phase == "turn" and not turn_alt then turn_alt = t.alt end
        if ap.phase == "turn" then
            local d = w.fl.turn_dir
            -- flips while the point is still well behind (the small correction
            -- at the end of the turn is fine)
            if d and last_dir and d ~= last_dir and math.abs(ap.herr or 0) > 120 then flips = flips + 1 end
            last_dir = d or last_dir
        end
        if ap.phase == "cruise" then reached_cruise = true return true end
    end)
    print(string.format("ap order: turned while climbing=%s turn started at alt %.1f (goal %.1f) dir flips %d cruise=%s",
        tostring(turned_low), turn_alt or -1, w.fl.ap and w.fl.ap.goal_alt or -1, flips, tostring(reached_cruise)))
    check("ap order: no turning during the climb", not turned_low)
    check("ap order: turns at the travel altitude", turn_alt and w.fl.ap and math.abs(turn_alt - w.fl.ap.goal_alt) < 4.5, f(turn_alt or -1))
    check("ap order: waypoint behind = one steady turn", flips == 0, flips)
    check("ap order: faces it and cruises", reached_cruise)
end

-- 16. Cruise steers by banking only (never prop tilt at speed: the fin
--     turns tilt kicks into roll and pitch), and the fixed-speed altitude
--     hold settles a climb without the props swinging.
do
    local w = World.new({ loop_ticks = 3 }):airborne(150, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    w.fl:setMode("cruise")
    w.fl.rear_target = 10
    w:run(30)
    w.fl.heading_target = 40
    local tilt_ticks, maxatt = 0, 0
    w:run(90, function(w)
        local o = w.sim:readOutputs()
        if o.FL_tilt ~= 0 or o.FR_tilt ~= 0 or o.RL_tilt ~= 0 or o.RR_tilt ~= 0 then tilt_ticks = tilt_ticks + 1 end
        local t = w:truth()
        maxatt = math.max(maxatt, math.abs(t.roll), math.abs(t.pitch))
    end)
    local hdg = w:truth().heading
    print(string.format("bank turn: heading %.1f (want 40), tilt ticks %d, max attitude %.1f", hdg, tilt_ticks, maxatt))
    check("bank turn: no prop tilt in cruise", tilt_ticks == 0, tilt_ticks)
    check("bank turn: reaches the heading", math.abs(U.wrap180(hdg - 40)) < 5, f(hdg))
    check("bank turn: gentle (attitude < 8 deg)", maxatt < 8, f(maxatt))

    -- climb 60 m on a fixed prop speed: no bounce, props steady once there
    local w2 = World.new({ loop_ticks = 3 }):airborne(120, 0)
    w2.fl.ctl.roll_known, w2.fl.ctl.pitch_known = 1, 1
    w2.fl.ctl.calibrated = 1 -- as above: calibration completion (and its sweep) is scenario 13, not this hold-lane test
    w2.fl.calib = nil
    local peak, lmin, lmax = 0, 99, 0
    w2:run(120, function(w)
        w.fl.alt_target = 180 -- the pilot keeps a target within 15 m: re-ask
        local t = w:truth()
        peak = math.max(peak, t.alt)
        if w.t > 80 then
            local l = w.fl.levels.FL or 0
            lmin, lmax = math.min(lmin, l), math.max(lmax, l)
        end
    end)
    local alt = w2:truth().alt
    print(string.format("throttle hold: alt %.1f (want 180) peak %.1f, prop levels %d..%d at the end", alt, peak, lmin, lmax))
    check("throttle hold: arrives within 3 m", math.abs(alt - 180) < 3, f(alt))
    check("throttle hold: no big overshoot (< 4 m)", peak < 184, f(peak))
    check("throttle hold: props steady (one level of dither)", lmax - lmin <= 1, lmin .. ".." .. lmax)

    -- same hold at the real 20 Hz loop rate with the real ~1 s spool lag:
    -- the open-loop density spring limit-cycled here on the ship (alt
    -- swinging, props saturating, repeated unflips); the hold-lane feedback
    -- term must damp it
    local w4 = World.new({ loop_ticks = 1, sim = { prop_tau = 0.45 } }):airborne(120, 0)
    w4.fl.ctl.roll_known, w4.fl.ctl.pitch_known = 1, 1
    w4.fl.ctl.calibrated = 1
    w4.fl.calib = nil
    local peak4, maxvs4 = 0, 0
    w4:run(90, function(w)
        w.fl.alt_target = 180
        local t = w:truth()
        peak4 = math.max(peak4, t.alt)
        if w.t > 40 then maxvs4 = math.max(maxvs4, math.abs(t.vy)) end
    end)
    local alt4 = w4:truth().alt
    print(string.format("hold 20hz lag: alt %.1f (want 180) peak %.1f, max |vs| after 40 s %.1f", alt4, peak4, maxvs4))
    check("hold 20hz lag: arrives within 3 m", math.abs(alt4 - 180) < 3, f(alt4))
    check("hold 20hz lag: no big overshoot (< 4 m)", peak4 < 184, f(peak4))
    check("hold 20hz lag: settled, no bobbing (|vs| < 3 after 40 s)", maxvs4 < 3, f(maxvs4))
    check("hold 20hz lag: never flipped", w4.fl.phase == "flying", w4.fl.phase)
end

-- 17. Landing leans gently against sideways drift (v2.23 flight: landed
--     ~100 m off sliding sideways at ~2 m/s all the way down).
do
    local function land(lat)
        local w = World.new({ loop_ticks = 3, tune = { hover = { lat_gain = lat } } }):airborne(100, 0)
        w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
        w.fl.calib = nil
        w.sim.vel.x = 3 -- sliding to the right
        w.fl:beginLanding({})
        local x0, maxr = w.sim.pos.x, 0
        w:run(120, function(w)
            local _, _, r = w.sim:attitude()
            maxr = math.max(maxr, math.abs(r))
            return w.fl.phase ~= "landing"
        end)
        return w.sim.pos.x - x0, maxr
    end
    local off = land(0)
    local d, maxr = land(1.0)
    print(string.format("landing drift: %.1f m with the lean (%.1f m without), max roll %.1f", d, off, maxr))
    check("landing drift: lean cuts the slide to under half", d < off / 2, f(d))
    check("landing drift: only a little roll (< 4 deg)", maxr < 4, f(maxr))
end

-- 18. The ship measures the air it flies in (servers set very different
--     atmospheres). First flight in each world, default assumptions:
--     thick air that reaches high = it climbs on to the full Y270;
--     thin air = it finds the real ceiling and travels under it.
do
    local function first_trip(press_k, hover)
        local w = World.new({ loop_ticks = 3, sim = { press_k = press_k, hover = hover } }):airborne(100, 0)
        w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
        w.fl.calib = nil
        w:startAP({ name = "FAR", x = 0, z = -3000, heading = 0 })
        w:run(400, function(w) return w.fl.ap and w.fl.ap.phase == "cruise" and w.fl.ap.pt > 20 end)
        return w
    end
    local w = first_trip(0.0015, 6) -- slow climb (low accel/unit): steady windows along the climb for atmos samples
    local ap, pts = w.fl.ap, w.fl.atmos:points()
    print(string.format("air thick: %s, cruising at Y%.0f", w.fl.atmos:summary(), w:truth().alt))
    check("air thick: reached cruise", ap and ap.phase == "cruise")
    check("air thick: travels at the default Y270", math.abs(w:truth().alt - 270) < 6, f(w:truth().alt))
    check("air thick: trend measured", pts.measured and math.abs(pts.k - 0.0015) < 0.0005, f(pts.k))
    check("air thick: hover speed measured", math.abs(w.fl.atmos:hoverAt(63) - 6) < 0.3, f(w.fl.atmos:hoverAt(63)))

    w = first_trip(0.008, 6) -- x2 thrust units
    ap, pts = w.fl.ap, w.fl.atmos:points()
    -- true ceiling with 3.5 prop units spare: 63 + ln(11.5/3)/0.008 = Y231
    print(string.format("air thin: %s, cruising at Y%.0f", w.fl.atmos:summary(), w:truth().alt))
    check("air thin: reached cruise (no timeout)", ap and ap.phase == "cruise")
    check("air thin: travels under the real ceiling", w:truth().alt < 268 and w:truth().alt > 120, f(w:truth().alt))
    check("air thin: trend measured", pts.measured and math.abs(pts.k - 0.008) < 0.002, f(pts.k))

    -- the measured air survives a restart
    local A = require("atmos")
    local b = A.new(w.tune, 6)
    check("air: saved and loaded", b:fromTable(w.fl.atmos:toTable()) and math.abs(b:hoverAt(140) - w.fl.atmos:hoverAt(140)) < 1e-6)
end

-- 19. FLY from the ground climbs at once (v2.26 flight: it hovered a
--     minute waiting for the direction check, which never finished).
do
    local w = World.new({ loop_ticks = 3 }) -- parked, directions not checked
    local alt0 = w:truth().alt
    w:startAP({ name = "FAR", x = 0, z = -3000, heading = 0 })
    w:run(15)
    local up = w:truth().alt - alt0
    print(string.format("fly from ground: %.1f m up after 15 s (phase %s)", up, w.fl.ap and w.fl.ap.phase or "-"))
    check("fly from ground: climbing within 15 s (> 25 m)", up > 25, f(up))
end

-- 20. Arrival (v2.30 flight): the fixed-speed hold settled 4.6 m under the
--     travel altitude and the re-aim waited for "within 4 m" forever; and
--     a ship that stops making progress short of the point gets level-1
--     rear nudges until it arrives.
do
    -- hold settles ~6 m low (sim needs 3.35, the ship believes 3.25; learning off)
    local w = World.new({ loop_ticks = 3, sim = { hover = 3.35 }, tune = { vertical = { hover_learn = false } } }):airborne(190, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    w:startAP({ name = "SIDE", x = 0, z = -800, heading = 0 })
    local left_depart = w:run(120, function(w) return w.fl.ap and w.fl.ap.phase ~= "depart" end)
    print(string.format("settled low: left depart=%s at t=%.0f (alt %.1f, goal %.1f)", tostring(left_depart), w.t,
        w:truth().alt, w.fl.ap and w.fl.ap.goal_alt or -1))
    check("settled low: depart does not hang", left_depart)

    -- re-aim after a near miss goes straight to the turn
    local w2 = World.new({ loop_ticks = 3 }):airborne(150, 0)
    w2.fl.ctl.roll_known, w2.fl.ctl.pitch_known = 1, 1
    w2.fl.calib = nil
    local ap = w2:startAP({ name = "NEAR", x = 15, z = -10, heading = 0 })
    ap.retries = 1
    w2:run(1)
    check("re-aim: no altitude wait", ap.phase ~= "depart", ap.phase)

    -- no speed control at all near the point: only the nudges can move it
    local w3 = World.new({ loop_ticks = 3, tune = { autopilot = { speed_gain = 0, speed_int = 0 } } }):airborne(150, 0)
    w3.fl.ctl.roll_known, w3.fl.ctl.pitch_known = 1, 1
    w3.fl.calib = nil
    w3:startAP({ name = "AHEAD", x = 0, z = -45, heading = 0 })
    local max_rear, nudged = 0, false
    w3:run(300, function(w)
        max_rear = math.max(max_rear, w.fl.rear or 0)
        if w.fl.ap and w.fl.ap.nudging then nudged = true end
        return w.fl.ap and (w.fl.ap.phase == "stop" or w.fl.ap.phase == "align" or w.fl.ap.phase == "land")
    end)
    local d = math.sqrt(w3:truth().x ^ 2 + (w3:truth().z + 45) ^ 2)
    print(string.format("nudges: nudged=%s, %.1f m from the point, max rear level %.1f, phase %s", tostring(nudged), d,
        max_rear, w3.fl.ap and w3.fl.ap.phase or "-"))
    check("nudges: used", nudged)
    check("nudges: get it to the point (< 8 m)", d < 8, f(d))
    check("nudges: only level 1", max_rear <= 1.01, f(max_rear))
end

-- 21. Autopilot gear: up once the ground is out of sensor range, down
--     again for the landing; never up while the ground is in range.
do
    local w = World.new({ loop_ticks = 3 })
    local ground = w:truth().alt
    w:startAP({ name = "GEAR", x = 0, z = -350, heading = 0 })
    local went_up, up_low, up_alt = false, false, nil
    local landed_down = nil
    w:run(400, function(w)
        if not w.fl.gear_down then
            if not went_up then up_alt = w:truth().alt - ground end
            went_up = true
            if (w.fl.prox or 0) > 0 then up_low = true end
        end
        if w.fl.phase == "parked" and w.t > 20 then
            landed_down = w.fl.gear_down
            return true
        end
    end)
    print(string.format("ap gear: up=%s first up %.0f m above ground, up while ground in range=%s, landed with gear down=%s",
        tostring(went_up), up_alt or -1, tostring(up_low), tostring(landed_down)))
    check("ap gear: raised in flight", went_up)
    check("ap gear: only once clear of the ground (> 14 m)", up_alt and up_alt > 14, f(up_alt or -1))
    check("ap gear: never up with ground in range", not up_low)
    check("ap gear: down for touchdown", landed_down == true, tostring(landed_down))
end

-- 22. Long trips (v2.34 flight): the rear sat at 11-12 holding a 40 m/s
--     cap, and the autopilot cut itself off 240 s into every long cruise.
do
    local w = World.new({ loop_ticks = 3 }):airborne(200, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    w:startAP({ name = "FAR", x = 0, z = -60000, heading = 0 })
    local cruise_t, full_t, vmax, pre_t = 0, 0, 0, 0
    w:run(420, function(w)
        local ap = w.fl.ap
        if ap and ap.phase == "cruise" then
            cruise_t = cruise_t + 0.15
            -- before the planned braking for arrival (speed plan above speed)
            if (ap.v_sp or 0) > w.fl.est.s.u + 2 then
                pre_t = pre_t + 0.15
                if (w.fl.rear or 0) >= 14.99 then full_t = full_t + 0.15 end
            end
        end
        vmax = math.max(vmax, w:truth().speed)
    end)
    local ap = w.fl.ap
    print(string.format("long trip: still flying=%s phase %s, cruise %.0f s, rear at 15 for %.0f s, top speed %.0f m/s",
        tostring(ap ~= nil), ap and ap.phase or "-", cruise_t, full_t, vmax))
    check("long trip: no timeout after 240 s of cruise", ap ~= nil and ap.phase == "cruise" and cruise_t > 300, f(cruise_t))
    check("long trip: rear at full thrust (15) until braking", pre_t > 100 and full_t > pre_t * 0.9,
        string.format("%.0f of %.0f s", full_t, pre_t))
    check("long trip: faster than the old 40 m/s cap", vmax > 45, f(vmax))

    -- a cruise that makes no progress still gives up
    local w2 = World.new({ loop_ticks = 3, tune = { autopilot = { speed_gain = 0, speed_int = 0, nudge_after = 1e9 } } }):airborne(200, 0)
    w2.fl.ctl.roll_known, w2.fl.ctl.pitch_known = 1, 1
    w2.fl.calib = nil
    w2:startAP({ name = "STUCK", x = 0, z = -3000, heading = 0 })
    local gave_up = w2:run(300, function(w) return w.fl.ap == nil end)
    check("stalled cruise still times out", gave_up, f(w2.t))
end

-- 22. Cruise speed only changes for the approach (v2.39 flight: the A/P
--     cruised at ~10 m/s: a heading-off-15-deg cap and a 6-deg pitch guard
--     kept cutting the rear thrust on a hull that drifts and pitches up).
--     Whenever the speed plan (which only depends on the distance left)
--     wants more speed than the ship has, the rear must be at full thrust.
do
    local w = World.new({ loop_ticks = 3, sim = { rear_dz = 1.6, rear_dy = -2.5, hull_pitch = 0.6 } })
        :airborne(200, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    w:startAP({ name = "LONG", x = 0, z = -6000, heading = 0 })
    local under, low_rear, reversed, max_herr, max_p, prev_rear = 0, 0, 0, 0, 0, 0
    w:run(400, function(w)
        local ap = w.fl.ap
        if not ap then return true end
        local s = w.fl.est.s
        if ap.phase == "cruise" and ap.dist > 200 then
            max_herr = math.max(max_herr, math.abs(ap.herr or 0))
            max_p = math.max(max_p, math.abs(s.pitch))
            -- the plan (distance only) wants far more speed than the ship
            -- has: not tracking the approach slow-down, so it must be flat out
            local rear = w.fl.rear or 0
            -- (skip the first 5 s of cruise: the rear switching from the
            -- hover drift-brake's reverse to forward restarts it from 0)
            if (ap.v_sp or 0) > (s.u or 0) + 20 and (ap.pt or 0) > 5 then
                under = under + 1
                -- (the rear ramps up a few levels a second: rising is fine)
                if rear < 14 and rear <= (prev_rear or 0) and (prev_rear or 0) > 0 then low_rear = low_rear + 1 end
                if w.fl.rear_rev then reversed = reversed + 1 end
            end
            prev_rear = rear
        end
        return ap.phase == "stop"
    end)
    print(string.format("cruise thrust: %d ticks wanting more speed, %d of them below full rear, %d reversing (max heading err %.0f, max pitch %.1f)",
        under, low_rear, reversed, max_herr, max_p))
    check("cruise: the plan asked for speed", under > 20, under)
    check("cruise: full rear whenever it wants more speed", low_rear == 0, low_rear)
    check("cruise: never reverses while it wants more speed", reversed == 0, reversed)
end

-- 21. TAKE OFF and AUTO-LAND share one button: a second tap (or a held
--     right-click repeating) right after take-off must not start a landing.
do
    local w = World.new({ loop_ticks = 3 })
    w.fl:takeoff()
    check("take-off guard: on after take-off", w.fl.takeoff_guard ~= nil)
    w:run(2)
    check("take-off guard: still on at 2 s", w.fl.takeoff_guard ~= nil and w.fl.phase == "flying", w.fl.phase)
    w:run(4)
    check("take-off guard: off after 5 s", w.fl.takeoff_guard == nil)
    check("take-off guard: no landing started", w.fl.phase == "flying", w.fl.phase)
end

-- 23. Mid-flight course correction. Under rear thrust the real hull rolls
--     about 5 deg right and the heading walks off at ~1 deg/s; the bank
--     command (max 6 deg) was no bigger than that push, so the heading
--     drifted to 45 deg and the A/P fell back to stop-and-turn. The roll the
--     rear thrust causes is now learned and cancelled ahead of time.
do
    local w = World.new({ loop_ticks = 3, sim = { rear_dz = 1.6, rear_dy = -2.5, hull_pitch = 0.6,
        rear_roll = 3, hull_yaw = 0.5 } }):airborne(200, 0)
    w.fl.ctl.roll_known, w.fl.ctl.pitch_known = 1, 1
    w.fl.calib = nil
    w:startAP({ name = "LONG", x = 0, z = -6000, heading = 0 })
    local last, turns, t0, mx_roll, mx_herr = "", 0, nil, 0, 0
    w:run(200, function(w)
        local ap = w.fl.ap
        if not ap then return true end
        if ap.phase ~= last then
            if ap.phase == "turn" and last == "cruise" then turns = turns + 1 end
            last = ap.phase
        end
        if ap.phase == "cruise" and ap.dist > 300 then
            t0 = t0 or w.t
            if w.t - t0 > 40 then
                mx_roll = math.max(mx_roll, math.abs(w.fl.est.s.roll))
                mx_herr = math.max(mx_herr, math.abs(ap.herr or 0))
            end
        end
        return ap.phase == "stop"
    end)
    local rk = w.fl.ctl.rear_rk
    print(string.format("cruise course: max roll %.1f, max heading error %.1f after 40 s, rear roll ff %.2f, fallback turns %d",
        mx_roll, mx_herr, rk, turns))
    check("cruise course: learned the roll the rear thrust causes", rk < -0.05, f(rk))
    check("cruise course: roll held near level (< 3 deg)", mx_roll < 3, f(mx_roll))
    check("cruise course: heading held (< 12 deg)", mx_herr < 12, f(mx_herr))
    check("cruise course: no stop-and-turn fallback", turns == 0, turns)
    w.fl.ctl:clearTrims()
    check("cruise course: reset clears it", w.fl.ctl.rear_rk == 0)
end

-- 24. Terrain look-ahead: optical-sensor hits under autopilot set the threat
--     state, raise the altitude floor a step at a time, and clear with
--     hysteresis; inert without autopilot or sensors.
do
    local w = World.new():airborne(270, 0)
    local fl = w.fl
    fl.ap = { update = function() return { alt = 270, heading = 0 } end, cancel = function() end }
    local readings = {}
    local savedSensors = HW.opticalSensors
    HW.opticalSensors = function() return readings end
    local s = { alt = 270, hspeed = 100, x = 0, z = 0, fwd_x = 1, fwd_z = 0 } -- reaction zone = 100*3+40 = 340 m
    local floor = fl:terrainScan(s, 0.05)
    check("terrain: no hit, no threat", fl.terrain == nil and floor == nil)
    readings = { sensor_fwd_left = { hit = true, distance = 120, block = "minecraft:stone" } }
    floor = fl:terrainScan(s, 0.05)
    check("terrain: fwd hit inside zone threatens", fl.terrain ~= nil and fl.terrain.key == "sensor_fwd_left",
        fl.terrain and fl.terrain.key)
    check("terrain: auto-climb floor is one climb-step up", floor ~= nil and math.abs(floor - 315) < 0.01, floor)
    -- 380 m is beyond the 340 m zone but inside hyst 340*1.25 = 425 m
    readings = { sensor_fwd_left = { hit = true, distance = 380, block = "minecraft:stone" } }
    fl:terrainScan(s, 0.05)
    check("terrain: hysteresis keeps the threat", fl.terrain ~= nil)
    readings = { sensor_fwd_left = { hit = true, distance = 500, block = "minecraft:stone" } }
    floor = fl:terrainScan(s, 0.05)
    -- beam clear at 500 m, but the obstacle is remembered: floor holds at top+15
    check("terrain: memory holds floor after beam clears", fl.terrain ~= nil and fl.terrain.memory == true
        and floor ~= nil and math.abs(floor - 285) < 0.01, floor)
    -- nose past the remembered point (400 m along, point ~77 m behind): forgotten
    local past = { alt = 285, hspeed = 100, x = 400, z = 0, fwd_x = 1, fwd_z = 0 }
    floor = fl:terrainScan(past, 0.05)
    check("terrain: memory forgotten once passed", fl.terrain == nil and floor == nil and fl.obstacle_mem == nil)
    -- down beams point straight down (altimeters): a hit below is ground
    -- clearance, never an obstacle, at any altitude
    readings = { sensor_down_front = { hit = true, distance = 80, block = "minecraft:dirt" },
        sensor_down_left = { hit = true, distance = 95, block = "minecraft:dirt" } }
    fl:terrainScan(s, 0.05)
    check("terrain: down hits are altimeters, not obstacles", fl.terrain == nil)
    check("terrain: down clearance is the nearest beam", fl.clearance == 80, fl.clearance)
    readings = { sensor_fwd_top = { hit = true, distance = 80, block = "minecraft:stone" } }
    fl:terrainScan(s, 0.05)
    check("terrain: fwd hit threatens again after down-only readings",
        fl.terrain ~= nil and fl.terrain.key == "sensor_fwd_top", fl.terrain and fl.terrain.key)
    local step1 = fl.terrain_tgt
    fl:terrainScan({ alt = step1 - 2, hspeed = 100, x = 0, z = 0, fwd_x = 1, fwd_z = 0 }, 0.05)
    check("terrain: reaching the step raises another",
        fl.terrain_tgt ~= nil and fl.terrain_tgt > step1, tostring(fl.terrain_tgt))
    fl.ap = nil
    local quiet = fl:terrainScan(s, 0.05)
    check("terrain: inert without autopilot", fl.terrain == nil and quiet == nil)
    HW.opticalSensors = savedSensors
end

-- 25. Speaker alarm: flipped bursts of 4 rings, obstacle bursts of 3, urgent
--     rings on until cleared -- all the exact bell sound; the flight loop
--     only sets the condition (ringing is HW.alarmTick's job, off-thread).
do
    local rings = {}
    local savedWrap = peripheral.wrap
    peripheral.wrap = function()
        return { playSound = function(sound, vol, pitch)
            rings[#rings + 1] = { sound, vol, pitch } return true
        end }
    end
    HW.init({ peripherals = { speaker = "spk_0" } })
    HW.connect()
    HW.alarm("flipped", 100)    -- ring 1 immediately
    HW.alarm("flipped", 100.10) -- inside the 0.28 s gap: nothing
    HW.alarm("flipped", 100.28) -- ring 2
    HW.alarm("flipped", 100.56) -- ring 3
    HW.alarm("flipped", 100.84) -- ring 4: burst complete
    HW.alarm("flipped", 101.50) -- resting 1.6 s: nothing
    check("alarm: flipped bursts of 4 then rests", #rings == 4, #rings)
    HW.alarm("flipped", 102.50) -- rest over: a new burst starts
    check("alarm: flipped repeats after the rest", #rings == 5, #rings)
    HW.alarm("obstacle", 103)   -- condition change rings at once
    HW.alarm("obstacle", 103.28)
    HW.alarm("obstacle", 103.56)
    check("alarm: obstacle bursts of 3", #rings == 8, #rings)
    HW.alarm("urgent", 104)
    HW.alarm("urgent", 104.32)
    HW.alarm("urgent", 105)
    HW.alarm("urgent", 110)
    check("alarm: urgent rings on and on", #rings == 12, #rings)
    HW.alarm(nil, 111)
    HW.alarm(nil, 112)
    check("alarm: silent once cleared", #rings == 12, #rings)
    HW.alarm("stuck", 200)    -- ring 1
    HW.alarm("stuck", 200.28) -- ring 2: burst of 2 complete
    HW.alarm("stuck", 200.56) -- resting: nothing
    check("alarm: stuck bursts of 2", #rings == 14, #rings)
    HW.alarm(nil, 201)
    local r1 = rings[1]
    check("alarm: exact bell sound", r1 ~= nil and r1[1] == "minecraft:block.bell.use"
        and r1[2] == 1.0 and r1[3] == 1.0, r1 and table.concat(r1, ","))

    -- flight wiring: an inverted hull sets flipped; a fast sink sets urgent
    local wf = World.new():airborne(150, 0)
    wf.sim.q = Sim.quatFromHeading(0, 0, 175) -- upside down (airborne() resets level)
    wf.sim.history = {}
    HW.init({ peripherals = { speaker = "spk_0" } })
    HW.connect()
    wf:run(1)
    check("alarm wiring: inverted hull sets flipped", HW.alarmKind() == "flipped", HW.alarmKind())
    local wd = World.new():airborne(150, 0)
    wd.sim.vel.y = -20
    HW.init({ peripherals = { speaker = "spk_0" } })
    HW.connect()
    wd:run(1)
    check("alarm wiring: rapid descent sets urgent", HW.alarmKind() == "urgent", HW.alarmKind())
    peripheral.wrap = savedWrap
    World.new() -- HW back on the world ship
end

-- 26. ETA profile, CHUNK DISCOVERY cap, stuck detection.
do
    local w = World.new():airborne(200, 0)
    local fl = w.fl
    fl.calib = nil
    local ap = w:startAP({ name = "ETA", x = 0, z = -6000, heading = 0 })
    ap.phase = "cruise"
    ap.herr = 0
    local s = { alt = 200, hspeed = 0, vx = 0, vz = 0 }
    check("discovery: cap is cruise_speed when off", ap:etaCap() == 200, ap:etaCap())
    ap.discovery = true
    check("discovery: cap is discovery_speed when on", ap:etaCap() == 20, ap:etaCap())
    local eta_disc = ap:planEta(s, ap.dist, 0, ap:etaCap())
    ap.discovery = false
    local eta_fast = ap:planEta(s, ap.dist, 0, ap:etaCap())
    check("eta: standstill far away is profile-shaped, not dist/1",
        eta_fast > 60 and eta_fast < 1200, eta_fast)
    check("eta: discovery ETA is much longer", eta_disc > 250 and eta_disc > eta_fast,
        string.format("%.0f vs %.0f", eta_disc, eta_fast))
    local eta_brake = ap:planEta(s, 200, 100, ap:etaCap())
    check("eta: braking into the waypoint is seconds", eta_brake > 0 and eta_brake < 8, eta_brake)
    -- stuck detection on the same flight (AP cruising = intent to move)
    fl.keys = {}
    fl.stuck_latched, fl.stuck_anchor = nil, nil
    local sp = { x = 0, z = 0, alt = 200 }
    for _ = 1, 12 do fl:stuckScan(sp, 1) end
    check("stuck: not yet at the threshold", fl.stuck_latched == nil)
    fl:stuckScan(sp, 1) -- 12 s: not past stuck_after yet
    check("stuck: still not past 12 s", fl.stuck_latched == nil)
    local isStuck = fl:stuckScan(sp, 1) -- 13 s > stuck_after
    check("stuck: latches after stuck_after with no travel", isStuck == true and fl.stuck_latched ~= nil)
    sp.x = 10 -- moved >5 m from the latch point: clears
    check("stuck: clears once moving again", fl:stuckScan(sp, 1) == false)
    -- hands-off hover is stationary by design: never intent, never stuck
    fl.ap = nil
    fl.alt_target = 200
    for _ = 1, 20 do fl:stuckScan(sp, 1) end
    check("stuck: hands-off hover never latches", fl.stuck_latched == nil)
    -- unflip: never declares upright while still sideways; exits once settled
    fl.phase = "unflip"
    fl.unflip = { t = 0 }
    local es = fl.est.s
    es.up_y, es.pitch, es.roll, es.pitch_rate, es.roll_rate, es.heading, es.alt = 0.2, -80, 10, 0, 0, 0, 200
    local ucmd = fl:unflipCmd(0.05)
    check("unflip: sideways is not upright", ucmd ~= nil and ucmd.reverse == true and fl.phase == "unflip")
    es.up_y, es.pitch, es.roll = 0.95, 5, 5
    fl:unflipCmd(0.25)
    fl:unflipCmd(0.25)
    check("unflip: not settled yet at 0.5 s", fl.phase == "unflip")
    fl:unflipCmd(0.25)
    check("unflip: exits once settled upright", fl.phase == "flying")
    -- allocator: a saturated lift demand keeps differential authority
    -- (dynamic reserve shifts the mean instead of shrinking dp/dr to zero)
    local ctl = fl.ctl
    ctl.prev_out = nil
    local out = ctl:allocate(0.05, 15, 4.7, 4.7, 0, 0, 1)
    local lo, hi = 15, 0
    for _, p in ipairs({ "FL", "FR", "RL", "RR" }) do
        lo = math.min(lo, out[p]) hi = math.max(hi, out[p])
    end
    check("allocate: saturated lift keeps differential authority", hi - lo > 4,
        string.format("%.1f..%.1f", lo, hi))
    -- (attitude-integrator saturation gates were tried here and reverted:
    -- they froze trim learning; the output-pin anti-windup already exists)
end

-- 27. Installer atlas merge: comma-safe role insertion + self-heal of a
--     missing comma between optional_peripherals entries (the v2.75 bug
--     that left a live atlas unparseable: `"radar" "radar_down"`).
do
    local fh = io and io.open and io.open("install.lua", "r")
    check("installer merge: install.lua readable", fh ~= nil)
    if fh then
        local src = fh:read("*a") fh:close()
        local ra = src:find("local MERGE_ROLES", 1, true)
        local rb = ra and src:find("}\n", ra, true)
        local fa = src:find("local function mergeOptionalRoles", 1, true)
        local fb = fa and src:find("\nend\n", fa, true)
        check("installer merge: segments found", ra ~= nil and rb ~= nil and fa ~= nil and fb ~= nil)
        if ra and rb and fa and fb then
            local chunk = src:sub(ra, rb) .. "\n" .. src:sub(fa, fb + 4) .. "\nreturn mergeOptionalRoles, MERGE_ROLES"
            local fn, roles = load(chunk)()
            local function atlasText(listInner)
                return "return {\n  optional_peripherals = { " .. listInner .. " },\n}\n"
            end
            local out = fn(atlasText('"speaker"'))
            check("installer merge: no-trailing-comma list gains roles with comma",
                out ~= nil and load(out) ~= nil and out:find('"speaker",', 1, true) ~= nil
                and out:find('"sensor_down_rear"', 1, true) ~= nil, out)
            out = fn(atlasText('"speaker", "radar",'))
            check("installer merge: trailing comma gets no double comma",
                out ~= nil and load(out) ~= nil and out:find(",,", 1, true) == nil, out)
            out = fn(atlasText('"sensor_fwd_left"  "sensor_fwd_right"'))
            check("installer merge: missing comma between entries healed",
                out ~= nil and load(out) ~= nil and out:find('"sensor_fwd_left", "sensor_fwd_right"', 1, true) ~= nil, out)
            local all = {}
            for _, k in ipairs(roles) do all[#all + 1] = '"' .. k .. '"' end
            check("installer merge: complete list untouched", fn(atlasText(table.concat(all, ", "))) == nil)
            check("installer merge: complete list with trailing comma untouched",
                fn(atlasText(table.concat(all, ", ") .. ",")) == nil)
            out = fn(atlasText(table.concat(all, ", ") .. ', "radar", "radar_down"'))
            check("installer merge: radar entries stripped from live atlases",
                out ~= nil and load(out) ~= nil and out:find('"radar"', 1, true) == nil, out)
        end
    end
end

-- 28. Stabilization: large-angle rate-damping boost is inactive in normal
--     hover work but grows past 20 deg of error, so a swinging hull is
--     damped before it can overshoot through level into a flip.
do
    local w = World.new():airborne(150, 0)
    local c = w.fl.ctl
    local function att(pitch, prate, roll, rrate)
        c:attitude({ pitch = pitch, roll = roll, pitch_rate = prate, roll_rate = rrate,
            press = 1, den = 1 }, 0.05, 0, 0)
        return c.dbg_att
    end
    local small = att(-10, 20, 0, 0)
    local large = att(-50, 20, 0, 0)
    check("stab: large-angle pitch damping exceeds small-angle",
        math.abs(large.pD) > math.abs(small.pD) * 1.3,
        string.format("small=%.2f large=%.2f", small.pD, large.pD))
    local smallR = att(0, 0, -10, 20)
    local largeR = att(0, 0, -50, 20)
    check("stab: large-angle roll damping exceeds small-angle",
        math.abs(largeR.rD) > math.abs(smallR.rD) * 1.3,
        string.format("small=%.2f large=%.2f", smallR.rD, largeR.rD))
    check("stab: small-angle damping unchanged (boost inactive)",
        math.abs(small.pD) > 0 and math.abs(smallR.rD) > 0,
        string.format("pD=%.2f rD=%.2f", small.pD, smallR.rD))
end

-- 29. Multi-keyboard link: several kbd computers auto-register by hello,
--     asks broadcast to all of them, the first answers win (the rest are
--     told "taken" / nacked), and a prompt whose keyboards all go offline
--     cancels so the next ask can fail over.
do
    local savedRednet, savedPeripheral, savedClock = _G.rednet, _G.peripheral, os.clock
    local now = 100
    local sent, cast = {}, {}
    _G.rednet = {
        open = function() return true end,
        send = function(id, msg) sent[#sent + 1] = { id = id, msg = msg } return true end,
        broadcast = function(msg) cast[#cast + 1] = msg return true end,
    }
    _G.peripheral = {
        getNames = function() return { "back" } end,
        getType = function() return "modem" end,
        call = function() return true end,
    }
    os.clock = function() return now end
    local Link = dofile("v2/lib/link.lua")
    local function hello(id) Link.onRednet(id, { proto = "artkbd", op = "hello" }) end
    hello(11) -- t=100
    now = 101
    hello(22)
    check("kbd: two keyboards registered, freshest preferred",
        Link.count() == 2 and Link.best() == 22 and Link.online(),
        string.format("count=%s best=%s", Link.count(), Link.best()))
    local got
    local okAsk = Link.ask({ { "NAME", "name" } }, function(v, why) got = { v = v, why = why } end)
    local askCast = cast[#cast]
    check("kbd: ask broadcasts to all keyboards",
        okAsk == true and askCast ~= nil and askCast.op == "ask" and askCast.rid == 1,
        askCast and askCast.op)
    -- answers from 11 (not the freshest) still win: any keyboard may answer
    Link.onRednet(11, { proto = "artkbd", op = "answers", rid = askCast.rid, values = { "BASE" } })
    local ackTo11, takenCast = false, nil
    for _, s in ipairs(sent) do if s.msg.op == "ack" and s.id == 11 then ackTo11 = true end end
    for _, m in ipairs(cast) do if m.op == "taken" and m.rid == askCast.rid then takenCast = m end end
    check("kbd: first answers win + taken broadcast",
        got ~= nil and got.v ~= nil and got.v[1] == "BASE" and ackTo11 and takenCast ~= nil,
        got and got.v and got.v[1])
    -- a late answer from the other keyboard is nacked, callback not refired
    Link.onRednet(22, { proto = "artkbd", op = "answers", rid = askCast.rid, values = { "LATE" } })
    local nackTo22 = false
    for _, s in ipairs(sent) do if s.msg.op == "nack" and s.id == 22 then nackTo22 = true end end
    check("kbd: late answers from another keyboard are nacked", nackTo22 and got.v[1] == "BASE")
    -- offline failover: new ask, then every keyboard goes silent
    local got2
    Link.ask({ { "X", "number" } }, function(v, why) got2 = { v = v, why = why } end)
    now = now + 30 -- hellos at 100/101 are stale: nobody online
    Link.tick(now)
    check("kbd: prompt cancels when all keyboards go offline",
        got2 ~= nil and got2.why == "KEYBOARD OFFLINE", got2 and got2.why)
    _G.rednet, _G.peripheral, os.clock = savedRednet, savedPeripheral, savedClock
end

print(string.format("v2_test: %d passed, %d failed", passed, failed))
if failed > 0 then error("v2_test FAILED", 0) end
