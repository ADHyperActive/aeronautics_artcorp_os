-- v2 control laws. Pure maths: state + setpoints in, actuator demands out.
--
-- The design goals, each a fix for something the original fought with:
--   1. LIFT IS NEVER SPENT ON ATTITUDE. Pitch/roll corrections move props in
--      pairs, one up and one down, so the mean lift stays put. Only when a
--      prop would pass 0 or 15 is the mean shifted, by at most `reserve`.
--   2. TILT IS PAID FOR PER PROP. A tilted prop keeps cos(25) of its lift, so
--      exactly that prop spins faster. Turning no longer sinks the ship.
--   3. ALTITUDE IS A CLIMB-RATE LOOP. Altitude error picks a climb rate (with
--      a braking curve), and a PI loop on the measured climb rate picks the
--      lift. Same law for climbs, holds and landings.
--   4. TILT IS ON/OFF, SO IT IS MODULATED IN TIME. Any signal gives the full
--      25 deg; a sigma-delta modulator with a minimum dwell turns a 0..1
--      demand into the right fraction of time tilted.
--   5. CONSTANT DISTURBANCES ARE LEARNED. Small integrators on pitch, roll
--      and yaw rate soak up an off-centre hull, the rear thruster's torque
--      and whatever makes the ship drift right in cruise.
local U = require("util")

local Ctl = {}
Ctl.__index = Ctl

local PROPS = { "FL", "FR", "RL", "RR" }
local FRONT = { FL = 1, FR = 1, RL = -1, RR = -1 }
local LEFT = { FL = 1, FR = -1, RL = 1, RR = -1 }

function Ctl.new(tune)
    local self = setmetatable({}, Ctl)
    self.t = tune
    self.cos_tilt = math.cos(math.rad(tune.physics.tilt_deg))
    self.hover = tune.ship.hover_throttle
    self:reset()
    return self
end

-- Hover thrust (0..15 units) calculated from first principles: the ship's
-- weight (mass x gravity, in the contraption diagram's pN units) divided by
-- the thrust one RPM of lift-prop speed generates across all lift props.
-- Per-prop thrust is linear in RPM (150,345 pN at 256 RPM ~= 587.2 pN/RPM
-- with the x2 bearing-thrust config), so no altitude-targeted sweep is
-- needed to find hover: this is the feed-forward seed, and learnHover still
-- refines it (and the air model) in flight. Returns thrust units at
-- reference density, or nil when the mass is unknown.
function Ctl:calcHover(mass)
    local k = self.t.ship.prop_thrust_rpm or 587.2
    local n = self.nprops or 4
    if not mass or mass <= 0 or not k or k <= 0 then return nil end
    local weight = mass * self.t.physics.gravity
    return U.clamp(weight / (n * k) / 256 * 15, 0, 15)
end

function Ctl:reset()
    self.vi = 0          -- climb-rate integrator (m/s^2)
    -- trims are LEARNED values: kept across an engine start (they used to be
    -- zeroed here on every start, so a calibration never survived a flight)
    self.pi_, self.ri = self.pi_ or 0, self.ri or 0
    self.yi = self.yi or 0
    -- learned per-rear-level feedforwards (pitch units, yaw duty)
    self.rear_pk = self.rear_pk or 0
    self.rear_rk = self.rear_rk or 0
    -- which way a correction actually moves the hull: +1 as designed, -1 if
    -- the ship is wired/oriented the other way. Measured at take-off (see
    -- Flight:calibStep) and kept with the learned values.
    self.roll_sign = self.roll_sign or 1
    self.pitch_sign = self.pitch_sign or 1
    self.rear_yk = self.rear_yk or 0
    self.rear_level = 0
    self.sd = { L = { frac = 0 }, R = { frac = 0 }, Y = { out = 0, t = 99 }, F = { out = 0, t = 99 } }
    self.prev_out = nil
    self.sat = 0         -- last allocation: +1 lift capped high, -1 low
    self.margin = 15
end

-- RESET LEARNED VALUES: trims and feedforwards back to zero, calibration
-- needed again (the measured air is kept: it belongs to the world).
function Ctl:clearTrims()
    self.pi_, self.ri, self.yi = 0, 0, 0
    self.rear_pk, self.rear_rk, self.rear_yk, self.yaw_brake = 0, 0, 0, nil
    self.calibrated = 0
end

-- Trims learn faster while calibrating, and not at all once calibrated
-- (frozen until the next RESET).
function Ctl:trimRate()
    if (self.calibrated or 0) > 0 then return 0 end
    return self.calibrating and (self.t.calibration and self.t.calibration.boost or 4) or 1
end

-- Keep learned trims, forget transient state (used on mode changes).
function Ctl:softReset()
    self.vi = 0
end

-- ------------------------------------------------------------ vertical

-- Climb-rate setpoint toward a target altitude: proportional close in,
-- limited by a braking curve and the climb/sink caps.
function Ctl:rateFor(s, alt_target)
    local v = self.t.vertical
    local e = alt_target - s.alt
    local mag = math.min(v.alt_gain * math.abs(e), U.brakeSpeed(math.abs(e), v.brake_accel))
    if e >= 0 then return math.min(mag, v.climb_max) end
    return -math.min(mag, v.sink_max)
end

-- Lift (mean prop thrust in vertical units, i.e. before tilt compensation)
-- that drives the measured climb rate to vs_sp.
function Ctl:lift(s, dt, vs_sp)
    local v, g = self.t.vertical, self.t.physics.gravity
    local err = vs_sp - s.vs
    local can_int = not ((self.sat > 0 and err > 0) or (self.sat < 0 and err < 0))
    if can_int then
        self.vi = U.clamp(self.vi + v.rate_int * err * dt, -v.int_limit, v.int_limit)
    end
    local a_cmd = U.clamp(v.rate_gain * err + self.vi, -0.8 * g, 0.9 * g)
    local cosatt = math.max(math.abs(s.up_y or 1), 0.5)
    self.vs_sp, self.a_cmd = vs_sp, a_cmd
    return self.hover / (s.press * s.den) * (1 + a_cmd / g) / cosatt
end

-- Altitude hold the pilot's way: set the prop speed that exactly holds the
-- ship up AT the target altitude, and keep it there. Below the target the
-- air is thicker, so that speed lifts; above it the air is thinner, so it
-- sinks; climbing fast, the airflow through the props takes lift away. The
-- air itself brings the ship most of the way to the target; a small P/D
-- feedback term (clamped to a few thrust units) damps the arrival, because
-- the density spring alone is underdamped behind ~1 s of prop spool lag --
-- and wherever the air is unmeasured the assumed trend is wrong outright.
-- The learned hover throttle (see below) corrects the speed if the ship
-- settles a little off.
function Ctl:holdLift(s, alt_target)
    local cosatt = math.max(math.abs(s.up_y or 1), 0.5)
    self.vi = 0
    self.vs_sp, self.a_cmd = nil, 0
    local v = self.t.vertical
    local fbMax = v.hold_fb_max or 2.5
    local fb = U.clamp((v.hold_fb_gain or 0.12) * (alt_target - s.alt)
        - (v.hold_fb_damp or 0.18) * (s.vs or 0), -fbMax, fbMax)
    if self.atmos then return (self.atmos:hoverAt(alt_target) + fb) / cosatt end
    local ph = self.t.physics
    local press_t = math.exp(-ph.press_k * (alt_target - ph.press_ref))
    return (self.hover / press_t + fb) / cosatt
end

-- In-flight air learning: when the ship hangs steady, the lift it is
-- actually using IS the hover speed at this altitude. With an atmosphere
-- model (atmos.lua) every such moment is a measurement of the air there;
-- `hover` (the speed at the reference altitude) is then read off the model.
-- Not near the ground (ground effect) and not moving fast (airflow).
function Ctl:learnHover(s, dt, lift_used, near_ground)
    local v = self.t.vertical
    if not v.hover_learn or not lift_used then return end
    -- untilted props only: with a tilt on, the vertical share of the
    -- thrust is only estimated and would bias the measurement
    local untilted = (self.sd.L.frac or 0) < 0.01 and (self.sd.R.frac or 0) < 0.01
    -- Not accelerating = lift equals weight, also while climbing or sinking
    -- at a steady rate (the airflow term `den` corrects for the speed): the
    -- ship measures the air on its way up, not only when it hangs still.
    local steady = math.abs(s.vs) <= 7 and math.abs(s.accel or 0) <= 0.3
        and math.abs(s.pitch) <= 6 and math.abs(s.roll) <= 6 and untilted
    -- (props pinned at full speed and still hanging there is a good sample
    -- too: it is the ceiling. lift_used is what the props really got.)
    -- props take a second or so to reach a new speed: only measure once the
    -- ship has been steady for a while and the lift asked for is not moving
    -- faster than a steady climb needs (else the props are still on their
    -- way to it and the sample is biased; this used to feed on itself: a
    -- sample moved the model, which moved the command)
    local lp = self.lu_prev or lift_used
    if math.abs(lift_used - lp) > (0.005 + 0.07 * dt) * math.max(lift_used, 1) then steady = false end
    self.lu_prev = lift_used
    self.steady_t = steady and (self.steady_t or 0) + dt or 0
    if self.steady_t < 3 then return end
    local g = self.t.physics.gravity
    local here = lift_used * s.den * math.abs(s.up_y or 1) / (1 + (s.accel or 0) / g)
    local base = self.t.ship.hover_throttle
    if self.atmos then
        if near_ground or (s.hspeed or 0) > 12 then return end
        -- Plausibility gate. A ship RESTING on the ground while the phase
        -- says "flying" (this ship's proximity sensor reads 0 grounded, so
        -- near_ground above never fires and touchdown never registers) is
        -- perfectly steady with the controller asking for low lift -- the
        -- ground supplies the rest, and every steady guard passes. Recording
        -- that lift as the hover speed poisoned the air model on v2.45
        -- (hover collapsed 6.00 -> 0.66). A genuinely airborne steady ship
        -- cannot hover at a sixth of the model's speed, so reject samples
        -- far below the model. Trade-off: a world whose true hover is >5x
        -- away from the model cannot learn via atmos (the model starts at
        -- the configured base) -- accepted; the clamp on the result below
        -- has the same spirit as the non-atmos fallback.
        local expected = self.atmos:hoverAt(s.alt)
        if here < 1.0 or here < expected / 5 then return end
        self.atmos:observe(s.alt, here, dt)
        if #self.atmos:points() > 0 then
            self.hover = U.clamp(self.atmos:hoverAt(self.t.physics.press_ref), base * 0.6, base * 1.5)
        end
        return
    end
    local meas = here * s.press
    meas = U.clamp(meas, base * 0.6, base * 1.5)
    self.hover = U.lowpass(self.hover, meas, dt, v.hover_learn_tau)
end

-- ------------------------------------------------------------ attitude

local function deadband(e, d)
    if e > d then return e - d elseif e < -d then return e + d end
    return 0
end

-- Per-prop differential (prop units) for pitch and roll setpoints.
-- dp > 0 raises the nose (front props up, rear down); dr > 0 rolls right
-- side down (left props up, right down).
function Ctl:attitude(s, dt, pitch_sp, roll_sp)
    local a = self.t.attitude
    local scale = U.clamp(1 / (s.press * s.den), 1, 3)

    local ep = U.wrap180(pitch_sp - s.pitch)
    local er = U.wrap180(roll_sp - s.roll)
    -- rear thrust pitches the hull in proportion to its level: learn that
    -- gain (adaptive feedforward, regressor = rear level) so the correction
    -- arrives with the thrust instead of after the integrator catches up
    local rl = (self.rear_level or 0) / 15
    if math.abs(rl) > 0.1 then
        self.rear_pk = U.clamp(self.rear_pk + a.ki * 4 * ep * rl * dt, -a.max_corr, a.max_corr)
        -- Rear thrust rolls the hull too (about 5 deg right at cruise speed
        -- on the real ship, steady, and it slowly walks the heading off):
        -- learned the same way, so the bank command is not spent fighting it
        self.rear_rk = U.clamp(self.rear_rk + (a.rear_roll_ki or 0.008) * er * rl * dt, -a.max_corr, a.max_corr)
    end
    -- separate roll gains: a long, narrow hull is far harder to pitch than
    -- to roll, and pitch-level damping makes the light roll axis oscillate
    local rk = a.roll or {}
    -- Large-angle damping boost: past ~20 deg of error the kd term grows up
    -- to 1.5x, killing angular momentum BEFORE the hull swings back through
    -- level (the overshoot-into-flip failure). Inactive in normal hover and
    -- cruise attitude work, so trim/hover behaviour is unchanged.
    local function kdBoost(err) return 1 + 0.5 * U.clamp((math.abs(err) - 20) / 40, 0, 1) end
    local pP, pD = a.kp * deadband(ep, a.deadband), -a.kd * kdBoost(ep) * s.pitch_rate
    local rP, rD = (rk.kp or a.kp) * deadband(er, rk.deadband or a.deadband), -(rk.kd or a.kd) * kdBoost(er) * s.roll_rate
    local dp = pP + pD + self.pi_ + self.rear_pk * rl
    local dr = rP + rD + self.ri + self.rear_rk * rl
    -- debug (black box): each term's share, prop units, before clamp/scale
    self.dbg_att = { pP = pP, pD = pD, pI = self.pi_ + self.rear_pk * rl, rP = rP, rD = rD, rI = self.ri + self.rear_rk * rl, scale = scale }
    -- integrate only while the output is not pinned (anti-windup)
    if math.abs(dp) < a.max_corr then
        self.pi_ = U.clamp(self.pi_ + a.ki * self:trimRate() * ep * dt, -a.int_limit, a.int_limit)
    end
    if math.abs(dr) < a.max_corr then
        self.ri = U.clamp(self.ri + (rk.ki or a.ki) * self:trimRate() * er * dt, -a.int_limit, a.int_limit)
    end
    dp = U.clamp(dp, -a.max_corr, a.max_corr) * scale
    dr = U.clamp(dr, -a.max_corr, a.max_corr) * scale
    self.att_scale = scale
    return dp * self.pitch_sign, dr * self.roll_sign
end

-- ------------------------------------------------------------ yaw

function Ctl:yawRateFor(heading_err)
    local y = self.t.yaw
    local e = math.abs(heading_err) - y.hold_band
    if e <= 0 then return 0 end
    local brake = 0.7 * (self.yaw_brake or y.brake_accel)
    local mag = math.min(y.heading_gain * e, U.brakeSpeed(e, brake), y.rate_max)
    return U.sign(heading_err) * mag
end

-- Tilt duty -1..1 (+ = turn right) that holds yaw rate at rate_sp.
function Ctl:yaw(s, dt, rate_sp)
    local y = self.t.yaw
    local err = rate_sp - s.yaw_rate
    -- holding still and barely turning: leave the tilts alone (every tilt
    -- change is a small lift transient on that side)
    if rate_sp == 0 and math.abs(s.yaw_rate) < 1 then
        self.dbg_yaw = { sp = 0, u = 0 }
        return 0
    end
    local rl = (self.rear_level or 0) / 15
    if math.abs(rl) > 0.1 and math.abs(err) < 4 then
        self.rear_yk = U.clamp(self.rear_yk + y.rate_int * 4 * err * rl * dt, -1, 1)
    end
    local u = y.rate_gain * err + self.yi + self.rear_yk * rl
    -- the integrator learns steady torques, so it only runs near a steady
    -- rate (during a big turn the error is the turn, not a disturbance)
    if math.abs(u) < 1 and math.abs(err) < 4 then
        self.yi = U.clamp(self.yi + y.rate_int * self:trimRate() * err * dt, -y.int_limit, y.int_limit)
    end
    u = U.clamp(u, -1, 1)
    self.dbg_yaw = { sp = rate_sp, u = u }
    -- learn how hard the ship can actually brake a turn: full opposite tilt
    -- while still turning, measured from the rate change
    -- (whole braking episodes, averaged: a per-tick derivative is too noisy)
    local r = s.yaw_rate
    local braking = math.abs(u) > 0.95 and u * r < 0 and math.abs(r) > 2
    local ep = self.yaw_ep
    if braking and not ep then
        self.yaw_ep = { t = 0, r0 = math.abs(r) }
    elseif braking then
        ep.t = ep.t + dt
        ep.r1 = math.abs(r)
    elseif ep then
        if ep.t >= 0.6 and ep.r1 and ep.r0 > ep.r1 then
            local decel = (ep.r0 - ep.r1) / ep.t
            local prev = self.yaw_brake or y.brake_accel
            self.yaw_brake = U.clamp(prev + 0.5 * (decel - prev), 0.5, 20)
        end
        self.yaw_ep = nil
    end
    return u
end

-- Fore/aft tilt duty -1..1 (+ = push forward) toward a forward speed.
function Ctl:fwd(s, u_sp, fine)
    local h = self.t.hover
    local e = u_sp - s.u
    if math.abs(e) < h.fwd_dead then return 0 end
    return U.clamp(h.fwd_gain * (fine and 2.5 or 1) * e, -1, 1)
end

-- Bank angle (deg) that cancels sideways drift toward w_sp.
function Ctl:lateral(s, w_sp, fine)
    local h = self.t.hover
    local g, m = h.lat_gain, h.lat_max
    if fine then g, m = g * 2, m * 1.5 end
    return U.clamp(g * ((w_sp or 0) - s.w), -m, m)
end

-- ------------------------------------------------------------ allocation

-- On/off tilt with hysteresis and minimum hold times. A huge hull reacts
-- slowly, so instead of flickering the tilt many times a second (each flip
-- is a big torque kick: the vibration), a side tilts only when the demand
-- is clearly there, stays tilted at least `min_on`, and once released stays
-- level at least `min_off`. Between pulses the ship coasts on momentum.
local function modulate(ch, u, dt, tc)
    ch.t = (ch.t or 0) + dt
    local want = ch.out
    if ch.out == 0 then
        if u >= tc.on then want = 1 elseif u <= -tc.on then want = -1 end
        if want ~= 0 and ch.t < tc.min_off then want = 0 end
    else
        -- keep going while the demand still points the same way
        if u * ch.out < tc.off then want = 0 end
        if ch.t < tc.min_on then want = ch.out end
    end
    if want ~= ch.out then
        ch.out = want
        ch.t = 0
    end
    return ch.out
end

-- lift: mean vertical thrust; dp/dr: differentials; fwd/yaw: tilt duties.
-- moment_sign = -1 while the lift is reversed (unflip). Returns
-- { FL = speed, ..., tilt = { FL = -1|0|1, ... } } and records saturation.
function Ctl:allocate(dt, lift, dp, dr, fwd, yaw, moment_sign)
    local a, y = self.t.attitude, self.t.yaw
    moment_sign = moment_sign or 1
    yaw = (yaw or 0) * y.sign
    fwd = (fwd or 0) * self.t.hover.tilt_sign
    -- Two pulse channels, turn and travel; each side is their sum, so a turn
    -- always tilts both sides at the same instant (pure rotation, no shove).
    local tc = self.t.tilt
    local Y = modulate(self.sd.Y, yaw, dt, tc)
    local F = modulate(self.sd.F, fwd, dt, tc)
    local tl = U.clamp(F + Y, -1, 1)
    local tr = U.clamp(F - Y, -1, 1)

    -- lift compensation follows the mechanism's travel, not the command
    local lag = math.max(self.t.physics.tilt_lag or 0, dt)
    for side, t in pairs({ L = tl, R = tr }) do
        local ch = self.sd[side]
        ch.frac = U.approach(ch.frac, (t ~= 0) and 1 or 0, dt / lag)
    end
    local c, d = {}, {}
    for _, p in ipairs(PROPS) do
        local frac = self.sd[(LEFT[p] > 0) and "L" or "R"].frac
        c[p] = 1 - (1 - self.cos_tilt) * frac
        d[p] = moment_sign * (FRONT[p] * dp + LEFT[p] * dr)
    end

    -- High side: shift the mean down (up to `reserve`), then shrink the
    -- differential. Low side mirrors it. Altitude takes the small hit,
    -- attitude keeps its authority. The reserve GROWS with the differential
    -- demand (up to 7): a fixed 2 meant a saturated climb pinned every prop
    -- at 15 with zero attitude authority left (the obstacle-climb wedge).
    local dem = 0
    for _, p in ipairs(PROPS) do dem = math.max(dem, math.abs(d[p])) end
    local reserve = U.clamp(math.max(a.reserve or 2, dem * 0.65), 2, 7)
    local sat = 0
    local over = -math.huge
    for _, p in ipairs(PROPS) do over = math.max(over, lift + d[p] - 15 * c[p]) end
    if over > 0 then
        sat = 1
        lift = lift - math.min(over, reserve)
        local k = 1
        for _, p in ipairs(PROPS) do
            if d[p] > 0 then
                local room = 15 * c[p] - lift
                if lift + d[p] > 15 * c[p] then k = math.min(k, math.max(room, 0) / d[p]) end
            end
        end
        for _, p in ipairs(PROPS) do d[p] = d[p] * k end
    end
    local under = math.huge
    for _, p in ipairs(PROPS) do under = math.min(under, lift + d[p]) end
    if under < 0 then
        sat = -1
        lift = lift + math.min(-under, reserve)
        local k = 1
        for _, p in ipairs(PROPS) do
            if d[p] < 0 and lift + d[p] < 0 then k = math.min(k, math.max(lift, 0) / -d[p]) end
        end
        for _, p in ipairs(PROPS) do d[p] = d[p] * k end
    end

    local out = { tilt = {} }
    local margin, used = 15, 0
    -- prop speeds change at most `slew` units/s: smooth thrust changes on a
    -- hull this size instead of step kicks every tick
    local slew = (a.slew or 8) * dt
    local prev = self.prev_out or {}
    self.prev_out = prev
    for _, p in ipairs(PROPS) do
        local v = U.clamp((lift + d[p]) / c[p], 0, 15)
        if prev[p] then v = U.clamp(v, prev[p] - slew, prev[p] + slew) end
        prev[p] = v
        out[p] = v
        out.tilt[p] = (LEFT[p] > 0) and tl or tr
        used = used + v * c[p]
        margin = math.min(margin, 15 - v)
    end
    self.sat, self.margin = sat, margin
    out.lift_used = used / 4
    return out
end

return Ctl
