-- v2 hardware layer: relays, sensors, and the CC:Sable ship state.
--
-- Wire conventions (same physical ship as the original OS):
--   * prop speed: rotational speed controller RPM (setTargetSpeed, positive
--     = up) when output_map[prop].controller is assigned and wrapped;
--     otherwise the inverted slow-down relay link, signal = 15 - thrust
--   * rear level: rotational speed controller signed RPM (positive =
--     forward, negative = reverse) when assigned, else the inverted
--     slow-down relay link, signal = 15 - thrust
--   * prop tilt: one face per direction; ANY signal = the full 25 deg tilt,
--     so v2 treats tilt as on/off and writes 15 or 0 (stays on the relays)
--   * rear reverse, gear, starter, clutch: plain on/off
--   * lift reverse: the computer's own left face (auto-unflip)
-- Every write is cached per pin and skipped when unchanged. RSC speed
-- writes are queued (see setProp) and flushed with the telemetry fetch.
local U = require("util")

local HW = {}

local cfg, dev, cache = nil, {}, {}
local pending = {} -- queued rotational-speed-controller writes, by prop
local PROPS = { "FL", "FR", "RL", "RR" }
HW.PROPS = PROPS

-- Simulated optical sensors (peripheral type "optical_sensor"), assigned by
-- the setup wizard like any other peripheral: four forward beams at
-- different hull points plus three downward beams. Reads are plain cached
-- peripheral calls (only setRange is mainThread=true, done once at connect).
local SENSORS = { "sensor_fwd_left", "sensor_fwd_right", "sensor_fwd_top",
    "sensor_fwd_bottom", "sensor_down_front", "sensor_down_left", "sensor_down_right" }
HW.SENSORS = SENSORS
local OPTICAL_RANGE = 400 -- blocks; matches simulated-server.toml optical_sensor_max_range

function HW.init(ship)
    cfg = ship
end

function HW.connect()
    dev, cache, pending = {}, {}, {}
    local missing = {}
    for key, name in pairs(cfg.peripherals or {}) do
        -- kbd_computer is a computer ID, not a peripheral name
        if type(name) == "string" and name ~= "" and key ~= "kbd_computer" and not name:match("^%d+$") then
            local p = peripheral.wrap(name)
            if p then dev[key] = p else missing[#missing + 1] = key end
        end
    end
    -- Optical sensors: raise any shorter per-sensor range to the ship's
    -- look-ahead horizon once, here at connect (setRange is mainThread=true,
    -- so it must never happen inside the 20 Hz control tick).
    for _, k in ipairs(SENSORS) do
        local d = dev[k]
        if d and type(d.setRange) == "function" then
            local cur
            if type(d.getRange) == "function" then
                local ok, v = pcall(d.getRange)
                if ok and type(v) == "number" then cur = v end
            end
            if type(cur) ~= "number" or cur < OPTICAL_RANGE then
                pcall(d.setRange, OPTICAL_RANGE)
            end
        end
    end
    table.sort(missing)
    return missing
end

function HW.device(key) return dev[key] end

function HW.feature(name)
    local f = cfg.features or {}
    if f[name] == nil then return true end
    return not not f[name]
end

-- Call timing (debug): how long each kind of peripheral call keeps the
-- control loop waiting. Real milliseconds (os.epoch "utc"); main.lua reads
-- and resets HW.stats every tick. A call that waits for the game's main
-- thread costs a whole game tick (50 ms) of loop time.
local function now_ms()
    if os.epoch then return os.epoch("utc") end
    return os.clock() * 1000
end
HW.now_ms = now_ms
HW.stats = {}
function HW.resetStats()
    HW.stats = { pose_ms = 0, vel_ms = 0, mass_ms = 0, in_ms = 0, in_n = 0, out_ms = 0, out_n = 0 }
end
HW.resetStats()
local function stat(k, ms, nk)
    local st = HW.stats
    st[k] = (st[k] or 0) + ms
    if nk then st[nk] = (st[nk] or 0) + 1 end
end

local function write(relayKey, side, value)
    local r = dev[relayKey]
    if not r or not side then return false end
    local ck = relayKey .. ":" .. side
    if cache[ck] == value then return true end
    local t0 = now_ms()
    local ok = pcall(r.setAnalogOutput, side, value)
    stat("out_ms", now_ms() - t0, "out_n")
    if ok then cache[ck] = value end
    return ok
end

local function level(v)
    return U.clamp(math.floor((v or 0) + 0.5), 0, 15)
end

-- thrust for a lift prop: 0..15 forward, NEGATIVE to reverse (unflip on
-- an RSC-driven prop is just a negative RPM demand -- no reverse link).
-- With a rotational speed controller
-- assigned (output_map[prop].controller, wrapped with setTargetSpeed) the
-- demand converts to RPM at full float precision -- thrust/15*256, no
-- 15-level quantisation -- and is QUEUED, not called: setTargetSpeed is
-- @LuaFunction(mainThread=true), so calling it here would suspend this
-- control tick until the next server tick. Queued writes flush together
-- with the next telemetry fetch (HW.ship), all landing on the server
-- thread at the same tick boundary a tick later, so the loop keeps its
-- 50 ms period at the cost of one tick of actuation latency. Without a
-- usable controller, the inverted relay slow-down link is used as before.
function HW.setProp(prop, thrust)
    local m = (cfg.output_map or {})[prop]
    if not m then return end
    local d = m.controller and dev[m.controller] or nil
    if d and type(d.setTargetSpeed) == "function" then
        local rpm = U.clamp(math.floor((thrust or 0) / 15 * 256 + 0.5), -256, 256)
        if cache["rsc:" .. prop] ~= rpm or pending[prop] then
            pending[prop] = { dev = d, rpm = rpm }
        end
        return
    end
    write(m.relay, m.speed, 15 - level(thrust))
end

-- Does this prop's speed go straight to a rotational speed controller
-- (fractional demand, no quantise) rather than the relay speed face?
function HW.propDirect(prop)
    local m = (cfg.output_map or {})[prop]
    local d = m and m.controller and dev[m.controller] or nil
    return d ~= nil and type(d.setTargetSpeed) == "function"
end

-- tilt -1 (back) / 0 / +1 (forward)
function HW.setTilt(prop, t)
    local m = (cfg.output_map or {})[prop]
    if not m then return end
    write(m.relay, m.tilt_fwd, t > 0 and 15 or 0)
    write(m.relay, m.tilt_bwd, t < 0 and 15 or 0)
end

function HW.setRear(lvl, reverse)
    local m = (cfg.output_map or {}).REAR
    if not m then return end
    -- Rotational speed controller (when assigned): signed RPM -- positive
    -- is forward thrust, negative is reverse (the relay rev face's job,
    -- without a direction-change respool on the relay side). Queued and
    -- batched exactly like the lift props; falls back to the relay faces
    -- below when there is no usable controller.
    local d = m.controller and dev[m.controller] or nil
    if d and type(d.setTargetSpeed) == "function" then
        local signed = (reverse and HW.feature("rear_reverse") and -1 or 1) * (lvl or 0)
        local rpm = U.clamp(math.floor(signed / 15 * 256 + 0.5), -256, 256)
        if cache["rsc:REAR"] ~= rpm or pending.REAR then
            pending.REAR = { dev = d, rpm = rpm }
        end
        return
    end
    local s = 15 - level(lvl)
    write(m.relay, m.fw, s)
    write(m.relay, m.bw, s)
    if m.rev and HW.feature("rear_reverse") then
        write(m.relay, m.rev, reverse and 15 or 0)
    end
end

function HW.setGear(down)
    local g = cfg.gear_output
    if not g then return end
    write(g.relay, g.side, down and (g.deploy or 15) or (g.retract or 0))
end

local function engine() return cfg.engine or {} end

function HW.setStarter(on)
    if not HW.feature("engine_auto_start") then return end
    local e = engine()
    write(e.relay_key or "engine_relay", e.start_side or "left",
        on and (e.active or 15) or (e.inactive or 0))
end

function HW.setClutch(on)
    if not HW.feature("clutch") then return end
    local e = engine()
    write(e.relay_key or "engine_relay", e.clutch_side or "right",
        on and (e.active or 15) or (e.inactive or 0))
end

function HW.setLiftReverse(on)
    local v = on == true
    local side = engine().lift_reverse_side or "left"
    local ck = "computer:" .. side
    if cache[ck] == v then return end
    if pcall(function() return redstone.setOutput(side, v) end) then cache[ck] = v end
end

-- Steam-engine running sense: a redstone input on the computer's own face
-- (ship.engine.sense_side -- "right" on Atlas, the face opposite the
-- lift-reverse output, wired to a link that is on while the steam engine
-- turns). nil when the ship has no such input, so boot keeps its old
-- fixed timing there; true/false once wired. (CC names sides from the
-- computer's perspective: the face on YOUR left when facing the screen
-- is its "right".)
function HW.engineRunning()
    local side = engine().sense_side
    if not side then return nil end
    local ok, v = pcall(function() return redstone.getInput(side) end)
    return ok and v == true or false
end

-- Every prop stopped and untilted, rear off, reverses off. Clutch untouched.
function HW.cutAll()
    for _, p in ipairs(PROPS) do
        HW.setProp(p, 0)
        HW.setTilt(p, 0)
    end
    HW.setRear(0, false)
    HW.setLiftReverse(false)
    HW.setStarter(false)
    HW.flushProps() -- RSC speeds to 0 now (defined below; queued by setProp)
end

-- Pilot inputs: { W=0..15, S=..., SPACE=..., ... } from the input relays.
function HW.inputs()
    local keys = {}
    for relayKey, sides in pairs(cfg.input_map or {}) do
        local r = dev[relayKey]
        for key, side in pairs(sides) do
            local v = 0
            if r then
                local t0 = now_ms()
                local ok, val = pcall(r.getAnalogInput, side)
                stat("in_ms", now_ms() - t0, "in_n")
                if ok and type(val) == "number" then v = val end
            end
            keys[key] = v
        end
    end
    return keys
end

function HW.proximity()
    local p = cfg.proximity
    if not p then return 0 end
    local r = dev[p.input_key]
    if not r then return 0 end
    local t0 = now_ms()
    local ok, v = pcall(r.getAnalogInput, p.side)
    stat("in_ms", now_ms() - t0, "in_n")
    if not ok or type(v) ~= "number" then return 0 end
    return U.clamp(math.floor(v), 0, 15)
end

-- Optical-sensor look-ahead: role -> { hit, distance, block, range } for
-- every assigned sensor that answers; {} on ships fitted with none. The
-- distance is the precise float from the CC peripheral (true world distance
-- along the beam, sublevel-aware), not a 0-15 redstone level. nil distance
-- means the beam hit nothing within its range.
function HW.opticalSensors()
    local out = {}
    for _, k in ipairs(SENSORS) do
        local d = dev[k]
        if d and type(d.getDistance) == "function" then
            local e = {}
            local ok, v = pcall(d.getDistance)
            if ok and type(v) == "number" then e.distance = v end
            if type(d.hasHit) == "function" then
                local ok2, h = pcall(d.hasHit)
                if ok2 then e.hit = h == true end
            end
            if e.hit == nil then e.hit = e.distance ~= nil end
            if type(d.getBlock) == "function" then
                local ok3, b = pcall(d.getBlock)
                if ok3 and type(b) == "string" and b ~= "" then e.block = b end
            end
            if type(d.getRange) == "function" then
                local ok4, r = pcall(d.getRange)
                if ok4 and type(r) == "number" then e.range = r end
            end
            out[k] = e
        end
    end
    return out
end

-- Radar Mk.1 contact (Create Avionics): { kind, distance, closing, name?,
-- range? } or nil when no radar is assigned / no contact. kind is
-- "terrain" | "ship" | "obstructed". getContact/getRange are bare
-- @LuaFunction cache reads (not mainThread), safe in the control tick.
function HW.radar(role)
    local d = dev[role or "radar"]
    if not d or type(d.getContact) ~= "function" then return nil end
    local ok, c = pcall(d.getContact)
    if not ok or type(c) ~= "table" then return nil end
    local out = { kind = c.kind, distance = c.distance, closing = c.closingSpeed, name = c.name }
    if type(d.getRange) == "function" then
        local okr, r = pcall(d.getRange)
        if okr and type(r) == "number" then out.range = r end
    end
    return out
end

-- ------------------------------------------------------------- speaker alarm
--
-- Patterned bell rings via the wizard-assigned speaker peripheral
-- (dev.speaker, role "speaker"; silent no-op when none is assigned):
--   flipped   4 rings, rest, repeat     obstacle  3 rings, rest, repeat
--   urgent    rings on and on (rapid descent / engine will not start)
--                 until the condition clears
-- Call every control tick with the current condition (or nil); `now` is
-- os.clock() seconds and injectable for tests.
local ALARM_PATTERNS = {
    flipped = { rings = 4, gap = 0.28, rest = 1.6 },
    obstacle = { rings = 3, gap = 0.28, rest = 1.6 },
    stuck = { rings = 2, gap = 0.28, rest = 1.6 },
    urgent = { rings = 0, gap = 0.32, rest = 0 }, -- 0 rings = forever
}
local alarmState = { kind = nil, count = 0, nextAt = 0 }

-- The control loop only SETS the condition (no peripheral call, so audio
-- can never stall it); the ringing itself happens in HW.alarmTick, driven
-- by the event-side alarm loop in main.lua. (playSound is a bare
-- @LuaFunction -- not mainThread -- so even a direct call would not yield;
-- the split keeps it that way regardless.)
function HW.setAlarm(kind, now)
    if kind ~= alarmState.kind then
        alarmState.kind, alarmState.count = kind, 0
        alarmState.nextAt = now or os.clock()
    end
end

function HW.alarmTick(now)
    local kind = alarmState.kind
    if not kind then return end
    local d = dev.speaker
    if not d or type(d.playSound) ~= "function" then return end
    now = now or os.clock()
    if now < alarmState.nextAt then return end
    pcall(d.playSound, "minecraft:block.bell.use", 1.0, 1.0)
    local p = ALARM_PATTERNS[kind]
    alarmState.count = alarmState.count + 1
    if p.rings > 0 and alarmState.count >= p.rings then
        alarmState.count = 0
        alarmState.nextAt = now + p.rest
    else
        alarmState.nextAt = now + p.gap
    end
end

function HW.alarmKind() return alarmState.kind end

-- Set + tick in one call (tests; anything not on the control thread).
function HW.alarm(kind, now)
    HW.setAlarm(kind, now)
    HW.alarmTick(now)
end

-- ---------------------------------------------------------------- Sable

local function quatParts(q)
    if type(q) ~= "table" then return nil end
    if type(q.v) == "table" and q.a ~= nil then
        return q.v.x, q.v.y, q.v.z, q.a
    end
    return q.x, q.y, q.z, q.w
end

-- Rotate vector v by unit quaternion (x,y,z,w): v' = q v q*
local function rotate(x, y, z, w, vx, vy, vz)
    local tx = 2 * (y * vz - z * vy)
    local ty = 2 * (z * vx - x * vz)
    local tz = 2 * (x * vy - y * vx)
    return vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx)
end
HW._rotate = rotate

-- Raw ship state. The ship's local axes (as built): +X nose, +Y up, +Z right.
-- Returned as world-space unit vectors so nothing downstream depends on any
-- Euler convention.
local mass, mass_n = 0, 0

-- Set by fetchParallel when a "timer" event arrives while telemetry is being
-- fetched: the control loop arms its next timer BEFORE the tick's work (so
-- the wait overlaps the work), and if that timer fires during the fetch, the
-- fetch's event loop consumes the event. This flag tells the control loop
-- its timer already fired and it must not pull for it again (that pull would
-- hang: the only timer is spent). Cleared by the control loop.
HW.timer_pending = false

local function canYield()
    if coroutine.isyieldable then return coroutine.isyieldable() end
    local co, isMain = coroutine.running()
    return co ~= nil and not isMain
end

-- Run fns in parallel coroutines (a trimmed copy of CC's parallel.waitForAll
-- event loop). Every CC:Sable call is @LuaFunction(mainThread=true): it
-- suspends the caller and the task runs on the server thread at the NEXT
-- tick. Pose and velocity fetched sequentially therefore cost two server
-- ticks (100 ms) of every control tick; issued together, both tasks run at
-- the start of the same next tick, so the fetch costs one tick, and pose and
-- velocity are also measured at the same instant instead of a tick apart.
-- (The redstone relays are NOT like this -- plain @LuaFunction, no yield --
-- which is why wrapping relay reads/writes in parallel would gain nothing.)
local function fetchParallel(fns)
    local cos, filters, alive = {}, {}, #fns
    for i, fn in ipairs(fns) do cos[i] = coroutine.create(fn) end
    local event = { n = 0 }
    while alive > 0 do
        for i = 1, #fns do
            local co = cos[i]
            if co and (filters[i] == nil or filters[i] == event[1] or event[1] == "terminate") then
                local ok, param = coroutine.resume(co, table.unpack(event, 1, event.n))
                if not ok then error(param, 0) end
                if coroutine.status(co) == "dead" then
                    alive, cos[i] = alive - 1, nil
                else
                    filters[i] = param
                end
            end
        end
        if alive > 0 then
            event = table.pack(os.pullEventRaw())
            -- only the CONTROL loop's timer (HW.timer_id, set by main.lua when
            -- it arms it): other loops' timers (screen refresh, ...) also pass
            -- through here and must not count as the control timer firing
            if event[1] == "timer" and event[2] == HW.timer_id then HW.timer_pending = true end
        end
    end
end

-- Snapshot the queued RSC writes as fetch functions. A write clears its
-- queue entry (and caches the RPM) only on success, so a failed call is
-- retried next tick. Returns fns, count, and a getter for the slowest
-- call's duration (the calls run concurrently, so the batch's wall time
-- is the max, not the sum -- stat that once, not per write).
local function takeWriteFns()
    local fns, count, wall = {}, 0, 0
    for prop, e in pairs(pending) do
        count = count + 1
        local ck = "rsc:" .. prop
        fns[#fns + 1] = function()
            local t0 = now_ms()
            local ok = pcall(e.dev.setTargetSpeed, e.rpm)
            local dur = now_ms() - t0
            if dur > wall then wall = dur end
            if ok then
                cache[ck] = e.rpm
                if pending[prop] == e then pending[prop] = nil end
            end
        end
    end
    return fns, count, function() return wall end
end

-- Flush queued RSC writes on their own (fetchParallel batch, sequential
-- when the caller cannot yield). HW.ship flushes them as part of its
-- telemetry batch; this is for paths where no fetch follows (cutAll on
-- power-off / boot sequence).
function HW.flushProps()
    local fns, count, wallOf = takeWriteFns()
    if count == 0 then return end
    if canYield() then
        pcall(fetchParallel, fns)
    else
        for _, fn in ipairs(fns) do fn() end
    end
    stat("out_ms", wallOf(), nil)
    HW.stats.out_n = (HW.stats.out_n or 0) + count
end

function HW.ship()
    local s = { ok = false }
    -- mass is not used for control: read it once in a while only, alongside
    -- the pose+velocity fetch so even that costs no extra tick
    mass_n = mass_n - 1
    local wantMass = mass_n <= 0
    if wantMass then mass_n = 200 end
    local pose, vel, perr, verr
    local poseDur, velDur, massDur = 0, 0, 0
    local function fetchPose()
        local t0 = now_ms()
        local ok, v = pcall(function() return sublevel.getLogicalPose() end)
        poseDur = now_ms() - t0
        if ok then pose = v else perr = v end
    end
    local function fetchVel()
        local t0 = now_ms()
        local ok, v = pcall(function() return sublevel.getLinearVelocity() end)
        velDur = now_ms() - t0
        if ok then vel = v else verr = v end
    end
    local fns = { fetchPose, fetchVel }
    if wantMass then
        fns[#fns + 1] = function()
            local t0 = now_ms()
            local ok, m = pcall(function() return sublevel.getMass() end)
            massDur = now_ms() - t0
            if ok then mass = m end
        end
    end
    -- RSC writes queued by last tick's setProp ride along in this batch:
    -- issued now, they execute at the same next-tick boundary as the pose
    -- and velocity reads, so the whole tick's main-thread work is one tick.
    local wfns, wcount, wwall = takeWriteFns()
    for _, fn in ipairs(wfns) do fns[#fns + 1] = fn end
    if canYield() then
        local ok, err = pcall(fetchParallel, fns)
        if not ok then
            if wcount > 0 then stat("out_ms", wwall(), nil) HW.stats.out_n = (HW.stats.out_n or 0) + wcount end
            s.err = tostring(err) return s
        end
    else
        -- Nothing above us can yield (boot-time call on the root coroutine,
        -- or a plain test script): fetch sequentially instead.
        for _, fn in ipairs(fns) do fn() end
    end
    stat("pose_ms", poseDur)
    stat("vel_ms", velDur)
    if wantMass then stat("mass_ms", massDur) end
    if wcount > 0 then stat("out_ms", wwall(), nil) HW.stats.out_n = (HW.stats.out_n or 0) + wcount end
    if perr or verr then s.err = tostring(perr or verr) return s end
    local ok, err = pcall(function()
        local p = pose.position
        s.x, s.y, s.z = p.x, p.y, p.z
        local qx, qy, qz, qw = quatParts(pose.orientation)
        if not qw then error("no orientation") end
        local n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if n < 1e-9 then error("bad orientation") end
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
        s.fx, s.fy, s.fz = rotate(qx, qy, qz, qw, 1, 0, 0)
        s.ux, s.uy, s.uz = rotate(qx, qy, qz, qw, 0, 1, 0)
        s.rx, s.ry, s.rz = rotate(qx, qy, qz, qw, 0, 0, 1)
        s.vx, s.vy, s.vz = vel.x or 0, vel.y or 0, vel.z or 0
        s.mass = mass
        s.ok = true
    end)
    if not ok then s.err = tostring(err) end
    return s
end

return HW
