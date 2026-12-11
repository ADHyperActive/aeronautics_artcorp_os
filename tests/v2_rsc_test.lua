-- Rotational speed controllers (v2.47): lift-prop speed goes straight to
-- Create RSC peripherals in RPM (setTargetSpeed, mainThread=true), batched
-- concurrently -- queued by setProp, flushed with the telemetry fetch --
-- while props without a usable controller keep the relay slow-down link.
package.path = "./v2/lib/?.lua;" .. package.path
for _, m in ipairs({ "hw", "util" }) do package.loaded[m] = nil end

local passed, failed = 0, 0
local function check(name, ok, detail)
    if ok then passed = passed + 1 else
        failed = failed + 1
        print("FAIL: " .. name .. (detail and (" -- " .. tostring(detail)) or ""))
    end
end

local saved = { peripheral = rawget(_G, "peripheral"), redstone = rawget(_G, "redstone"),
    sublevel = rawget(_G, "sublevel"), pullEventRaw = os.pullEventRaw }

-- ------------------------------------------------------------ fakes
-- mainThread-peripheral behaviour: when called from a yieldable coroutine
-- the call suspends until its "task_complete" event is fed back (the same
-- mock pattern as the Sable calls in v2_main_test.lua).
local pending, task_n = {}, 0
local function yielding(fn)
    return function(...)
        local args = { ... }
        if coroutine.isyieldable() then
            task_n = task_n + 1
            local n = task_n
            pending[#pending + 1] = { "task_complete", n, true }
            repeat local _, id = coroutine.yield("task_complete") until id == n
        end
        return fn(table.unpack(args))
    end
end

local function fakeRSC()
    local r = { calls = {}, target = 0 }
    -- the call is ISSUED (task queued + recorded) the moment it is made;
    -- the speed itself lands only when the task_complete comes back
    function r.setTargetSpeed(rpm)
        r.calls[#r.calls + 1] = rpm
        if coroutine.isyieldable() then
            task_n = task_n + 1
            local n = task_n
            pending[#pending + 1] = { "task_complete", n, true }
            repeat local _, id = coroutine.yield("task_complete") until id == n
        end
        r.target = rpm
    end
    r.getTargetSpeed = function() return r.target end
    return r
end

local function fakeRelay()
    local r = { out = {}, inp = {} }
    function r.setAnalogOutput(side, v) r.out[side] = v end
    function r.getAnalogInput(side) return r.inp[side] or 0 end
    return r
end

local ship = {
    features = {},
    peripherals = {
        output_FL = "relay_3", output_FR = "relay_4", output_RL = "relay_5", output_RR = "relay_6",
        controller_FL = "speed_FL", controller_FR = "speed_FR",
        controller_RL = "speed_RL", controller_RR = "speed_RR", controller_REAR = "speed_REAR",
    },
    output_map = {
        FL = { relay = "output_FL", tilt_fwd = "front", tilt_bwd = "back", speed = "left", controller = "controller_FL" },
        FR = { relay = "output_FR", tilt_fwd = "front", tilt_bwd = "back", speed = "right", controller = "controller_FR" },
        RL = { relay = "output_RL", tilt_fwd = "front", tilt_bwd = "back", speed = "left", controller = "controller_RL" },
        RR = { relay = "output_RR", tilt_fwd = "front", tilt_bwd = "back", speed = "right", controller = "controller_RR" },
        REAR = { relay = "output_REAR", fw = "front", bw = "back", rev = "top", controller = "controller_REAR" },
    },
}
local rsc, relays = {}, {}
_G.peripheral = {
    wrap = function(name)
        if name:match("^speed_") then
            rsc[name] = rsc[name] or fakeRSC()
            return rsc[name]
        end
        relays[name] = relays[name] or fakeRelay()
        return relays[name]
    end,
    getNames = function() return {} end,
    getType = function() return nil end,
}
_G.redstone = { setOutput = function() end }
_G.sublevel = {
    getLogicalPose = yielding(function()
        return { position = { x = 0, y = 100, z = 0 }, orientation = { x = 0, y = 0, z = 0, w = 1 } }
    end),
    getLinearVelocity = yielding(function() return { x = 0, y = 0, z = 0 } end),
    getMass = function() return 1000 end,
}
os.pullEventRaw = function(filter) return coroutine.yield(filter) end

local HW = require("hw")
HW.init(ship)

-- Drive a coroutine to completion, feeding it the queued task_complete
-- events (FIFO). Returns everything the final resume returned.
local function drive(fn, ...)
    local args = { ... }
    local co = coroutine.create(function() return fn(table.unpack(args)) end)
    local res = { coroutine.resume(co) }
    while coroutine.status(co) ~= "dead" do
        local ev = table.remove(pending, 1)
        if not ev then error("drive: coroutine yielded with no event queued") end
        res = { coroutine.resume(co, table.unpack(ev)) }
        if not res[1] then error(tostring(res[2])) end
    end
    if not res[1] then error(tostring(res[2])) end
    return table.unpack(res, 2, #res)
end

-- ------------------------------------------------------------ sequential (root) behaviour
HW.connect()
check("rsc: propDirect when a controller with setTargetSpeed is wrapped", HW.propDirect("FL") == true)
HW.setProp("FL", 7.5)
check("rsc: setProp only queues (no call yet)", #rsc.speed_FL.calls == 0)
HW.flushProps()
check("rsc: flush at root (sequential) writes thrust 7.5 -> 128 RPM",
    #rsc.speed_FL.calls == 1 and rsc.speed_FL.calls[1] == 128 and rsc.speed_FL.target == 128,
    table.concat(rsc.speed_FL.calls, ","))
HW.setProp("FL", 7.5)
HW.flushProps()
check("rsc: unchanged RPM is deduped by the cache", #rsc.speed_FL.calls == 1)
HW.setProp("FL", 6) HW.flushProps()
HW.setProp("FL", 15) HW.flushProps()
HW.setProp("FL", 0) HW.flushProps()
HW.setProp("FL", 99) HW.flushProps()
check("rsc: mapping 6->102, 15->256, 0->0, clamp 99->256",
    rsc.speed_FL.calls[2] == 102 and rsc.speed_FL.calls[3] == 256
    and rsc.speed_FL.calls[4] == 0 and rsc.speed_FL.calls[5] == 256,
    table.concat(rsc.speed_FL.calls, ","))
HW.setProp("FL", -7.5) HW.flushProps()
HW.setProp("FL", -99) HW.flushProps()
check("rsc: negative thrust -> negative RPM (unflip reverse), clamp -99->-256",
    rsc.speed_FL.calls[6] == -128 and rsc.speed_FL.calls[7] == -256,
    table.concat(rsc.speed_FL.calls, ","))

-- ------------------------------------------------------------ concurrent batch
HW.connect()
for _, p in ipairs({ "FL", "FR", "RL", "RR" }) do rsc["speed_" .. p].calls, rsc["speed_" .. p].target = {}, 0 end
HW.setProp("FL", 1) HW.setProp("FR", 2) HW.setProp("RL", 3) HW.setProp("RR", 4)
local issuedAtFirstYield
local co = coroutine.create(function()
    HW.flushProps()
    return "done"
end)
local ok = coroutine.resume(co)
issuedAtFirstYield = rsc.speed_FL.target == 0 and rsc.speed_FR.target == 0
    and rsc.speed_RL.target == 0 and rsc.speed_RR.target == 0
    and #rsc.speed_FL.calls == 1 and #rsc.speed_FR.calls == 1
    and #rsc.speed_RL.calls == 1 and #rsc.speed_RR.calls == 1
check("rsc: all four writes ISSUED before any completes (concurrent, one tick)", ok and issuedAtFirstYield)
while coroutine.status(co) ~= "dead" do
    local ev = table.remove(pending, 1)
    if not ev then error("concurrent flush starved") end
    ok = coroutine.resume(co, table.unpack(ev))
end
check("rsc: concurrent flush lands 1->17, 2->34, 3->51, 4->68 RPM",
    ok and rsc.speed_FL.target == 17 and rsc.speed_FR.target == 34
    and rsc.speed_RL.target == 51 and rsc.speed_RR.target == 68,
    string.format("%s/%s/%s/%s", rsc.speed_FL.target, rsc.speed_FR.target,
        rsc.speed_RL.target, rsc.speed_RR.target))

-- ------------------------------------------------------------ pipelined through HW.ship
HW.setProp("FL", 7.5) -- queued, not yet sent
check("rsc: queued write not sent by setProp", rsc.speed_FL.target == 17)
local s = drive(HW.ship)
check("rsc: HW.ship flushes the queued write in its telemetry batch",
    s.ok == true and rsc.speed_FL.target == 128 and s.x == 0 and s.y == 100, s.err)
check("rsc: ship pose+velocity still read alongside the write", s.ok == true)

-- ------------------------------------------------------------ rear thruster on RSC (signed RPM)
HW.setRear(7, false)
HW.flushProps()
check("rear rsc: level 7 forward -> +119 RPM", rsc.speed_REAR.target == 119, rsc.speed_REAR.target)
HW.setRear(7, true)
HW.flushProps()
check("rear rsc: reverse -> -119 RPM", rsc.speed_REAR.target == -119, rsc.speed_REAR.target)
ship.features = { rear_reverse = false }
HW.setRear(7, true)
HW.flushProps()
check("rear rsc: reverse ignored without the rear_reverse feature -> +119",
    rsc.speed_REAR.target == 119, rsc.speed_REAR.target)
ship.features = {}

-- ------------------------------------------------------------ cutAll zeroes RSCs
HW.cutAll()
check("rsc: cutAll flushes 0 RPM to every controller",
    rsc.speed_FL.target == 0 and rsc.speed_FR.target == 0
    and rsc.speed_RL.target == 0 and rsc.speed_RR.target == 0
    and rsc.speed_REAR.target == 0)

-- ------------------------------------------------------------ relay fallback
local ship2 = {
    features = {},
    peripherals = { output_FR = "relay_4" },
    output_map = { FR = { relay = "output_FR", speed = "right" } }, -- no controller key
}
HW.init(ship2)
HW.connect()
check("relay: propDirect false without an assigned controller", HW.propDirect("FR") == false)
HW.setProp("FR", 3)
check("relay: fallback writes inverted slow-down 15-3=12 to the speed face",
    relays.relay_4.out.right == 12, relays.relay_4.out.right)

-- a wrapped device WITHOUT setTargetSpeed must also fall back
ship2.output_map.FR.controller = "speed_FR"
HW.init(ship2)
rsc.speed_FR.setTargetSpeed = nil
HW.connect()
check("relay: propDirect false when the wrapped device has no setTargetSpeed",
    HW.propDirect("FR") == false)

-- ------------------------------------------------------------ restore
_G.peripheral, _G.redstone, _G.sublevel = saved.peripheral, saved.redstone, saved.sublevel
os.pullEventRaw = saved.pullEventRaw
for _, m in ipairs({ "hw", "util" }) do package.loaded[m] = nil end
print(string.format("v2_rsc_test: %d passed, %d failed", passed, failed))
if failed > 0 then error("v2_rsc_test FAILED", 0) end
