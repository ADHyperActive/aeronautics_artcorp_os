-- Flight OS version. Numbering: 2.8, 2.9, 2.20, 2.21 ... 2.99, 2.100 (the part
-- after the dot is a plain counter, never "3.0"). Bumped with EVERY change that reaches the ship, with a
-- short keyword saying what the change aimed at, so the pilot can tell at a
-- glance which build is running. The keyword shows on the ship terminal at
-- start-up, in the log and on the error screen; the cockpit screen (start
-- screen, SHIP tab) shows the number only. Newest first.
local history = {
    { "2.57", "CAL FULL", "calibration is a fullscreen cockpit screen (FLY layout, gauges replaced with calibration state) entered from a START CALIBRATION start screen when uncalibrated, instead of a banner" },
    { "2.59", "UPDATE", "UPDATE button on CTRL (replaces LAND + OFF): type a commit code on the keyboard computer or press enter for latest; downloads and applies the update on restart, no need to reach the ship computer" },
    { "2.58", "HOVER CALC", "hover feed-forward calculated from ship mass and per-prop thrust per RPM instead of the altitude-targeted sweep (removed); learning still refines it" },
    { "2.56", "CAL VIEW", "monitor shows live calibration(s) - trim and hover sweep stage, measurements, progress bar and ETA - on every tab while they run" },
    { "2.55", "HOVER MAP", "after calibration trim lands, a hover sweep probes RPM 10-256 at the calibration altitude and stores the measured hover speed as a feed-forward point, so the altitude PID only cleans up residuals instead of doing all the work" },
    { "2.54", "REVERSE RPM", "unflip reverse on speed-controller props is a negative RPM demand instead of driving the lift-reverse link (link kept only for relay-driven props)" },
    { "2.53", "SENSE SIDE", "engine-running sense link is read on the computer's right face (the side opposite the lift-reverse output)" },
    { "2.52", "RPM+SENSE", "throttle values display in RPM; prop bars are green forward / blue reverse / red fault (full commanded, not climbing); boot waits for the engine-running sense link after the starter (skipped if already on)" },
    { "2.51", "NUMPAD", "tap any gain in the TUNE PID panel to open its numpad page and type the exact value (HOVER takes RPM 0-256); navbar taps exit the page" },
    { "2.50", "HOVER", "the TUNE PID panel can now step the hover thrust itself (the learned hover both altitude lanes fly on), live and saved across restarts" },
    { "2.49", "FULL RPM", "the rear thruster also runs on its rotational speed controller: signed RPM (forward positive, reverse negative), relay faces kept as fallback" },
    { "2.48", "TUNE", "manual PID tuning on the SHIP tab: +/- steps pitch/roll/trim and altitude gains by 15% live, saved across restarts, DEFAULTS restores them" },
    { "2.47", "RPM", "lift-prop rotational speed controllers drive the props directly in RPM (256 steps, no 15-level redstone quantisation); tilt stays on the relays" },
    { "2.46", "STEADY", "altitude hold stops bobbing: hover learning rejects ground-rest samples that poisoned the air model (hover had collapsed to 0.66), and poisoned saved values are clamped/rejected on boot" },
    { "2.45", "ON TIME", "control loop back to 20 Hz: pose+velocity fetched together (one server tick, not two) and the tick timer armed before the work; was ~150 ms" },
    { "2.44", "STAY ON COURSE", "cruise learns the roll the rear thrust causes, so banking can steer back mid-flight" },
    { "2.43", "NO AUTO-LAND", "TAKE OFF button cannot turn into AUTO-LAND for 5 s; a held tap counts once" },
    { "2.42", "CAL LIMIT", "calibration always finishes (120 s limit); its % counts toward that, no more stuck at 99%" },
    { "2.41", "AUTO START", "a remote DISPATCH starts the engines itself, then takes off and flies" },
    { "2.40", "FULL SPEED", "A/P cruise speed only drops for the approach: no heading cap, pitch guard only at 20 deg" },
    { "2.39", "PLUG IN", "no in-game setup: v1-style plug-in wizard for peripheral names; disk = world data only; ATLAS splash" },
    { "2.38", "SHOW ME", "setup fires each relay face and asks what moved: learns relays AND faces, any wiring" },
    { "2.37", "WELCOME", "first-launch setup (wiring, first-flight guide, tour) and a save-slot manager" },
    { "2.36", "CALIBRATE", "trims kept across engine starts; after RESET: hover hands-off, calibrate, freeze" },
    { "2.35", "FULL THRUST", "A/P cruises at full rear thrust; no more cruise timeout on long trips" },
    { "2.34", "DISPATCH", "ArtCorp remote can send the ship to any of its waypoints; full waypoint list on request" },
    { "2.33", "GEAR UP", "autopilot raises the gear once the ground is out of sensor range" },
    { "2.32", "NO ESCAPE", "pilot can't cancel, land, E-STOP or switch off a summoned ship, or clear an ArtCorp E-STOP" },
    { "2.31", "NUDGE", "level-1 rear nudges when stalled short of the waypoint; re-aim no longer waits on altitude" },
    { "2.30", "FLEET LINK", "ArtCorp remote can scan, E-STOP, force-land, summon and lock this ship over rednet" },
    { "2.29", "TAKE OFF", "TAKE OFF button: title only (no stale \"LIFT TO 6 M\")" },
    { "2.28", "SHIP DISK", "save / load the ship (wiring, learned, air, waypoints) to a floppy" },
    { "2.27", "QUICK START", "A/P climbs at once (no wait for the direction check); take-off +20 m" },
    { "2.26", "W FORWARD", "hover W/S tilt direction matches the ship (W was going backwards)" },
    { "2.25", "AIR SENSE", "measures the air it flies in: ceiling + altitude hold adapt to any world; cruise Y270" },
    { "2.24", "SIDE LEAN", "lean against sideways drift when stopping/landing; turns aim at a fixed heading" },
    { "2.23", "GLIDE", "fixed prop speed holds altitude (air settles it); cruise steers by banking, no tilt" },
    { "2.22", "YAW FLIP", "yaw direction reversed to match the ship; A/P climbs first, then turns" },
    { "2.21", "REAL TIME", "uses the real control tick (~0.2 s, not 0.05 s); black box + call timing logs" },
    { "2.20", "CALM ROLL", "gains for a strong, 1 s late hull; fine prop steps; lag-proof direction check" },
    { "2.9", "DIR CHECK", "take-off check of which way pitch/roll corrections move the hull" },
    { "2.8", "GENTLE STAB", "gentler stabiliser for a naturally steady hull" },
    { "2.7", "ROLL GAINS", "separate roll gains: no roll swinging on a narrow hull" },
    { "2.6", "NO HOLD", "level + rear-thruster braking only; straight-line autopilot" },
    { "2.5", "PARK START", "engine start parks the ship (no tilt on the ground)" },
    { "2.4", "SMOOTH TILT", "long tilt pulses, coast on momentum (no vibration)" },
    { "2.3", "TOUCH FIX", "taps read as pixels; screen, control and input loops split" },
    { "2.2", "SHIP LOG", "diagnostics log on the ship's disk" },
    { "2.1", "AUTOBOOT", "boots straight into v2, restarts itself after an error" },
    { "2.0", "REWRITE", "new flight OS written from scratch" },
}

local latest = history[1]
return {
    number = latest[1],
    keyword = latest[2],
    note = latest[3],
    date = "2026-12-11",
    history = history,
    -- "v2.41 AUTO START"
    label = "v" .. latest[1] .. " " .. latest[2],
}
