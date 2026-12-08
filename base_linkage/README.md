# base_linkage

ESP-IDF firmware and web console for the six wheel linkages of Ken's **Lift Drive –
Holonomic** base: 4 corner 4-bars (one motor each) and 2 middle 5-bars (two motors
each), 8 Eyou PHU-25H-110 actuators (100:1, CANopen/DS402) on one CAN bus. Same
structure as `STEM_V3` (controller + espp USB dispatcher module + single-page web
console). Geometry, calibration and limits: `Geometry.md`.

- **Board**: Waveshare ESP32-P4-ETH. CAN 1 Mbit/s, RX GPIO 16 / TX GPIO 17.
- **Motors** (even = left, low = front):

  | Linkage | Node(s) |
  |---|---|
  | Front left / right corner | 108 / 107 |
  | Middle left 5-bar (front, rear crank) | 110, 112 |
  | Middle right 5-bar (front, rear crank) | 109, 111 |
  | Rear left / right corner | 114 / 113 |

- **Hub wheels** (AMPS L2DB48xx, CANopen nodes FL 1, FR 2, RR 3, RL 4, MR 5, ML 6): bench spin
  one at a time only (console Wheels page, CLI `wheel <0..5> <rpm>`, + = forward). Each wheel's
  forward sign starts as a guess (left −, right +, from PEAR's bench) and is confirmed or
  flipped once on the bench, saved on the board (CLI `wheel_fwd <0..5> <1|-1|0>`).
- **Driving** (`main/drive_kinematics.hpp`, `main/drive_controller.*`, Geometry.md §7):
  - *Holonomic* (middles lifted, corners down): the four omnis; stick forward / sideways /
    any angle = translate, twist = turn on the spot about the centre. Caps 0.15 m/s, 15°/s.
  - *Forward drive* (middles 100 mm forward and down, front corners raised): the middles only,
    differential; rear omnis roll free. Stick forward = forward, right or twist = turn about the
    middle axles. Caps 0.25 m/s, 20°/s.
  - The mode is only allowed in its pose (checked every tick); the linkages are locked while a
    mode is on. Speed = cap × profile (LOW / NORMAL / HIGH = 50 / 75 / 100 %).
  - Sources: the console **Drive** page (pad, keys WASD / arrows + Q/E) or the joystick HMI.
    CLI `drive <off|holo|fwd|auto>` (auto picks the mode the pose allows), `dstat`.
- **Joystick HMI** (`main/joystick_logic.hpp`, `main/joystick_link.*`): RTPS over the board's
  Ethernet (PoE switch to the HMI, as on PEAR). The board is the DHCP server, 192.168.4.1/24
  (menuconfig `BASE_DHCP_MODE` to make it a client). Subscribes `XYTwist` and `DriveCommand`,
  publishes `MibStatus` every 500 ms. ENABLE takes the mode the pose allows (or shows ERROR
  with the reason on the HMI); the stick is ignored until it is centred once after ENABLE;
  DISABLE stops; AUTONOMOUS, SHARED and push assist are refused with the reason.
  - **Poses and heights from the HMI** (2026-12-02; `main/pose_planner.hpp`, `main/pose_runner.*`),
    **hold-to-run**: `BasePoseCommand` (resent ≤100 ms while held) in, `BaseStatus` (where it is,
    allowed buttons, moving / reached / refused / stopped + reason) out every 200 ms
    (`main/base_message.hpp`: a LOCAL COPY of the draft on Jon's rammp-rtps branch
    `feat/base-pose-command`; pace-hmi-fw needs the same copy until it moves to rammp-rtps).
    - Positions: HOLO, FWD, HOME (all six wheels down, level, plate 3 in off the floor) and heights
      4 .. 9 in (10 in is past the limits: max 9.96 in). HOLO ↔ FWD, HOLO/FWD ↔ HOME, HOME ↔ height,
      height ↔ height; a height never goes straight to a driving pose or back (greyed out on the
      HMI from `BaseStatus.allowed`).
    - Routes: HOLO ↔ FWD and HOLO ↔ HOME are planned once at boot (~1 min: one side check is ~15 ms
      on the board) with the console's Go rules and run without re-checking each line (option B:
      move_group checks each side's end pose, the watchdog checks the live pose every tick).
      FWD → HOME = FWD → HOLO (front omnis down first) + HOLO → HOME; HOME → FWD the reverse.
      Heights: `move_level` (all six on one plane). A move stopped part way is planned from the
      live pose (slow, every line re-checked) and only HOLO / FWD are offered from there.
    - Never slides a grounded middle wheel fore/aft. **The web console's Go does not check this:**
      e.g. FWD → "All home" → Go would drag both middle wheels 100 mm (17 of the 480 test cases).
    - Starts only with no drive mode on, brakes released, nothing moving. Release, 300 ms of
      silence, a stick deflection, any DriveCommand or the console STOP halts it where it is.
    - Tests: `pose_host_test` (same plans as the console's own code, `test/pose_ref/`),
      `pose_sim_test` (simulated robot, every route and refusal), `joystick_host_test`.
  - **Spec:** rammp-rtps **main** at `eee8b44`, the commit pace-hmi-fw main pins (ROS 2 wire
    names `rt/rammp/joystick/xy_twist`, `rt/rammp/drive_command`, `rt/rammp/mib/status`), from
    this project's own submodule `external/rammp-rtps-main`. PEAR keeps `external/rammp-rtps`
    on its branch. **Flash the HMI from pace-hmi-fw main** (or any build at the same
    rammp-rtps commit); an older HMI (v4.0.0-alpha, old topic names) will not find this board.
  - One source drives at a time: while the joystick drives, the console's pad is idle and its
    commands are refused (switch a mode on in the console to take over), and the reverse.

## Safety

- Drives stay **off at boot**; the torque limit (0x6072, default 187‰ = 0.30 Nm motor ≈
  30 Nm output) is written and read back before any drive is enabled. Ceiling 300‰
  (menuconfig `BASE_MAX_TORQUE_PERMILLE`).
- A corner whose direction is **not confirmed** only accepts `jog` (≤ 3°), and only when
  *both* possible directions keep the side allowed.
- No per-command step limit (removed 2026-12-01). A 5-bar move runs both cranks on scaled
  profile speeds so they start and arrive together (straight path in crank angles).
- Watchdog (20 Hz): overshoot or wrong way by 1°, a fault, a timeout, a side leaving the
  allowed region while moving (2° / 1 mm settle slack), a holding drive drifting 1°,
  **overspeed** (> 1.5× its profile + 3°/s) or **lag** (more than 3° + 0.25 s × speed behind
  its own trapezoid plan, after STEM_V3's level guard: a stalled linkage stops the others
  before the chassis twists) → STOP. Each arrival logs its worst lag, for tuning.
- Every move first reads the drive's speed profile back and rewrites it if a reset lost it.
- **Speed**: 10°/s at boot; console box / CLI `speed <deg/s>` sets it for every following
  move, up to 120°/s (the PHU-25H-110 rated output speed, 20 rpm; set in main.cpp). Ramps scale with it.
- **Level move** (console Go all to a level target from a level pose, CLI `level <depth mm> <mm/s>`):
  one smooth profile move per motor, no streaming. The middle axles keep their fore/aft position
  (straight up / down). All eight are armed first, then started back to back with speeds scaled
  to their own travel, so they share one timing and arrive together; plane ~mm/s, the longest
  motor no faster than the °/s speed. By geometry the wheels then stay within ~0.3 mm (127→152 mm),
  2.6 mm (127→200) or 11 mm (full range) of one plane. The firmware computes that expected spread
  first and STOPs if the real spread goes 8 mm past it; the usual lag / overspeed / region guards
  run too. The start must be level within 3 mm. Single and paired moves are unchanged.
- **Brakes latched** at boot and by Engage brakes: no move or jog until Release brakes.
- A wrong saved corner direction would make every check use a mirrored pose, so saving
  one takes two clicks in the console and is logged; the 3D model then shows the wheel
  moving the way the robot does, or it doesn't.
- **STOP** (console button / Esc / Space, CLI `stop`) halts every enabled drive and
  holds, so hanging wheels don't drop. A drive that does not confirm is disabled.
- **Engage brakes & stop** (console toggle, CLI `brakes`) halts, then switches every
  drive off at once so the actuator brakes hold every linkage; **Release brakes** (two
  clicks, CLI `release`) switches every drive on holding where it is, all or nothing.
  The supply switch is the real e-stop.
- Moves are refused until the torque limit and speed profile are confirmed on every
  motor since boot. Motors powered after boot: the firmware probes every 2 s and finishes
  the setup (profile, 0.30 Nm) by itself once all 8 answer.
- Telemetry carries the CAN controller state and error counters (TEC/REC, ack, stuff/form/bit,
  bus-off), as in STEM_V3. The build line ends with the ELF hash, which changes with every
  different build, so the console shows whether a flash took.
- The corner-to-5-bar clearance comes from Jon's 3D CAD, sliced per part (Geometry.md §6);
  minimum 2 mm. Corner upper limit +44° (Geometry.md Rev M: the corner hits itself near +49.6).
  A corner found outside its travel may still move back in (never further out; the move must end
  inside), so Home always works; the error shows until it is back (Rev N).
- **Driving**: a stopped stream holds zero after 0.5 s (no new command) and STOPs after 2 s
  (joystick or console lost); STOP, Engage brakes, Drives off and Wheels off all end the drive
  mode; any pose test failing while driving STOPs. Wheels a mode does not use are switched off
  (shaft free), never held. Per-wheel set-points are scaled together to stay ≤ 40 rpm.

## The chair build: base + seat on this board (CONFIG_BASE_WITH_SEAT)

Since 2026-12-03 this firmware also runs the STEM seat, on the same board and the same
CAN bus: the six seat motors (Eyou 91-94 for M1/M2 since 2026-12-07, 105/106 for M3; three
pairs), the seat swivel (MyActuator id 6)
and the seat's USB module 7 next to the base's module 8. The seat code is not copied: it
is built from `../STEM_V3/main` (`stem_seat.hpp` and the seat controller / swivel /
module), which STEM_V3 builds on its own too. menuconfig *Base linkage* ->
`BASE_WITH_SEAT` (default on) turns it off for a base-only board.

- **One console:** `web/chair_console.html` shows the base and seat consoles over one
  USB link (the seat console is `../STEM_V3/web/stem_console.html`).
- **CLI:** the base commands as before; `seat` enters the seat's commands (`help` there,
  `exit` back).
- **One STOP stops everything:** a base STOP (console, CLI `stop`, the HMI's DISABLE
  ending joystick driving) also stops the seat and the swivel; a seat STOP (console, CLI,
  a seat guard, seat "Engage brakes & stop") also stops driving, the wheels and the base
  linkages. A repeated DISABLE from an HMI that was not driving does not stop the seat.
- **Seat calibration:** the STEM_V3 board's zeros and swivel settings are imported once
  on this board with `seat` -> `import_stem_cal ok` (refuses if seat values are already
  saved here). Then `check_zero` and `swivel`; the swivel zero is confirmed every boot
  as before (`swivel_zero keep`). The replacement M1/M2 motors 91-94 (2026-12-07) bring
  their stand zeros with `seat` -> `import_m1m2_zeros ok` (once per board).
- **Seat limits (operable_range.hpp Rev E, 2026-12-07):** no box any more. The seat axis M3
  may go anywhere the linkage reaches while every part keeps its clearance from the chair:
  35 mm from the mid-wheel motors, 40 mm from the deck and its wires, 25 mm from everything
  else, 100 mm from the moving wheel linkages. Forward / recline limits by seat position,
  swivel ±90°. **HOME is now M3 (120, 290)** (the old home, 170 / 230, is outside the new
  limits). The consoles draw the old window dashed, for reference only. Project doc
  `claude/stem_seat_window.md` (Rev B).
- **Torque (2026-12-07):** boot limit 1.0 Nm on every base and seat motor
  (`BASE_BOOT_TORQUE_PERMILLE` / `SEAT_BOOT_TORQUE_PERMILLE` 625). Ceilings: base 2.16 Nm
  (1350), seat 1.36 Nm (`SEAT_MAX_TORQUE_PERMILLE` 850: x100 = 136 N m at the output, the
  brake's holding torque).
- **Seat joystick topics:** `rt/rammp/joystick/seat/xy_twist` and
  `rt/rammp/joystick/swivel/xy_twist`, type `RAMMP_ROS_TYPE_XY_TWIST` (rammp-rtps main wire
  names; STEM_V3 alone uses the PEAR names). The HMI sends these names since 2026-12-07
  (before, it sent them without `rt/`, so they never arrived). Off at every boot: `seat_joy 1`.
- **ProtoBOB (the HMI's ProtoBOB screen, base_message.hpp Rev C):** the joystick releases
  and engages the brakes (base and seat together: `BaseCommand`) and moves the seat to a
  point of its map or the swivel to an angle (`SeatMoveCommand`, hold-to-run: the HMI resends
  it, 300 ms without one stops the move). `SeatMoveStatus` and `BaseStatus.brakes` answer.
  Code: `seat_runner.hpp`, `seat_hooks.hpp`, `joystick_logic.hpp` Rev K/L. The seat may move
  while driving (Rev L). Needs the RTPS limits in `sdkconfig` (readers 10, per participant 12,
  writers per participant 8); the boot line `RTPS up on ...` lists every endpoint.
- **Seat motion streaming (pose moves, 2026-12-07):** set-points lead the plan by 0.35 s (was
  0.2 s) and carry the plan's own speed (was step / tick, which also sent a speed surge on each
  move's first set-point). To compare, until reboot: `seat` -> `stream_tuning <lead_ms> <every>`
  (`stream_tuning 0 0` shows it) and `stream_speed <0|1>` (0 = the old way); the `TEMP tick`
  lines show the real tick period during a move. Velocity streaming
  is an optional build (`SEAT_VELOCITY_STREAMING`, off): even built, it needs `heartbeat_test`
  to pass, then `stream_mode 1`.
- **Bus budget:** CAN receiver slots base 16 + wheels 12 + seat 12 + swivel 4 = 44 of 64.
  Bus load with both telemetry streams is not measured yet: watch for "tx queue full" /
  SDO timeouts and the seat's TEMP tick log on the first runs.
- **Heartbeat:** the seat drives are set up as consumers of this board's heartbeat
  (node 127, 50 ms), as on the STEM board; per the STEM notes (Nov) the Eyou drives ignored
  it. `seat` -> `heartbeat_test` checks it now: brakes released, seat still; it pauses the
  heartbeat 700 ms, lists which drives faulted, then engages the brakes.

## Build, flash, test

VS Code with the ESP-IDF extension (v6.1): open `prototype-fw`, select the
`base_linkage` folder, then Build ▸ Flash ▸ Monitor. Or:

```console
idf.py build
idf.py -p COM10 flash monitor
```

**Delete `sdkconfig` before the first build after 2026-12-02** (Ethernet, PSRAM, RTPS, bigger
stacks come from `sdkconfig.defaults`, which only applies to a fresh sdkconfig). Needs the
`external/rammp-rtps-main` submodule (`git submodule update --init external/rammp-rtps-main`). **Never
`idf.py erase-flash`**: the middle zeros live in NVS. The partition table is unchanged,
so NVS survives a normal flash.

Host tests (no hardware): geometry vs CAD, drive kinematics + controller, the joystick logic
(with the rammp-rtps message structs), the wire protocol, and the **simulated
robot** (the real controller + USB module against 8 simulated actuators: refusals,
direction-test jogs, every watchdog trip, STOP, saved directions):

```console
cd test && ./run_host_tests.sh          # after one idf.py build (uses managed_components)
```

## Hardware notes

- Two USB-C cables: the **UART** port (COM10, CLI + flashing) and the **USB-OTG** port
  (web console). Chrome or Edge.
- The USB-OTG port carries frames, not the CLI.
