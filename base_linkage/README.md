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
