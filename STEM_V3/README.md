# STEM_V3

ESP-IDF firmware for the STEM prototype: a planar 5-bar seat linkage (see
`Geometry.md`) driven by three reversed pairs of Eyou harmonic rotary actuators
(CANopen/DS402) over CAN, on the Waveshare ESP32-P4-ETH. Same linkage/IK/USB
protocol design as the original `STEM` project (RMD-X6-S2 motors); this variant
swaps the actuator layer for `EyouMotor`/`PairedEyouActuator`.

- **Board**: Waveshare ESP32-P4-ETH (ESP32-P4, 16 MB flash), `espp::Esp32P4Eth`
- **Motors**: Eyou harmonic rotary actuators, CANopen/DS402 profile-position
  mode, CAN on GPIO 16 (TX) / 17 (RX)
- **Pairs**: left = motors 2/1, right = 4/3, seat = 6/5 (`PairedEyouActuator`,
  the secondary motor runs mirrored)
- **Speed**: EyouMotor moves at a pre-configured profile velocity (set once at
  boot via `EyouMotor::configure_profile_position`), not a per-call speed; the
  `rpm` parameters in the CLI/USB protocol are accepted for compatibility but
  ignored.

## What it does

- **Kinematics** (`main/ik_5bar.*`): inverse kinematics from an end-effector
  target (M3) to crank angles, and forward kinematics back from crank angles
  to every joint. Both enforce the two assembly-mode invariants of the built
  machine (crossed cranks, seat bar on the CCW side of J1→J2) and pick the
  branch nearest the documented calibration pose. Verified against the joint
  tables in `Geometry.md` by `test/kinematics_host_test.cpp`.
- **Controller** (`main/stem_controller.*`): the one place that turns targets
  into pair commands (IK reference convention, pair sign convention, position
  limits, tracked target / pose). Shared by the CLI and the USB module; moves
  whose pair angles fall outside the limits are **rejected**, not clamped.
- **Console CLI** (USB-Serial-JTAG / UART0): `move <x_rel> <y_rel>`, `home`,
  `stop`, `set <pair> <deg>`, `get`, `status`, `release`, `zero <pair|all>`,
  `zero_align <pair|all>`, `ik <x> <y>`, `ik_ref <x_rel> <y_rel>`,
  `torque_limit <Nm>`, `torque_limit_permille <n>`, `reset_fault`,
  `set_node_id <old> <new>`, `can`, `can_recover`; since 2026-12-07 `home` goes to M3
  (120, 290) (the reference pose (170, 230) is outside the Rev E limits), and
  `stream_tuning <lead_ms> <every>` / `heartbeat_test` / `stream_mode <0|1>` tune and test
  pose-move streaming (see `../base_linkage/README.md`, the chair build).
- **Safety, from the single-actuator test stand and the PEAR base**
  (`main/stem_controller.*`, `main/Kconfig.projbuild`):
  - every motor's **torque limit** (CANopen Max torque 0x6072, per-thousand
    of the rated torque) is written before the drives are enabled
    (`STEM_BOOT_TORQUE_PERMILLE`, default 300) and may be raised from the
    console / CLI up to the ceiling the firmware was built with
    (`STEM_MAX_TORQUE_PERMILLE`, default 500) - a browser cannot ask the
    linkage to push harder than the person who flashed it allowed; a move
    cannot exceed the limit in any mode;
  - **STOP halts** the drives with the profile deceleration and holds the
    linkage there, drives enabled (`EyouMotor::halt`); a pair that does not
    confirm the halt is disabled and coasts. The old stop disabled everything,
    and the linkage sagged under its own weight. A set-point nobody
    acknowledged, stuck in the TWAI queue, is flushed first so the halt does
    not queue behind it;
  - the drives are put in profile-position mode **before** the DS402 enable
    sequence (a fresh Eyou drive refuses the enable otherwise), and a drive in
    **Fault** gets its fault reset on the way (a drive in Fault ignores
    Shutdown, so the enable used to time out); `reset_fault` (CLI) and the
    console's *Reset fault* button clear every faulted motor and re-enable its
    pair - a fault that comes straight back has its cause still present;
  - the **CAN controller's** error state and counters (TWAI; wiring /
    bitrate diagnosis) are in the telemetry and the CLI `can`; bus-off
    recovers automatically (`can_recover` by hand). The CAN driver retries a
    frame that lost arbitration to a drive's reply instead of dropping it;
  - `set_node_id` re-addresses a replacement actuator in place (both Node-ID
    objects, saved, communication reset), then that motor object follows it.
- **Native USB** (`main/main.cpp`): an espp *dispatcher* device on the P4's
  USB-OTG port — a composite WebUSB vendor interface + CDC-ACM port, each
  carrying [`stream_frame`](https://github.com/esp-cpp/espp/tree/main/components/stream_frame)
  traffic routed by module id, with capability discovery for the espp Device Hub:

  | module | protocol | browser console |
  |---|---|---|
  | 0 | espp OTA (`ota_stream`) | [ota_console](https://esp-cpp.github.io/espp/apps/ota_console.html) |
  | 4 | espp core dump (`CoreDumpService`) | [coredump_console](https://esp-cpp.github.io/espp/apps/coredump_console.html) |
  | 7 | STEM (`main/stem_protocol.hpp`) | `web/stem_console.html` |

  USB VID:PID `1209:0d3a`, product "STEM Linkage". OTA updates alternate
  between two 4 MB app slots with rollback (`partitions.csv`); panics are
  saved to the `coredump` partition and reported on the next boot / served to
  the core-dump console.
- **Web console** (`web/stem_console.html`): draws the linkage from the
  firmware's measured pose, lets you drag the end effector to move it, sends
  direct pose / pair commands, sets the torque limit, and streams motor
  telemetry (DS402 state, position, torque, velocity) and the CAN controller's
  state. Protocol v2 (`main/stem_protocol.hpp`); a v1 device still works
  without the new fields. See `web/README.md`.

Note on "current pose": each Eyou motor reports its actual output position
over CANopen (object 0x6064, relative to the saved software zero), and the
firmware reads the pairs live; the pose it reports is the FK of those measured
positions. The DS402 statusword (target-reached bit) is the "still moving"
indicator.

## Build, flash, test

```console
idf.py build
idf.py -p PORT flash monitor
```

`sdkconfig.defaults` selects the 16 MB flash / OTA partition table, the TinyUSB
vendor + CDC classes and flash core dumps; delete a stale `sdkconfig` if it
predates those defaults. The top-level `CMakeLists.txt` relaxes one
warning-as-error for `espp/esp32-p4-eth` under ESP-IDF 6.1 (its DPI callback
struct gained an `on_vsync` field); drop that block once espp ships a fix.

Host-side tests (no hardware; kinematics vs. `Geometry.md`, the wire
protocol against the real `stream_frame` codec, the seat swivel against a
simulated MyActuator in both protocols, `test/swivel_host_test.cpp`, and the
seat joystick jog against a fake controller, `test/seat_joystick_host_test.cpp`):

```console
cd test && ./run_host_tests.sh          # after one idf.py build (uses managed_components)
cd test && ./run_host_tests.sh ~/esp-cpp/espp
```

`visual_check_5bar.py` plots the IK for the documented poses (Python /
matplotlib).

## Seat swivel

The MyActuator RMD X6-40 on CAN id 6 (7 is wanted for clarity; this V2 driver ignored `swivel_set_id 6 7 ok`, so the id must be changed with MyActuator's PC tool first, then `kSeatSwivelMotorId` in main.cpp) turns the seat through a 12-tooth pinion
in the 100-tooth ring gear (8.33 actuator degrees per seat degree).
`main/seat_swivel.*` drives it with absolute position commands only, inside
limits (-90 … +90°, + = seat turns left), with follow / arrival / drift / jump
guards, and STOP stops it with the linkage. Setup (protocol, direction, the
zero every boot) is in `web/README.md`; CLI: `swivel`, `swivel_move`,
`swivel_jog`, `swivel_stop`, `swivel_zero`, `swivel_dir`, `swivel_protocol`,
`swivel_clear`. The old base swivel (id 5) is gone.

## Joystick seat control (staged, off at boot)

Staged 2026-12-02 so the combined base + STEM build inherits it; not yet tested
on hardware, and nothing publishes the topics yet (see below).

- **Off at every boot.** `seat_joy 1` on the CLI turns it on until the next
  reboot, `seat_joy 0` turns it off (the reply shows the state). There is no
  web console switch yet.
- **One switch for both sticks.** It gates the seat stick *and* the swivel
  stick; before this change the swivel stick was always live.
- **Seat stick** (`rammp/joystick/seat/xy_twist`, `main/seat_joystick.hpp`): a
  rate jog. Deadband 0.2, then up to **15 mm/s** per axis. Default mapping
  (a decision still to confirm): stick **forward = seat up** (`y_rel`), stick
  **right = seat forward** (`x_rel`). Each tick of the 10 Hz motion task sends
  the same re-planning MOVE the console's live drag uses, aimed slightly ahead
  (0.3 s) of the jog point so the seat keeps moving; on release it settles on
  the jog point.
- **Dead man:** no sample for 300 ms counts as a released stick.
- **Never fights another source:** a console / CLI move, STOP or the brakes
  pause the jog until the stick returns to centre; a jog does not start while
  another move runs; brakes engaged, measure mode or a zero mismatch refuse it.
- **At the edge of the operable range** it slides along the edge on the free
  axis, else holds and warns.
- **Swivel stick** (`rammp/joystick/swivel/xy_twist`): unchanged rate control
  (stick y, 10 °/s), only now behind `seat_joy`.

**For it to do anything, the HMI must publish** `rammp/joystick/seat/xy_twist`
and `rammp/joystick/swivel/xy_twist` as `rammp::XYTwist` (the same type as the
drive stick; identical in the rammp-rtps main and PEAR specs, so no spec change
or PR is needed: the topic names are local constants in `main.cpp`). The
pace-hmi-fw side is not done.

Tuning constants (speed, lead, deadband, timeout, mapping) are at the top of
`main/seat_joystick.hpp`. Each jog tick logs one "level move" line, as live
drag does.

## USB / hardware notes

- The USB frame streams use the ESP32-P4 **USB 2.0 OTG (HS)** port with its own
  PHY, so the USB-Serial-JTAG console keeps working alongside it.
- WebUSB / Web Serial need Chrome or Edge. Each browser console opens its own
  connection to the device.
- `webserial_example/` is an earlier text-protocol experiment superseded by
  the USB module + `web/stem_console.html`.

## Shared with base_linkage (the chair build)

The seat itself (motors, pairs, controller, swivel, joystick jog, heartbeat, motion task,
RTPS joystick subscribers, the CLI) lives in `main/stem_seat.hpp` / `stem_seat.cpp` since
2026-12-03; `main.cpp` adds this board's USB / OTA / core dump / Ethernet around it.
`../base_linkage` builds the same files to run the seat next to the base on one board
(see its README). Change the seat there once and both builds get it.
