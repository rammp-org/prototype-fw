# STEM web console

`stem_console.html` is the browser front end for the STEM firmware's USB
interface: a **3D view** of the v3.1 rig posed by the measured motor angles
(with a see-through ghost of the target and a draggable seat-swivel ring), the
to-scale 2D linkage drawing (drag the seat axis M3 to move), the seat swivel
panel, pose / pair commands and motor telemetry. It is ONE self-contained page
(three.js, the CAD meshes and the app inside it; no CDN, works from `file://`)
and speaks the STEM module (7) of the firmware's espp dispatcher — see
`../main/stem_protocol.hpp` for the wire protocol (v5: seat swivel).

## Build (only when you change `src/`)

The page is generated, the same way as `base_linkage/web` (so the two can merge
later). Edit `src/shell.html` (layout + the console script) or `src/app3d.js`
(the 3D view), then:

```console
cd STEM_V3/web/src
npm install          # once: esbuild + three
npm run build        # writes ../stem_console.html (commit it)
```

`src/assets/` holds the CAD scene and meshes, pulled out of the v3.1
motion-study viewer by `src/tools/viewer_to_assets.py` (seat swivel only; the
old base swivel and the hidden parts are dropped; pinion ratio 100/12).

## Seat swivel setup (once, then the zero every boot)

The swivel (MyActuator RMD X6-40, CAN id 6) refuses to move until three things
are known; the panel walks through them (CLI equivalents in brackets):

1. **Protocol** V2 or V3 (`swivel_protocol <2|3> ok`). They differ by 36x in
   units. A V3 driver names itself (model shown); a V2 one does not. Check the
   label / the MyActuator tool before confirming. Saved.
2. **Direction** (`swivel_jog 2`, then `swivel_dir 1|-1`): Jog +2°, then say
   whether the seat turned left or right. Saved. Small jogs (<= 10°) work
   before a zero, to bring the seat round to the front.
3. **Zero, every boot** (`swivel_zero here|keep`): the motor's angle does not
   survive its own power cycle. "Seat faces forward: zero here", or "Keep saved
   zero" after checking the 3D seat sits where the real one is.

Then: drag the ring (or the slider) to place the target, Go. STOP (any of
them) stops the swivel with the linkage; the brakes-engaged state and measure
mode block it too. A guard trip (seat not following, drift, out of limits,
motor reboot) stops it and latches until "Clear fault".

Firmware update and crash-dump inspection are **not** part of this page: the
firmware runs the standard espp OTA (module 0) and core-dump (module 4)
protocols on the same USB streams, so the stock espp consoles handle those.

## Run

Chrome / Edge only (WebUSB and Web Serial). Serve the directory over
`localhost` (WebUSB requires a secure context; `file://` also works for a
single page):

```console
cd STEM_V3/web
./fetch_espp_consoles.sh            # once: hub + OTA + core-dump consoles from esp-cpp.github.io
# or: ./fetch_espp_consoles.sh ~/esp-cpp/espp   (copy from a local espp checkout)
python3 -m http.server 8000
```

Then open <http://localhost:8000/stem_console.html> — or
<http://localhost:8000/dispatcher_hub.html>, which discovers the device's
modules and links each console. The fetched espp consoles are git-ignored.

Two transports carry the same protocol, pick either:

- **Connect (WebUSB)** — the vendor interface (VID `0x1209`, PID `0x0d3a`,
  product "STEM Linkage"). Chrome shows the device's landing page notification
  on plug-in.
- **Connect (Web Serial)** — the CDC-ACM port of the same composite device.
  This is a *frame* stream, not the console: the CLI stays on the board's
  USB-Serial-JTAG / UART0 console.

Each console opens its own connection, so disconnect one before connecting
another to the same transport (or use WebUSB for one and Web Serial for the
other).

## What the page shows

- **Linkage view** (analysis frame, mm: origin at M1, +x toward M2, +y up):
  the solid linkage is the firmware's pose — the forward kinematics of the
  pair positions the Eyou motors report over CANopen (actual position, object
  0x6064, relative to the software zero); the DS402 statusword (target
  reached) is the "still moving" indicator. The dashed box is the documented
  design travel with the five edge poses marked.
- **Target** (translucent): drag anywhere in the drawing. The page runs the
  same IK and pair-limit checks as the firmware and turns the ghost red when a
  point is unreachable or a pair would leave its limits; such targets are not
  sent (and the firmware rejects them anyway instead of clamping). "Move when
  the drag is released" sends one `MOVE_TO` on release; "live" sends while
  dragging at 4 Hz.
- **Pose command**: `x_rel` / `y_rel` are millimetres relative to the IK
  reference pose (the firmware / CLI convention, `home` = 0, 0); the readouts
  also give the plate-frame coordinates from `Geometry.md`.
- **Actuator pairs**: measured position per pair, direct `Set`, per-pair
  `Zero` / `Zero-align`, `Zero all`, `Zero-align all` and `Release brakes`.
  - `Zero` marks the current position as 0 without moving. `Zero-align` /
    `Zero-align all` (confirmation required) first drive each motor to its
    encoder zero — **the motors move** — then zero the pair: the once-per-power-up
    calibration step, to be done after reaching the calibration pose. Same as the
    CLI's `zero_align`.
  - **Seat tilt**: an offset in seat-pair degrees that the firmware adds to the
    IK's level seat angle on *every* move, so the seat keeps its tilt as the
    linkage moves (a plain `Set` on the seat pair would be undone by the next
    move). `Apply tilt` re-commands the seat immediately; the device's current
    value is shown next to it and the drag preview's limit check includes it.
    Same as the CLI's `tilt <deg>`.
- **Set a pair**: per pair, type an angle and *Set left / right / seat* drives
  that pair alone, no IK (the CLI's `set <pair> <deg>`) - the way to bring the
  linkage into the calibration pose before *Zero*.
- **Torque limit**: every motor's Max torque (0x6072, per-thousand of the
  rated torque); the device reports the limit in force and the ceiling its
  firmware allows, and refuses more.
- **CAN controller**: the TWAI error state and counters (stuff/form/bit =
  signal integrity, ACK = nobody heard us), as the CLI `can` prints them.
- **Motor telemetry**: per-motor status streamed by the firmware at the chosen
  period (device-side streaming; the page does not poll).

The page works offline too: without a device it draws the reference pose from
the geometry in `Geometry.md` and the drag / IK preview still runs.

## Inside the chair console

`../../base_linkage/web/chair_console.html` shows this console next to the base-linkage console over
the same USB link(s), with one STOP ALL. It loads this page as `stem_console.html?hosted`: the Connect
buttons are hidden and the chair page forwards this module's frames (module 7). STOP or Esc here
also stops the other console. Opened without `?hosted` this page works exactly as before.
