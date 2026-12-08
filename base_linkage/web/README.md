# Base linkage web console

`base_console.html` is the browser front end for the base_linkage firmware: the 3D
model of the base (from the wheel-linkage motion-study viewer) driven by the robot.
It is one self-contained page (three.js, the app and the CAD meshes are inside it; no
CDN) and speaks module 8 of the firmware's espp dispatcher. The protocol is in
`../main/base_protocol.hpp`.

## Run

Chrome or Edge. Plug the board's **USB-OTG** port into the PC, double-click
`base_console.html` (`file://` works), then **Connect (WebUSB)** and pick
"Base Linkages". *Connect (Web Serial)* uses the CDC port of the same device. That is
a frame stream, not the CLI, which stays on the UART COM port.

OTA update and crash dumps use the stock espp consoles
(<https://esp-cpp.github.io/espp/apps/dispatcher_hub.html>).

## What the page shows

- **Layout**: cards placed like the robot seen from above (left column FL / ML / RL, right
  column FR / MR / RR), the 3D view between them, everything on one screen. Each card shows
  live, sliders, Go / Home / Off; jogs, the direction test and Set reference are folded
  under *Jog · direction · reference*.
- **Solid model** = the measured pose: every motor's 0x6064 through the calibration in
  `../Geometry.md`. It never follows a slider. A linkage with no reading (offline, motor
  unpowered) stays at its last measured pose (before any reading: the as-calibrated rest
  pose, corners s 30.53, middles ±75°) and is drawn see-through grey. A corner whose
  direction is not confirmed is drawn at its calibrated pose.
- **Ghost** = the target: soft see-through (corners orange, middles blue), shown wherever
  the target differs from the solid; red if the target breaks a limit.
- The sliders cannot reach a limit: a drag stops at the last
  pose the same `check_side` rules as the firmware allow, checked along the whole drag so a
  fast drag cannot hop over a blocked band (the firmware checks again). The ghost only shows
  red when *Targets = live* copies a live pose that is already outside the limits.
- **Nothing moves until Go.** Sliders, Home and the all-heights slider only move the
  ghost. **Go** (per card, follows the groups) or **Go all** sends one command per linkage,
  no step limit, all at once with speeds scaled so every linkage arrives together (the robot
  moves along one straight line, which is checked first). STOP, an error reply, a lost link
  or a move not arriving in time cancels it.
- **Home** (per wheel) and **All home** set the target to a console-only pose, not the motor
  zeros: every wheel bottom on a plane 5 in (127 mm) below the chassis plate underside
  (y 76 → y −51): corners s −33.4°, middle cranks a1 208.7° / a2 −28.7°.
- **Go all on one plane**: when every target is level (All 6 heights / All home) and the robot
  is level now (within 3 mm), Go all sends one level move: the six wheels move as one plane at
  **plane mm/s** (bottom panel, default 20). Otherwise Go all is the joint move (each motor
  straight to its target, all arriving together) and the log says so. Single-card and
  grouped (pair) Go are unchanged.
- **Holonomic** / **Forward mode** (bottom panel, next to All home): set all six targets to
  Jon's CAD driving poses (Go all moves). Holonomic: corners at the CAD pose, both middles
  lifted 25 mm. Forward mode: front corners up 58 mm (s +44; Rev M), both middle axles 100 mm
  forward on the ground, rear corners on the ground.
- **Two-step Go**: when the straight way to the targets crosses a limit, Go tries the middles
  first and then the corners (or the other way round) and runs it in two steps if that is
  clear (e.g. CAD / Holonomic → Forward mode: middles first; out of Forward mode: corners first).
- **Middle wheels lift / lower straight** (Geometry.md §8): a Go that takes a middle wheel off or
  onto the ground with a fore/aft change (Holonomic ↔ Forward) runs as a few steps — straight
  up/down as far as the limits allow, a ramp along the over-centre limit, then straight to the
  goal — so it does not drag along the floor. Wheels coming down move first, wheels going up
  after (four wheels stay down). The log says "Go in N steps".
- **Limits** match the firmware (Geometry.md Rev N): corner travel −151.7 … +44 (a corner already outside it may be sent back in, never further out), axle up to
  5 mm over centre, every corner ≥ 2 mm from its 5-bar in 3D (from Jon's CAD) within ±3°.
- **All 6 heights**: one slider puts all six wheel bottoms on one plane, given as depth below
  the plate (middle axles straight below their CAD x). Its range is what every wheel can
  reach inside the limits.
- On connect, the targets are set to the live pose, so nothing moves until you change a
  slider.
- **Per wheel**: live readout, target slider(s), axle IK for the 5-bars, **Go**
  (corner / 5-bar move), **jog** ±1/±2° raw, **Off**, drive state chip.
- **Direction test** (corners): jog +2, then click *Up* or *Down* twice (the second
  click within 8 s saves it on the board). Go on a side needs both its corners saved.
- **Set reference here** (corners, after the direction): jog the corner into the CAD pose
  (crank pin 17.6 mm outboard of the motor shaft), click twice; that reading becomes s 30.53.
  Go is disabled until the side is calibrated and the target is allowed.
- **Groups**: front pair, rear pair, 4 corners, middle pair. A grouped slider moves
  every member, and Go sends every member.
- **Speed** (top bar, °/s at the output): every following Go / jog; the firmware caps it
  (120°/s, the motor's rated output speed).
- **Live line**: torque in ‰ of rated (motor side, includes the gearbox friction) and
  **out** = the output torque sensor (0x27BD) in N·m at the flange. STEM found the sensor may
  only update in torque mode; if it stays flat while a wheel is loaded, it is not usable
  in position mode.
- **CAN** health on the second line of the top bar; a hint appears only for new ack errors
  (nobody answered: motors unpowered / bus open) or new stuff/form/bit errors (wiring).
- **Opens in the Plan view**: from above and a little behind, front at the top, so the
  robot is laid out like the panels (FL top left).
- **Wheels page** (scroll past the Torque page): one card per hub wheel, laid out like the
  robot. **Hold forward / hold back** runs that wheel at the rpm box while held (stops when
  released, and 0.5 s after the last command). Forward = the top of the tire moves toward the
  front. **✓ that was forward** or **⇄ that was backward: flip** saves that wheel's forward
  sign on the board; the card shows guess / confirmed. **Scan bus** lists the CANopen nodes.
- **Drive page** (after the Wheels page): **Holonomic** / **Forward drive** / **Off**, each
  with its readiness line (why the pose does not allow it yet) and a **Go to … pose** button
  (sets the targets; Go all moves the linkages). Speed 25 / 50 / 100 % of the caps (start at
  25 %). Hold the pad's knob (or WASD / arrows, Q / E to turn) to drive: the page sends 10
  commands a second while held and zeros when released; releasing, Esc / Space, or a lost
  link stops (the board holds zero after 0.5 s, stops after 2 s). The table shows each
  wheel's set-point; the joystick line shows the HMI link (none / heard / driving). While a
  mode is on the linkages are locked and the wheel bench buttons are disabled. While the
  joystick drives, the pad is greyed out and the page sends nothing (click a mode to take over).
- **Torque page** (scroll down, or **▾ Torque** in the bottom panel): a table of every motor
  (drive state, position, torque ‰, torque from current × 100, output sensor, speed) and
  one chart per linkage laid out like the robot: the last 30 s in N·m at the output, solid
  = output torque sensor, dashed = from motor current (includes gearbox friction), one
  shared scale; hover for values, **Pause** to freeze.
- **● Record** (bottom panel) logs every telemetry frame (each motor's raw, model, torque,
  output torque, speed, state; the targets; speed; torque limit; CAN; log events) until
  stopped; **Save CSV** downloads it, **Copy CSV** puts it on the clipboard.
- A board running older firmware than the page is flagged in red (OLD FIRMWARE: flash it).
- **Torque limit** (top panel, Nm at the motor, like the STEM console): one limit for
  all 8 motors at once; refused above the firmware ceiling (0.48 Nm = 300‰). Default 0.30 Nm, set at boot
  or, if the motors were unpowered then, as soon as they answer.
- **Release brakes / Engage brakes & stop** (top panel toggle, like the STEM console).
- **STOP** (button, Esc, Space) halts and holds every enabled drive. Engage brakes also
  switches every drive off.

## Rebuild the page

Only needed after editing `src/` (Node 18+):

```console
cd base_linkage/web/src
npm install
npm run build        # writes ../base_console.html
```

`src/assets/` holds the CAD meshes and geometry exported from Ken's STEP (scene.json,
mesh.b64), the same data as the motion-study viewer.

## Chair console (base + seat): `chair_console.html`

`chair_console.html` (this folder) is one page for the whole chair. It shows the base-linkage console
(`base_console.html`, module 8) and the STEM seat console
(`../STEM_V3/web/stem_console.html`, module 7), each unchanged, side by side or one at a
time, over one set of USB links, with one **STOP ALL**.

It works today with **two boards** (base board + STEM board, one USB cable each) and later
with **one combined board** (one cable, both modules), with no change: each board is asked
which modules it runs (the dispatcher's discovery request) and its traffic goes to the
matching console.

### Run

Chrome or Edge. Keep the folder layout: the page loads `base_console.html` from this folder and
`../../STEM_V3/web/stem_console.html`. Double-click `chair_console.html`, then
**Connect board (WebUSB)** once per board. The pills show which board serves the base and
which the seat. *Connect board (Web Serial)* uses a board's CDC port instead.

Both consoles open with `?hosted`: they hide their own Connect buttons and talk through
this page. Opened directly (no `?hosted`) they work stand-alone, exactly as before.

### The Chair panel (the default view)

Everything needed to move the chair on one screen: STOP ALL; brakes for the base and the seat
(each, or both at once); torque limits; the last warning from each; base poses (Home,
Holonomic, Forward mode: one click moves all six linkages) and driving (mode buttons and a
hold-to-run pad with a turn slider); the seat position (live x / y / tilt, Home / Up /
Forward / Rear / Down, or an x / y target) and tilt; the swivel (live angle, jogs, Front, an
angle). The panel does not speak the protocols: the two consoles run hidden behind it, post
a status summary and take its commands, so every move goes through the same planning and
checks as in the consoles. The Base / Seat / Side by side buttons show the full consoles.

**Confirmations:** no pop-up dialogs anywhere. A risky action (release brakes, zero-align,
measure mode, swivel zero / protocol) arms its button on the first click (amber, "Click again
to confirm") and acts on a second click within 5 s. The same in both consoles and the panel.

### STOP

- **STOP ALL** (top right), **Esc** or **Space** on this page: STOP to every connected module.
- **STOP** or **Esc** inside either console: that console stops as before, and the chair page
  then stops the other one too.
- Each STOP is also sent directly by this page as a backstop (STOP is idempotent).

This is a software stop through USB. It does not replace the boards' own watchdogs, and the
power switch is still the e-stop. With two boards, a STOP only reaches a board whose USB link
is up.

### Limits / not yet

- Side by side needs a wide screen (about 2200 px or more); each console is laid out for a full
  window. Narrower screens default to one console at a time (Base / Seat buttons).
- At most two boards. A second board offering a module that is already connected is refused.
- No combined 3D view (seat on the base) yet: each console keeps its own model.
- Headless test: `../test/chair_console_test.py` (fake boards answering discovery) covers routing, both
  directions, STOP fan-out from every place, a refused duplicate board, disconnect and a
  combined board. It has not been run against real boards yet.
