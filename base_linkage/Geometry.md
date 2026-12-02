# base_linkage geometry, calibration and limits

**Rev N — 2026-12-02**

| Rev | Date | Change |
|---|---|---|
| A | 2026-11-30 | First version: from the base-linkage handoff Rev B and Jon's as-calibrated STEP |
| B | 2026-11-30 | Clearance estimate checked against exact 3D distances (§6); minimum raised 3.0 → 3.5 mm. Corner directions saved on the board (§5). |
| C | 2026-12-01 | Corner references can be re-set on the bench (§5): the corners were found a few degrees apart, not all at the as-calibrated pose. Gauges for the calibrated pose. |
| D | 2026-12-01 | ±3° corner calibration grace on the clearance check (§4). Bench references: RL was 10.5° above the assumed pose, FR 5°, RR 3°. |
| E | 2026-12-01 | Corner reading window centred on the travel (−66 ± 180): the old window wrapped at s −149.5, so a corner driven lower read as +210 and locked its side. Settle slack: a part the command does not move may sit up to 2° / 1 mm past a limit (also the watchdog's margin while moving). No per-command step limit; 5-bar cranks on scaled speeds. |
| F | 2026-12-01 | Corner bottom from Jon's CAD: the Linkage Drive Link meets the Swing Arm Linkage Front Plate (tangent) at s −154.70 (was −165, swing plate on the lever); usable minimum −151.7 with a 3° guard. Moves can carry a speed scale so linkages started together arrive together. |
| G | 2026-12-01 | Level move: wheel bottoms on one plane. Corner tire radius 108.05 mm (CAD ground y −1.95 under W0; derived, not measured); corner s found from the bottom height by bisection; 5-bar IK with elbows outward (front elbow −x, rear +x). |
| H | 2026-12-01 | Level move is one synchronized profile move per motor (not a streamed plane). Middle axles held at their fore/aft x. Corner-vs-middle mismatch of a straight-line joint move: 0.3 mm (127→152), 2.6 mm (127→200), 11.2 mm (49→253); the firmware predicts it and STOPs at prediction + 8 mm. |
| I | 2026-12-01 | Corner-to-5-bar clearance from Jon's 3D CAD (§6), replacing the 2D estimate (§6 old) and the middle collision grid; minimum 2 mm (Jon); corner travel top +33 → +50 (Jon's FWD-mode pose +49.58); axle may sit up to 5 mm above an elbow (FWD mode has 2 mm). Each side checked with its own parts: the right 5-bar is the left one turned 180°. |
| J | 2026-12-02 | Drive kinematics from the CAD (§7): wheel contacts, radii and omni roll directions for the Holonomic and Forward-drive poses; the pose tests the controller uses before it will drive. Corner omnis form an X (FL/RR roll forward-right): turn lever 468 mm, not PEAR's 28 mm. |
| K | 2026-12-02 | Middle wheels leave / meet the ground vertically between Holonomic and Forward (§8, console Go): the direct crank move dragged them 24 mm fore/aft within 1 mm of the floor; now 0 mm. Only ~2–3 mm of straight lift is possible 100 mm forward (over-centre limit), then a ramp along that limit. |
| L | 2026-12-02 | Ramp with one stop fewer (§8): ramp points the wheel can pass in one allowed crank move without sinking are skipped (Forward → Holonomic: corners, lift, ramp to −80, goal; same 0.0 mm drag). |
| M | 2026-12-02 | Corner travel top +50 → **+44**: near +49.6 the corner hits itself (the mirror of the bottom contact; the front corners stalled at the torque limit going into FWD mode). Ken (CAD): 5 mm less wheel lift clears; lift is ~1 mm/° there (63.5 mm at +49.58, 58.1 mm at +44). FWD-mode front corners +49.58 → +44. The corner reading window keeps its centre (−50.85). |
| N | 2026-12-02 | Recovery from outside the travel (§4): a corner read outside its travel may move back in, never further out; every command must end inside the travel; the side still shows the error until it is back. |

Sources: Ken's STEP (CAD pose) and Jon's STEP rebuilt at the calibrated pose
(2026-11-30). Code: `main/base_geometry.hpp`, `main/base_calibration.hpp`; checked by
`test/geometry_host_test.cpp`. Drive kinematics (§7): `main/drive_kinematics.hpp`, checked by
`test/drive_host_test.cpp`.

## 1. Frame

CAD frame of Ken's STEP, mm and degrees: x along the chassis, **front = −x**; y up,
ground at y ≈ −2; z lateral, left = +z. The rear corners mirror x, the right side mirrors z.

## 2. Corner 4-bar (front-left canonical)

| Point | x, y |
|---|---|
| O motor | −325, 160.7 |
| A rocker pivot | −235, 110.7 |
| C0 crank pin (CAD) | −354.7, 245.7 |
| D0 rocker pin (CAD) | −260.4, 278.8 |
| F10 fork pin (CAD) | −393.5, 156.5 |
| W0 wheel center (CAD) | −483.4, 106.1 |

Crank 90.04, coupler 99.94, rocker 170.01. CAD crank angle 109.26°.
**Slider s** = crank change from CAD, **+ = wheel up**; crank angle = 109.26 − s.

## 3. Middle 5-bar

Motors M1 (−65, 260.7), M2 (65, 260.7); cranks 160.01; links 235.03; axle at CAD
(0, 118.8); tire radius 120.75. CAD cranks: front a1 = 198.55°, rear a2 = −18.55°.

## 4. Limits (`check_side`, all refused, never clamped)

1. Corner s within **−151.7** … **+44**. **Recovery (Rev N):** a corner read outside it (after a limit change, a stall, a push) gets its own reading +0.5° as its bound, tightening as it comes back; any Go / jog that ends inside the travel and never takes it further out is allowed, so you can always get Home. Status keeps showing "outside its travel" until it is back. Travel: bottom = drive link meets the swing arm front plate at −154.70 (Jon's CAD, tangent) plus a 3° guard; top = **+44** (Rev M): the corner hits itself near +49.6; Ken: 5 mm less wheel lift (58 mm) clears.
2. Front crank a1 within 90 … 270, rear a2 within −90 … 90 (±90° of horizontal, outward).
3. 5-bar closes; the axle at most **5 mm** above either elbow (FWD mode: the rear lower link is nearly flat, axle 2 mm above its elbow).
4. Wheel bottom at or below the base underside (y 76).
5. Every corner ≥ **2 mm** from the same-side 5-bar in 3D (§6), for every corner angle within **±3°** of the measured one (hand calibration grace).

## 5. Calibration

| Item | Value | Source |
|---|---|---|
| Corner pose at calibration | crank 78.73°, **s = +30.53**, wheel ≈ 43 mm above CAD | Jon's STEP; error < 2° (Jon) |
| Corner raw at that pose | default FL 108 / RL 114: −120.0, FR 107 / RR 113: 5.0; **re-set on the bench** with "Set reference here" / CLI `ref <node> 30.53` (NVS `base_linkage/ref_<node>`) | readings 2026-11-30; bench 2026-12-01 |
| Corner direction | saved on the board (NVS `base_linkage/sign_<node>`) from the console direction test or CLI `sign`; menuconfig `BASE_SIGN_<node>` is the default; 0 = not confirmed | jog test |
| Middle zero | NVS `eyou_motor/zero_<node>` = cranks hanging straight down (−90°) | Ken |
| Middle direction | left: + = CCW in the CAD xy view; right reversed | Rev A |
| Middle pose at calibration | ±75° from the zero → a1 = 195°, a2 = −15°, axle y 135.5 | Ken; Jon's STEP |

Corner: `s = c + wrap180(30.53 + sign × (raw − raw_ref) − c)` with c = −59.35, the middle of the travel, i.e. the reading is unwrapped onto s −239 … +121 (Rev E; centred on 30.53 it wrapped at s −149.5).

Calibrated corner pose gauges (each corner in its own mirrored frame): crank pin center **17.6 mm outboard** of the motor shaft center (1.55 mm per degree; 88.3 mm above it), wheel center **11.9 mm below** the shaft center (1.25 mm per degree).
Middle: `a = −90 + side × wrap180(raw − zero)` (side +1 left, −1 right).

A crank bolted one hole off (16 holes, 22.5°) would not show in the < 2° figure; the
jog test or a tape check of the corner wheel height closes that.

## 6. Corner-to-5-bar clearance (Rev I, from Jon's 3D CAD)

Source: `Lift_Drive_-_Holonomic_-_HOLONOMIC.STEP` (corners at the CAD pose, middles at axle y 144)
and `…_FWD_MODE.STEP` (to assign every part to its moving body). Generator:
`analysis/gen_clear.py` → `main/clear3d_data.hpp` and `web/src/clear3d_data.js`.

- Every corner and middle part is meshed and sliced in z every 0.5 mm, and assigned to its body
  (corner: crank, drive link, swing arm, lever, fork + wheel, fixed; middle: front / rear crank,
  front / rear link, fixed), checked by matching each part's motion between the two STEPs.
- For each corner part / middle part pair that overlaps in z, the overlap is split into layers
  where neither outline changes by more than 0.3 mm; per layer both outlines are kept, grown
  0.25 mm and simplified (so the gap reads up to ~0.5 mm low). Pairs that never come within
  20 mm in a broad sweep are dropped: 811 layer pairs, 1162 outlines.
- The gap of a pose = smallest 2D distance of those outlines, each moved by its body. Parts in
  different z planes are not checked: they pass each other by design (Jon).
- The right 5-bar is the left one turned 180°, so a different link faces each corner: left front
  and right rear face the Link Lower (in a lower plane, 0.05 mm below the drive link: stacked, not
  checked); left rear and right front face the Link Lower Rear, in the drive link's plane.

Checked against exact 3D (FCL) distances:

| Pose | Model | 3D | Note |
|---|---|---|---|
| as-calibrated (s +30.53, cranks 195 / −15), Lower Rear side | 6.42 | 6.45 | |
| Jon's FWD mode, right front | 8.0 (clevis / tire) | 2.7 | 3D is diagonal to the drive link's upper layer, which the Lower Rear passes under |
| Jon's HOLONOMIC pose | 34 | | |

Consequences:
- FWD mode (front s +44 since Rev M; Jon's CAD +49.58; both axles 100 mm forward on the ground) and HOLONOMIC pose
  pass on both sides, ±3° grace included.
- A straight joint move from the CAD or HOLONOMIC pose into FWD mode brings the right front drive
  link into the Lower Rear half way: the console splits such a Go (middles first, then corners;
  out of FWD mode: corners first).
- At the as-calibrated pose the Lower Rear side corners (left rear, right front) can rise only
  to about s +31.3 before the ±3° grace reaches 2 mm; the other two corners to about +46.

## 7. Drive kinematics (Rev J, from the CAD)

Robot frame: x forward, y left, turn rate w counter-clockwise (seen from above), origin at the
centre of the base. Wheel order FL FR ML MR RL RR (node ids 1 2 6 5 4 3).

| Wheel | Contact x, y (mm) | Radius (mm) | Rolls toward | Source |
|---|---|---|---|---|
| FL | +483.6, +261.1 | 107.0 | forward-right (cos 30°, −sin 30°) | HOLONOMIC STEP, omni hub axis and tread mesh |
| FR | +483.6, −261.1 | 107.0 | forward-left (cos 30°, +sin 30°) | " |
| RL | −483.6, +261.1 | 107.0 | forward-left | " |
| RR | −483.6, −261.1 | 107.0 | forward-right | " |
| ML / MR | 0 (Forward pose: +100), ±276.7 | 119.7 | forward | 5-bar wheel mesh |

The radii are read off the CAD meshes (outer tread), not measured: a worn or compressed tire
makes every speed read high by the same ratio. Wheel rpm = (contact velocity · roll direction)
/ (2π r); a powered wheel is given rpm × its saved forward sign; a set that would put any wheel
past `max_wheel_rpm` (40) is scaled down as a whole, so the direction is kept.

**Holonomic** (pose: middles lifted, corners on the ground). The four omnis are powered, the
middles off. Stick: forward → +x, right → −y, any angle → strafe at that angle; twist clockwise →
turn clockwise about the centre. At the caps (0.15 m/s, 15°/s): forward 11.6 rpm on every omni;
strafe 6.7 rpm (strafe right: FL and RR forward, FR and RL back); turn 10.9 rpm (turn left:
left side back, right side forward). Turn lever = 468 mm per omni.

PEAR's table had FL rolling forward-left (a diamond, not an X). With that layout the roll
directions nearly line up with the radius to the centre, the turn lever is about 28 mm, and a
turn needs ~17× the wheel speed — the ×20 turn factor in PEAR's code. On this base the CAD
shows the X, so no factor is used. **Check on the stand:** a strafe right must show the
pattern above; if FL and FR match instead, the table (not the signs) is wrong.

**Forward drive** (pose: middles 100 mm forward and on the ground, front corners raised). Only
the middles are powered (differential drive); the rear omnis roll free and the front corners are
off. Stick: forward → +x; right or twist → turn about the point between the middle axles
(x +100); sideways speed is ignored. At the caps (0.25 m/s, 20°/s): forward 19.9 rpm, turn on
the spot 7.7 rpm.

**When the controller will drive** (`DriveController::why_not`, read every tick; any failure
while driving = STOP with zero held):

| Test | Holonomic | Forward |
|---|---|---|
| Pose known, nothing moving | yes | yes |
| Corner s within ±20° of the CAD pose | all four | the two rears |
| Wheels on the ground level (bottoms within 6 mm) | the four corners | the two rears and both middles |
| Lifted ≥ 10 mm above the highest wheel on the ground | both middles | both front corners |
| Middle axles concentric (fore/aft within 5 mm) | — | yes |

The Forward test does not check that the middles sit at x +100: elsewhere, the turn centre in
the kinematics is off by the difference (the base still drives straight).

The linkages are locked while a drive mode is on (jog, move, level, reference all refused).

## 8. Middle wheels on and off the ground (Rev K, console Go)

A Go moves each motor along a straight line in crank angle, so the axle of a 5-bar follows a
curve. Between the Holonomic pose (axle 25 mm up, x 0) and the Forward pose (axle on the ground,
100 mm forward) that curve meets the ground at a shallow angle: **23.7 mm of fore/aft travel
while the wheel is within 1 mm of the floor** (31 mm within 2 mm) — the drag Jon saw.

The console now plans such a Go (any middle going between "on the ground" — wheel bottom within
3 mm of the lowest corner wheel — and lifted, with more than 2 mm fore/aft change):

1. **Straight up / down first**, as far as the limits allow at that fore/aft position. At 100 mm
   forward the over-centre limit (axle at most 5 mm above an elbow) allows only **~2–3 mm**
   (1 mm kept as margin: 1.9 mm used).
2. **A ramp along that limit**: every 10 mm fore/aft, as high as allowed (−90: +7.3 mm,
   −80: +13.5 mm).
3. Once 10 mm clear, **straight to the goal** if that crank move stays allowed and ≥ 5 mm clear.
4. (Rev L) Ramp points the wheel can pass in one crank move that stays allowed and never sinks
   below where it started are dropped: lift 1.9 mm, one leg to −80 / +13.5 mm, then the goal.

Result (Forward → Holonomic, from the commanded cranks): **0.0 mm fore/aft within 1 mm of the
floor, 0.1 mm within 2 mm, 5.9 mm within 5 mm**; the long last leg stays ≥ 13.5 mm up. Holonomic →
Forward is the same path backwards. Every leg is checked with the same limits as any Go.

Order keeps four wheels down: wheels coming down move first, wheels going up after —
Holonomic → Forward: middles (ramp down), then the front corners up; Forward → Holonomic: the
front corners down, then the middles (ramp up). 4 steps each; each step stops and waits for
arrival (the drives do not blend set-points; the console sees arrival on its 200 ms telemetry).

**Open (on the floor):** the straight lift at the Forward position is only ~2 mm. If the middle
tires deflect more than that under load, the wheel is still touching for the start of the ramp
(rising ~0.5 mm per mm of travel there). Watch it on the first floor test. Options if it still
scuffs: allow more over-centre at that pose (Ken's call: the 5-bar nears its toggle), or put the
Forward axle at 90 mm forward (8 mm straight lift possible).

