# STEM M1/M2 motor replacement: new motors 91–94

**Rev F · 2026-12-07**

Motors 101–104 (PHU-25H-110 -F) are being replaced with new non-F PHU-25H-110 motors under **new node ids 91–94**.

- Each new motor is zeroed on the EYOU stand with the one-click calibration (`prototype-fw/eyou_calibration`). The zero is the arm tip touching the plate, which puts an output M4 hole at 12 o'clock.
- Each motor is then installed at the same angle as the motor it replaces, so the linkage pose and every angle-based setting stay the same.
- Only the node ids and the zeros change; nothing relies on the old motors' counts.

The controller-facing data is in `prototype-fw/eyou_calibration/calibrations/stem_m1m2_motor_replacement.json`.

## Motors

| Slot | Replaces | New id | Id (stand) | Zero offset (pulses) | Install angle | Status |
| --- | --- | --- | --- | --- | --- | --- |
| M1_Seat secondary | 101 | **91** | 111 | **−8459337** | +25.22° | Zeroed (spread 0.007°); at +25.22°; re-ID'd |
| M1_Seat primary | 102 | **92** | 112 | **−14884407** | −25.25° | Zeroed (spread 0.006°); at −25.25°; re-ID'd |
| M2_Seat secondary | 103 | **93** | 113 | **−17121462** | −0.22° | Zeroed (spread 0.024°); at −0.22°; re-ID'd |
| M2_Seat primary | 104 | **94** | 114 | **−9884469** | +0.25° | Zeroed (spread 0.004°); at +0.25°; re-ID'd |

M3_Seat (105/106), base nodes 107–114 and the swivel (CAN id 6) are unchanged. Nothing else on the chair bus uses ids 91–94.

## Open items

- **Re-ID:** done 2026-12-07 with the EYOU tool (111 → 91, 112 → 92, 113 → 93, 114 → 94).
- **Power-off check:** not separately recorded. On install, confirm each motor reads within about 1° of its install angle before any powered move.
- **Reflash the stand board.** Until it's reflashed, set the torque limit (0.25 Nm motor side) *before* Calibrate. On 113 the restore put back 2937 ‰ (about 250 Nm output) and the limit had to be reset by hand.

## Stand steps, per motor

1. **Calibrate.** Run **Talk to** the current id (111–114), **Enable**, then click **Calibrate** with the tip about 10° above the plate. The console records the result automatically.
2. **Move to the install angle** in the table above.
   - **Positive angles:** safe with the arm on, because they swing the tip up.
   - **102 (−25.25°) and 103 (−0.22°):** remove the arm first. Negative angles drive the tip into the plate.
3. **Disable** the motor; the brake holds the output.
4. **Re-ID with the EYOU programming tool:** 111 → 91, 112 → 92, 113 → 93, 114 → 94. Our own id change doesn't stick on these drives, because their save command (0x1010) never confirms.
5. After all four: in the console, click **Download calibration file**, then update the zero offsets in the JSON above.

## Chair / STEM controller changes

Both STEM_V3 and base_linkage use one copy of the seat code: `STEM_V3/main/stem_seat.cpp` (base_linkage builds it with `CONFIG_BASE_WITH_SEAT`).

- **Lines 733–736:** change motor ids 101, 102, 103, 104 to **91, 92, 93, 94**. Keep the order, because the pairs are built from it (M1 = [1] primary / [0] secondary, M2 = [3] / [2]).
- **Zeros:** write NVS `zero_91`…`zero_94` with the offsets above.
  - The existing `import_stem_cal` (lines 45–46, 654) has the old 101–104 values.
  - Its `force` option also rewrites 105/106 and the swivel settings with the 2026-12-02 read-out, so don't use it as-is.
- **Text only:** line 374, lines 754–755, and `stem_controller.hpp` lines 101–102.
- **No change** to angles, the operable range, IK, limits or the tilt offset.

## Checks after install

- Each pair reads mirrored within 0.3° (91 + 92 ≈ 0, 93 + 94 ≈ 0), and `check_zero` passes.
- Each motor reads within about 1° of its install angle at home.
- Make the first moves with a low torque limit.
- **Power-off check, on the stand, for each motor:** turn the motor off and on, and confirm the angle reads the same within 0.01°. The raw position has to survive power-off for the zero to be valid on the chair. Not yet checked on these motors.

## Known differences

- **No torque sensor:** the non-F motors have no output torque sensor, so the pair-balance tool and measure mode won't work on M1/M2. Motion and telemetry are unaffected.
- **Torque units:** torque is reported in ‰ of the *motor's* rated 1.6 Nm. The calibration panel converts it to output Nm (1000 ‰ = 84 Nm).

## Revision history

| Rev | Date | Change |
| --- | --- | --- |
| F | 2026-12-07 | All four re-ID'd to 91–94; ready for the chair controller. |
| E | 2026-12-04 | 112, 113, 114 calibrated; all four zero offsets filled in; open-items list added (re-ID, power-off check, torque-limit restore bug). |
| D | 2026-12-04 | New plan: motors get new ids 91–94 (no reuse of 101–104, no reliance on old counts). Added the slot / role table, the controller change list and `stem_m1m2_motor_replacement.json`. |
| C | 2026-12-04 | Re-ID with the EYOU programming tool; re-ID as the last stand step. |
| B | 2026-12-04 | 111 assigned to slot 101; moving to the install angle is the last calibration step. |
| A | 2026-12-04 | First issue: 111 calibrated; next-stage steps and open checks. |
