# EYOU stand calibration

Firmware and web console for zeroing an EYOU PHU actuator on the arm-and-plate stand with one click.

The firmware is the Eyou motor test-stand console (`components/eyou_motor/webapp_example`, module 0x20) with an added calibration module (0x21, `eyou.calibration`). Everything the old console does still works:

- live angle, torque and current, with charts
- the torque limit
- moves and jogs
- enable, disable, reset fault and halt
- zero, save zero and load zero
- node id: **Talk to** and **Program drive id**

Hardware is the same Waveshare ESP32-P4-ETH as the old console: CAN on TX 17 / RX 16 at 1 Mbit/s, and the console on the 4-pin USB connector.

## Build and flash

```bash
cd eyou_calibration
idf.py set-target esp32p4
idf.py build flash monitor
```

Then open `web/eyou_calibration_console.html` in Chrome or Edge and click **Connect (WebUSB)**.

## Menuconfig defaults

These are under *Eyou Calibration Configuration*.

| Setting | Default | Why |
| --- | --- | --- |
| Node id | 121 | The new motors' working ids are 121–124. |
| Max torque the console may set | 300 ‰ of rated | About 25 Nm on an 84 Nm PHU-25H. The stand never needs more. |
| Torque limit at boot | 150 ‰ | About 12.6 Nm. |

## Re-ID a new motor (111 → 121)

Connect only one motor to the bus at a time.

1. In the Device panel, enter `111` and click **Talk to**.
2. Enter `121`, then click **Program drive id** twice within 5 s.
3. If the reply says "power-cycle", power-cycle the motor, then **Talk to** `121`.

Repeat for 112 → 122, 113 → 123 and 114 → 124.

## Calibrate

1. Bolt the arm to the **16 tapped M4 holes on Ø77**. The non-F output face has a second hole circle offset by 11.25°; don't use it.
2. Click **Enable**. Jog the arm a few degrees each way to see which direction lowers the tip, then set **Tip goes down with** to match.
3. Jog the tip **5–10° above the plate**.
4. Click **Calibrate**.

The board then:

- drops the torque limit to the calibration limit;
- approaches the plate at 2°/s;
- learns the free-running torque over the first 3° of travel (the lead-in);
- calls it contact once the torque rises more than max(2 Nm, 6 × baseline noise) above that baseline for 3 samples in a row;
- records the angle where the rise began, not where the motor stopped;
- halts, returns to the start, and repeats (3 runs by default).

If the runs agree within 0.10°, the mean contact angle becomes 0 and is saved to NVS for this node id. If they don't, no zero is set. Either way, the torque limit and profile are restored at the end.

**Record** the "offset … pulses" value shown under Zero for every motor. You will need it on the chair.

## Things to know

- **Not built or run on hardware yet.** The calibration logic only passed a syntax check against stub headers, and the console was only smoke-tested in a browser. Expect a build fix or two. For the first run, stay close to the motor's power and keep **Abort** within reach.
- **Torque signal on the non-F.** It has no torque sensor, so the torque reading is computed from motor current and includes gear friction. The baseline subtraction removes the friction, which only holds if every run approaches from the same side at the same speed. Keep the defaults unless runs disagree.
- **Torque limit vs. the threshold.** The calibration limit must be well above the contact threshold, or the motor stalls before contact registers. A 10 Nm limit against a 2 Nm threshold is fine.
- **The zero lives on this board, not in the motor.** It is a software offset stored in this board's NVS under the node id. The chair's board will not see it until the pulse value is loaded there. STEM_V3 can't do that today; a `set_zero <node> <pulses>` command is the next item.
- Saving a zero for 121 here overwrites any zero this board already has for 121.
