# Settings: motor IDs

The five main pages are Calibration, Control, Replay, Plot and Settings.
Calibration / Joint Calibration opens by default. Settings contains Renumber
Motor, Control Parameters and Diagnostics.

Tactile sensor renumbering was removed: the PaXini modules on this hand do not
accept the documented SPI ID write (correct unlock/rename frames, 1 MHz and
100 kHz, split and single CS session, unlock bytes A1-A3 — the address never
changed, including after a power cycle). Tactile data still arrives over the
direct S3 USB link; only the ID editor is gone.

## Motor inventory and renumbering

Connect P4 and wait for fresh status. **Scan (0–30)** probes 124 addresses
across BUS0–BUS3. **Scan (0–253)** probes 1016 addresses on the same buses.
Run either scan after changing which motors are connected.
Enter New IDs and press **Renumber All**. New IDs range from 0 to 252 and must
be globally unique. A motor found at 253 can be assigned a new ID.
The host checks source and target addresses before writing and uses 253 only
to resolve an exchange or cycle. If a write fails or times out, use
**Scan (0–253)** to read the current addresses and enter new targets.

Firmware/configuration checks run automatically when a motor comes online.
Renumber All only changes and verifies IDs. It does not read or write registers
84/85/86. After maintenance ends, rediscovery performs the common online check.
Affected Auto/LUT, ABS limits and multiturn anchors become invalid. Manual
joint endpoints remain. Recalibrate before control; fixed product bindings do
not change.

**Multiple motors with the same ID on one bus cannot be identified or
renumbered separately. Connect them separately before renumbering.**

## Buzz: unloaded motor check

**Disconnect the tendons first. Test unloaded motors only.** Motors that share
both a bus and an ID move together. Isolate them before testing.

Clear the full travel before clicking **Buzz**. One click runs **one round
trip** from the starting position. It moves 180° out (towards tendon release
for mapped IDs) and 180° back: one revolution of travel. At 400 counts/s this
takes about 11 seconds. The motor must have room for the full stroke; the
firmware will not shorten it or reverse direction to fit. Press **STOP** to
interrupt. After an unsafe stop the motor may be away from its starting
position; do not assume it returned.

The tested row shows **Measuring load…** during motion. P4 returns both
median loads together after the round trip, not as a live stream. The desktop
logs each result by bus and ID. A load of 500 or more stops the test.

- Both medians below 200: **Normal**. This resets the high-load count.
- Either median at least 200: one high result, even if both directions are
  high. **Retest** after the first or second high result.
- Three consecutive high results: **FAULT — Replace motor**. This does not
  prevent renumbering or start another operation.

Counts are separate for each bus and ID and persist across presses until a
rescan, renumber or disconnect. Failed moves, insufficient travel or samples,
and load-protection stops give **no result**: they neither increment nor clear
this count. Protection alone does not diagnose a faulty motor. Check for
obstructions or external loads before testing again.

Buzz requires a fresh scan and a stopped, unowned P4. It never clears STOP,
resets faults or takes control. One click sends one maintenance v3 operation 7
(angle byte 180 = 2048 counts) in its own session. Upgrade older P4 firmware;
the desktop never retries with operation 5 or the short 192-count operation 6.

## Control and calibration

No joint or motor is selected at startup or reconnect. ENABLE Selected releases
the old control scope and holds the measured current pose in the new mode.
ENABLED follows P4 confirmation. Feedback and Direct remain enabled until a
scope/mode change, STOP, disconnect or fault. There is no Pause or Exit Control.
STOP latches; Clear Faults is explicit and never restores movement.

Control Parameters stores defaults/current JSON under desktop/resources/config.
The host sends and separately queries the entire revision/CRC before allowing
control. ROS2 input is /mmhand/joint_angle_deg, Float32MultiArray of21 degrees
[J00_deg,...,J20_deg]. Only ROS2 input uses One Euro plus fixed-anchor hysteresis.

Set Min/Max uses a fresh click-time raw snapshot, or waits at most1s for a
sample under300ms old. The row shows capture/save/verification and disables
repeat requests. Motor Calibration highlights only the current joint as
CALIBRATING. Connection Rx age measures age of a valid frame, not round-trip
latency; only direct S3 frames update its own link clock.
