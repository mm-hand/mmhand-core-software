# MM-Hand NiceGUI UI

Launch from the repository root with `python run.py --no-ros2`, then open `http://127.0.0.1:8080`.
If port 8080 is occupied, the app automatically serves on the next free port
and prints the chosen port. Omit `--no-ros2` when the ROS2 environment is
available.

`browser_view.py` builds the fixed connection bar, status bar, four main tabs with subpages and dialogs.
Session logs, including slow UI ticks, go to logs/session_*.log without an on-screen log panel. `web/` has one ordinary build/refresh module per page, and
`common.py` provides small native component helpers. No page base class or
separate frontend project is used.

Calibration / Joint Calibration is the default page. Main tabs are Calibration,
Control, Plot and Settings. Calibration contains Joint, optional Contact, optional
Visual and Motor Calibration, in that order. Control contains Feedback Control, Direct Control and Replay; Plot
contains Hand and Curves; Settings contains Renumber Motor, Control Parameters and Diagnostics. The two optional
calibration pages and Plot > Hand are built on first visit. Plot > Hand splits
the preview left/right:
the left pane is the interactive URDF pose scene (gray current pose, light-green
target pose, Reset view), the right pane is the MMHand palm stereo feed. The tactile editor was removed: the
PaXini modules on this hand do not accept the documented SPI ID write.
The motor editor warns that same-bus duplicate IDs cannot be distinguished or
renamed separately. See `docs/debug/id-reset.md`.

The connection bar also owns the palm UVC camera: the `Palm camera` picker and
`Connect` button sit after the P4 and S3 controls. The palm camera is
process-wide because a V4L2 node has one owner; `Connect` opens it, `Disconnect`
releases it, and Plot > Hand shows the latest frame at native aspect ratio
(`OFF` while disconnected). Camera enumeration and the latest-frame reader live
in `desktop/core/palm_camera.py` and mirror the Teleop application, so both
programs accept the same nodes; `opencv-python` is required. RealSense exposes
its depth node (Z16) next to the colour node, and sysfs gives them the same
truncated name; only the colour node can be captured. A depth node fails with
the same "cannot open" message, which names both a busy device and an
unsupported colour format.

ROS2 receives only `/mmhand/joint_angle_deg`:21 degree values J00–J20. Control
settings and defaults live in `desktop/resources/config`. Every connection
applies a complete parameter revision to P4 and queries its actual revision/CRC.
There is no Pause or Exit Control. No joints or motors are preselected.

Hardware operations go through HandBackend. UI owns only target drafts and
display caches. Endpoint confirmations, transactions, recording lifecycle and
quality interpretation belong to core/application_actions.py and
core/console_snapshot.py.

Snapshots refresh at three rates: connection/status/Rx age and badges at 10 Hz,
non-plot page content at 2 Hz, and visible plots/tactile charts at 1 Hz. Every
tick is change-detected and back-pressured; a stalled tick is skipped. A separate
heartbeat drives the reconnect overlay. If it stays stale after the reload delay,
the visible page reloads (twice at most); a recovered heartbeat cancels the reload.
Input edits never send commands. Blocking device writes run
outside the NiceGUI event loop. STOP uses the existing backend cancellation path.

This is the only GUI: Qt pages, compatibility helpers and Qt-only tests were
removed and are not coming back. Core control, communications, calibration,
ROS2 and replay stay independent of UI.

## Page roles and control handover

- Joint Calibration captures Manual Min/Max, loads a calibration bundle and
  releases tendons. It shows Manual, URDF and JSON status; automatic calibration
  results stay on Motor Calibration.
- Contact Calibration records synchronized pressure from two tactile pads on
  different fingers. Connect P4 and S3 over USB, complete Joint Calibration,
  and keep P4 idle. Zero the unloaded sensors, start recording, then slide one
  pad along the other and lift. Each completed slide includes a measured release.
  The five rows show completed sample counts (including releases), joint angle spans
  in degrees and P90 gap and pressure-center separation in mm. The angle cells
  include the slide in progress. Amber means more coverage is needed.
  Re-record accepts only pairs involving that finger. Stop Recording replaces
  all its old paired slides if at least one new slide was completed. Both fingers
  share a slide, so the other finger's counts can change too. Unrelated pairs
  remain intact. An empty or interrupted retake keeps the previous dataset.
  Solve refits the joint model using all retained slides. A holdout consists of
  entire slides covering all recorded fingers if the training set also covers
  those fingers. Otherwise the table shows training metrics.
  Each Start recording or Re-record creates a separate JSON Lines file under `logs/contact_calibration/`
  (under `MMHAND_LOG_DIR` if set); **Raw samples** shows its path. Batches are
  written as they arrive, even without Solve or Save Contact Calibration.
  They include P4 magnetic encoders and tactile summaries, S3 per-taxel normal pressure,
  frame timestamps, validity masks and batch IDs, and the completed trajectories
  used by the solver. This includes feedback during the unloaded baseline and
  frames not selected for fitting. The header records P4 identity, Manual Min/Max
  and the selected finger index (null or absent for all fingers).
  Stopping, deleting an in-page trajectory, clearing optional calibration, or
  closing the page does not remove previously written batches.
- Visual Calibration needs a D435 and `python -m pip install pyrealsense2` in the
  console's Python environment. Use AprilTag 36h11 tags measuring 50 mm across
  the outer black square. Connect Camera, select the palm and any fingertips by
  their visible IDs, and Start Recording with P4 idle after Joint Calibration.
  Move the selected fingers slowly by hand, then Stop Recording. Preview,
  detection and recording do not need mounting coordinates. Before Solve,
  [configure the tag mounts](#apriltag-mounts-for-urdf_l_1) for this recording.
  The D435 uses only the two infrared streams at
  848×480 (30 FPS), falling back to 640×480 (30 or 15 FPS). The browser fetches
  one left IR preview JPEG at a time, at most 512 pixels wide.
  Both eyes must detect the same unique ID. The worker triangulates the four
  full-resolution corners and refines the pose against both images (2 px RMS
  limit per eye). Hold still to check 3 s RMS jitter in left-camera coordinates
  (mm / degrees). Recording requires the palm and at least one selected tip.
  Both streams need valid D435 `backend_timestamp` values (Unix milliseconds on
  Windows) within 12 ms of each other. Otherwise only the left preview is available.
  A reload returns to Visual Calibration without reopening the camera or recording.
  Gray and light-blue hands show before/after FK with the same encoder readings.
  The five rows show synchronized sample counts, joint spans (1st–99th percentile
  in degrees using the manual mapping) and fitted RMS on the solver check set.
  Red/amber flag fewer than 500/1500 samples, less than 30/70 percent of URDF
  travel, and errors above 12/8 mm or 8/5 degrees. They do not block saving.
  Use Re-record to capture just one mapped finger and Stop Recording to finish.
  Only fingers with new samples replace prior takes on Stop. Interruptions
  leave the previous take intact. Solve fits pending fingers and merges them
  with the other results. A new device, snapshot or manual range starts a
  separate set of takes. Reloading clears in-memory results.
  Each Start Recording creates a JSON Lines file in `logs/visual_calibration/`
  (under `MMHAND_LOG_DIR` if set). Valid synchronized samples are appended during
  recording, even if you never press Solve or Save Visual Calibration. The first
  line stores Tag IDs, zero-based joint order and Manual Min/Max. Each sample
  stores the finger, camera timestamp `t_s` (Unix seconds), signed encoder counts
  and `palm_T_tip`, a 4×4 fingertip Tag pose in the palm Tag frame, with position
  in metres. No images are saved. An interruption leaves completed batches on disk.
- Contact and Visual share projected LM. Both fit translation, two joint-axis
  tilt components and encoder gain and offset. The joint origin is corrected
  in its local frame. Save stores the fitted joints on this PC. The last save for a
  joint wins. Motor Calibration applies only values accepted by its existing
  mapping checks. Clear Optional Calibration on the Contact page clears both
  methods' saved results without commanding motors.
- Motor Calibration runs the host automatic calibration and shows Auto
  Min/Max/Span plus return-offset/travel-shortfall diagnostics. Both `Calibrate
  Selected` and `Calibrate All` ask whether all tendons are tightened on every
  run. Only `Start` proceeds. Cancelling or dismissing the dialog preserves
  the current selection, even for `Calibrate All`.
  Automatic sweeps wind or pay out at 400 counts/s, accounting for command
  latency. A dual joint holds the opposite tendon until the pulling load
  reaches 200, then pays it out in sync. At MAX the primary holds while the
  secondary tightens to 200. The reverse sweep requires a load of 250 at MIN.
  A pulled endpoint must be within 8° of target and stable for three 200 ms
  windows (drift at most 1°). A single tendon returns on its spring: at least
  8° of return travel and within 30° of MIN. MAX, preload and MIN time out
  after 20, 12 and 30 s respectively. The overload threshold is 500.
  An AA or CMC failure skips dependent joints, not unrelated fingers, unless
  the session is aborted.
  Use the buttons on **Motor Calibration** to tighten individual tendons. The
  table shows each motor's load magnitude (`—` for missing or stale feedback).
  Dual tendons use Manual MIN (secondary) and MAX (primary), regardless of the
  model angle direction. If either motor on the joint has an untrusted multi-turn
  position, pressing the button offers the same coordinate initialization as
  Direct Control. Cancel stays on this page. `Initialize Motor Coordinates` sets
  every online, routable motor's current position to ABS 2048 and clears its saved
  motor calibration. It does not tighten. Wait for completion and press again.
  After each desktop app launch, the first eligible press with trusted positions
  sends only `RESET` to P4.
  It cannot override an explicit STOP or an active fault. Wait for confirmation,
  release, then press and hold to tighten. An unconfirmed reset leaves the next
  press reset-only. This step is shared across motors, tabs and reconnects.
  A blue `Hold` button accepts a new press. Orange `Tightening` means the press has an active request,
  not that motor movement has been confirmed. A gray button shows why a new
  press is blocked (for example `No data`, `Taut`, or `Locked`). If a request
  ends while still held, lift your finger before trying again. Only the selected
  motor winds; releasing the button switches off torque on that motor only.
  A valid, saved Manual pair matching P4, fresh feedback and an idle, fault-free
  controller are required. A span difference greater than 360 counts from URDF
  still shows an installation warning but does not block manual tightening.
  A mechanical endpoint alone does not block slack take-up. P4 also switches off
  torque at load magnitude 200 or after 200 ms
  without a tightening command. The host stops on loss of the button heartbeat
  or after 12 s. Sustained unilateral tension with a stationary
  mid-travel joint locks both buttons until inspection. Nothing restarts automatically.
- Feedback Control and Direct Control own one control mode each. Pressing
  `ENABLE Selected` on the target page performs the P4 ownership handover; tabs
  only change the view. The top-right button is `■ STOP` while running and
  becomes `Clear Faults` after a latched STOP.
- Starting a calibration or maintenance action normally releases an active
  control owner. Manual tightening is an exception: it requires idle control
  and never takes over. A latched STOP is never cleared automatically.
- Calibration failure dialogs are scoped to the page that started the operation
  and are acknowledged once; they do not replay on page reloads or other tabs.

## Desktop model and control angles

Plot > Hand, Contact Calibration and Visual Calibration use the left-hand
[URDF_L_1 assembly](../resources/assembly_mmhand_sensor_description/urdf/assembly_mmhand.urdf).
The root is `base_link`; the fingers extend along +X. In hardware order,
`f4`, `f3`, `f2`, `f1`, `thumb` mean little, ring, middle, index and thumb.
Each has AA, FE, PIP and DIP channels, followed by thumb CMC at J20. Each
finger has three fixed sensor frames: tip (52 taxels), distal and proximal
(25 each). The 15 modules use the same 510 points for display and contact FK.
Only the interpolated heatmap is raised along each sensor's local +Z to clear
its housing (0.75 mm at the tip, 0.60 mm on the pads). This does not move
the measured points, force arrows or calibration surfaces.

Joint Calibration shows the URDF_L_1 limits and compares the measured Manual
span with the model's travel in encoder counts. With fresh P4 status and a valid,
saved pair, a difference of at most 360 counts gives `READY`; a larger difference
triggers an installation warning. This badge does not authorize motion.
Automatic motor calibration maps raw encoders through Manual MIN/MAX to P4
control angles for endpoint sweeps, neighboring finger clearance and LUTs.
A helper already within 8° of its target stays put. The AA midpoint tolerance
for calibrating other joints on the same finger is 15°.

P4 still uses the original control limits in `robot_model.json` and its existing
calibration CRC. The desktop maps each control range linearly to the model
limits, reversing the endpoints for J00, J04, J08 and J12 (four finger AA axes).
Optional calibration stores model angles under the new joint names. Motor
Calibration converts fitted gain and offset back to control angles before its
usual checks. Old joint corrections do not apply to the new model. The endpoint
mapping is a model convention, not a validation of physical direction or travel.

## AprilTag mounts for URDF_L_1

In [visual_tag_mounts.json](../resources/config/visual_tag_mounts.json), replace
`null` only for mounts known from CAD or measurement **in the new link frames**.
Solve and Save require `base_link` and the `*_fingertip` entry for each finger
with retained samples, not every finger. The status line names missing or
invalid entries. The page rechecks the file once per second while idle and
before saving. A tip correction requires solving that finger again; a palm
correction requires solving all recorded fingers again. Neither requires a new
take if the physical mounts did not move. Do not reload to pick up an edit:
reloading discards in-memory takes. Do not reuse the previous
URDF's transforms or substitute a zero pose for an unknown mount.

Each entry is an object with two arrays of three finite numbers: `xyz_m` is
**the tag center in the link frame**, in metres; `rpy_rad` is roll, pitch, yaw
in radians. The transform is `link_T_tag`, not its inverse:

    p_link = Rz(yaw) @ Ry(pitch) @ Rx(roll) @ p_tag + xyz_m

Use the printed tag orientation, not just the mounting plate axes. In detector
corner order the centered tag coordinates in mm are `(-25, 25, 0)`,
`(25, 25, 0)`, `(25, -25, 0)`, `(-25, -25, 0)`. The solver compares the tip
tag pose relative to the palm tag, not relative to the camera or `base_link`.

## Shared calibration solver

For each active joint the parameters are (tx, ty, tz, alpha, beta, k, b).
The rotation vector is alpha and beta along the two axes perpendicular to
the nominal joint axis. The joint angle in degrees is k times the signed
encoder count plus b. With N training rows and J active joints, the loss is
the mean squared data residual plus a per-joint prior:

    1/N sum_i ||r_i||² + 0.3/J sum_j (||delta t_j||² / (10 mm)² + ||delta tilt_j||² / (5 deg)²)

r_i is the data residual vector of training row i.

Project every finite-difference probe and trial onto separate per-joint
balls of radius 5 mm and 8 degrees around the initial geometry. The solver
uses scaled damped least squares for up to 12 iterations, with projected
gradient backtracking if the LM trials fail. Only cost reductions are accepted.
The prior and projection leave k and b free.

Visual uses palm-relative tag translations divided by 10 mm and rotation
log vectors divided by 5 degrees. The GUI reserves the last 20% per finger
for checking. On the training portion, reject isolated jumps between stable
neighbors and outliers against a local consensus within 1.5 s and 0.5 degrees.
Two fingers disagreeing with their local consensus invalidate the entire
shared training frame. Capture rejects all-zero raw finger packets before
interpolation. There is no smoothing. For a separate validation recording use
`solve_visual(samples, mappings, holdout_fraction=0)` with rows of
`(signed_counts, palm_T_tip, t_s, frame_sequence)` from the training file.
Legacy count/pose pairs have no timing for temporal checks.

Contact uses complete slides with a valid release, finite encoders and
paired centers. For gap d between the closest taxels, contact probability
is sigmoid((0.8 mm - d) / 0.4 mm). Each row contributes twice
the binary cross-entropy with release weight N_contact/N_release.
For each touching pair add 8 (sqrt(1 + (D / 2 mm)²) - 1), where D is
the distance between the two transformed pressure centers. This robust
loss limits the influence of large center errors. Both P90 metrics are
computed on touching rows only. They measure pairs, not individual pose errors.

## Control > Replay (live motion)

Import a motion or joint-feedback CSV, select joints explicitly, then press
**Play**. This enables the selection and sends real targets, taking over from
ROS2. Loop is off by default. With **Loop** on, **Repeat Count** is the total
number of plays (1 = once, 0 = continuous). **Interval (s)** holds the last
target between rounds, before a smooth return to each participating joint's
first recorded target. The return uses a nominal peak of 30°/s in target
space; it does not limit or smooth the original recording or the first move.
The last finite round ends at the final target. Progress is per round.

**Stop Replay** cancels scheduling, including the wait and return, without
requesting torque-off. The hand may still move toward its last received
target. Use the global **STOP** to request torque-off. Loss of control,
stale P4 status/feedback, a fault or a rejected target ends playback without
automatic restart. Check calibration and clear the workspace before playing.

## Replaying Contact Calibration offline

Run from the repository root in the desktop Python environment:

```python
from desktop.core.contact_calibration import initial_mappings
from desktop.core.contact_recording import read_contact_recording
from desktop.core.dual_contact_calibration import solve_dual_contact

header, endpoints, events = read_contact_recording("path/to/contact_recording.jsonl")
if events:
    result = solve_dual_contact(events, initial_mappings(*endpoints))
```

The default reader returns the solver inputs originally written during recording.
Pass `recapture=True` to rerun synchronization, pressure-baseline estimation, and
trajectory selection from the recorded feedback with the current capture code.
Replay does not connect to hardware or change the active calibration bundle.

Each batch stores `now` and frame `received_at` in Unix seconds, and P4 frames
also store the device timestamp `p4_time_ms`. For S3, `values` contains 45 force
summary components followed by 510 normal-pressure values in hardware taxel
order. The archive stores decoded feedback, not USB packets. Sample centers are
in their respective sensor frames in metres; a release sample has no centers.
