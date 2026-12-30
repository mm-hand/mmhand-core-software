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

## Load Calibrations

Joint and Motor Calibration share **Load Calibrations**. Choose a V8 JSON file,
check **Replace** and **Clear**, then click **Load**. This saves on the PC first.
The GUI syncs the latest calibration when the matching P4 is online, idle and
has confirmed its control parameters. It does not enable motion or clear STOP.
If sync fails, inspect the error and reconnect or load again.

Each finger with calibration data replaces that **entire** finger, including
missing joints and its motors' recovery anchors. A Manual-only index finger
replaces J12–15 and M15–19; it inherits no previous motor or kinematic results.
Other fingers are untouched. Only transfer a complete finger with its own motors
at the same joint and motor IDs. A file containing Manual data for all five
fingers replaces all five, even if it contains only one automatic calibration.

The single active file is `calibration_YYYYMMDD_HHmm.json` in `MMHAND_DATA_DIR`
(default `desktop/resources/config`). Previous calibrations go to `backups/`.
Position-only refreshes do not rotate the file or create backups. V7 files are
not migrated. V8 stores `identity`, `fingers`, `anchors` and an integrity digest.
Each joint can contain `manual`, `kinematics` (k, b, xyz in m, rpy in rad) and
`auto` (its own accepted mapping, measured endpoints, Manual CRC and motor LUTs).
Limits are rebuilt from the LUTs and current margins. Anchors are trusted motor
positions, not motion targets. Re-establish coordinates if the motor could have
turned a full revolution or moved against the release direction while unpowered.

## Page roles and control handover

- Joint Calibration captures Manual Min/Max, loads a calibration bundle and
  releases tendons. It shows Manual/URDF/JSON status only; automatic and motor
  calibration status belongs to Motor Calibration.
- Contact Calibration records synchronized pressure from two tactile pads on
  different fingers. Connect P4 and S3 over USB, complete Joint Calibration,
  and keep P4 idle. Zero the unloaded sensors, start recording, then slide one
  pad along the other and lift. Each completed slide includes a measured release.
  The preview updates each live joint independently and lists fingers with
  incomplete feedback. Missing encoders on unrelated fingers do not block
  capture. Both contacting fingers must have valid readings through release.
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
  console's Python environment. Use the `URDF_FOR_CALIBRATION_1` palm and fingertip
  mounts. Center each AprilTag 36h11 in the recess with its original orientation.
  The black border measures **50 mm** across, not the 70 mm plate width. The print
  fills the 0.5 mm recess flush with the rim. Record new samples after changing mounts.
  Connect Camera, select the palm and any fingertips by their visible IDs,
  and Start Recording with P4 idle
  after Joint Calibration. Move the selected fingers slowly by hand, then Stop
  Recording and Solve. The D435 uses only the two infrared streams at
  848×480 (30 FPS), falling back to 640×480 (30 or 15 FPS). **Left IR** and
  **Right IR** show the two full views from the same capture. They share one
  preview JPEG (up to 512 pixels per eye) and stack on narrow screens.
  Keep the palm and fingertip borders inside both views throughout the motion.
  Both eyes must detect the same unique ID. The worker triangulates the four
  full-resolution corners and refines the pose against both images (2 px RMS
  limit per eye). Each view shows its own yellow corners and green tag IDs.
  Cyan outlines mark unique matches in a synchronized pair; orange means no
  match. A match still needs a valid pose and encoder feedback to count as a sample.
  Hold still to check each tag's last second of stereo motion in either view:
  T is the norm of the three translation standard deviations (mm), R the angular
  RMS about the mean orientation (degrees). `--` means warming up or no valid
  stereo pair. Recording requires the palm and at least one selected tip.
  Both streams need valid D435 `backend_timestamp` values (Unix milliseconds on
  Windows) within 12 ms of each other. Otherwise the available images are
  preview-only. A missing eye shows `No frame` instead of the previous image.
  A reload returns to Visual Calibration without reopening the camera or recording.
  Gray and light-blue hands show before/after FK with the same encoder readings.
  The five rows show synchronized sample counts, joint spans (1st–99th percentile
  in degrees using the manual mapping) and training RMS in mm and degrees.
  The summary compares the same final training samples before and after fitting
  and reports how many samples were used and removed.
  After Solve, click **View** under **RMS** for the same training samples in
  0.5 s bins from the first synchronized sample. Empty bins leave gaps in the
  RMS curves. Below, select a joint to see
  its angle (fitted k × counts + b) at each recorded frame. Hover for the time
  and angle in degrees. Scroll to zoom, drag to pan,
  and use the reset icon to restore the full range.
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
  `PALM_TAG` and `TIP_TAG` in `desktop/core/visual_calibration.py` store the fixed
  tag poses relative to the palm and each fingertip link, not the printed IDs.
  To recover the fingertip link in the palm link frame, compose
  `PALM_TAG @ palm_T_tip @ inverse(TIP_TAG)`. Solve runs this relation in reverse:
  it predicts the tag pose from the hand model and compares it with the recording.
  Save stores fitted joint parameters, not the fixed mounts.
- Contact and Visual share projected LM. Both fit translation, two joint-axis
  tilt components and encoder gain and offset. The joint origin is corrected
  in its local frame. Save stores the fitted joints on this PC. The last save for a
  joint wins. Motor Calibration applies only values accepted by its existing
  mapping checks. Clear Optional Calibration on the Contact page clears both
  methods' saved results without commanding motors.
- Motor Calibration runs host automatic calibration and shows Auto Min/Max/Span
  and diagnostics. Both Joint and Motor Calibration have **Release Selected Tendons**
  and **Release All Tendons**. Each confirmed release unwinds another 1500 counts,
  invalidates the affected motor calibration and anchors, and keeps Manual pairs.
- Feedback Control and Direct Control own one control mode each. Pressing
  `ENABLE Selected` on the target page performs the P4 ownership handover; tabs
  only change the view. The top-right button is `■ STOP` while running and
  becomes `Clear Faults` after a latched STOP.
- Starting a calibration or maintenance action automatically releases an active
  control owner. A latched STOP is never cleared automatically.
- Calibration failure dialogs are scoped to the page that started the operation
  and are acknowledged once; they do not replay on page reloads or other tabs.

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

Visual fits the entire recording using palm-relative tag translations divided
by 10 mm and rotation log vectors divided by 5 degrees. Capture rejects all-zero
raw finger packets before interpolation. The solver rejects isolated jumps
between stable neighbors and outliers against a local consensus within 1.5 s
and 0.5 degrees. Two fingers disagreeing with their local consensus invalidate
the shared frame. Legacy count/pose pairs skip these temporal checks.
After the initial fit, remove a sample if its position error exceeds
10 mm **or** its rotation error exceeds 6 degrees. If any samples are removed
at this step, refit that finger once from the original parameters.

Contact uses complete slides with a valid release, finite encoders on both participating fingers and
paired centers. For gap d between the closest taxels, contact probability
is sigmoid((0.8 mm - d) / 0.4 mm). Each row contributes twice
the binary cross-entropy with release weight N_contact/N_release.
For each touching pair add 8 (sqrt(1 + (D / 2 mm)²) - 1), where D is
the distance between the two transformed pressure centers. This robust
loss limits the influence of large center errors. Both P90 metrics are
computed on touching rows only. They measure pairs, not individual pose errors.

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
In the 21-entry signed counts (`c` and `pre_c`), unavailable channels on other
fingers are `null`, not measured zeros. Raw packets retain their validity masks.
