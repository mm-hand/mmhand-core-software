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
  releases tendons. It shows Manual/URDF/JSON status only; automatic and motor
  calibration status belongs to Motor Calibration.
- Contact Calibration records synchronized pressure from two tactile pads on
  different fingers. Connect P4 and S3 over USB, complete Joint Calibration,
  and keep P4 idle. Zero the unloaded sensors, start recording, then slide one
  pad along the other and lift. Each completed slide includes a measured release.
- Visual Calibration needs a D435 and `python -m pip install pyrealsense2` in the
  console's Python environment. Use 50 mm AprilTag 36h11 black borders on the
  original mounts, with the same print orientation. Connect Camera, select the
  palm and any fingertips by their visible IDs, and Start Recording with P4 idle
  after Joint Calibration. Move the selected fingers slowly by hand, then Stop
  Recording and Solve. The D435 uses only the two infrared streams at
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
  Use 重新录制 to capture just one mapped finger and 停止录制 to finish.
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
- Contact and Visual use the same unconstrained LM. Visual fits fingertip position
  and full rotation relative to the palm and reports errors on the last part of
  the recording. Save stores the fitted joints on this PC; the last save for a
  joint wins. Motor Calibration applies only values accepted by its existing
  mapping checks. Clear Optional Calibration on the Contact page clears both
  methods' saved results without commanding motors.
- Motor Calibration runs the host automatic calibration and shows Auto
  Min/Max/Span plus return-offset/travel-shortfall diagnostics.
- Feedback Control and Direct Control own one control mode each. Pressing
  `ENABLE Selected` on the target page performs the P4 ownership handover; tabs
  only change the view. The top-right button is `■ STOP` while running and
  becomes `Clear Faults` after a latched STOP.
- Starting a calibration or maintenance action automatically releases an active
  control owner. A latched STOP is never cleared automatically.
- Calibration failure dialogs are scoped to the page that started the operation
  and are acknowledged once; they do not replay on page reloads or other tabs.
