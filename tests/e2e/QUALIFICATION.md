# UGV driver qualification

Use the commands in [README.md](README.md) against a built ARM64 image. Start
with the isolated broker and simulated ROS hardware. Platform checks require an
accessible Cyberwave deployment; physical checks require a paired robot and a
clear movement area. Record missing prerequisites as unverified, not passed.

## Automated checks

| Case | Pass condition |
| --- | --- |
| Image startup | The native build and `tests/verify_build.sh` pass; required packages and launch assets are installed. A digit-leading twin UUID produces valid ROS topic names. |
| Motion and feedback | Both MQTT transports preserve requested speeds, final servo targets and pose envelopes. Stop commands reach zero velocity. Native and canonical joint schemas produce consistent feedback without changing hardware command directions. |
| Camera capture | RGB, BGR and YUYV frames decode with padded strides. Missing or stale frames produce neither placeholder video nor successful snapshots. Capture resumes with fresh pixels after interruption. |
| Capture health | Frames captured before monitoring starts do not inflate session counts. New captures advance health; a capture stall becomes stale and recovery clears it. Replayed frames do not count as new captures. |
| Camera identity | The declared sensor ID matches `capabilities.sensors`. Snapshots reject a different sensor, and device recovery preserves the selected camera. |
| Video transport | H264 loopback decodes the injected image. The separate signaling runner completes MQTT offer/answer negotiation and receives video through both MQTT transports. |
| Battery | Valid values publish on `battery/status` as finite percentages from 0 to 100. Invalid BatteryState percentages are suppressed; the Float32 voltage estimate remains bounded. |
| Endpoint configuration | Production defaults, explicit endpoints and MQTT username overrides pass. Isolated tests do not contact production services. |

The adapted Colab flow checks SDK command production, requested velocity,
encoder feedback where available, and stop/disconnect cleanup. The isolated
fixture supplies an attached policy; it does not test policy creation. Driver
snapshots and cloud frame retrieval are separate checks.

## Platform and physical acceptance

For a platform test, create a dedicated environment, add a UGV and assign its
controller. Verify that the resolved camera sensor and driver configuration are
present before connecting the edge. If using a template, compare its configuration
with a blank environment and repeat the same checks.

In Simulate and Live, check that camera controls update numeric joint state,
head meshes and the view cone, retaining the final position after release. Move
forward, turn, then move forward again: displayed heading and travel direction
must agree. MQTT receipt alone does not establish correct rendering. Inspect the
camera attachment at zero and nonzero pan/tilt, recording the asset revision.

On the robot, verify the running image ID as well as its tag. Check camera and
serial-device identity, bounded motion in all four directions, zero-velocity
stops, final pan/tilt state and changing video. Wheel encoders demonstrate wheel
motion; they do not establish chassis travel without slip or correct yaw
odometry. Use `verify_live_video.py` independently to check cloud frames.

Test camera unplug/replug and restart recovery using a stable device path.
Confirm that frames come from the selected robot camera, and exercise representative
network interruptions and endurance. A successful short video session does not
qualify those recovery cases.

Compare optical coverage with measured camera intrinsics at the actual capture
resolution. Lens FOV, pan/tilt travel and cropped stream coverage are distinct;
a software conversion of a manufacturer angle is not optical calibration.

Record image and SDK versions, asset revision, deployment configuration, commands,
results and limitations with each qualification run. Keep platform, catalog,
simulator and installer failures separate from driver defects rather than changing
unrelated components to make the driver checks pass.
