# rollio-device-xrobot

XRoboToolkit controller leader. Loads SDK at `run` time, copies callback frames
into a bounded queue, and publishes one ordinary Rollio robot channel per hand.
Control policy belongs to `teleop-router` control groups.

## Runtime contract

- One unique SDK frame causes at most one pose/input pair. No EKF, smoothing,
  prediction, or timer-driven repeated publishing runs in this driver.
- Position uses `p_world = B * p_xr`; orientation uses
  `R_world = B * R_xr * B^T`, with the official Python Sample
  `R_HEADSET_TO_WORLD` matrix as default.
- Finite-pose, quaternion, monotonic timestamp, gap, malformed-frame,
  tracking-loss, and disconnect checks remain active. Invalid/disconnected
  samples publish explicit invalid `XrControllerInput`.
- This driver does not interpret Grip, Trigger, A/B, robot modes, or gripper
  width. Coordinator and pairing router own those policies.

Controller pose topic:

```text
{bus_root}/{hand}_controller/states/pose
```

Controller input topic:

```text
{bus_root}/{hand}_controller/states/input
```

`Pose7` layout is `[x,y,z,qx,qy,qz,qw]`. `XrControllerInput` is fixed 40-byte
typed payload containing connection/tracking flags, button bits, Trigger,
Grip, and joystick values. `timestamp_us` uses host receipt time; SDK time is
used only for ordering and gap checks.

## XRobot-Nero controls

The driver publishes raw controller input only. The following operator mapping
is configured by
[`config/xrobot-nero-paxini-dual-rgb-collect.toml`](../../config/xrobot-nero-paxini-dual-rgb-collect.toml):
the right controller is the mode and motion controller, while the left
controller owns episode collection. It applies to that control group, not to
every XRobot configuration.

Hold a button for at least the control group's `button_chord_ms` (150 ms by
default). Releasing it earlier cancels the action. `primaryButton`/
`secondaryButton` correspond to A/B on the right controller and X/Y on the
left controller.

| Controller and input | Function |
| --- | --- |
| Right A (`primaryButton`) | Toggle the Nero arm and gripper together between `FreeDrive` and `CommandFollowing`. From `Disabled`, it enters `FreeDrive` only after the configured 3 s disabled-settle interval. |
| Right B (`secondaryButton`) | No standalone binding. |
| Right A+B | Immediately fail closed: disable the arm and gripper, revoke group permit, and disarm the arm Grip gate. Release both buttons before using A again. |
| Right Grip | Arm clutch. In `CommandFollowing` with a valid group permit, squeeze to at least `0.7` to capture the controller and follower anchors; keep holding to drive relative Cartesian motion. Release holds the follower target. The next squeeze captures fresh anchors. |
| Right Trigger | Gripper aperture command, independent of Grip: released is `0.07 m` open, fully pressed is `0 m` closed, with linear interpolation between them. |
| Right thumbstick, thumbstick click, Menu | Published in `XrControllerInput`, but unbound in this configuration. |
| Left X (`primaryButton`) | Episode `Trigger`: `Idle -> Recording`, `Recording -> Pending` (stop), `Pending -> Idle` while keeping the episode. |
| Left Y (`secondaryButton`) | Episode `Abort`: discard the in-flight recording or pending episode; no effect while idle. |
| Left X+Y | Intentionally unbound; it suppresses an individual X or Y episode action. |
| Left Grip, Trigger, thumbstick, thumbstick click, Menu | Published in `XrControllerInput`, but unbound in this configuration. |

Do not use the control buttons as an emergency stop. Right A+B is a
software fail-closed transition; use the physical emergency stop whenever the
robot's motion is unsafe.

## Offline checks

These commands do not initialize XRoboToolkit:

```bash
cargo test -p rollio-device-xrobot
target/debug/rollio-device-xrobot run \
  --config robots/xrobot/config.example.toml \
  --dry-run
```

Live `run` requires XRoboToolkit PC Service and the configured SDK `.so`.
Downstream `teleop-router` owns controller anchoring, relative pose mapping,
gripper mapping, mode switching, and follower command publication.
