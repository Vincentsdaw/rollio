# rollio-teleop-router

**Mirrors motion between two robot channels** in **teleop** collection mode: read the **leader’s** **state** stream, transform it according to **`MappingStrategy`**, and write **commands** onto the **follower’s command** topic. By default, a **[ruckig](../third_party/ruckig) online trajectory generator** turns sparse leader updates into a smooth, jerk-limited high-rate stream. A pairing can instead use ruckig only for safe startup alignment, then forward leader samples directly.

---

## Concepts & behaviors

### One process per teleop **pair**

`ProjectConfig` can define multiple leader/follower pairs; each gets its **own** `rollio-teleop-router` child so a bug or restart in one pair does not block another.

### Modes still live on the devices

The router **never** replaces per-channel **mode** IPC. For teleop to move hardware:

- Each device channel must be in **`command-following`** (or whatever that driver requires) on **`.../control/mode`**.
- The router only **publishes command samples**; the follower driver decides whether to apply them.

### Mapping strategies (high level)

Examples (see `TeleopRuntimeConfigV2` in [`rollio-types`](../rollio-types/README.md)):

- **Direct joint** — map leader joint indices → follower joints (possibly with scaling).
- **Cartesian policies** — require **pose-shaped** leader/follower state streams; FK/IK and device-frame normalization remain inside **drivers**, not here. An optional rigid base transform rotates/translates the normalized leader pose before optional positive x/y/z position scaling.

### Continuous ruckig smoothing (default)

With `ruckig_smoothing_enabled = true`, the router runs a **fixed-rate control loop** (`control_rate_hz`, resolved by the controller from the pairing's `router_loop_hz` → the follower channel's `control_frequency_hz` → 250 Hz default). Each tick it feeds the latest leader target to ruckig and publishes the interpolated, jerk-limited output:

- **Seeding** — the generator's start state is taken from the **follower's** first reported state, so motion eases out of where the follower actually is (no jump at engagement). With no follower-state subscription it starts from the first leader target instead.
- **Target tracking** — each new leader sample updates the ruckig target; the target velocity is estimated so a moving target tracks fluidly rather than easing to a stop at every waypoint. MIT command kinds also carry the ruckig velocity as feed-forward.
- **Leader-velocity filter** — the target-velocity estimate is a **dt-aware EMA low-pass** of the leader finite difference (`alpha = 1 - exp(-dt/tau)`), not a raw 2-point difference. At high leader rates the per-sample displacement is tiny and the inter-arrival `dt` is jittery (occasionally sub-millisecond when samples bunch), which makes a raw difference spike and the follower lurch. The EMA rejects that. The time constant `tau` is either the per-pairing `velocity_filter_tau_ms` override, or auto-resolved to `max(velocity_filter_floor_ms, measured leader interval)` — the floor (default 50 ms) provides smoothing at high rates while low rates stay responsive. A 1 ms denominator floor guards the instantaneous estimate, and the result stays clamped to the follower velocity envelope. The filter resets on (re)seed and when the leader goes stale. Target **acceleration is left at zero** (ruckig's accel/jerk limits shape the follower); only velocity is filtered. Cartesian orientation is unaffected (it uses zero target velocity + slerp).
- **Leader staleness** — if no fresh leader sample arrives for 500 ms, the router latches the ruckig target to the current command state with zero target velocity/acceleration so the follower jerk-limits to rest in place instead of coasting on the last finite-difference velocity or continuing toward the final leader waypoint.
- **Kinematic limits** — per-DoF velocity / acceleration / jerk come from the **follower channel's** required `motion_limits` (joint/parallel vectors, plus cartesian linear+angular limits for `end_pose`).
- **Wedged-follower guard** — if the published command would lead the **live** follower by more than the channel's `max_tracking_error`, the trajectory freezes (it does not run away from a stalled follower). The follower state is only a one-sided gate, never fed back into the trajectory, so it cannot inject closed-loop oscillation.

Cartesian (`end_pose`) smoothing runs ruckig on the 3 translational DoFs and a jerk-limited slerp on orientation.

### Startup alignment, then direct forwarding (non-relative routes)

With `ruckig_smoothing_enabled = false`, matching follower position feedback is required. The router waits for fresh leader and follower samples before publishing anything, then compares the mapped/scaled target with the follower using its reported tracking-error limits:

- If the initial gap is within every limit, the stored leader target is published unchanged and the router enters direct mode immediately.
- If the gap is too large, ruckig starts from the follower state and tracks the newest leader target at `control_rate_hz`. Leader staleness and the wedged-follower guard remain active during this alignment.
- Direct mode begins after fresh leader and follower samples remain within all tracking limits continuously for one second. The transition is permanent for that router process.
- Direct mode polls at 1 ms and forwards every queued leader sample in FIFO order, suppressing consecutive duplicate timestamps. It preserves mapping, scaling, command gains, and the leader timestamp; raw MIT commands use zero feed-forward velocity.
- Non-relative direct mode emits no synthetic repeats and does not apply interpolation,
  velocity filtering, tracking guards, or stale-target deceleration. Later target
  jumps are forwarded unchanged.

### Clutch-gated relative Cartesian direct forwarding

With `cartesian_relative = true` and `ruckig_smoothing_enabled = false`, the router
uses a separate direct loop. It still requires matching pose/gate timestamps, captures
leader and follower anchors on Grip, maps the relative translation/orientation,
and enforces follower freshness and release-after-fault. A control-group coordinator
owns mode changes and publishes the route-private gate; the motion loop never changes
device modes. Each healthy matched sample publishes the mapped relative `end_pose`
unchanged; no EMA, Ruckig, interpolation, or synthetic target stream is created. On
release or stale input it publishes the latest follower pose as a hold target while
Nero remains in command-following.

Vector routes compare each DoF independently. Cartesian routes use translation norm and shortest-quaternion angular error.

### Subcommands

Two subcommands:

- **`run`** — execute one `TeleopRuntimeConfigV2` route.
- **`coordinate`** — execute one `TeleopControlGroupRuntimeConfigV2` coordinator.

Both accept either **`--config`** or **`--config-inline`**.

---

## iceoryx2

**Subscribe:** `control/events`; leader (and optional follower) **`.../states/{kind}`** topics.

**Publish:** follower **`.../commands/{kind}`** topic matching configured command type.

---

## Lifecycle

**Spawned by:** `rollio collect` when `CollectionMode::Teleop`.

**Children:** none.

---

## Built product & dependencies

**Binary:** `rollio-teleop-router`; workspace Rust + iceoryx2 only.

## Configuration

One `[[pairings]]` block spawns one router process. Defaults shown:

```toml
[[pairings]]
leader_device = "leader_arm"           # required
leader_channel_type = "arm"            # required
follower_device = "follower_arm"       # required
follower_channel_type = "arm"          # required
mapping = "direct-joint"               # default: direct-joint | cartesian | parallel
leader_state = "joint_position"        # required — must be in leader publish_states
follower_command = "joint_position"    # required — from follower query --json
ruckig_smoothing_enabled = true         # default; false = align once, then forward directly
joint_index_map = [0, 1, 2, 3, 4, 5]   # optional — direct-joint permutation
joint_scales = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]  # optional
# cartesian_base_transform = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]  # [t, q], Cartesian only
# cartesian_position_scales = [0.5, 1.0, 2.0]  # Cartesian x/y/z only; default [1,1,1]
# velocity_filter_tau_ms — optional EMA time constant (ms)
# velocity_filter_floor_ms = 50        # default when tau auto-resolved
```

Cartesian tuning is applied to the driver-normalized leader pose before
smoothing:

```text
p_out = [sx, sy, sz] ⊙ (R_offset · p_leader + t_offset)
q_out = normalize(q_offset) ⊗ q_leader
```

`cartesian_base_transform` uses `[tx, ty, tz, qx, qy, qz, qw]`; all seven
values must be finite and the quaternion must be nonzero. The position scales
must be positive and finite. The leader timestamp is preserved, and
device-specific frame alignment remains inside the driver.

Omit entire `[[pairings]]` section when `mode = "intervention"`.

## See also

- [`robots/README.md`](../robots/README.md) (channel independence), device READMEs for command acceptance.
