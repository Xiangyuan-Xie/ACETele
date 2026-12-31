# ACETele development guide

Start with [the architecture](docs/architecture.md), [device contracts](docs/adapters.md), and [the verification workflow](CONTRIBUTING.md). The public Python package is under `src/acetele`. Install it before running tools or tests.

## Module boundaries

- `sdk` is the public device API. Keep these immutable, vendor-neutral contracts independent of application code, middleware, hardware libraries and UI dependencies. Use SI units, ordered canonical URDF names and xyzw quaternions.
- Register trusted device classes through the `acetele.inputs` and `acetele.robots` entry point groups. Constructors and `describe` are offline. SDK handles and physical ports belong to the spawned device process. Do not add brand checks to the control loops.
- `config.py` owns common session options. Device-specific fields belong to their adapters. `launch.py` composes one role and owns cleanup. `session.py` makes pure decisions. `teleop.py` applies them. `motion` owns FK, IK, filtering, dynamics and local trajectory steps.
- Keep the shared bounded wire format and peer gates under `transport`. Separate peer traffic from private device IPC. Accept only complete envelopes and commit a sequence after admission. Never derive leases from remote wall clocks.
- Keep the ROS 2 packages under `ros2` and optional native targets under `native`. The wheel includes local model and browser assets but no third-party source trees, C++ SDKs or ROS packages. Avoid editing submodules unless requested.
- The physical-input browser is read-only. Only an explicitly selected WebInput can jog. Keep camera and recorder work outside the motion path. Regenerate static files from `frontend`, never edit bundles directly.

## Hardware and safety

Live hardware and live ROS nodes require explicit authorization. Confirm the intended role, config, ports, power, mechanical support, clearance and independent emergency stop before connecting to hardware, enabling torque, moving a joint or writing nonvolatile memory. Default to static `acetele check --config FILE` and hardware-free tests.

- Startup must read fresh measurements and seed the follower into a controlled hold. Validate full commands before partial writes. Maintain explicit sync, independent arm and end-effector behavior, latched STOP, rejection of late generations and handling of stale input. A stationary gripper cannot renew an arm lease.
- Preserve active ACE leader alignment, release-to-close start, explicit authorization without a trigger, gravity and posture assistance. Keep a single owner per serial port. Lifecycle operations retain FIFO barriers, streaming targets use a bounded latest-value mailbox and hardware deadlines use monotonic time. Count latency through successful physical writes.
- Keep exact model, firmware and capability checks and the 70% bus budget. Never infer servo IDs from joint names, guess identity registers or copy torque constants between models. Unverified model identity requires an explicit independent check. Unverifiable disable requires an independent emergency stop and `external_estop`. Preserve state estimation gates, fault containment and bus watchdogs.
- Calibration is local-only. Preflight before connecting and require an interactive review before writing. Do not publish calibration operations on the network.
- Only the optional `px4_required` policy owns mandatory arm telemetry. Bring it up before hardware. Publication failure requests hold, and only measured arm joints enter the PX4 message. Standalone operation must not import or start the PX4 stack.
- D1-T is the original six-axis model. The modified five-axis D1-T Nano never addresses J0. Keep checked calibration and firmware gates, channel ownership and local controller deadlines. Never ship guessed servo endpoints or a confirmed hardware profile.
- Software containment cannot cover host power loss or all failures inside a driver. Keep these limitations visible to operators.

## Verification

Inspect `git status --short` before edits and preserve unrelated changes. Run the targeted tests plus Ruff, mypy, pytest and `git diff --check` for broad changes. Run browser, native and wheel checks when their source or packaging changes. Do not start a live robot through examples. Use only the two example fixture packages and native test targets for process tests.

Keep `README.md` and `README.en.md` aligned. This project is Apache-2.0. Update packaging metadata, third-party notices and integration checks when assets, entry points or dependencies change.
