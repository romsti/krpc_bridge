# `conn.telemetry`: what observes

**kRPC service:** `conn.telemetry` · **assembly:** `Plugins/KRPC.Bridge.Telemetry.dll` · **scenes:** flight

The physics-rate state of the vessels and of their actuators, read-only towards the game. Its large transports have pages of their own: [DynamicsV3](dynamics_v3.md), [DynamicsExtV1](dynamics_ext_v1.md), [ContactV1](contact_v1.md), [legs geometry](legs_geometry_v1.md).

## At a glance

| | |
|---|---|
| **What it does** | Actuator samples, aero actuators, tracked vessels by `persistentId`, batched aerodynamic wrenches, the reflection-cache identity check. |
| **Procedures** | The member table below (and the pages above). |
| **Writes in game** | Nothing. `track_vessel_v3` and `dynamics_ext_enable_v1` start captures inside the bridge only. |
| **Layouts** | `engine_sample`, `gimbal_sample`, `thrust_direction_sample`, `thrust_position_sample`, `aero_actuator_v1`, `aero_actuator_status_v1`, `aero_wrench_batch_v1`, `dynamics_tracked_v3`, `dynamics_reflection_check_v1`, `history_v1`. |
| **Born closed** | Tracking is leased (0.5-60 s, at most four vessels) and stops by itself. |
| **Refusals** | `[NOT_LOADED]` (no active vessel, a vessel not loaded), `[BUSY]` (the tracked-vessel limit), `[NOT_FOUND]` (a vessel not tracked). |
| **Python** | No dedicated client in this repository. |
| **Tests** | the maintainer's replay harness (not shipped) (samples, aero, tracked vessels, wrench batch, reflection check); `ReflectionTests` in `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2). |

```python
rows = conn.telemetry.engine_sample()             # 9 values per engine
engines = [rows[i:i + 9] for i in range(0, len(rows), 9)]
```

What observes (refactor R3, `KRPC.Bridge.Telemetry.dll`): the physics-rate state of the vessels
and of their actuators, read-only towards the game. Its captures run inside Control's pump (one
physics driver, `ControlWatcher`), at the point of the step where they always ran. Until R3
these members were on `conn.actuators`, with the same names and arguments.

| Member | Returns | Meaning |
|---|---|---|
| `available` | `bool` | Always `True` when the service loaded. |
| `ping()` | `str` | Returns `"pong"`. |
| `engine_sample()` | `list[float]` | Rows of 9 values: part `flight_id`, engine ordinal, ignited, realized throttle, realized thrust, max thrust, thrust limit, independent mode, independent percentage. |
| `gimbal_sample()` | `list[float]` | Rows of 8 values: part `flight_id`, gimbal ordinal, locked, limiter, range, measured local X/Y/Z actuation in degrees. During a lease, response-speed limiting can make this lag the target. |
| `thrust_direction_sample()` | `list[float]` | Rows of 5 values: part `flight_id`, engine ordinal, then unit direction X/Y/Z in the vessel frame (right, forward, bottom). Reads each current `ModuleEngines.thrustTransforms`, so it remains valid after a revert even when stock kRPC's cached `Thruster` wrapper is stale. |
| `thrust_position_sample()` | `list[float]` | Rows of 5 values: part `flight_id`, engine ordinal, then the thrust-weighted lever X/Y/Z from the current centre of mass in the vessel frame. Prefer the per-transform v2 rows for exact multi-nozzle geometry. |
| `aero_actuator_snapshot_v1()`, `aero_actuator_frames_v1(since_tick=0, max_frames=64)`, `aero_actuator_status_v1()` | `list[float]` | Same-FixedUpdate state of the active vessel's aero surfaces and deployment animations (header protocol, schema, tick, UT, row count, stride `9`; rows `part_flight_id, module_kind, module_ordinal, deploy_bool, deploy_fraction, authority_limiter, deploy_angle_deg, animation_open_hint, enabled_hint`). The realized deflection angle is in DynamicsExtV1. |
| `track_vessel_v3(persistent_id, lease_seconds=5)` / `untrack_vessel_v3(persistent_id)` | `bool` | Starts/renews (0.5–60 s) or stops the capture of a loaded vessel by `persistentId` (decimal string), active or not. At most four. |
| `tracked_vessels_v3()` | `list[float]` | The tracked-vessel registry. |
| `tracked_dynamics_snapshot_v3(persistent_id)`, `tracked_dynamics_frames_v3(persistent_id, since_tick=0, max_frames=64)`, `tracked_dynamics_ext_frames_v1(persistent_id, since_tick=0, max_frames=64)` | `list[float]` | v3 / DynamicsExtV1 frames of one tracked vessel, [below](#tracked-vessels-by-persistentid). |
| `simulate_aerodynamic_wrench_batch_v1(states, non_rotating_frame=True, persistent_id="")` | `list[float]` | Up to 32 `Flight.simulate_aerodynamic_wrench_at` evaluations in one call, [below](#batched-aerodynamic-wrench). Read-only. |
| `dynamics_reflection_check_v1()` | `list[float]` | QW6 identity check: the active vessel's v3 frame and aero-actuator rows captured through the legacy and the cached reflection readers, compared bit for bit, [below](#reflection-cache-qw6). Read-only. |

## Tracked vessels by persistentId

`track_vessel_v3(persistent_id, lease_seconds)` makes the bridge capture one loaded vessel
by identity in every FixedUpdate, whether it is active or not, in exactly the v3 frame
format. That vessel gets its own ring, finite differences and topology generation.
- Header fields 7–10 carry the v2 controller's sequence data only when that vessel is the
  one under v2 control; otherwise they are 0.
- An unloaded vessel yields no frame, and the channel is cleared.
- The registration is a real-time lease the client renews.
- At most four vessels are tracked.
- The active-vessel stream is unaffected.

Get the persistentId of a kRPC `Vessel` handle from `conn.ident.vessel_ids(vessel)`, which
returns `persistentId<TAB>Guid`. `tracked_vessels_v3()` returns `protocol, count, stride (6)`
then rows `persistent_id, loaded, lease_remaining_s, topology_generation, latest_tick,
history_count`. The tracked snapshot and frame calls raise when the vessel is not tracked.
While DynamicsExtV1 is armed, tracked vessels also get their ext frames (without response
rows).

## Batched aerodynamic wrench

`simulate_aerodynamic_wrench_batch_v1(states, non_rotating_frame=True, persistent_id="")`
runs the installed kRPC `Flight.simulate_aerodynamic_wrench_at` for up to 32 hypothetical
states in one call.
- Each state is 14 doubles: position xyz (m), velocity xyz (m/s), rotation xyzw,
  angular velocity xyz (rad/s), ut.
- The frame is the main body's non-rotating frame, which kRPC recommends for prediction,
  or its rotating frame.
- The reply is `protocol (1), count, stride (7), frame code`, then per state
  `ok, force_xyz_n, torque_xyz_nm` in the same frame. A failed or non-finite state gives
  `ok = 0` and NaNs.
- The kRPC member is bound in a separate method, so a kRPC build without it fails this call
  only.

Each state walks every part's drag cubes on the Unity thread; keep the batches small.

## Reflection cache (QW6)

The v3 capture and `AeroActuatorV1` read a few KSP members by reflection every physics
tick. Until this build, the v3 reader built the key `AssemblyQualifiedName + "|" + name` on
every access (about thirty per tick) and the aero reader called `GetField` /
`GetProperty` / `GetIndexParameters` for every module at every tick. Both now resolve a
member once per (runtime type, name), with the same resolution order and binding flags,
and bind property getters to a delegate once. A Unity `Quaternion` is read directly instead
of by four reflective reads. The values are the same objects, so the frames are the same
bytes.

`dynamics_reflection_check_v1()` proves it on the real vessel: it captures the active
vessel's v3 frame and aero rows twice in one call, through the legacy readers (kept
verbatim) and through the cache, into scratch buffers (no ring is touched), and returns
`protocol (1), v3_length, v3_mismatches, first_v3_mismatch (-1 if none), aero_length,
aero_mismatches, first_aero_mismatch, legacy_capture_us, cached_capture_us` (mean of five
alternated captures each). Expect zero mismatches. `build/tests` runs the same comparison
on synthetic types, with copies of the legacy readers, at every build.
