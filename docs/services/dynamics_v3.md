# DynamicsV3: the physics-step dynamics frames

**kRPC service:** `conn.telemetry` · **assembly:** `Plugins/KRPC.Bridge.Telemetry.dll` · **scenes:** flight

A read-only snapshot of the active vessel at the end of every physics step, kept in a 1000-frame ring.

## At a glance

| | |
|---|---|
| **What it does** | State, engines, gimbals and thrust transforms of the active vessel after the step's actuator frame, so the next frames show the response to a known command. |
| **Procedures** | The [table](#procedures) below: `dynamics_snapshot_v3`, `dynamics_frames_v3`, `dynamics_status_v3`, `dynamics_protocol_version`. |
| **Writes in game** | Nothing. |
| **Layouts** | `dynamics_v3`, `dynamics_status_v3`, `history_v1`. |
| **Born closed** | Nothing to close: captured at every step, read-only. |
| **Refusals** | `[NOT_LOADED]` without an active vessel. |
| **Python** | `python/dynamics_v3.py` (decoder: `decode_snapshot`, `decode_history`). |
| **Tests** | `python/test_dynamics_v3_decoder.py`; the maintainer's replay harness (not shipped) (snapshots and histories decoded with the published layouts); `build/tests/core` (the frame recorder). |

```python
import dynamics_v3                                # python/ of this repository
snapshot = dynamics_v3.decode_snapshot(conn.telemetry.dynamics_snapshot_v3())
history = dynamics_v3.decode_history(conn.telemetry.dynamics_frames_v3(0, 64))
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `dynamics_protocol_version` | `int` | `3`, the protocol of the dynamics frames below. |
| `dynamics_snapshot_v3()`, `dynamics_frames_v3(since_tick=0, max_frames=64)`, `dynamics_status_v3()` | `list[float]` | Read-only FixedUpdate dynamics of the ACTIVE vessel, [below](#dynamics-protocol-v3-pdg2). |

## Dynamics protocol v3 (PDG2)

`dynamics_snapshot_v3()` is a **read-only FixedUpdate snapshot** designed for PDG2 and
for the common BB/flip/coast system-identification path. Unlike `control_snapshot_v2()`,
it is captured automatically at the end of every `ControlWatcher.FixedUpdate` (the actuator pump), after
any queued actuator frame and leased-gimbal update for that callback. The next frames
therefore show the physical response to a known `last_applied_sequence` /
`last_applied_tick` pair.

The bridge keeps the latest 1000 frames (about twenty seconds at 50 Hz). Use
`dynamics_frames_v3(since_tick, max_frames)` to retrieve the ring without relying on the
Python/RPC polling cadence. `max_frames` is clamped to 1–128. A topology or active-vessel
change clears the ring rather than mixing incompatible actuator row layouts.

This stream always follows `FlightGlobals.ActiveVessel`. With two boosters in flight, the
process flying the non-active one must use a [tracked vessel](telemetry.md#tracked-vessels-by-persistentid)
instead, or it reads the other booster.

### Wire compatibility

The protocol remains **3**. Schema **2** is an append-only extension of schema 1:

- the 22-value header is unchanged;
- the first 67 state values are byte-for-byte the schema-1 layout;
- engine/gimbal/thrust-transform row formats are unchanged;
- schema 2 appends 49 canonical SI dynamics values and raises state stride to `116`.

`python/dynamics_v3.py` decodes schemas 1, 2 and 3, so historical V3.1 logs remain usable in
the same replay tooling. Schema **3** (refactor R3) appends, after the last thrust-transform
row, the one-value clock section (`master_tick`); the header, the state and the rows are
schema 2's.

The snapshot starts with a 22-double header:

| Offset | Meaning |
|---:|---|
| 0–1 | protocol (`3`) and schema (`3` since refactor R3: the frame then ends with the [clock section](conventions.md#one-tick-in-every-frame-refactor-r3); `2` before) |
| 2–6 | physics tick, UT, fixed delta time, vessel persistent id, topology generation |
| 7–10 | last accepted sequence, last applied sequence, last applied tick, actuator result |
| 11 | capability bit mask; absent quantities are `NaN`, never plausible zeros |
| 12 | state stride (`116` in schema 2; `67` in schema 1) |
| 13–14 | engine count / stride (`20`) |
| 15–16 | gimbal count / stride (`19`) |
| 17–18 | thrust-transform count / stride (`10`) |
| 19–20 | history capacity and number of frames present before this capture |
| 21 | capture phase (`0` = pre-integration state sampled from the FixedUpdate callback) |

### Schema-1 prefix: offsets 0–66 of the state block

```text
position_world_xyz
orbital_velocity_world_xyz
surface_velocity_world_xyz
surface_acceleration_derived_xyz
orbital_acceleration_derived_xyz
rotation_world_xyzw
angular_velocity_world_xyz
angular_acceleration_derived_xyz
mass_tonnes
com_world_xyz
moi_native_xyz
gravity_world_xyz
atm_density
static_pressure_kpa
dynamic_pressure_kpa
mach
altitude_asl_m
radar_altitude_m
latitude_deg
longitude_deg
global_throttle
aero_force_raw_xyz
aero_torque_raw_xyz
drag_vector_raw_xyz
lift_vector_raw_xyz
surface_speed_ms
orbital_speed_ms
gee_force_raw
situation
mission_time_s
packed
surface_velocity_reference_xyz
aoa_raw
sideslip_raw
```

These values preserve the V3.1 native-KSP contract. `mass_tonnes` is tonnes and engine
`final_thrust_kn` / `max_thrust_kn` are kN, retaining the convenient
`kN / tonne = m/s²` relationship. The `_raw` aerodynamic fields remain best-effort
reflection probes and should not be used by new flight-critical code.

**Two names in this prefix do not mean what they say** (verified 2026-09-19 against the
decompiled KSP 1.12.5 `VesselPrecalculate.CalculatePhysicsStats` and three flights). The
names are kept for wire and log compatibility; read them as follows:

| Field | Actual frame and unit |
|---|---|
| `angular_velocity_world_xyz` | **Vessel BODY frame** (right, forward, bottom), rad/s. KSP's `Vessel.angularVelocity` is the mass-weighted mean of `Inverse(ReferenceTransform.rotation) * rb.angularVelocity`. On three flights the published quaternion's derivative matches it with a 0.2–0.5 % median residual in the body frame, against more than 100 % in the world frame. Rotate by `rotation_world_xyzw` to get Unity world. |
| `angular_acceleration_derived_xyz` | Tick difference of the above, so body frame too (rad/s²). Because ω×ω = 0 it equals the world angular acceleration expressed in the body frame. |
| `moi_native_xyz` | **Diagonal** of the inertia tensor about the CoM, body frame, in **tonne·m²** (built from `rb.mass`, in tonnes). kRPC's `Vessel.moment_of_inertia` is exactly this × 1000 (kg·m²); `Vessel.inertia_tensor` is the full tensor × 1000 in the same frame. |

Beware of the obvious cross-check: kRPC's `vessel.angular_velocity(vessel.reference_frame)`
is **always zero**, because it returns `frame.Rotation⁻¹·(ω_root − ω_frame)` and the vessel
frame rotates with the vessel. Use `vessel.angular_velocity(body.non_rotating_reference_frame)`
and bring it to the vessel frame with `vessel.rotation(body.non_rotating_reference_frame)`.

### Schema-2 extension: offsets 67–115 of the state block

All forces/torques in this block are canonical SI quantities. The body frame is the
vessel frame used elsewhere by the bridge: **X right, Y forward, Z bottom**.

| State offset(s) | Field | Unit / notes |
|---:|---|---|
| 67–69 | `engine_force_body` | N |
| 70–72 | `engine_force_world` | N |
| 73–75 | `engine_torque_body` | N·m about current CoM |
| 76–78 | `engine_torque_world` | N·m about current CoM |
| 79–81 | `aero_force_body` | N, official kRPC live `Flight.AerodynamicForce` |
| 82–84 | `aero_force_world` | N |
| 85–87 | `aero_torque_body` | N·m, official kRPC live `Flight.AerodynamicTorque` |
| 88–90 | `aero_torque_world` | N·m |
| 91–93 | `aero_lift_body` | N |
| 94–96 | `aero_drag_body` | N |
| 97–99 | `aero_side_force_body` | N, reconstructed exactly as total − lift − drag |
| 100 | `dynamic_pressure_pa` | Pa |
| 101 | `static_pressure_pa` | Pa |
| 102 | `atmosphere_density_kg_m3` | kg/m³ |
| 103 | `speed_of_sound_ms` | m/s |
| 104 | `true_air_speed_ms` | m/s |
| 105 | `aoa_deg` | degrees |
| 106 | `sideslip_deg` | degrees |
| 107–109 | `external_force_residual_world` | N |
| 110–112 | `external_force_residual_body` | N |
| 113–115 | `unexplained_non_aero_force_world` | N |

The realized engine wrench is computed from each live `ModuleEngines.finalThrust` and its
current `thrustTransforms`, distributing total engine thrust by the stock transform
multipliers. KSP thrust transforms point along the exhaust/nozzle direction; the realized
force exported here is the reaction force applied to the vessel, i.e. `-transform.forward`. The per-nozzle force and current CoM give
`r × F` for the realized engine torque. This uses the same live nozzle geometry exposed by
the actuator snapshot, including engines that have more than one thrust transform.

The translational residual is deliberately named **external force residual**, not
`aero_force`:

```text
F_external = m * (a_orbital_derived - g) - F_engine
```

It is valid only after two consecutive physics ticks provide the inertial velocity
derivative. It can contain aerodynamics, RCS/contact/joint forces, and measurement/frame
error. When official live aerodynamic force is also available the bridge additionally
publishes:

```text
F_unexplained_non_aero = F_external - F_aero_live
```

That last signal is a diagnostic for missing force providers or a frame/sign/model error;
it is **not** assumed to be zero in all KSP situations.

A torque residual is intentionally not published yet. With changing mass distribution a
naive `I*omega_dot + omega×I*omega` residual can be misleading unless `dI/dt` and the
other torque providers are accounted for.

### Capability bits

The legacy V3.1 bits 0–21 are unchanged. Schema 2 adds:

```text
22 realized_engine_wrench
23 krpc_live_aero_force
24 krpc_live_aero_torque
25 krpc_live_aero_components
26 krpc_aero_angles
27 krpc_aero_thermo
28 external_force_residual
29 unexplained_non_aero_force
30 realized_engine_force_on_vessel
```

A capability bit is the authority; a `NaN` is never silently converted to zero. In
particular, live aerodynamic torque may be unavailable with an aerodynamic overhaul that
does not expose the corresponding live quantity.

The engine rows are:

```text
flight_id, ordinal, ignited, requested_throttle, current_throttle,
final_thrust_kn, max_thrust_kn, thrust_percentage,
independent_throttle, independent_percentage,
finite_response, acceleration_speed, deceleration_speed,
requested_mass_flow, propellant_requirement_met, real_isp_s,
thrust_transform_count, leased, flameout, min_thrust_kn
```

The gimbal and thrust-transform row schemas are the same as protocol v2. This duplication
is intentional: PDG2 can consume state and actuator realization from **one physics-tick
frame**, instead of joining independently sampled RPCs later.

`dynamics_frames_v3()` returns a six-value history header:

```text
protocol, schema, frame_count, oldest_tick, newest_tick, dropped_before
```

followed by `frame_length, frame_payload` for each returned v3 frame. `dropped_before=1`
means the requested `since_tick` predates the oldest frame still in the ring.

`dynamics_status_v3()` returns:

```text
protocol, schema, latest_tick, history_count, history_capacity,
capability_mask, latest_applied_sequence, latest_applied_tick, actuator_result
```

`python/dynamics_v3.py` is the canonical dependency-free decoder for both RPCs. Keep BB,
coast and PDG2 behind that decoder instead of hard-coding offsets in multiple places.
It also decodes every transport below, and `canonical_rotation_state()` returns the body
angular rates and the inertia in kg·m² under names that say so.
