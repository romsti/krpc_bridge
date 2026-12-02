# `conn.control`: leases and the atomic protocol v2

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

What flies. This page holds the actuator leases and the atomic protocol v2; the other members of `conn.control` have a page of their own (table below).

## At a glance

| | |
|---|---|
| **What it does** | Per-engine independent throttle and per-gimbal leases that restore themselves, and the v2 protocol: one coherent snapshot, one exclusive owner, one validated frame applied in one `FixedUpdate`. |
| **Procedures** | The member table below. |
| **Writes in game** | Yes: `lease_*`, `apply_control_frame` (engines' independent throttle, gimbal targets); `release_*` restore. `control_snapshot_v2`, `control_status_v2`, `protocol_version` read. |
| **Layouts** | `control_snapshot_v2`, `control_v2`. |
| **Born closed** | A lease or a frame expires by itself (0.05-1 s, 0.1-5 s for the v2 owner) and restores the fields it saved; nothing stays written without a client renewing it. |
| **Refusals** | `[TOKEN_EXPIRED]`, `[TOKEN_INVALID]`, `[BUSY]` (another owner), `[NOT_LOADED]`, `[NOT_FOUND]`, `[TRANSIENT]`; result codes of `control_status_v2` below. |
| **Python** | No dedicated client in this repository; the autopilot's `bridge_client` drives it. |
| **Tests** | the maintainer's replay harness (not shipped): leases, acquire, frames, old sequences, release, status; `build/tests/core` (the lease arithmetic). |

```python
token = conn.control.acquire_control("me", 1.0)
part = conn.space_center.active_vessel.parts.engines[0].part
fid = float(conn.ident.part_flight_id(part))
tick = conn.control.apply_control_frame(token, 1, 0, 0, 1.0, [fid, 0, 50.0], [])  # its engine 0 at 50 %
status = conn.control.control_status_v2()     # layout control_v2: decode by name, never by length
conn.control.release_control(token)
```

**The other members of `conn.control`**, by service page:

| Service | Page | Members |
|---|---|---|
| AttitudeV1, the physics-rate attitude loop | [attitude_v1.md](attitude_v1.md) | `attitude_*` (arming, references, options, frames, throttle, ring, allocation, effectors) |
| Lateral force (translation) | [translation.md](translation.md) | `attitude_translation_*` |
| SurfaceModelV1, the control surfaces | [surface_model_v1.md](surface_model_v1.md) | `attitude_surfaces_*`, `surface_model_v1`, `surface_kappa_v1` |
| Gimbal authority per kN | [gimbal_authority_v1.md](gimbal_authority_v1.md) | `gimbal_authority_v1` |
| Mount check of the control surfaces | [mount_check_v1.md](mount_check_v1.md) | `mount_check_v1` |
| Control authority per axis and sense | [authority_v1.md](authority_v1.md) | `authority_v1` |
| Mass properties | [mass_properties_v1.md](mass_properties_v1.md) | `mass_properties_v1` |
| PlacementV1 | [placement_v1.md](placement_v1.md) | `placement_*_v1` |
| NodeGuardV1 | [node_guard_v1.md](node_guard_v1.md) | `*_node_guard_v1` |

## Leases and the v2 protocol

What flies (refactor R3, `KRPC.Bridge.Control.dll`): stock KSP actuator authority used by the
GNC, the atomic protocol v2, and the AttitudeV1 loop. Commands use short leases: if the Python
client stops renewing, the plugin restores the engine's previous fields within at most one
second. Until R3 these members were on `conn.actuators`, with the same names and arguments;
the observing half moved to [`conn.telemetry`](telemetry.md) (see
[Service names](conventions.md#service-names-refactor-r3)).

| Member | Returns | Meaning |
|---|---|---|
| `available` | `bool` | Always `True` when the service loaded. |
| `ping()` | `str` | Returns `"pong"`. |
| `lease_independent_throttle(flight_id, engine_ordinal, percentage, lease_seconds=0.25)` | `bool` | Gives one engine an absolute independent throttle for 0.05–1 s. Renew to continue. |
| `release_independent_throttle(flight_id, engine_ordinal)` | `bool` | Restores the fields saved when that engine's first lease began. |
| `lease_gimbal(flight_id, gimbal_ordinal, x_degrees, y_degrees, lease_seconds=0.25)` | `bool` | Directly commands one gimbal's local X/Y target for 0.05–1 s. Refuses a locked gimbal, clamps each direction to its installed KSP limits and preserves the configured response speed. Renew to continue. |
| `release_gimbal(flight_id, gimbal_ordinal)` | `bool` | Restores the rotations and active state saved when that gimbal's first lease began. |
| `release_all()` | `int` | Restores every active throttle and gimbal lease and returns the number restored. |
| `protocol_version` | `int` | `2` for the atomic snapshot/control-frame protocol below. |
| `control_snapshot_v2()` | `list[float]` | One coherent, timestamped snapshot containing all engines, gimbals and individual thrust transforms. |
| `acquire_control(owner, lease_seconds=1)` | `str` | Acquires exclusive v2 engine/gimbal authority for 0.1–5 s and returns an opaque token. Existing legacy leases are restored during this explicit handover. |
| `renew_control(token, lease_seconds=1)` | `bool` | Renews exclusive authority. It does not extend an actuator command: frames still need to be refreshed. |
| `apply_control_frame(token, sequence, apply_tick, valid_until_tick, lease_seconds, engine_commands, gimbal_commands)` | `int` | Validates a complete frame and queues it for one `FixedUpdate`; returns its scheduled tick. |
| `control_status_v2()` | `list[float]` | Ownership, queue, acknowledgement and result state described below. |
| `release_control(token)` | `int` | Cancels the pending frame, restores all v2 actuator leases and releases authority. |
| `acquire_control_for_v1(owner, lease_seconds, persistent_id)` | `str` | Refactor R3 (state per vessel): `acquire_control` for the vessel the client names; refused with `[NOT_LOADED]` unless `persistent_id` (decimal string) is the loaded active vessel, the only one the v2 protocol drives. |

`thrust_limit` and independent throttle are different controls. The former is a ceiling
already exposed by stock kRPC's `Engine.thrust_limit`; the latter makes one engine stop
following the vessel's main throttle. S7 uses the second mechanism for differential
thrust.

`lease_gimbal()` does not merely write `ModuleGimbal.actuationLocal`: KSP would overwrite
that field and the nozzle transforms in `ModuleGimbal.FixedUpdate`. The lease temporarily
disables that stock calculation, applies the same installed-KSP transform formula with an
absolute X/Y command, advances toward it with the installed response-speed rule, and
reapplies it each physics tick. Expiry, explicit release, scene change and add-on
destruction all restore the captured actuation, rotations and stock active state.
This is actuator authority only; it is not evidence that a guidance law improves flight.

## Atomic protocol v2

`control_snapshot_v2()` has a 14-double header:

| Offset | Meaning |
|---:|---|
| 0–7 | protocol version, physics tick, UT, fixed delta time, vessel persistent id, topology generation, last applied sequence, last result code |
| 8–9 | engine row count and stride (`18`) |
| 10–11 | gimbal row count and stride (`19`) |
| 12–13 | thrust-transform row count and stride (`10`) |

The three row sections immediately follow the header, in that order.

An engine row is: `flight_id, ordinal, ignited, requested_throttle,
current_throttle, final_thrust, max_thrust, thrust_percentage,
independent_throttle, independent_percentage, finite_response,
acceleration_speed, deceleration_speed, requested_mass_flow,
propellant_requirement_met, real_isp, thrust_transform_count, leased`.

A gimbal row is: `flight_id, ordinal, locked, stock_active, limiter, range,
range_x_negative, range_x_positive, range_y_negative, range_y_positive,
finite_response, response_speed, actual_x, actual_y, actual_z,
transform_count, leased, target_x, target_y`.

A thrust-transform row preserves the geometry that an engine-level average loses:
`flight_id, engine_ordinal, transform_index, multiplier, lever_x, lever_y,
lever_z, direction_x, direction_y, direction_z`. Lever and direction use the vessel
frame (right, forward, bottom); the lever is measured from the current centre of mass.
Unavailable transform geometry is represented by six `NaN` values, never plausible zeros.

`apply_control_frame()` accepts engine rows of `flight_id, ordinal, percentage` and
gimbal rows of `flight_id, ordinal, x_degrees, y_degrees`. All identifiers must be exact
integers carried as doubles and no actuator may appear twice. `sequence` is strictly
increasing for one authority token. Use `apply_tick=0` for the next observed physics tick
and `valid_until_tick=0` for the same tick; explicitly scheduled frames are bounded to 250
ticks ahead. The method only queues after every row has resolved and validated. The add-on
then applies the whole frame from one `FixedUpdate` callback.

`control_status_v2()` returns 12 doubles (layout `control_v2`, schema 2): `protocol, tick,
topology_generation, owner_active, owner_ttl_seconds, pending_sequence, pending_tick,
last_accepted_sequence, last_applied_sequence, result, last_applied_tick,
vessel_persistent_id`. The last one (refactor R3, appended) is the persistentId of the vessel
the v2 authority drives, NaN without an owner; a client reads the first eleven by position or
every field by name (`layout_v1("control_v2")`), never the length.

Result codes are `0` none, `1` queued, `2` applied, `-1` frame expired, `-2` authority
lost/expired, `-3` topology or active vessel changed, `-4` unexpected application failure,
`-5` a queued frame was superseded, and `-6` the queued frame was dropped by a cut of NodeGuardV1 (never
without an armed contract). A topology change invalidates the token rather
than applying commands addressed to stale part/module ordinals. While v2 authority is
active, legacy per-actuator lease procedures reject commands so two control paths cannot
silently fight.

The part id is returned as a double in the flat samples because all KSP `uint` flight ids
are exactly representable by a double. Pass it back as a decimal string to command or
release a lease.
