# ContactV1: contact by leg

**kRPC service:** `conn.telemetry` · **assembly:** `Plugins/KRPC.Bridge.Telemetry.dll` · **scenes:** flight

When a vessel touched the ground, to the physics step, per leg: latched by a watcher that runs at every step.

## At a glance

| | |
|---|---|
| **What it does** | The master tick of the first contact of each leg and of the vessel, of every leg down, of `Landed` and of the LANDED situation, with events on the V2 bus. |
| **Procedures** | The [table](#procedures) below: `contact_v1(persistent_id)`. |
| **Writes in game** | Nothing. |
| **Layouts** | `contact_v1`. |
| **Born closed** | Nothing to close: the active vessel is always watched; another loaded vessel from the first call that names it, for 3000 master ticks. |
| **Refusals** | A vessel not loaded answers `found` 0 and no row. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/contact` (`ContactTests`: touchdown, every leg, bounce, collision, rescan); the maintainer's replay harness (not shipped). |

```python
values = conn.telemetry.contact_v1("")          # decode with conn.bridge.layout_v1("contact_v1")
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `contact_v1(persistent_id)` | `list[float]` | The contact of a vessel with the ground by leg and by part, and the master tick of each first contact (refactor lot 3), [below](#contact-by-leg-contact_v1-refactor-lot-3). `""`: the active vessel. Read-only. |

## Contact by leg (`contact_v1`, refactor lot 3)

`Landed` says THAT a vessel touched, at a rendered frame, after the fact. `contact_v1` says WHEN,
to the physics step, per leg: the master tick of the first contact of each leg and of the vessel,
of every leg on the ground, of `Vessel.Landed` and of the LANDED situation, latched by a watcher
that runs at **every physics step** inside the actuator pump, right after the V3 capture. A
client that reads at its own rate (50 Hz at best, with holes) still learns the exact step: the
ticks are the `master_tick` of the V3 frames, so the two join on it.

**Which vessels.** The active vessel at every step. Another loaded vessel from the first
`contact_v1` that names it, and for 3000 master ticks (60 s at 50 Hz) after each one: a double
flight reads its non-active booster from the start. At most 8 vessels; nothing survives the
flight scene. A packed vessel is not stepped (its latches wait). A vessel that is not loaded
answers `found` 0 and no row: this procedure never throws for that (a malformed id is a
`ValueError`).

**Definitions.** The vessel is **in contact** when a wheel is grounded (`WheelState.grounded`,
the wheel collider's ground hit) or a part has `Part.GroundContact` or `PermanentGroundContact`
(the flags `Vessel.checkLanded` reads). A collision with another vessel alone (a tower's arms,
debris) is not a contact: it has its own latch, `collision_tick`. An **episode** starts at a step
in contact after a step without: the per-leg first ticks and `all_legs_tick` belong to the current
episode and restart at the next one (a bounce); `first_episode_tick` keeps the very first. Every
other `*_tick` is the LAST rising edge seen. `-1`: none seen by this watch (a watch started on the
pad sees no rising edge until it has flown).

**Timing.** Unity orders the pump and the wheels' own `FixedUpdate` freely: a wheel grounded by
the physics of step N is seen at step N or N+1; `Part.GroundContact` set by a collision callback
after the physics of step N is seen at N+1. One step of jitter, the same for every leg.
`Vessel.Landed` is set inside the wheels' `FixedUpdate` (`ModuleWheelBase.LandingDetectionUpdate`
→ `Vessel.checkLanded`); the **situation** changes in `Vessel.LateUpdate` (once per rendered
frame), and that is what kRPC's `vessel.situation` reports.

Layout `contact_v1` (protocol 1, schema 1; `conn.bridge.layout_v1("contact_v1")`): a header of
45 doubles, then `wheel_count` rows of `wheel_stride` doubles, one per wheel module
(`ModuleWheelBase`: legs and wheels), in part order. Live fields are read when the call runs;
latched fields come from the watcher's last step (`last_step_tick`).

| Header field | Meaning |
|---|---|
| `protocol`, `schema`, `persistent_id`, `found` | 1, 1, the vessel, 1 when it is loaded. |
| `tick`, `ut` | Master tick and UT of the call. |
| `watched`, `watch_start_tick`, `last_step_tick` | 1 once the watcher has stepped it; its first and last step. |
| `started_in_contact`, `contact_now` | The contact at the watch's first step and at its last (NaN before the first). |
| `landed`, `splashed`, `situation` | `Vessel.Landed`, `Splashed`, the situation code (`Vessel.Situations` flags: 1 LANDED, 2 SPLASHED, 4 PRELAUNCH, 8 FLYING...), now. |
| `parts_ground_contact`, `parts_permanent_contact`, `parts_colliding` | Parts with `GroundContact` or `PermanentGroundContact`, with `PermanentGroundContact`, with a current collision, now. |
| `wheels_grounded`, `legs`, `legs_deployed` | Now. A leg is a `ModuleWheelBase` of type `LEG`; deployed when `ModuleWheelDeployment.position` is within 0.01 of `deployedPosition` (KSP's own test), or when it has no deployment. |
| `episodes`, `first_episode_tick` | Rising edges of the contact seen, and the first. |
| `airborne_since_tick`, `lost_tick` | The last time the vessel left the ground (or the watch start when it began airborne), and the last falling edge. |
| `first_contact_tick`, `first_contact_ut` | The current episode's first contact. |
| `first_contact_source` | Bits (`bits_v1("contact_v1.sources")`): 1 a wheel grounded, 2 a part without a wheel in ground contact (the body), 4 a wheel part's own `GroundContact` flag. |
| `first_contact_part_pid` | The part that touched first (a wheel's part when a wheel did). |
| `first_contact_vertical_speed_ms`, `first_contact_horizontal_speed_ms`, `first_contact_tilt_rad` | `Vessel.verticalSpeed` (up +), `horizontalSrfSpeed`, and the angle between the nose and the local vertical, at that step. |
| `all_legs_tick` | Every deployed leg grounded, in the current episode. |
| `landed_tick`, `situation_landed_tick`, `collision_tick` | Last rising edge of `Vessel.Landed`, of the situation LANDED or SPLASHED, of any part colliding. |
| `height_from_terrain_m`, `terrain_normal_body_x/y/z`, `terrain_tilt_rad` | KSP's own per-step raycast (`Vessel.UpdatePosVel` → `GetHeightFromTerrain`): from the vessel transform down to layer 15 (Local Scenery) only, `-1` without a hit — over a barge (parts, layer 0) it is the sea floor or nothing; the normal in the body frame and its angle to the local vertical (NaN without a hit). |
| `tilt_rad`, `vertical_speed_ms`, `horizontal_speed_ms` | Now. |
| `wheel_count`, `wheel_stride` | The rows that follow (stride 25). |

| Wheel row field | Meaning |
|---|---|
| `part_persistent_id`, `part_flight_id`, `module_ordinal` | The wheel's part and its rank among the part's wheel modules. |
| `wheel_type` | 0 FREE, 1 MOTORIZED, 2 LEG. |
| `deploy_position`, `deployed_position`, `deployed` | `ModuleWheelDeployment.position`, `deployedPosition` (NaN without a deployment module), and the verdict. |
| `grounded`, `module_grounded`, `part_ground_contact` | `WheelState.grounded` (NaN before the controller is initialised), `ModuleWheelBase.isGrounded` (what its last `FixedUpdate` copied), `Part.GroundContact`. |
| `downforce_n`, `suspension_force_n` | `WheelState.downforce` (the suspension force plus extra, times the cosine of the contact angle, floored at the module's minimum) and `hit.force` (the suspension force alone), KSP's kN × 1000. On level ground at rest, the legs' `suspension_force_n` should add up to the weight. |
| `suspension_compression`, `contact_depth_m`, `compression_rate_ms` | `contactDepth / suspension travel` (a fraction), `contactDepth`, and `WheelState.contactSpeed` = d`contactDepth`/dt: the rate of compression, NOT the touchdown speed (use the vessel's vertical speed for that). |
| `normalized_load` | `WheelState.normalizedLoad`. |
| `hit_normal_body_x/y/z`, `hit_layer` | The ground hit's normal in the body frame and its collider's layer (15 terrain, 0 a part: a barge, a tower), NaN and -1 when not grounded. |
| `first_grounded_tick`, `first_grounded_ut`, `first_grounded_compression_rate_ms` | The wheel's first ground in the current episode. |
| `grounded_transitions`, `last_change_tick` | Edges of `grounded` since the watch started, and the last one. |

The transitions are also published on the event bus V2 (`contact.first`, `contact.leg`,
`contact.all_legs`, `contact.landed`, `contact.situation_landed`, `contact.collision`,
`contact.lost`): a client that polls `poll_events_v2` once per tick learns them without calling
`contact_v1` every tick.

**Cost.** Per watched vessel and physics step: one pass over its parts (three flags and a
collision count each) and over its wheels, no allocation (the wheel list is rescanned into
preallocated lists when the vessel object or its part count changes, and every 250 steps). The
call itself builds one list of 45 + 25 per wheel doubles.

```python
c = conn.telemetry.contact_v1(pid)
names = [row.split("\t")[2] for row in conn.bridge.layout_v1("contact_v1")
         if row.startswith("header\t")]
head = dict(zip(names, c[:45]))
if head["first_contact_tick"] >= 0:
    print("first contact at tick", int(head["first_contact_tick"]))
```
