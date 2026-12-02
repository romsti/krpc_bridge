# `conn.tower`: catch tower ground tests

**kRPC service:** `conn.tower` · **assembly:** `TowerCatch/Plugins/KRPC.Bridge.Tower.dll` · **scenes:** flight

Ground-test tools for the catch tower, shipped with the optional `TowerCatch` package: place and hold a vessel, the ground anchor, hinge and joint probes, the exhaust damage switch, the hinge lock at rest.

## At a glance

| | |
|---|---|
| **What it does** | Test tools, not a flight feature: `place_v1` teleports a vessel. |
| **Procedures** | The member table below. |
| **Writes in game** | `place_v1`/`v2` (teleport and hold), `release_v1`, `exhaust_damage_v1`/`v2`, `hinge_lock_at_rest_v1` (locks a hinge), `hinge_lock_cancel_v1`. The others read. |
| **Layouts** | `hinge_lock_at_rest_v1` (declared when the Core is present). |
| **Born closed** | The hinge watcher exists only after `hinge_lock_at_rest_v1` and ends at its time limit. |
| **Refusals** | `[NOT_FOUND]` (no such vessel, a part without a hinge module), `[NOT_LOADED]`. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/tower` (`TowerTests`: the hinge lock at rest); the maintainer's replay harness (not shipped; the pure half, the `hinge_lock_at_rest_v1` status decoded with the published layouts). |

```python
if hasattr(conn, "tower"):                    # absent without the TowerCatch package
    print(conn.tower.holding)
```

Ground-test tools for the booster catch tower (Terminal Guidance). A separate assembly
(`KRPC.Bridge.Tower.dll`) with no compile reference to the Core, like `conn.stock`: if it
fails to load, KSP skips it and every other `conn.*` service is untouched. **It is part of the
optional `TowerCatch` package** (`GameData/TowerCatch/Plugins/`), not of `KRPC.Bridge`: without that
package `conn.tower` and `conn.tower_site` do not exist (`hasattr(conn, "tower")` is `False`). It
declares a `KSPAssemblyDependency` on the Core, so KSP loads it after it. Flight scene only.
**A test tool, not a flight feature**: `place_v1` teleports a vessel.

| Member | Returns | Notes |
|---|---|---|
| `ping()` | `str` | Returns `"pong"`. |
| `place_v1(vessel, position, rotation, reference_frame, hold_seconds)` | `bool` | Teleports a loaded, unpacked vessel so that its ROOT part has the pose `position` [x, y, z] and `rotation` (quaternion [x, y, z, w]) in `reference_frame`, then holds it there, velocity and spin zero, until `release_v1()` or for `hold_seconds` of game time (clamped to 0.1–120 s). Every rigid body, robotic parts' moving bodies included, moves by the same rigid transform, so the vessel keeps its shape. The pose is kept relative to the body and re-applied every physics tick: use a body frame. Raises on a missing vessel or frame, on a malformed position or rotation, and on a vessel that is not loaded or is packed. True when the vessel is held. |
| `release_v1()` | — | Stops the hold: physics takes over. |
| `holding` | `bool` | Property. Whether a vessel is held by `place_v1`. The hold also ends by itself when its time runs out or the vessel dies or unloads. |
| `is_anchored(vessel)` | `bool` | Whether this catch tower (root part `TG.TowerBase`) is anchored to the ground right now (see below). False while it is packed or not landed, and before its first unpacked tick. |
| `hinge_drive_v1(part)` | `list[float]` | Read only. What the joint of a robotic hinge (`ModuleRoboticServoHinge`, e.g. `TG.TowerHinge`) really has, rather than the module's fields: [0] positionSpring, [1] positionDamper, [2] maximumForce of the joint's angular X drive; [3] motorOutput, [4] servoMotorLimit (%), [5] servoMotorSize (%), [6] hingeDamping (%), [7] driveTargetAngle, [8] targetAngle, [9] traverseVelocity (deg/s); [10] low and [11] high angular X limit of the joint (deg); [12] has enough resources, [13] motor engaged, [14] locked (1 or 0); [15] currentAngle (deg). NaN where a value cannot be read. Raises when the part has no hinge module. **[15] is the module's `currentAngle` FIELD, which `ModuleRoboticServoHinge` writes only in `UpdatePAWUI`, i.e. while the part action window is open (decompiled): stale otherwise.** The angle of the hinge is kRPC's `RoboticHinge.current_angle` (`modelInitialAngle + currentTransformAngle()`), or `angle_deg` of `hinge_lock_status_v1`. |
| `exhaust_damage_v1(vessel, enabled)` | `int` | Turns the exhaust damage of every engine module of the vessel on or off, and returns how many modules changed. `ModuleEngines.EngineExhaustDamage` raycasts along each nozzle up to `exhaustDamageMaxRange` (10 m by default) and adds the WHOLE thrust of that nozzle as a force on any part it hits: a booster hovering over the tower arms pushes them with ~110 kN per engine at idle, against hinge motors that hold 12 kN·m. Not persistent: the next load of the vessel has the engines' own setting back. |
| `joints_v1(part)` | `list[str]` | Read only. Every physics joint touching a loaded, unpacked part — those on its own game object and those of other parts whose connected body is this part — one string per joint: `owner\|connected\|type\|role\|xMotion,yMotion,zMotion\|angX,angY,angZ\|breakForce\|breakTorque`. A part is named `partName#flightID`, a body without a part `go:<name>`, no body at all `world`; role is `attach` (the part's own attach joint), `servo` (a robotic part's servo joint) or `other`; the motions are `-` for a joint that is not a `ConfigurableJoint`. |
| `hinge_lock_at_rest_v1(part, max_rate_deg_s, timeout_s)` | `list[float]` | Locks a robotic hinge (`ModuleRoboticServoHinge`) AT REST: a watcher reads its angle every physics step and, at the first step whose INSTANTANEOUS rate is at or under `max_rate_deg_s`, locks it, bypassing `IsMoving` (see below). Gives up after `timeout_s` seconds of game time. A hinge locked already is not touched (state 3). Arming the same part again replaces its watcher (the old one ends cancelled). Returns the status (layout `hinge_lock_at_rest_v1`, below). Both numbers come from the client, finite and > 0 (`ValueError` otherwise); no default, no clamp. Raises `[NOT_FOUND]` on a part without a hinge module (or a KSP without the members the lock needs) and `[NOT_LOADED]` when the part's vessel is not loaded or is packed. A hinge at rest when armed locks on the second physics step: arm only when the lock is wanted now. |
| `hinge_lock_status_v1(part)` | `list[float]` | Read only. The status of the watcher of this part (layout `hinge_lock_at_rest_v1`); state 0 and NaN fields when there is none in this scene. Raises `[NOT_FOUND]` on a part without a hinge module. |
| `hinge_lock_cancel_v1(part)` | `list[float]` | Cancels the watcher of this part if it is armed (state 5) and returns its status. A hinge it already locked stays locked. |
| `place_v2(persistent_id, position, rotation, reference_frame, hold_seconds)` | `bool` | `place_v1` of the vessel of that persistentId (decimal string, first field of `conn.ident.vessel_ids`). Refactor R3. |
| `is_anchored_v2(persistent_id)` | `bool` | `is_anchored` of the vessel of that persistentId. Refactor R3. |
| `exhaust_damage_v2(persistent_id, enabled)` | `int` | `exhaust_damage_v1` of the vessel of that persistentId. Refactor R3. |

**By persistentId (refactor R3, 2.7).** The `_v2` vessel procedures answer exactly as the
procedure they call, for the vessel of that persistentId whichever vessel is active: a process
without a kRPC handle of the vessel (an observer, a tool) names it the way every other bridge
service does. The lookup is the `conn.stock` one (no Core here), over `FlightGlobals.Vessels`:
`ArgumentException` on a persistentId that is not a decimal uint, `[NOT_FOUND]` when the game
has no such vessel; then the `_v1` checks (loaded, unpacked) apply. The part procedures keep
their part handle, which already names one part of one vessel.

**Hinge lock at rest.** KSP refuses to lock a hinge that moves: `BaseServo.EngageServoLock`
does nothing when `IsMoving()`, and `ModuleRoboticServoHinge.IsMoving` compares to 0.049 deg/s a
MOVING AVERAGE of the absolute rate over the last 20 physics steps
(`BaseServo.CalculateAverageRateOfMovement`; all decompiled from KSP 1.12.5). A catch tower arm
that vibrated on the spot (a recorded flight: ±0.08–0.17° at the hinge, period
1.15–1.2 s, undamped) kept that average near 0.3 deg/s even at its turning points: the lock was
refused for 18 s and the capture with it. The instantaneous rate goes through zero twice a
period. The watcher, stepped from `TowerAddon.FixedUpdate`, takes the hinge's angle as kRPC's
`current_angle` does (`modelInitialAngle + currentTransformAngle()`), its rate between two
DIFFERENT physics steps (`Time.fixedTime`; the first step after arming only records), and on the
first step at or under the threshold runs exactly the two instructions of `EngageServoLock` that
follow its test: `Fields["servoIsLocked"].SetValue(true, module)` (which fires `OnValueModified`,
to which the module subscribed `ModifyLocked`, as in the stock path) then `ModifyLocked(null)`
(protected, by reflection): lock angle recorded, attach nodes updated, `CycleAllAutoStrut`,
`onRoboticPartLockChanged`. Order of the tests on each step: a hinge locked by someone else ends
the watcher (state 3); a slow step locks, even past the time limit; then the time limit. The
watcher ends lost (state 6) when its vessel unloads, packs or dies, and every watcher is
forgotten at the end of the flight scene. Log lines `[KRPC.Bridge.Tower] hinge lock at rest ...`
say every arming, lock (angle, rate, KSP's average), expiry and loss.

| Index | Field | Unit | Meaning |
|---|---|---|---|
| 0 | `protocol` | | 1 |
| 1 | `state` | | 0 none (never armed in this scene), 1 armed, 2 locked by the watcher, 3 already locked (when armed, or by someone else while armed: nothing done), 4 expired, 5 cancelled (by the client or a new arming), 6 lost (vessel unloaded, packed or destroyed, part or module gone), 7 failed (the lock was applied and the hinge did not say locked) |
| 2 | `elapsed_s` | s | game time since arming, frozen at the end |
| 3 | `lock_angle_deg` | deg | the angle of the step it locked at (NaN otherwise) |
| 4 | `lock_rate_deg_s` | deg/s | the instantaneous rate of that step (NaN otherwise) |
| 5 | `max_rate_deg_s` | deg/s | as armed |
| 6 | `timeout_s` | s | as armed |
| 7 | `steps` | | physics steps watched |
| 8 | `min_rate_deg_s` | deg/s | the slowest instantaneous rate seen (NaN before two steps) |
| 9 | `ksp_average_rate_deg_s` | deg/s | `BaseServo.transformRateOfMotion` now, the average `IsMoving` compares to 0.049 |
| 10 | `locked` | | the hinge's `servoIsLocked` now (1 or 0; NaN when its vessel is not loaded) |
| 11 | `angle_deg` | deg | the hinge's angle now (the last one watched when its vessel is not loaded) |
| 12 | `turning_points` | | reversals of direction seen |

The layout is versioned by `HingeRestWatch.Protocol` and `Schema` (1, 1) and declared at load
into the Core's layout registry by reflection (`conn.bridge.layout_v1("hinge_lock_at_rest_v1")`,
kind `status`, one section `status`), since this DLL has no Core reference; without a Core, or
with one older than R1, it is not declared and one log line says so. Its row in
`BridgeManifest.Known` (refactor R3) puts it in `manifest_v1`, read from the constants of the
loaded Tower DLL like every other row. Pure tests:
`build/tests/tower` (the sinusoid and the arm's own trace of 132656: locked at the first turning
point, where IsMoving's average says 0.3 deg/s; the time limit, the order of the tests, the
descriptor against the real `LayoutRegistry`).

**Anchoring, with no call needed.** Every loaded, unpacked, landed (or pre-launch) vessel whose
root part is `TG.TowerBase` gets one unbreakable `FixedJoint` from its root rigid body to the
world, on its FIRST unpacked physics tick. It is released when the tower packs, is no longer
landed, unloads, or at the end of the scene. Why: stock launch clamps hold a tall vessel on
soft joints, and Kerbal Joint Reinforcement skips its ground joints when the vessel unpacks far
from the floating origin; the tower rocked by 1–4.5° (29/09/2026). A world joint keeps its
world anchor, so every anchor is destroyed in the floating-origin shift event itself and made
again on the next tick. The tower is never straightened: it keeps the pose it was saved in, and
its tilt against the local vertical is logged at every anchoring
(`[KRPC.Bridge.Tower] anchored <name> to the ground, tilt <deg> deg`). A tower saved tilted is
re-posed by the client.
