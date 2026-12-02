# `conn.stock`: stock utilities

**kRPC service:** `conn.stock` · **assembly:** `Plugins/KRPC.Bridge.Stock.dll` · **scenes:** flight

KSP's stock delta-v simulation and stage table, staging from the frame loop, the aerodynamic force without the launch clamps, the landing legs' deployment, and part-module fields and events.

## At a glance

| | |
|---|---|
| **What it does** | Small stock utilities that need no Core (the assembly loads alone). |
| **Procedures** | The member table below. |
| **Writes in game** | `stage_in_frame_v1`/`v2` (stage like the space bar), `module_trigger_event_v1` (clicks a part-menu button), `recalculate_*` and `unstick_*` (restart the delta-v simulation). Everything else reads. |
| **Layouts** | None declared: flat lists documented per member. |
| **Born closed** | Nothing to close: every write is one explicit call. |
| **Refusals** | `[NOT_FOUND]` for a persistentId the game does not have; `RuntimeError` for a missing field or event. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/stock` (`StockTests`: staging locks; `ModuleStatesTests`). |

```python
vessel = conn.space_center.active_vessel
stages = conn.stock.stages_v1(vessel)            # seven numbers per activation stage
```

A separate assembly (`Plugins/KRPC.Bridge.Stock.dll`, no dependency on Core, like Tower) for
KSP's stock utilities. Until refactor R3 it was `Plugins/KRPC.Bridge.StockDeltaV.dll` and the
service `conn.stock_delta_v`; the members kept their names and arguments.

It started with KSP's stock delta-v simulation, `VesselDeltaV`, which kRPC's
`Vessel.stages` reads every number from. kRPC refuses with *"Delta-v has not been
calculated for this vessel yet"* until it is ready; on 01/10/2026 two ascents out of
three never got it, from the pad to orbit.

It is now the home of small "stock" utilities that do not need the Core: the stage table read in the game (`stages_v1`), staging from the frame loop
(`stage_in_frame_v1`, `stage_in_frame_v2`) and the locks that hold it (`staging_locks_v1`), the aerodynamic force without the launch clamps (`aero_force_v1`) and
the deployment of the landing legs (`legs_deployment_v1`) and the fields and events of part modules (`module_states_v1` and its three siblings). Flight scene only.

| Member | Type | Notes |
|---|---|---|
| `state_v1(vessel)` | `list[float]` | 1 = true, 0 = false, NaN = unreadable: [0] has a `VesselDeltaV`, [1] `IsReady`, [2] `DoStockSimulation`, [3] `SimulationRunning`, [4] `UpdateFlightScene`, [5] `DeltaVGlobals.DoStockSimulations`, [6] `GameSettings.DELTAV_CALCULATIONS_ENABLED`, [7] operating stage count, [8] active vessel, [9] loaded, [10] packed, [11] `calcsDirty` (private), [12] a simulation coroutine is held (private), [13] `FlightGlobals.ready`. Read only. |
| `recalculate_v1(vessel)` | `bool` | Enables the simulation if the settings allow and it is off, then `SetCalcsDirty(true, true)`. False without a `VesselDeltaV`. |
| `unstick_v1(vessel)` | `bool` | Clears a simulation left marked as running (private `simulation` handle and `updateFlightScene`), then marks it dirty. Only for one that stays "running" and never becomes ready. |
| `aero_force_v1(vessel, body, position, velocity, rotation, reference_frame, without_clamps)` | `list[float]` | The force of `Flight.simulate_aerodynamic_force_at` (same arguments, same frame), without the parts carrying a `LaunchClamp` module when `without_clamps`: [Fx, Fy, Fz] in N, clamp parts left out, parts summed. With the clamps it must equal kRPC's; the ascent checks that before trusting the clamp-free drag (the clamps stay on the ground at lift-off: on 03/10/2026 the drag in flight was 13-35 % below the pad measurement). kRPC's own `StockAerodynamics.SimPartAeroForce` by reflection; FAR refused. Read only. |
| `stages_v1(vessel)` | `list[float]` | The stage table kRPC's `Vessel.stages` would give, read from the vessel at each call: seven numbers per activation stage, stages in increasing order, `[number, start mass (kg), end mass (kg), vacuum thrust (N), vacuum Isp (s), sea-level thrust (N), sea-level Isp (s)]`. Empty while the simulation is not ready. Why: kRPC's object store hands back an existing `Stage` equal to a new one (same vessel id and number), and that object keeps the Unity vessel it was built with; after a revert to launch that reloads the vessel with the same id (FMRS), kRPC's `stages` refuses with "Delta-v has not been calculated" for as long as the server runs (02/10/2026: 60 s of refusals while KSP said ready). Same stage numbers and fields as kRPC (`ActivationStageNumbers`, `GetStage`). Read only. |
| `stage_in_frame_v1()` | `int` | Activates the next stage of the active vessel at the next **frame** (`Update`, where the space bar does it), not in the physics loop where kRPC runs every call. Returns the count of such stagings done before this request: wait for `stages_activated_in_frame_v1()` to exceed it. Raises `RuntimeError` with no active vessel or when staging is locked. Why: a radial decoupler pushes the separated part with a coroutine that waits two frames; on 02/10/2026 the side boosters of a three-core launcher staged by kRPC left nose towards the core and hit it, staged with the space bar they left nose outwards. |
| `stages_activated_in_frame_v1()` | `int` | The count of stagings done by `stage_in_frame_v1()` since the flight scene started. |
| `stage_in_frame_v2()` | `int` | `stage_in_frame_v1()` that does not stop at the lock KSP sets while its window does not have the focus (`flightDriver_ApplicationFocus`, every control type: `FlightDriver.OnApplicationFocus`, KSP 1.12.5 decompiled). Any other lock holding the staging (the Alt+L stage lock, the pause, the hidden stage stack...) still raises `RuntimeError` "Staging is locked by: id=0xMASK, ...". Same return value, same frame-loop staging, counted by `stages_activated_in_frame_v1()`. Why: `StageManager.ActivateNextStage` checks no lock and kRPC's `Control.activate_next_stage` only the Alt+L lock, but V1 refused on the focus lock: on 16/10 and 20/10/2026 ascents launched from a window beside KSP never left the pad (30 refusals in 6.1 s) or kept their spent side boosters. |
| `staging_locks_v1()` | `list[str]` | The input locks holding the staging now, each as `"id=0xMASK"` (the ids of `InputLockManager.lockStack` whose mask includes `ControlTypes.STAGING`), the focus lock included; empty when nothing holds it. A client can say before a launch that the game window has lost the focus. Read only, never raises (`"(ExceptionType)"` when the stack cannot be read). |
| `legs_deployment_v1(vessel)` | `list[float]` | Six numbers per landing leg (a part whose `ModuleWheelBase` is of type LEG, kRPC's definition), in part order: `[animLength (s, clip at speed 1), extendDurationFactor, retractDurationFactor, position (0..1, now), deployedPosition, state]`, state 0 retracted, 1 deploying, 2 deployed, 3 retracting, 4 other (inoperable or unknown). A fixed leg (no `ModuleWheelDeployment`) gives `[0, 0, 0, 1, 1, 2]`. Empty list: no landing leg. A deployment from `position` lasts `animLength × |deployedPosition − position| / |extendDurationFactor|` seconds of game time (the animation runs on physics time). Why: the client asks for its legs at the start of the powered descent, at 45-160 kPa, and would rather ask as late as the deployment allows. Read only. |
| `module_states_v1(modules, with_values)` | `list[str]` | The events and the visible fields of ANY number of part modules in ONE call (`modules`: kRPC `SpaceCenter.Module` objects). What kRPC 0.6.0's `Module.events` and `Module.fields` gave, and what 0.7.0 (which removed them) gives only through `event_list` and `field_list` at one RPC for the list and one to three per member; the same answer on both, read from KSP's `PartModule`. One record per module, in the order of `modules`: `module name, nEvents, nEvents x event gui_name, nFields, nFields x (gui_name, value)`. Events: those that are **visible and active**, in the module's order. Fields: the **visible** ones, in the module's order, a repeated `gui_name` kept (0.6's dictionary raised on it; the client does). A count of `"-1"` stands for a section the game could not read and is followed by ONE string, the message (the other section is still given: a field whose value throws spoils the fields of that module only); a module whose object is gone gives an empty name and both sections `"-1"`. Without `with_values` no value is read and each is the empty string (enough to ask whether a module has a field of that name, and cheaper). Refused with `[MODULE_ACCESS]` when this kRPC's `Module` cannot be opened (neither its `InternalModule` property nor its `module` field): the client then goes back to the lists. Why: the autopilot's ship preparation (every module of every part, for the "Fuel Flow" field) went from under a second to 3 s on the heavy booster (a recorded flight) with the list path, and the opening of the grid fins reads and clicks a module several times a second. Read only. |
| `module_trigger_event_v1(module, gui_name)` | — | Clicks the **first** event of the module that is visible and active and has that `gui_name`: 0.6.0's `Module.trigger_event`. `RuntimeError` ("Sequence contains no matching element") when there is none. |
| `module_field_v1(module, gui_name)` | `str` | The value of the first **visible** field of the module with that `gui_name` (invariant culture): 0.6.0's `Module.get_field`. `RuntimeError` when there is none. Read only. |
| `module_field_by_id_v1(module, id)` | `str` | The value of the first visible field of the module whose identifier (`name`) is `id`, else of the first one of that identifier even if it is not shown (TweakScale's `currentScale`): 0.6.0's `Module.get_field_by_id`. `RuntimeError` when there is none. Read only. |
| `state_v2(persistent_id)`, `recalculate_v2(persistent_id)`, `unstick_v2(persistent_id)`, `stages_v2(persistent_id)`, `legs_deployment_v2(persistent_id)` | as V1 | Refactor R3 (state per vessel): the V1 procedure on the vessel named by its `persistentId` (decimal string), looked up in `FlightGlobals.Vessels` at each call instead of a kRPC `Vessel` object (which kRPC's object store can serve stale after a revert or an FMRS jump). Same answer, same refusals; `[NOT_FOUND]` when the game has no such vessel. |
| `aero_force_v2(persistent_id, body, position, velocity, rotation, reference_frame, without_clamps)` | `list[float]` | `aero_force_v1` on the vessel named by its `persistentId`, as above. |
| `ping()` | `str` | Returns `"pong"`. |

Nothing here touches the vessel or its flight except `stage_in_frame_v1()` and `stage_in_frame_v2()`, which stage like
the space bar, and `module_trigger_event_v1()`, which clicks a button of a part's menu; the rest reads KSP's own delta-v
bookkeeping, the legs or the part modules, or restarts the simulation.

**Part modules.** kRPC 0.7.0 retired the text members of `SpaceCenter.Module` (`fields`, `events`, `has_field`,
`get_field`, `get_field_by_id`, `trigger_event`, ...); the lists that remain (`field_list`, `event_list`) cost one RPC
for the list and one to three per member read. The four `module_*` procedures give 0.6.0's answers for any number of
modules in one call, from KSP's `PartModule`, with the rules of kRPC 0.6.0's `Module.cs` (decompiled): a field or an event
is *visible* when `guiActive` (`guiActiveEditor` in the editor); an event is listed and clicked only when it is also
`active`; the first match wins. They take the kRPC `Module` objects the client already holds, not an identifier: kRPC
keeps the `PartModule` private (`InternalModule`, by reflection here, in 0.6.0 and in 0.7.0 where it is resolved on the
part by name, occurrence and persistent id), and a persistent id plus an index would cost the client two RPCs per module
to rediscover. They compile against kRPC 0.6 and 0.7 from the same source (nothing here depends on `KRPC_07`). A
byproduct: kRPC 0.7's `PartField` and `PartEvent` find themselves again by NAME at every read (decompiled), so through
the lists two entries of the same identifier would both read as the first one; here every entry is its own.
