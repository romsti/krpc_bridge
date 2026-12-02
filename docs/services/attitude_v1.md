# AttitudeV1: the physics-rate attitude loop

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

An attitude law (INDI, weighted least squares) that runs at every physics step inside KSP, in shadow or writing the channels it is given, for up to two loaded vessels.

## At a glance

| | |
|---|---|
| **What it does** | Measures the realized torque and the actuator columns at every step, runs the law of `AttitudeMath.cs` toward the client's reference, and either publishes what it would command (shadow) or writes `ctrlState` and the gimbals on the axes the client armed. Options add a main-throttle order, a pointed roll, a reference ring, an engine-by-engine allocation, the RCS as KSP fires it. |
| **Procedures** | The [table](#procedures) below; arming `attitude_arm_v1`/`v2`, one reference per tick `attitude_reference_v1`/`v2`/`v3`, `attitude_renew_v1`, `attitude_release_v1`. |
| **Writes in game** | Only armed (`mode=1`) and only on the channels of `axes_mask` and of the reference's `write_mask`: `ctrlState` roll, pitch/yaw, the gimbals; options 512 (main throttle) and 8192 (engine allocation) write what they name. Shadow (`mode=0`), the status, the frames and the probe read. |
| **Layouts** | `attitude_v1` (frames), `attitude_status_v1`, `inactive_status_v1`, `attitude_options_v1`, `attitude_capabilities_v1`, `attitude_gimbal_pivots_v1`, `attitude_effectors_v1`, `attitude_effectors_config_v1`, `attitude_throttle_v1`, `attitude_reference_ring_v1`, `attitude_allocation`, `attitude_allocation_v1`, `attitude_allocation_frames_v1`, `attitude_order_probe_v1`. |
| **Born closed** | Nothing runs before an arming; `mode=0` writes nothing; every option bit, the pivots (`attitude_gimbal_pivots_v1`), the effector registry and the non-active authority (`attitude_arm_v2`) are 0 at every arming, and 0 is the behaviour without them, bit for bit. |
| **Refusals** | `[UNSUPPORTED_MODE]` (a mode, option or bit this build lacks), `[TOKEN_EXPIRED]`, `[TOKEN_INVALID]`, `[BUSY]` (vessel limit, another owner), `[NOT_FOUND]`; frame motif bits say why a step did not write. |
| **Python** | No dedicated client in this repository; the law's Python mirror and the client live in the autopilot. |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): the law against a brute-force QP and its golden vectors (`build/tests/golden/attitude_v1_golden*.json`), `ReflectionTests`, `InactiveVesselTests`, `PivotTests`, `FamilyEvidenceTests`, `EffectorTests`, `MainThrottleTests`, `RollTargetTests`, `ReferenceRingTests`, `EngineAllocationTests`, `EngineAllocationWriteTests`, `RcsCombinedTests`, `RcsInFlightTests`, `GimbalTrimTests`, `OpposedHeldTests`, `CoastWriteTests`, `BoostbackWriteTests`, `ContactHoldTests`, `ProvenRowsTests`; the maintainer's replay harness (not shipped) (arming, references, options, pivots, effectors, throttle, ring, probe). |

```python
def names(conn, layout):
    """The field names of a layout whose sections are all read once, in order (conn.bridge.layout_v1)."""
    return [r.split("\t")[2] for r in conn.bridge.layout_v1(layout)[1:] if not r.startswith("#section")]

pid = conn.ident.vessel_ids(conn.space_center.active_vessel).split("\t")[0]
token = conn.control.attitude_arm_v1(pid, "me", 1.0, 0, 3)          # mode 0: shadow, writes nothing
frame = conn.space_center.active_vessel.surface_reference_frame
ut = conn.space_center.ut
conn.control.attitude_reference_v2(token, 1, frame, 1.0, 0.0, 0.0, 0, 0.0, 0.0, 0.0,
                                   ut, ut + 0.5, 0.0, 0.0, 0.0, 0)  # write_mask 0
options = dict(zip(names(conn, "attitude_options_v1"), conn.control.attitude_options_v1(token, 0)))
conn.control.attitude_release_v1(token)
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `attitude_protocol_version` | `int` | `1`, the protocol of the AttitudeV1 frames and status. |
| `attitude_options_v1(token, options)` | `list[float]` | Refactor lot 1, born closed (0 at every arming): the option bits of an arming (per-family blocking, evidence aging, the non-converged iterate written, and every later bit up to the combined RCS), [below](#options-of-an-arming-refactor-lot-1-motif-15). Bits this build lacks: `[UNSUPPORTED_MODE]`. Layout `attitude_options_v1`. |
| `attitude_capabilities_v1()` | `list[float]` | Read-only, no token: the version, the options `attitude_options_v1` accepts, the evidence block's protocol, schema and field count, whether the surface neutralizer is available. Layout `attitude_capabilities_v1`. |
| `attitude_layout_v1(name)` | `list[str]` | The field names of any layout of `conn.bridge.layouts_v1()`, sections concatenated; an unknown name: `[NOT_FOUND]`. |
| `attitude_arm_v1(persistent_id, owner, lease_seconds=1, mode=0, axes_mask=3)` | `str` | Arms the AttitudeV1 loop for one loaded vessel (active or not), [below](#attitudev1-physics-rate-attitude-loop-shadow-and-armed-roll): `mode=0` shadow, `mode=1` armed on the channels of `axes_mask` (1 roll, 2 pitch/yaw ; pitch/yaw refused if another actuator owner is present). Returns a token. |
| `attitude_reference_v1(token, sequence, frame, dir_x, dir_y, dir_z, roll_mode, omega_ff_x, omega_ff_y, omega_ff_z, ut_stamp, ut_valid_until, omega_max)` | `int` | One reference per GNC tick (the AutoPilot's own). `1` accepted, `0` ignored. Renews the lease. Never allows a write. |
| `attitude_reference_v2(token, sequence, frame, dir_x, dir_y, dir_z, roll_mode, omega_ff_x, omega_ff_y, omega_ff_z, ut_stamp, ut_valid_until, omega_max_x, omega_max_y, omega_max_z, write_mask)` | `int` | V1 plus the AutoPilot's limit per body axis (per-axis ω guard) and the write permission of this reference (`1` roll, `2` pitch/yaw; with option 16 also `4` surfaces out of the law and `8` pitch/yaw holds the reference; with option 64 also `16` pitch/yaw only while the gimbals lead). Returns 0 ignored, else 1 + 2 (pitch/yaw written at the last physics step) + 4 (roll written). |
| `attitude_arm_v2(persistent_id, owner, lease_seconds=1, mode=0, axes_mask=3, inactive_options=0)` | `str` | born closed: `attitude_arm_v1` plus the non-active vessel's own authority (option 1 pitch/yaw, 3 + lateral force), [below](#non-active-vessel). |
| `attitude_inactive_status_v1()` | `list[float]` | the per-vessel authorities held on non-active vessels. Read-only. |
| `attitude_gimbal_pivots_v1(token, mode)` | `list[float]` | born closed (0 at every arming): 1 maps a gimbal module whose pivots are not parallel (AR-1 Cluster) per pivot, as stock does; 2 also gives the law its exact authority, [below](#gimbal-modules-with-several-pivots). |
| `attitude_effectors_v1(token, mode)` / `attitude_effectors_read_v1(persistent_id)` | `list[float]` | Refactor R1, born closed (0 at every arming): the effector registry, a model status per allocation column and a computed authority per family, [below](#effector-registry-refactor-r1-born-closed). |
| `attitude_renew_v1(token, lease_seconds=1)` / `attitude_release_v1(token)` | `bool` | Renews (0.2–10 s) or drops an armed vessel. |
| `attitude_status_v1()` | `list[float]` | Hook state and one row per armed vessel. Streamable. |
| `attitude_frames_v1(persistent_id, since_tick=0, max_frames=64)` | `list[float]` | AttitudeV1 frames of one armed vessel, v3 history layout. |
| `attitude_order_probe_v1(frames=50)` / `attitude_order_probe_read_v1()` | `bool` / `list[float]` | T-sol-0 order probe: which stage runs first in a physics step. Read-only. |
| `attitude_reference_v3(token, sequence, frame, dir_x, dir_y, dir_z, roll_mode, up_x, up_y, up_z, omega_ff_x, omega_ff_y, omega_ff_z, ut_stamp, ut_valid_until, omega_max_x, omega_max_y, omega_max_z, write_mask)` | `int` | born closed: `attitude_reference_v2` plus a roll mode and an up vector; `roll_mode=1` (refused without option 1024) points the roll, the roof toward the up vector, [below](#roll-pointed); `roll_mode=2` is its shadow (the roll error published, the law mode 0's). `roll_mode=0` is exactly V2. |
| `attitude_reference_ring_v1(token, sequence, frame, samples)` | `list[float]` | born closed (refused without option 2048): a REFERENCE RING of 2 to 64 dated samples (the nose, a lateral acceleration, the main throttle), interpolated at every physics step inside its span and served instead of the standing reference's direction, the request's acceleration and a ramp order's throttle, [below](#reference-ring). |
| `attitude_throttle_v1(token, sequence, kind, frame, parameters, ut_stamp, ut_valid_until)` | `list[float]` | born closed (refused without option 512): an order of the MAIN THROTTLE decided by the loop at every physics step and written at its fly-by-wire (ramp, pulse, cut when s = 0, ignition when h <= h_ign(v), the flip's calage), [below](#main-throttle-at-the-physics-step). A sequence not newer reads the state without changing the order. |
| `attitude_allocation_v1(token)` / `attitude_allocation_frames_v1(persistent_id, since_tick=0, max_frames=64)` | `list[float]` | (step 1), born closed (option 4096): the ENGINE-BY-ENGINE allocation in shadow -- the throttle of each engine, the gimbals and the RCS in one problem with the force and torque rows, strict priorities, the commands it would write (it writes none), the residuals and the lateral authority with the attitude kept and in function of the thrust, [below](#engine-by-engine-allocation-in-shadow-step-1); with option 8192 (step 2) it WRITES, [below](#engine-by-engine-allocation-writing-step-2). |

## AttitudeV1 (physics-rate attitude loop, shadow and armed roll)

`AttitudeV1` is the attitude loop of plan GNC v3. In mode `0` (step M2, **shadow**) it
computes and publishes and writes **no actuator**. Mode `1` (step M3, **armed**) is accepted
for the **roll only** (`axes_mask=1`): the loop writes `ctrlState.roll` after the kRPC
AutoPilot, which stays engaged and keeps pitch and yaw ([below](#armed-roll-m3)). Pitch/yaw
armed (`axes_mask` bit 2 with `mode=1`) is refused by this build.

**Placement and cadence.** A `TimingManager` callback at stage `Earlyish`, added when the
first vessel is armed and removed with the last one (or at scene exit). A witness counts its
calls; if the watcher `FixedUpdate` sees no `Earlyish` call for three physics steps, it runs
the attitude tick itself and every such frame says so (stage `2`, motif bit 11). Where
`Earlyish` falls relative to `ModuleEngines`, `ModuleGimbal`, `FlightInputHandler` and
`Planetarium` inside one step is measured by the order probe below, not assumed.

**Per armed vessel** (by `persistentId`, active or not, at most two), each physics step:
- ω = `Vessel.angularVelocity` (body), I = diag(`Vessel.MOI`) × 1000, ω̇ = Δω / Δt on
  consecutive ticks, else the filters restart;
- realized torque M = engines (Σ r × F per nozzle, `finalThrust`) + RCS
  (`thrustForces`) + reaction wheels (−`inputVector`);
- columns B: two per gimbal module (N·m/deg, the DynamicsExtV1 derivation at the realized
  deflection) and the ctrlState channel, three commands (pitch, roll, yaw) = RCS (the stock
  `ModuleRCS.FixedUpdate` thrust law evaluated per unit command, positive and negative
  separately) + reaction wheels (−torque × authority) + control surfaces
  (`GetPotentialTorque` magnitudes, stock sign; approximate, flagged);
- the law of `AttitudeMath.cs`: same 2nd-order low-pass H(z) (18 rad/s, ζ 0.7) on ω̇ and
  M; square-root reference toward the target direction, saturated at `omega_max`, plus
  the feed-forward rate, minus the pseudo-control hedge; ν = K_ω (ω_r − ω) bounded by the
  current authority α; torque-form INDI M_d = M_f + I (ν − ω̇_f); bounded weighted least
  squares (active set, warm start) of the increment that brings M to M_d; the unrealizable
  part feeds the hedge. Roll is rate damping only. The Python mirror
  (`guidance/attitude_c_loi.py` in the autopilot) replays golden vectors from
  `build/tests` exactly.

**Reference.** `attitude_reference_v1` carries what the client gives the kRPC AutoPilot:
a kRPC `ReferenceFrame` and a direction in it (converted to world with
`ReferenceFrame.DirectionToWorldSpace` at every tick, as the AutoPilot does), roll mode
`0` (rate damping, `target_roll` NaN), a feed-forward rate in the same frame, the UT of the
guidance state it came from, a validity UT, and the AutoPilot's `max_angular_velocity`
(0 = its default, 1 rad/s). `sequence` must increase. A reference past `ut_valid_until` is
not used (motif bit 2). An accepted reference renews the real-time lease; an expired lease
disarms the vessel (the client re-arms). `attitude_reference_v2` adds the AutoPilot's
`max_angular_velocity` per body axis (`omega_max_x` pitch, `omega_max_y` roll,
`omega_max_z` yaw; 0 = its default) for the per-axis ω guard, and `write_mask`, the write
permission of that reference (`1` = the roll may be written while it is valid, `0` =
shadow). The law's own rate limit stays `max(omega_max_x, omega_max_z)`, as the V1 client
sent, so the computed law is the one of M2. A V1 reference never allows a write.

**Frame** (`attitude_frames_v1`, v3 history layout, 1000-frame ring per vessel): a
24-double header, a 110-double state block (schema 3; 100 in schema 2, 79 in schema 1), then one row of 16
doubles per actuator column.

| Header offset | Meaning |
|---:|---|
| 0–1 | protocol (`1`), schema (`2`; `1` before M3) |
| 2 | attitude tick (+1 per attitude step; the ring key) |
| 3–4 | UT, fixed delta time |
| 5–6 | vessel persistent id, topology generation (of this vessel) |
| 7 | stage: `1` Earlyish, `2` watcher fallback |
| 8–9 | Actuators pump physics tick seen, `Time.fixedTime` (to join with v3) |
| 10–11 | mode (`0` shadow, `1` armed), axes mask |
| 12 | motif bits (below) |
| 13–15 | consumed reference sequence, its `ut_stamp`, transport delay UT − `ut_stamp` (s) |
| 16 | cost of the tick, microseconds (measurement + law + allocation) |
| 17–18 | allocation iterations, converged |
| 19 | actuator column count n |
| 20–22 | state stride (`100`), row count (n), row stride (`16`) |
| 23 | capability bits: 0 engine torque, 1 RCS torque, 2 wheel torque, 3 gimbal columns, 4 RCS columns, 5 wheel columns, 6 surface columns, 7 reference, 8 law ran, 9 a gimbal module mapped per pivot, 10 a mapped module's exact authority used (mode 2), 11 / 12 / 13 option 1 / 4 / 2 of `attitude_options_v1` active ([options](#options-of-an-arming-refactor-lot-1-motif-15)), 16 the RCS torque in flight taken off the allocation target this step (option 32), 17 a gimbal column without effect regularized toward neutral this step (option 128), 18 gimbal columns at the thrust of the spool's horizon this step (option 128), 19 the free authority of the lateral force computed this step (option 256), 20 the main throttle decided this step, written at its fly-by-wire (option 512), 21 the roll error of the reference's roll target in the frame's error y this step (option 1024, in the law under roll mode 1, published only under roll mode 2), 22 the reference ring served a channel this step (option 2048), 23 the engine-by-engine allocation solved in shadow this step (option 4096), 24 the engine-by-engine allocation wrote this step (option 8192), 25 the RCS nozzles modelled this step by ModuleRCS's combined rule (option 16384), 26 the law's roll held this step, written under the RCS dead zone (option 16384), 27 the law's pitch/yaw held this step (option 16384) |

State block (body frame: x right = pitch, y nose = roll, z bottom = yaw):

| Offsets | Field |
|---:|---|
| 0–2 | pointing error rotation vector e (rad) |
| 3–5, 6–8 | ω (rad/s), measured ω̇ (rad/s²) |
| 9–11 | filtered ω̇_f |
| 12–14 | authority α per axis (rad/s²) |
| 15–17, 18–20, 21–23 | square-root rate, reference rate ω_r, hedge rate ω_pch |
| 24–26 | pseudo-control ν (rad/s²) |
| 27–29 | inertia diagonal (kg·m²) |
| 30–32, 33–35 | realized torque M, filtered M_f (N·m) |
| 36–38, 39–41 | ΔM_d = I (ν − ω̇_f), wanted torque M_d = M_f + ΔM_d |
| 42–44, 45–47 | allocation target M_d − M, allocated B·Δu |
| 48–50 | unrealizable part ν_h (rad/s²) |
| 51–53, 54–56 | INDI residual Δω̇_f − I⁻¹ΔM_f, and its first-order filter (0.2 s) |
| 57–59 | target direction in the body frame |
| 60–62 | served ctrlState (pitch, roll, yaw) read from the vessel |
| 63–65 | feed-forward rate, body frame |
| 66 | ω_max used |
| 67–68 | saturated fraction, active bounds |
| 69 | guards (M2, vessel-wide): 1 residual > 0.5 α for 1 s, 2 \|ω\| > 1.5 ω_max, 4 > 50 % saturated for 1 s |
| 70–72, 73–75, 76–78 | RCS, wheel, engine torque (N·m) |
| 79–81 | schema 2: unrealized share of the authority \|ν_h,a\| / α_a per axis (law) |
| 82–84 | ω_max per axis used by the per-axis ω guard (rad/s) |
| 85 | per-axis guards: bit 3a residual, 3a+1 ω, 3a+2 saturation, body axis a (0 x, 1 y, 2 z) |
| 86 | gimbal-roll coupling ρ = Σ \|B_y,gimbal\|·span / \|B_y\| of the ctrlState roll column (+∞ written as-is when that column is null) |
| 87 | write state: `0` shadow, `1` armed and writing the roll this step, `2` armed and fallen back |
| 88 | roll command of this step, `clamp(u0 + (M_d − M)_y / B_yy, −1, 1)` (NaN if not computable), written only when 87 = 1 |
| 89 | fly-by-wire record: attitude tick of the step it belongs to (the PREVIOUS one; NaN if none) |
| 90–92 | ctrlState pitch, roll, yaw just before our callback in that step (AutoPilot + pilot + SAS) |
| 93 | roll written by our callback in that step (NaN if not written) |
| 94–96 | fly-by-wire chain: our index, kRPC PilotAddon index (−1 absent), length |
| 97–98 | chain reorders, roll writes (cumulative) |
| 99 | write permission of the current reference (`write_mask`) |
| 100 | schema 3 (M4): pitch/yaw write state, `0` shadow, `1` writing, `2` armed and fallen back |
| 101–102 | fly-by-wire: ctrlState pitch and yaw written by our callback in the previous step (NaN if not) |
| 103–104 | gimbals leased by the loop this step, actuator authority held (0/1) |
| 105 | contact (Landed or Splashed outside PRELAUNCH, or an impossible demand) |
| 106 | reference age, UT − `ut_stamp` (s) |
| 107–109 | ω guard limit per axis actually used (1.5 × the relative limit) |

Quantities of the law are NaN when it did not run; the filtered ones (9–14, 33–35, 51–56,
82–85) exist whenever the tick is consecutive, even without a reference.

Actuator rows: `kind (1 gimbal, 3 ctrlState, 4 differential-thrust motif), flight_id,
ordinal, axis, u0, du, u_min, u_max, active_set (0 free, -1 lower, 1 upper, 2 fixed),
b_pos_xyz, b_neg_xyz, priority`. Kind-4 rows exist only while the lateral-force layer puts
its two motif columns in the allocation ([below](translation.md#lateral-force-differential-thrust-and-common-gimbal-translation));
they come after the three ctrlState rows, so the frame keeps schema 3 and its strides.
Gimbal rows: axis 0 = δx, 1 = δy, u in degrees, `b_pos` = `b_neg` = the column (N·m/deg).
ctrlState rows: axis 0 pitch, 1 roll, 2 yaw, u in [−1, 1], `b_pos` the torque per unit of a
positive command, `b_neg` per unit of a negative one; the least squares uses their mean.
`u0` is the realized deflection or the served ctrlState; `u0 + du` is what the loop WOULD
command.

Motif bits: 0 lease expired, 1 no reference, 2 reference stale, 3 physics warp (Δt ≠ 0.02 or
rate ≠ 1), 4 tick gap (filters restarted), 5 unloaded or packed, 6 topology changed,
7 residual guard, 8 ω guard, 9 saturation guard, 10 exception, 11 Earlyish dead (watcher
fallback), 12 frame conversion failed, 13 RCS model approximate (precision mode or
`fullThrust`), 14 control-surface columns used (approximate), 15 allocation not converged.
Bits 7–9 (M2, vessel-wide) are kept for comparison and no longer decide anything. Schema 2
(M3): 16 per-axis residual guard, 17 per-axis ω guard, 18 per-axis saturation guard — on
the axes of the arm mask, in shadow too (what WOULD make an armed loop fall back); in mode
1 only: 19 roll channel unmodeled (ρ > 0.25 or no roll column), 20 fly-by-wire order not
verified, 21 our callback moved back to the end of the chain (informational), 22 the
reference does not allow the write, 23 fallback held after a guard (2 s of game time),
24 armed but not written this step (summary), 25 the previous step's decision never reached
the fly-by-wire chain. Schema 3 (M4), pitch/yaw: 26 reference older than 0.3 s, 27 contact
(also stops the roll), 28 actuator authority unavailable (another owner, not the active
vessel), 29 pitch/yaw armed but not written this step, 30 the reference does not allow
pitch/yaw, 31 pitch/yaw fallback held after a guard of its axes. Bits 32-36 exist only with
option 1 of `attitude_options_v1` ([options](#options-of-an-arming-refactor-lot-1-motif-15)),
which also makes 13, 14 and 20 informational (option 4: 15).

`attitude_status_v1()` returns `protocol, schema, count, stride (25), earlyish_registered,
earlyish_calls, fallback_ticks, attitude_tick, ut`, then per vessel `persistent_id, mode,
axes_mask, lease_remaining_s, loaded, last_motif, sequence, consumed_sequence,
reference_age_s, latest_tick, history_count, computed_ticks, exceptions, cost_last_us,
cost_max_us, accepted_references`, and (schema 2) `write_mask, order_verified, writes,
fly_by_wire_calls, chain_reorders, fallback_steps`, and (schema 3) `pitch_yaw_writes,
gimbal_authority, pitch_yaw_fallback_steps`.

### Armed roll (M3)

**Where the write happens.** One physics step runs, in this order (T-sol-0 probe, 49/50
steps on the pad): `Precalc > Earlyish > Normal > fly-by-wire > watcher >
FlightIntegrator > Late > BetterLateThanNever`. The law runs at `Earlyish`; the
AutoPilot writes `ctrlState` later, inside `FlightInputHandler.FixedUpdate` →
`Vessel.FeedInputFeed` → `Vessel.OnFlyByWire`, where kRPC's `PilotAddon.Fly` registered
its callback once per vessel (it ADDS the AutoPilot's output to the pilot state that
`FlightInputHandler` reset at the start of the step). A write at `Earlyish` would be
overwritten, so in mode 1 the loop appends its own callback to `Vessel.OnFlyByWire` and
keeps it LAST: every tick it compares the chain object with the one it verified (a
reference comparison; `Combine`/`Remove` always make a new object) and, when it changed,
re-reads the invocation list, moves itself back to the end if needed (motif 21) and
records its index and kRPC's (state 94–96; kRPC's entry is recognised as a delegate
whose method belongs to `KRPC.SpaceCenter.PilotAddon`). The write is allowed only if
kRPC's callback is present and runs before ours (else motif 20). Our callback records the
`ctrlState` it receives (the AutoPilot's output, state 90–92 of the next frame), then writes
`ctrlState.roll` with the value decided at this step's `Earlyish`, once; nothing it does can
throw into the chain.

**What is written.** `u = clamp(u0 + (M_d − M)_y / B_yy, −1, 1)`: the roll allocation
target on the ctrlState roll channel alone, the only actuator written. `u0` is the served
roll read at `Earlyish` (the loop's own previous write while it writes). `B_yy` is the
pure-roll RCS column; flight B measured the realized RCS roll torque at 2–7 % of it,
because stock `ModuleRCS` projects the lever on the plane of the TOTAL rotation input
(pitch and yaw commands shrink the roll lever) and ignores |roll| < 0.05. The column is an
upper bound of the effectiveness: INDI converges monotonically, slowly, without overshoot.

**When it is not written.** Any bit of the blocking set, bits 0–6, 10–20, 22 and 23
(not 7–9, 21, 24, 25). In particular: a stale reference (the safety of
M3: the client stops sending, the AutoPilot is back within the reference's validity), no
write permission in the reference, a per-axis guard on the roll (and 2 s after it clears),
the watcher-fallback stage, a changed topology, physics warp, and **thrust**: stock
`ModuleGimbal` mixes `ctrlState.roll` into the engine deflections, an effectiveness the
ctrlState column does not contain; flight B: ρ = 0 in flip and coast, median 1.2–1.5 and
up to 7 in boostback and descent, so the armed roll writes in the unpowered phases only.
When the loop does not write, nothing is restored: the AutoPilot's own roll, computed
every step, passes through untouched.

**Per-axis guards** (`AttitudeMath`, gains `guard_*`): residual |r_f,a| > 0.5 α_a for 1 s;
ω |ω_a| > 1.5 ω_max,a for 0.5 s, with the AutoPilot's limit on that axis; saturation
|ν_h,a| / α_a > 0.9 for 1 s, in the torque space (the M2 guard counted columns at a bound:
12 of 15 are gimbal columns). Replayed on flight B, they leave no trigger where the
AutoPilot held its attitude (the M2 guards fired 303 frames in boostback and 118 in
descent) and none on the roll; the remaining ones are the flip's RCS-versus-aero stall
(pitch) and the separation tumble (yaw).

**Lease and validity.** The lease (real time, 0.2–10 s) only keeps the vessel armed; the
reference's validity (game time) decides the writes. The M3 client arms with a 10 s lease,
above the measured holes of the Python loop (6.6 s at the flip entry, 1.3 s at the
boostback-to-coast transition), so the loop is not dropped and re-armed there, and sends
references valid 1 s of game time (the transport delay reached p99 0.46 s and ran past
0.5 s in 34 short bursts of the flight B coast): the AutoPilot takes the roll back 1 s
after the client stops.

### Armed pitch/yaw (M4)

**What is written.** The gimbals are LEASED at the allocation's deflections (`u0 + du` of
the gimbal columns, degrees), under an actuator authority the loop takes from inside the
plugin (the v2 owner `AttitudeV1:<persistentId>`, on the active vessel only). A leased
gimbal leaves the stock calculation, so `ctrlState` no longer moves it: the gimbal
columns of the model are exactly what is commanded (validated in shadow on three
flights: engine torque = columns × realized deflection, r = 1.000, slope 0.996–1.008 in
pitch and yaw). `ctrlState.pitch/yaw`, now RCS only (columns validated, slope
0.95–1.03), are written by the fly-by-wire callback after the AutoPilot, like the roll;
when the loop owns the gimbals the roll command is the allocation's too. The lease ramp
is the stock one (QW5): the realized deflection follows at `gimbalResponseSpeed`.

**When it is not written.** Each channel falls back on its own. Pitch/yaw needs a
direction younger than 0.3 s (motif 26; the roll keeps the 1 s of M3), the permission
bit 2, no guard on the x and z axes (and 2 s after), no contact (27: `Landed` or
`Splashed` outside `PRELAUNCH`, or an unrealizable share above 5 × α on an armed axis,
which the barge touchdown drives to 1e4–1e5), and the authority (28). On fallback the
gimbals are handed back WITHOUT a jump: `actuationLocal` and the public
`ModuleGimbal.oldActuationLocal` are set to the deflection the lease reached, so the
stock Lerp resumes from there toward the AutoPilot's command (a legacy lease restores
the rotation of BEFORE the lease, in one step). While the loop holds the authority,
`acquire_control` and the legacy lease procedures are refused; arming pitch/yaw is
refused when another owner (v2 control, legacy lease, the other armed vessel) is present.

**Guard on ω (all axes).** The limit is relative: 1.5 × the largest AutoPilot limit on
that axis over the last second, or the law's previous |ω_r| if larger. The AutoPilot cap
moves down near the target while the vessel still turns (flight B, 500–100 m: |ω_x| /
ω_max up to 2.8 with the AutoPilot at 1.1°).

**Write state for the guidance.** `attitude_reference_v2` returns the write state of the
last physics step (bit 2 pitch/yaw, bit 4 roll): the descent law D switches its attitude
time constant on it (step) without another RPC.

**Order probe (T-sol-0).** `attitude_order_probe_v1(frames)` stamps, for the next `frames`
physics steps (1–300), every call of the `Precalc`, `Earlyish`, `Normal`,
`FlightIntegrator`, `Late` and `BetterLateThanNever` stages, of the Actuators watcher and of
the active vessel's `OnFlyByWire` chain (read-only). `attitude_order_probe_read_v1()`
returns `version (1), armed, row_count, stride (13)` then `frame, call_index, stage (1
precalc, 2 earlyish, 3 normal, 4 integrator, 5 late, 6 better-late, 7 watcher, 8
fly-by-wire), fixed_time, ut, pump_tick, render_frame, served_pitch, first_gimbal_x,
first_engine_thrust, omega_x, first_rcs_thrust_sum, real_time`. A value that changes
between two stages of the same step names the module that ran in between.

### Non-active vessel

In a double flight (two boosters, one `FlightGlobals.ActiveVessel`) the actuator authority
the pitch/yaw channel takes (the v2 owner, `TryHoldForAttitude`) exists on the ACTIVE vessel
only: on the other booster every step fell back with motif 28 (`gimbal_authority`) and the
lateral force said reason 15 (a recorded flight: 1052 steps with the
permission, 0 pitch/yaw written; its fly-by-wire chain ran at every step and its roll was
written 1875 times). **Born closed**:

```
attitude_arm_v2(persistent_id, owner, lease_seconds=1, mode=0, axes_mask=3, inactive_options=0) -> str
attitude_inactive_status_v1() -> list[float]
```

`inactive_options` 0 is exactly `attitude_arm_v1`. Bit 1 (needs mode 1 with axes bit 2):
while the vessel is loaded, unpacked and NOT the active vessel, its pitch/yaw channel leases
its gimbals (and, with bit 2, the lateral force its independent throttles) under its OWN
per-vessel authority. Those leases live apart from the active vessel's: `RestoreAll`, the v2
owner and the "another owner is present" check neither see nor touch them, so the active
vessel's path is unchanged. They follow the same rules (QW5 ramp per physics step, gimbals
handed back without a jump, original throttle fields restored, real-time expiry, 1 s
authority renewed at every writing step) and the whole authority is handed back when the
vessel becomes the active one (before any frame of the active path), is unloaded or packed,
or the scene changes. With bit 1, a vessel loaded and not active at arming skips the "another
owner is present" check. Options 2 and above 3 are refused.

`attitude_inactive_status_v1()` returns `version (1), count, stride (6)`, then per authority
`persistent_id, gimbals leased, throttles leased, real-time lease left (s), vessel is the
active one now (0/1, handed back at the next step), held (0/1)`. In the frames, `gimbal_authority`
(state 104) reads 1 while either authority is held.

KSP (decompiled `Assembly-CSharp`): `ModuleGimbal.FixedUpdate` reads its own
`vessel.ctrlState` and returns while `gimbalActive` is false; `ModuleEngines.UpdateThrottle`
reads `independentThrottlePercentage`, else its own `vessel.ctrlState.mainThrottle`;
`Vessel.FeedInputFeed` calls `OnFlyByWire` then `propagateControlUpdate`. kRPC 0.6.0
`PilotAddon` hooks every vessel's `OnFlyByWire`, and serves a non-active vessel's throttle in
that `FlightCtrlState`. None tests the active vessel. To verify in game: the ground check
`tools/sol_attitude_v1.py --non-actif` (autopilot repository).

### Gimbal modules with several pivots

A `ModuleGimbal` may rotate several `gimbalTransforms` (pivots). Stock
(`ModuleGimbal.FixedUpdate` + `GimbalRotation`, decompiled `Assembly-CSharp`) computes the
deflection PER PIVOT: the vessel-frame command is brought into each pivot's own frame
(`t.InverseTransformDirection(ReferenceTransform.TransformDirection(PYR))`), so every nozzle
tilts the same way in the world. The lease and the AttitudeV1 columns apply ONE `(x, y)` to
every pivot in the pivot's own frame. That is the same thing when the module has one pivot,
or parallel pivots (every booster flown but the heavy one), and not when the pivots are
turned about the thrust axis: Near Future's AR-1 Cluster (`nflv-engine-ar1c-1`, six
`B_AR1C_Gimbal` pivots, one per nozzle, turned to its azimuth) then tilts its six nozzles in
six directions, a swirl: roll torque `sum r T` per degree, no pitch/yaw. Measured on the heavy
booster (a recorded flight, 8 such parts): published columns 350-600 N.m/deg of
pitch/yaw and 1.014e5 N.m/deg of roll per part at 4372 kN (the swirl model gives 1.0136e5;
`build/tests/PivotTests.cs`), against 8.26e5 N.m/deg of pitch/yaw for a coherent tilt;
realized engine torque under the lease ~250 N.m against 1.4 MN.m of RCS. **Born closed**:

```
attitude_gimbal_pivots_v1(token, mode) -> list[float]
```

Reset to mode 0 at every arming. Mode 0: V1, unchanged. Mode 1: a module whose pivots are not
all parallel to pivot 0 (unit axes within 1e-6 of `1 - cos`) is mapped per pivot
(`GimbalPivots.cs`): its `(x, y)` is a rotation in pivot 0's frame at rest, `w = x X0 + y Y0`,
and pivot `i` turns by `(w . X_i, w . Y_i)`, each component clamped to the module box (ranges
times limiter) as stock clamps each one. The columns are the chain rule of the pivots'
(`AttitudeGeometry.GimbalColumnsPivots`), the lease applies the same mapping
(`Actuation.ApplyGimbalPivots`, and the bumpless return writes each pivot's own reached
rotation into `oldActuationLocal[i]`), the lateral force uses pivot 0's axes and the pivots'
force columns, and a module that stock drives is read at pivot 0's rotation
(`oldActuationLocal[0]` with a response speed). Modules with one pivot, or parallel pivots,
take the V1 path in both modes. Frames of a step with at least one mapped module carry
capability bit 9. Returns `accepted (1), version (1), mode, gimbal modules, modules with two
pivots or more, modules mapped in mode 1, most pivots in one module, attitude tick` (counts
`NaN` while the vessel is not loaded). To verify in game: `tools/sol_attitude_v1.py
--couple-cardan` (autopilot repository).

**Saturation (ground check of 27/09).** The module box is `+-range` on each of `x`, `y`, so a
mapped module can be commanded to `|w|` up to `range sqrt 2` (2.83 deg), while every pivot
component stays free only up to `|w| = range` (the pivots' 12 axes are 30 deg apart). Beyond,
components clamp at the box as stock clamps them, and the published columns are the exact local
derivative: a clamped component counts nothing. In the clamps the law drove the heavy booster's
modules to their box corner: columns 70 890 and 55 500 N.m/deg for 76 460 at rest, exactly
`sqrt(31)/6` and `sqrt(19)/6` (2 and 4 components clamped), and `sum B.u0` was 0.57 of the
realized torque -- the clamp, reproduced to 2 % by `PivotTests` (realized 1.32 against 1.34
MN.m). INDI allocates increments on those local columns, which is right; the law's AUTHORITY
(`alpha = sum |B| span / I`) reads the module's columns with every component free
(`AttitudeInput.BAuthority`), otherwise it fell to 0.38 of the free value at a 45 deg module's
corner (under half the torque realized there) and the `nu` bound, the sqrt reference and the
guards would read a collapsing authority at saturation. The free authority is about 1.1 x the
torque the clamps realize at the corner. Mode 0, and a step with no mapped module: `alpha` from
`B`, bit for bit.

**translation and exact authority.** The translation by the engines solves a TOTAL
deflection from rest (tilt matrix `K phi = m a`, feed-forward of the common deflection's torque):
on the local columns a clamped component counted nothing, so the tilt matrix jumped to 4/6 as
soon as `|w|` passed the range along a pivot axis (0.378 at the 0.8 box's diagonal, where the
feed-forward cancelled 0.40 of the torque). For a mapped module the translation now reads the
FREE columns for the tilt matrix and the torque of a tilt, and the wrench the module REALIZES for
the common deflection (`GimbalPivots.Realized`: each pivot component clamped, holding its bound)
for the feed-forward and the commanded/realized accelerations. Every V1 module: unchanged. The
heavy booster never gets there: its 8 clusters share one axis, the differential has no lever
(0.133 m < 0.25 m) and the translation is refused (state 4, bit 6). **Mode 2** (born closed) is
mode 1 plus the EXACT authority: the largest torque the module realizes over the law's span box
(`GimbalPivots.ExactAuthority`, vertices of the clamp lines' arrangement: corners, edge crossings,
crossings; the corners alone miss it -- 5/6 with X0 on the axis), fed to the law as the free
columns scaled per axis; frames then carry capability bit 10. On the heavy booster's engines the
free authority is 1.159 x the exact one.

### Options of an arming (refactor lot 1: motif 15)

**Born closed**: every arming resets the options to 0, and options 0 are exactly the behaviour
without this call (same blocking sets, columns, writes, frames and returns, bit for bit).

```
attitude_options_v1(token, options) -> list[float]
attitude_capabilities_v1() -> list[float]
attitude_layout_v1(name) -> list[str]
```

`attitude_layout_v1(name)` returns the field names of a layout, in order: `translation_evidence`
as before, and since refactor R1 every layout of `conn.bridge.layouts_v1()` (sections
concatenated; `conn.bridge.layout_v1(name)` gives sections, strides and units); an unknown name
is refused with `[NOT_FOUND]`.

`attitude_options_v1` returns `accepted (1), version (1), options now, supported options (32767 in this build; each new option raised it: 7, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 16383, then 32767),
surfaces answering a ctrlState axis, of which neutralizable, axes they answer (bit 0 pitch, 1
roll, 2 yaw), attitude tick` (surface counts `NaN` while the vessel is not loaded); other bits
are refused. `attitude_capabilities_v1()` needs no token: `version (1), supported options,
evidence block protocol (1), its schema (1), its field count (11), surface neutralizer
available (1/0)`. A DLL without these procedures has none of the options.

- **Bit 1, per-family blocking.** A recorded flight: four grid fins with
  authority raised motif 14 at every tick, and 14 was in both blocking sets: 0 writes on 7 829
  frames, no gimbal per engine and no translation by the engines in the descent. With bit 1 a
  model motif sanctions the family it is about, never a whole channel:
  - 13 (RCS precision mode, `fullThrust`) and 20 (the kRPC AutoPilot's callback is not before
    ours) **freeze** the ctrlState columns: `B = 0`, bounds at the served `u0`, not written; the
    leased gimbals, which do not go through fly-by-wire, are allocated alone and written;
  - 14: the control surfaces leave `B` (`GetPotentialTorque` multiplies the torque by the
    lever, component by component: not a column). In every physics step where the loop writes
    ctrlState pitch/yaw (or wrote, at the last fly-by-wire, pitch/yaw or a roll the surfaces
    answer: whether a surface's FixedUpdate reads this step's fly-by-wire or the previous one is
    not measured, both are covered; a roll alone never starts it, but once the pitch/yaw channel
    has, a roll the loop keeps writing keeps them neutral, as the witness flights flew), each
    `ModuleControlSurface` that answers a ctrlState axis (enabled, range and authority limiter
    not 0, axis not ignored) is **held neutral for that step only**: its protected
    `deflectionDirection` (1 from the constructor, never persisted, not in the part menu, not
    exposed by kRPC) is set to 0 at Earlyish and put back at BetterLateThanNever of the same
    step (also at the next tick, `Drop`, scene change, the tick's exception). Its target
    deflection is then 0 and it returns to neutral at its actuator speed (grid fin KRE: 40°/s).
    Not `ignorePitch/Yaw/Roll` nor `authorityLimiter`: they are KSPFields, saved by a quicksave,
    shown in the menu and written by the client through kRPC (`ControlSurface.pitch_enabled`),
    and kRPC runs its RPCs inside the Earlyish..BetterLateThanNever window, so a restore could
    undo a client write. The price: every axis of the surface, the AutoPilot's roll too when
    the loop writes pitch/yaw but not the roll. A deployed surface (`deploy`) cannot be held
    neutral: it freezes the ctrlState axes it answers;
  - a roll written without that neutralization while a surface answers the roll is held back
    (motif 19 + 36): its roll effectiveness is not in the column;
  - 13, 14 and 20 stay in the frames, informational; the per-axis guards (16-18), fed by the
    measurement, stay the net. Frames carry capability bit 11 and the motif bits below.
- **Bit 2, evidence aging.** Bit 32 of the translation published the model's authority
  × the measured share, and the share moved only on a step following a translated step: a share
  measured at 0 stayed 0 while the client, reading 0, stopped asking for the translation that
  alone could measure it again (an absorbing state, 3-5 s in the heavy booster's precision
  phase). With bit 2 the forgetting means forget in GAME time whatever happens (a step without a
  sample is a zero contribution, `e^(-elapsed/τ)` on both means; after a regular step a sample
  is exactly the former update) and the published factor relaxes toward the model with the age
  `A` of the last sample: `f = 1 - (1 - f_measured) e^(-A/τ)`, τ = 1 s (the forgetting time).
  With the model above 0 the published authority is 0 only on a step whose fresh sample says 0;
  one step without a sample later it is ≥ `(1 - e^(-dt/τ))` × the model, half the model after
  τ ln 2 = 0.69 s, 95 % after 3τ = 3 s. Property test (`build/tests/FamilyEvidenceTests.cs`, fake
  game clock, the client asking only while the published authority is > 0, gimbals that never
  hold the common): never more than 2 steps at 0; without bit 2, stuck at 0 for good. Frames
  carry capability bit 13, and the translation return carries the evidence block below.
- **Bit 4, the non-converged iterate is served (motif 15).** The WLS iterate left when its 20
  iterations run out is feasible (the box holds by construction) and no worse than the warm
  start (primal active set on a convex QP: every step lowers the cost), and the hedge and the
  guards already read it. With bit 4, 15 is informational and that iterate is written, instead
  of a one-step fallback that hands the gimbals to the stock Lerp and back (7 and 45 such steps
  in the heavy booster's last two descents). Frames carry capability bit 12.
- **Bit 8, the gimbals held at the measured contact.** Six flights of a test booster
  (07/10-08/10): the client wrote pitch/yaw off 2 m above the contact and the kRPC AutoPilot took
  the gimbals back with its integrators wound up (its own command, which the loop overwrote at
  every step, stuck at -1 in pitch): gimbals 0.2-0.3° → 6-14° (stop 10.5°), |ω| ≤ 0.3 → 1.8-3.8
  °/s in the last 2.4 s. The client now keeps pitch/yaw until the contact it measures (its cut);
  the loop stops at the physics step of the contact (motif 27). With bit 8, at the MEASURED
  contact (Landed outside PRELAUNCH, or Splashed: not the impossible demand, which a flight can
  produce) and while the client's write mask still allows pitch/yaw, the gimbals the loop leased at
  its last write stay **leased at that deflection** (motif 39, write state fallback,
  `gimbals_leased` > 0) instead of going back to the stock Lerp toward the AutoPilot's ctrlState.
  Held, not recentred: that deflection balanced the torque about the centre of mass at the
  contact step, so holding it changes nothing while the legs take the load, and a bounce resumes
  the law from its own last output. The hold writes no ctrlState (the AutoPilot keeps the pitch/yaw
  RCS and the roll), gives the differential throttles of the lateral force back to the main
  throttle at its first step (the client's cut acts at once), and only continues a lease: the
  client's write-off, a reference older than 0.3 s, the lease, the authority, a topology change or
  an unloaded vessel hand the gimbals back as before; the contact's own consequences (axis guards
  and their hold, a step not converged or approximate, the fly-by-wire order) do not.
- **Bit 16, the coast write bits.** The loop owns pitch/yaw in the COAST (step M5), and the coast is not the descent: the control surfaces' authority grows with
  q (6 MN·m on pitch above 60 kPa on a test booster), and the Python loop is heavy there (the
  reference's age passed 0.3 s in 10-34 % of the coast steps of five flights, in about 110 runs a
  coast). Without bit 16 a `write_mask` above 3 is refused exactly as before. With it the
  `write_mask` of `attitude_reference_v2` may also carry, **per reference**:
  - `4`, **surfaces out**: no control surface is engaged into the law for this reference
    (SurfaceModelV1 sees none of the loop's axes as owned, sanction bits 15-17); out, every
    surface is stock, and while the loop writes pitch/yaw option 1 holds it neutral. The
    loop flies the coast on RCS and wheels alone; the client stops setting the bit in the descent,
    where the surfaces engage one written step later. Motif 41.
  - `8`, **hold the reference**: the pitch/yaw channel keeps this reference up to its own validity
    (`ut_valid_until`; motif 2 still ends it) instead of falling back past 0.3 s (motif 26): a
    fallback would hand the gimbals and ctrlState to a kRPC AutoPilot whose integrators wound up
    while the loop wrote over it, and that AutoPilot holds the same stale target anyway.
    Motif 40 on every step the hold keeps the channel.
  Both bits are read through the options of the tick: withdrawn, bit 16 masks them out of the
  stored mask. Nothing else changes: blocking sets, write rules, neutralization, roll gate.
- **Bit 32, the RCS torque in flight.** Stock KSP fires an RCS module from `inputRot`, which
  `ModuleRCS.Update` -- the RENDER frame, not the physics step -- fills from `ctrlState` (each
  component zero below the module's `EPSILON`, 0.05 by default, proportional above): a command the
  loop writes at the fly-by-wire of physics step k fires from step k + 1 at the earliest, one step
  after the wheels and the leased gimbals, later when two physics steps share a frame. The INDI
  increment (target `M_d - M` from the served command) took the measured torque for that of the
  served command when it was that of the command before: with a dominant RCS column
  `u_k = u_{k-1} - u_{k-2} + c`, poles at +-60 deg on the unit circle, a SIX-step cycle (8.3 Hz) held
  at the +-1 bounds. A recorded flight (the loop flying the coast on RCS and wheels):
  `-1, -1, 0, +1, +1, 0` at +-697 kN.m for a demand of 40-60 kN.m, served at +-1 on 65 % of the
  steps, 1.56 t of propellant in the coast (the wheels at 0 from mid-coast: the battery drained by
  the cycle, back at the first step of thrust). With bit 32, at every Earlyish, per RCS module: the
  torque of its columns (the WLS's own, signed) at the command its next Update will make of the
  served `ctrlState` (enable flags, its `EPSILON`), minus their torque at the command it fired at the
  previous step (its private `inputRot`, read at that step's Earlyish: exact at any frame rate), is
  taken off the allocation target (`AttitudeInput.TorqueFree`, the free torque of lot 3; the law's
  maths is unchanged): the RCS lands on the torque the law wants when it fires, and the model's
  error stays in the increment (integral action kept). Nothing for a module whose model is
  approximate (precision mode, `fullThrust`), at the first step of an arming, after a topology change
  or a tick gap, at the Pump's fallback stage, or when `inputRot` cannot be read; frames carry
  capability bit 16 on the steps that used it. The in-flight torque is published implicitly:
  `torque_desired - torque - torque_alloc_target`. Nothing changes where the served and fired
  commands agree (both in the dead zone: the descent, where the gimbals hold everything).
- **Bit 64, the boostback write bit.** The loop owns pitch/yaw in the BOOSTBACK (step M6) while its gimbals are its actuator. Offline closed loop of the law flying four
  boostbacks of a test booster (08-09/10; autopilot `tools/ombre_bb_loi.py`): at full thrust it holds them
  as the tuned AutoPilot does and points better, on gimbals alone; in the throttle taper that ends
  them the gimbals' authority falls below the RCS's (about 5 % of full thrust) while the law keeps
  allocating them first (priority 1 against 3): they run to their stops (up to 39 % of the
  gimbal-samples), and their torque comes with its lateral force, torque / lever (15-35 kN, four times
  the RCS's for the same torque), in the last seconds before the cut. Without bit 64 a `write_mask`
  carrying 16 is refused exactly as before. With it the `write_mask` may also carry, **per reference**:
  - `16`, **gimbals lead**: the pitch/yaw channel writes only while its gimbals LEAD -- on body x AND
    z, the authority of the gimbal columns, `sum_j |B_aj| span_j` (the law's own alpha rule, a mapped
    module's unclamped columns), is above zero and at least that of the three ctrlState columns
    (`AttitudeWrite.GimbalsLead`); motif 42 while they do not. Once the channel has written under the
    bit and they stop leading, it does not write again while the references keep the bit (the latch,
    motif 43; a reference without the bit, or a new arming, clears it): the AutoPilot keeps the end of
    the boostback, and the client resets it as at any handback. Before the thrust arrives the gimbals
    do not lead either: the channel waits for them.
  Read through the options of the tick: withdrawn, bit 64 masks it out of the stored mask. Nothing
  else changes: blocking sets, write rules, neutralization, roll gate, contact hold.
- **Bit 128, the gimbals without thrust to neutral and their columns at the coming thrust.**
  Measured (autopilot study of 14/10, 82 flights): a test booster's gimbals sit at a stop 33 % of its coast
  under the loop; at the heavy booster's descent ignition they are at 78-100 % of their travel and the thrust
  brings a 1.0-3.7 MN.m kick for 0.4-0.9 s, |omega| times 2 to 4. Two causes, two parts:
  - **the law** (`AttitudeMath`, `AttitudeInput.TrimNullColumns` = the gimbal columns): a column whose own
    effect at full span is below `EffectFloor` (no thrust) had the floor's regularization weight, about
    1e-12: its KKT multiplier never passed the solver's tolerance, so the warm working set kept a dead
    gimbal at the bound it reached under thrust. With the bit such a gimbal column gets the zero-span weight
    `sqrt(gamma)`: decoupled from every torque row, the WLS puts it exactly at `u_pref`, neutral, within its
    box. Columns with an effect are untouched (bit for bit). Golden vectors of the law with it:
    `build/tests/golden/attitude_v1_golden_trim.json` (the autopilot's mirror replays them; the historic
    `attitude_v1_golden.json` does not change);
  - **the columns** (`AttitudeV1GimbalTrim.cs`, `GimbalSpool`): each engine of a gimbal's part is taken at
    the thrust its stock spool (`ModuleEngines.UpdateThrottle`: a Lerp of `engineAccelerationSpeed` or
    `engineDecelerationSpeed` per second toward `requestedThrottle`, or at once without
    `useEngineResponseTime` or with the alternate law) reaches over the gimbal's own response time (the time
    constant of its stock Lerp, `-1 / ln(1 - gimbalResponseSpeed dt)` steps; one step for an instant
    gimbal): finalThrust per unit of currentThrottle while it thrusts, else `MaxThrustOutputAtm` at the
    part's pressure without the limiter; never below finalThrust (a spool down keeps the realized columns,
    true over modelled effectiveness in (0, 1]). The gimbal columns (a mapped module's free and per-pivot
    columns too) are computed at those thrusts, and the torque that spool adds with the nozzles where they
    are, `sum r x F` at the expected thrust minus at finalThrust (the misalignment of the thrust line
    included), is taken off the allocation target (`AttitudeInput.TorqueFree`): the gimbals go to the trim
    of the coming thrust instead of running to their stops on the small columns of a spool start. The
    lateral-force geometry keeps finalThrust. Bit 16 of `write_mask` (option 64) reads these columns: under
    bit 128 the gimbals lead from the spool start.
  Frames carry capability bits 17 (a null gimbal column regularized) and 18 (gimbal columns at the coming
  thrust). Bench (`build/tests/GimbalTrimTests.cs`): KSP's spool step by step, the dead gimbal held at its
  bound without the bit and at neutral with it; a closed loop of a saturating burn, a coast and an ignition
  (heavy booster's numbers): the gimbals' torque at the ignition 0.92 MN.m without, 0.018 with, |omega|
  0.0024 against 0.00011 rad/s. When the AutoPilot owns the coast (gimbals parked at their stop by its
  saturated ctrlState) and the law takes the ignition, the spool's free torque commands them back from the
  first step (0.83 against 0.92 MN.m): the full gain needs the law to own the seconds before the ignition.
- **Bit 256, the free authority of the lateral force.** Measured on eight pad landings of the heavy booster
  (autopilot `attitude_translation.jsonl`, the last six seconds): the authority of mode bit 32 (the model's times the
  measured share) was 0 on 24-33 % of the translating steps, in three or four holes of 0.5-1 s, while the gimbals
  realized the commanded common (realized / commanded 0.96-1.02). The measured share projects the TOTAL gimbal
  deflection on the realized common; the law's attitude part (its largest column at 74-104 % of a 2-degree span on
  that booster, against a common of about a tenth of a degree) projects at -1.0 to -1.5 times the common whenever the
  nose turns toward the demand (the gimbals push the tail the other way): the share goes negative, the published
  authority to 0, and the client's final phase switched law at every hole (4 to 6 times in 6 s). With the bit, every
  planned step with the computed levers (mode bit 4, the joint allocation prepared) also solves the joint allocation
  ALONG the gap the nose does not give (this step's `WantX`, `WantZ`, unit), on a scratch copy (the step's own
  allocation, its outputs and the law's input are not touched), twice:
  - with the model's bounds (`along_model`);
  - with what the attitude leaves (`along_free`): each usable gimbal column's directional ranges for the common are
    the smaller of its range and the room its REALIZED attitude part (u0 before the shift minus the realized common of
    the previous written step, the law's own) leaves in its box divided by `frac_gimbal` (so the common keeps within
    both `frac_gimbal` of the range and that room; the range itself, to the bit, while the attitude leaves the room);
    each motif amplitude's bounds keep its realized attitude part (realized amplitude minus the previous feed-forward)
    plus the translation's within the symmetric half width, 0 always inside; the RCS columns are the joint's own (mode
    bit 16: the nozzles' headroom after the served rotation).

  The free authority is the model's (offset 25 of layout 3, before the bit-32 factor) times `along_free / along_model`
  bounded to [0, 1] (`FreeAuthorityRatio`): the model's when the attitude leaves the room, lower when the attitude takes
  the range the translation needs, never a share the attitude's own deflection turns negative. An attitude part OPPOSED
  to the gap frees range on that side. No gap this step (no request, mode bit 2 off, the nose gives it all): the ratio
  is 1 (`source` 2); a failed solve or a model that reaches nothing along the gap: 1 (`source` 3). Published at offset 3
  of the free block while the layer may act (as offset 1), else 0. Nothing else changes: the layer, the law, every frame
  but capability bit 19, every other return value. Pure maths in `JointTranslation.cs` (`JointTranslation.CopyInputs`,
  `AuthorityAlong`, the variables' `Lower` / `Upper`, -1 / 1 for every other caller) and `AttitudeTranslation.cs`
  (`FreeGimbalRanges`,
  `FreeDiffBounds`, `FreeRatio`, `FreeAuthorityRatio`), golden vectors `build/tests/golden/attitude_v1_golden_free.json`
  (the autopilot's mirror, `guidance/attitude_c_loi.py`, replays them bit for bit). Bench (`build/tests`, the heavy
  booster model at throttle 0.08): the hole -- the attitude part at -1.3 times the common on every gimbal: measured
  factor 0, free ratio 1; no attitude part: `along_free == along_model` in 40 directions; the attitude part along the
  gap up to the stops: the ratio falls monotonically to 0.

| Motif bit | Name (bit 1 only, informational) |
|---:|---|
| 32, 33, 34 | ctrlState column of body x (pitch), y (roll), z (yaw) frozen this step |
| 35 | control surfaces held neutral this step |
| 36 | roll not written: a surface answers the roll and is not held neutral |
| 39 | (bit 8 only) pitch/yaw gimbals held leased at the measured contact |
| 40 | (bit 16, `write_mask` 8 only) pitch/yaw kept on a reference older than 0.3 s |
| 41 | (bit 16, `write_mask` 4 only) the client's write mask holds the surfaces out of the law |
| 42 | (bit 64, `write_mask` 16 only) pitch/yaw not written: the gimbals do not lead the ctrlState channel |
| 43 | (bit 64, `write_mask` 16 only) pitch/yaw not written: the gimbals stopped leading after a write (latched) |

**Evidence block** (bit 2). The `attitude_translation_v1` return of the mode's layout is padded
with `NaN` to 32 values (layout 3's length), then `protocol (1), schema (1), n` and `n` values,
whatever the mode. Fields are only ever appended; map them by name with
`attitude_layout_v1("translation_evidence")`, never by a copied index:

| Field | Meaning |
|---|---|
| `model_authority_ms2` | the model's lateral authority this step (NaN: the layer did not compute it) |
| `measured_share` | Σ u·c / Σ c² once evidence (NaN: none) |
| `evidence_deg2` | Σ c² mean, aged to this step |
| `evidence_min_deg2` | the evidence threshold, (0.05°)² per gimbal column |
| `evidence_age_s` | game seconds since the last sample (NaN: never) |
| `factor_unaged` | the factor before an earlier change |
| `factor` | the aged factor, applied to the model's authority (with mode bit 32) |
| `servable_authority_ms2` | = offset 1: model × factor while the layer may act, else 0 |
| `aging_tau_s` | τ of the forgetting and of the aging |
| `attitude_tick`, `ut` | the step these values belong to |

**Free block** (bit 256). The `attitude_translation_v1` return of the mode's layout is padded with `NaN` to 32
values, then the evidence block (always there under bit 256; its values `NaN` without bit 2), then `protocol (1),
schema (1), n` and `n` values. Fields are only ever appended; map them by name with
`attitude_layout_v1("translation_free")`:

| Field | Meaning |
|---|---|
| `free_authority_ms2` | model x ratio while the layer may act (as offset 1), else 0; NaN when not computed |
| `ratio` | `along_free / along_model` in [0, 1]; 1 without a gap or after a failed solve; NaN when not computed |
| `model_authority_ms2` | the model's authority this step (offset 25 of layout 3) |
| `along_model_ms2`, `along_free_ms2` | the joint allocation's reach along the gap, with the model's bounds, then with what the attitude leaves |
| `direction_x`, `direction_z` | the gap's unit direction, body (NaN: none) |
| `source` | 0 not computed (no planned step with the computed levers), 1 along the gap, 2 no gap (ratio 1), 3 a solve failed (ratio 1) |
| `gimbal_attitude_max` | the largest realized attitude part of a usable gimbal column over its directional range |
| `diff_attitude_max` | the larger realized attitude part of the two motifs over the symmetric half width |
| `attitude_tick`, `ut` | the step these values belong to |

KSP (decompiled `Assembly-CSharp`): `ModuleControlSurface.FixedUpdate` calls
`FixedCtrlSurfaceUpdate`, which reads `vessel.ctrlState` pitch/yaw/roll through
`ignorePitch/Yaw/Roll` and multiplies the clamped command by `deflectionDirection` (and again
after the deploy angle), then `MoveTowards(deflection, action, actuatorSpeed·dt)`; the
constructor sets `deflectionDirection = 1` and nothing else writes it. kRPC 0.6.0 runs its RPCs
in `KRPC.Addon.FixedUpdate`. To verify in game: `tools/sol_attitude_v1.py --familles`
(autopilot repository).

### Main throttle at the physics step

```text
attitude_throttle_v1(token, sequence, kind, frame, parameters, ut_stamp, ut_valid_until) -> list[float]
    # layout attitude_throttle_v1 (protocol 1, schema 1, 39 values)
```

**Born closed**: refused with `[UNSUPPORTED_MODE]` unless option 512 of `attitude_options_v1` is set; without it
the loop's fly-by-wire link never touches `ctrlState.mainThrottle`. Every thrust was decided and written by the
client: 0.26-0.70 s from the order to the thrust, a cadence guard of 0.4-1.3 s at the descent ignition
the flip's throttle of calage computed on a state 0.2-0.7 s old (the cross velocity of the flip
14-40 m/s on 11 of 42 replayed separations). With the option the client arms an ORDER; at every Earlyish the loop
decides the main throttle of the step (after the law) and its fly-by-wire link, last in the chain after kRPC's
control inputs and AutoPilot, writes it into `ctrlState.mainThrottle` (`ModuleEngines.UpdateThrottle` reads
`mainThrottle x thrustPercentage / 100`, decompiled).

| kind | parameters | the throttle |
|---|---|---|
| 0 stop | none | nothing written: the client's throttle |
| 1 ramp | `u0, slope (1/s)` | `clamp01(u0 + slope (ut - ut_stamp))` |
| 2 pulse | `u, steps` | `u` for `steps` physics steps, then the client's |
| 3 cut when s = 0 | `u_before, u_after, a_x, a_y, a_z, c, velocity (0 surface, 1 orbital)` | `u_before` while `s = a . V + c > 0` (`a` in `frame`, `V` the vessel's `srf_velocity` or `obt_velocity`), `u_after` from the first step `s <= 0`, latched |
| 4 ignition when h <= h_ign(v) | `u_before, u_after, h_ref, c0, c1, c2` | `u_before` while `h > c0 + c1 v + c2 v^2` (`h = altitude - h_ref`, `v` the vertical speed), then `u_after`, latched |
| 5 the flip's calage | `b_x, b_y, b_z, h_x, h_y, h_z, slope, rcs_x, rcs_z, verdict` | see below |

Every kind but 0 ends with an earlier change's thrust guard, `threshold, chain steps`: an episode of thrust starts at the
first step written above 0; past `(chain + 1)` physics steps (plus `-ln(1 - threshold) / engineAccelerationSpeed`
for a spooling engine) a realized thrust of the main-throttle engines below `threshold x` the episode's smallest
throttle `x` their full thrust (for the guard, every IGNITED main-throttle engine counts, one flamed out for want of
propellant included: kRPC's `max_thrust` over the active engines, the client's own guard) trips the guard, latched for
the order (state 3: the client's throttle). The order
is valid until `ut_valid_until` (game time) and while the arming lives; a renewal of the same kind (a newer
`sequence`) keeps its runtime (episode, guard, a fired trigger), another kind or a stop starts afresh.

**The flip's calage (kind 5)** is the autopilot's `guidance/flip.decision_manette_calage` at the
physics step, on the loop's own quantities: the law's pointing error, pseudo-command and inertia; the external
torque `I w_dot_f - M_f` of its filters (the measure checked against kRPC's aerodynamic torque, slope
0.99-1.005); the RCS + wheels authority of the order (`NaN`: the loop's ctrlState columns); the gimbals'
authority at full main throttle (each gimbal module's columns at the full thrust of its part's engines, the law's
alpha rule over the span; finalThrust per unit of currentThrottle while thrusting, `MaxThrustOutputAtm` at the
part's pressure otherwise, limiter excluded, times `thrustPercentage`). In order: an unreadable RCS authority or
torque decides nothing (motif 11); the nose not on the side of the boostback direction `b` or its horizontal
part against the burn axis `h` (both in `frame`): 0 (motif 7); then an earlier change's branch `calage` (the aerodynamic torque
along the error opposes the correction more than the RCS + wheels can) or an earlier change's branch `saturation` on the law's
REAL pseudo-command (`max over x, z of (|I nu - M| - R) / R` beyond the law's guard ratio, 0.9): the smallest
throttle whose gimbals cover the whole aerodynamic torque, clamped to 1 (motifs 4, 5; otherwise 1 nul, 2 aide,
3 sous_rcs: 0; 6 sans_cardan: nothing); then an earlier change's guard of a push: the required throttle above 1 (motif 8), or
above the cost cap `slope x mass / (full thrust x lost fraction)` with the lost fraction
`(1 - max(0, n.b)) + max(0, up.(n - (n.b) b))` on the loop's own nose and local vertical (motif 9), or an
unreadable slope (motif 10): 0. A step without the law's decision (tick gap, filter restart) holds the last value
for at most `chain + 1` steps (state 2), then 0 (motif 12). `verdict` (an earlier change's, -1 not judged, 0 the AutoPilot, 1
the law) is published: the calage pushes under the law and under the AutoPilot alike.

**Where it may write**: armed (`mode=1`) with its fly-by-wire link on the vessel, at Earlyish (not in the pump's
fallback), out of warp; otherwise the order is blocked (state 5) and the client's throttle flies. **The client's
throttle is always the fallback**: the loop writes `ctrlState` per step, after kRPC's control inputs wrote the
client's last throttle into it; whenever it does not write (an order ended, the guard, a blocked step, the option
withdrawn), the client's throttle flies at once. **At the expiry of the arming's lease** while the loop wrote the
throttle at the last step, a lone link at the end of the vessel's fly-by-wire chain writes 0 until the throttle
kRPC serves (the client's) changes, a new arming of the vessel or the scene's end: kRPC keeps a disconnected
client's throttle, the loop gives it back at zero.

The reply: `accepted (1, or 0 for a sequence not newer), protocol, schema, kind, sequence` (the order now), then
`decide_kind, decide_sequence, state` (0 idle, 1 writing, 2 held, 3 guard, 4 ended, 5 blocked), `motif` (0 none,
1 nul, 2 aide, 3 sous_rcs, 4 calage, 5 saturation, 6 sans_cardan, 7 hemisphere, 8 hors_autorite, 9 cout,
10 sans_cout, 11 sans_mesure, 12 sans_loi, 13 garde_poussee, 14 schedule, 15 pulse, 16 avant, 17 declenche,
18 anneau: a ramp order took the reference ring's throttle),
`decided` (the last Earlyish's value, `NaN` none), `written, client_throttle` (the last fly-by-wire's, at
`fly_by_wire_tick`), `decide_tick, decide_ut, fly_by_wire_tick, guard_tripped, episode_on, episode_min,
episode_seen, fired, writes, held, unrealized, required, cost_cap, fraction_lost, m_par_nm, rcs_par_nm,
gimbal_authority_x_nm, gimbal_authority_z_nm, torque_ext_x_nm, torque_ext_z_nm, full_thrust_n, thrust_now_n,
mass_kg, dot_target, verdict, missed, attitude_tick`. Law frames carry capability bit 20 on the steps that decided
a value. The pure part is `Model/MainThrottle.cs`; its golden vectors
(`build/tests/golden/attitude_v1_golden_throttle.json`) are replayed by the autopilot's mirror.

### Roll pointed

```text
attitude_reference_v3(token, sequence, frame, dir_x, dir_y, dir_z, roll_mode, up_x, up_y, up_z,
                      omega_ff_x, omega_ff_y, omega_ff_z, ut_stamp, ut_valid_until,
                      omega_max_x, omega_max_y, omega_max_z, write_mask) -> int
```

**Born closed**: `roll_mode=1` is refused with `[UNSUPPORTED_MODE]` unless option 1024 of `attitude_options_v1` is
set; `roll_mode=0` is exactly `attitude_reference_v2` (the up vector ignored), and every V1/V2 reference clears a
roll target. The law's roll was rate damping only (`w_s = 0` on body y): to align the roll (the tower's pins at a
catch) the client handed the roll to the kRPC AutoPilot (`set_direction_and_up`), which aligned it from 14 to 39 deg
at RCS +-1 while the lateral force fell to 0.28-0.40 of its authority (the autopilot's). With `roll_mode=1` the
up vector (in `frame`, need not be unit nor across the nose) is carried to the body at every step; the roll error is
the rotation about the nose that brings the roof (body -z) onto the up vector's part across the nose,
`atan2(-u_x, -u_z)` (a positive rate about +y reduces a positive error); it goes into the law's error (published in
the frame's error y) and the roll follows the square-root reference of the other axes on its own authority and its
own AutoPilot limit (`omega_max_y`, else the scalar limit): `w_r,y = sat(sign(e) min(K_lin |e|, sqrt(2 eta alpha_y
|e|))) + w_ff - w_pch`, `nu_y = K_w,roll (w_r,y - w_y)`, served by the same allocation as the translation's columns
and written by the roll channel (write-mask bit 1, its guards and coupling rules). A frame that no longer converts or
an up vector along the nose (less than `AttitudeMath.RollTargetMinAcross`, 1e-3 of it, across the nose: the body
conversion is float, ~1e-7) leaves the roll damped for the step. Law frames carry capability bit 21 on the steps with
the roll target. Pure part `AttitudeMath.RollError` and `AttitudeInput.RollTargetValid` (born false: the law bit for
bit); golden vectors `build/tests/golden/attitude_v1_golden_roll.json`. The roll profile brakes on the modelled
roll authority: an RCS roll column overestimated (the autopilot's M3: x15-40 on a test booster) slows the
convergence and overshoots (closed loop of the tests: 22 deg for x20); measure the column before arming.

**Roll mode 2, the shadow** (option 1024 too): the same roll error, carried and computed the same way, goes into the
frame's error y (capability bit 21) while the law stays exactly mode 0's (`RollTargetValid` false: `AttitudeMath`
ignores `Error[1]` then). The client flies the roll with the AutoPilot as before and reads, frame by frame, the error
the law would have pointed on, against the AutoPilot's own roll error, and the roll's realized response under the
AutoPilot's commands (the frame's measured and modelled roll acceleration): the in-flight check of the geometry and of
the roll column before mode 1 is armed.

### Reference ring

```text
attitude_reference_ring_v1(token, sequence, frame, samples) -> list[float]
    # layout attitude_reference_ring_v1 (protocol 1, schema 1, 20 values)
```

**Born closed**: refused with `[UNSUPPORTED_MODE]` unless option 2048 of `attitude_options_v1` is set; without it
nothing of the ring runs. The client's reference reached the loop 60 ms late at the median, 80 ms at p95, up to
0.2 s (the study of 14/10), and the loop held it until the next one: the law followed a staircase, always late. A
guidance that knows where its reference goes can send it ahead, dated: `samples` is a flat list of 2 to 64 samples
`[ut, dir_x, dir_y, dir_z, a_x, a_y, a_z, u]` in `frame`, `ut` strictly increasing. Three channels, each finite in
every sample or `NaN` in every one: the wanted nose (any length but not null, normalized when stored, two
consecutive samples less than 90 deg apart), the lateral acceleration of the translation request (m/s^2), the
main throttle (0-1). Any other list is refused with its reason.

At every Earlyish whose UT lies in `[ut_first, ut_last]`, the segment `ut_k <= ut <= ut_k+1` (the first such)
gives `f = (ut - ut_k) / (ut_k+1 - ut_k)` and every channel the ring has: the nose by normalized linear
interpolation (nlerp), the rest linearly. Each consumer takes its channel only where it acts without a ring:

* the law's reference takes the ring's nose (in the ring's frame) instead of the standing reference's, while that
  reference is valid, and then serves **no omega_ff** (the ring is a position, never a rate);
* the lateral force takes the ring's acceleration instead of the live request's (mode, validity: the request's);
* a live ramp order of `attitude_throttle_v1` (kind 1) decides the ring's throttle instead of `u0 + slope (t -
  t0)`, motif 18, under every rule of option 512 (validity, an earlier change's guard, the fallback, the zero at the lease's expiry).

Outside the ring's span nothing is served: the loop is the loop without a ring. **The ring renews nothing**: neither
the arming's lease, nor the standing reference's validity, nor its age (the pitch/yaw write rule of 0.3 s, an earlier change's
hold). A `sequence` not newer reads (nothing changes); an empty `samples` clears the ring; arming the vessel or
withdrawing option 2048 clears it too.

The reply: `accepted (1, or 0 for a sequence not newer), protocol, schema, sequence, count, channels` (1 direction,
2 lateral, 4 throttle), `ut_first, ut_last` (the ring now), then the ring's value at the last Earlyish: `served`
(channels), `served_ut, segment, fraction, dir_x, dir_y, dir_z, a_x, a_y, a_z, u` (`NaN` where not served), and
`attitude_tick`. Law frames carry capability bit 22 on the steps the ring served a channel. The pure part is
`Model/ReferenceRing.cs`; its golden vectors (`build/tests/golden/attitude_v1_golden_ring.json`) are replayed by
the autopilot's mirror.

### Engine-by-engine allocation in shadow (step 1)

```text
attitude_allocation_v1(token) -> list[float]
    # block_protocol (1), block_schema (2; 1 before step 2), block_n, then the fields of layout attitude_allocation
attitude_allocation_frames_v1(persistent_id, since_tick=0, max_frames=64) -> list[float]
    # history_v1 of layout attitude_allocation_frames_v1 (protocol 1, schema 2), one frame per physics step
```

**Born closed, and a shadow**: nothing runs without option 4096 of `attitude_options_v1`; with it the loop computes
and publishes, every physics step, what an allocation of EVERY actuator would command, and writes nothing (the
replay's `--allocation-pair`: every other answer, every frame and the game state identical). The law's allocation
solves torques only; the lateral force is a layer in front of it (`attitude_translation_v1`) whose share collapses when
the gimbals serve the attitude. Here one problem holds them all:

* **columns**: the throttle command of every engine the differential may drive (ignited, operational, not a solid, not
  someone else's independent throttle; slope `K (1 - throttleMin) tp`, force along its realized thrust direction, torque
  at its nozzle centroid), the two axes of every usable gimbal module (the law's torque columns, the translation
  layer's force columns), the ctrlState pitch, roll and yaw (the law's columns: RCS and wheels), the RCS translation
  ctrlState X and Y;
* **rows** (body): `Fx, Fy` (axial)`, Fz, Mx` (pitch)`, My` (roll)`, Mz` (yaw);
* **the variable is each actuator's REALIZED change at a common horizon** `H`: KSP Lerps every actuator toward its
  command (the gimbal and the bridge's lease ramp by `gimbalResponseSpeed dt`, the engine spool by
  `engineAccelerationSpeed dt` up and `engineDecelerationSpeed dt` down, at once without the response time or with the
  alternate law); held `H` steps, a command `c` realizes `phi (c - u0)`, `phi = 1 - (1 - f)^H` of its side. The box of
  each variable is exact, every row linear, and the wrench rows hold on the realized state (a common tilt and the
  differential that cancels it balanced where they ARE). `H` is the largest time constant of the actuators present
  (the slowest realizes `1 - 1/e`); RCS and wheels at `phi = 1`; the command is `u0 + x / phi`;
* **strict priorities**: (1) the axial force D asks (every engine at the served main throttle, realized at `H`), (2)
  pitch and yaw (the law's `M_d - M`), (3) the lateral force of the live translation request (the gap the nose does
  not give, as the translation layer computes it), only while one is live, (4) roll. A joint solve first (every row
  nearly an equality); when it meets every row it is the answer (`stages` 0, the usual case); otherwise a cascade in
  which each earlier level is held, nearly as an equality (weight 1e9 in shares of authority), at what it achieved;
* each stage is a box-constrained regularized least squares solved by a primal active set through the 6 x 6 matrix
  `diag(q) + A_F D^-2 A_F^T` (Woodbury): `O(36 n)` per iteration. Regularization only chooses among exact solutions
  (the joint translation's `SqrtGamma`, the law's priorities: gimbals 1, ctrlState 3, the throttles the translation's
  differential priority); preferred point: throttles at the main throttle, gimbals at neutral, ctrlState at 0;
* **authority**, for the solver: the largest lateral acceleration along body `+x, -x, +z, -z` with the axial force and
  the pitch/yaw torque held as equalities, roll free, at steady state: `free_*` from the realized state with the law's
  torque target (what the attitude leaves), `model_*` from the trim (throttles at a main-throttle level, gimbals at
  neutral, no torque wanted) at the current main throttle (`model_now_ms2`, at `model_now_throttle`) and at `k / 4`,
  the gimbal columns scaled by that level's thrust. One authority solve every second step, round robin (`free_age_steps`,
  `model_age_steps`: the oldest entry's age).

The block (`state`: 0 not computed, 1 solved, 2 the law did not run: no torque target, authorities only, 3 no
actuator; `reasons`: `bits_v1("attitude_allocation.reasons")` -- 1 no law target, 2 no actuator, 4 lateral demand
with the nose too far from the vertical, 8 not converged, 16 RCS columns approximate, 32/64/128/256 axial / pitch-yaw /
lateral / roll limited, 512 an RCS command inside ModuleRCS's dead zone (EPSILON), 1024 a jitter on the 6 x 6, 2048 no
live lateral demand): the cascade (`stages`, `iterations`, `converged`), the sizes, the horizon, main throttle,
thrust, mass, the lateral demand (`want_*`) and the realized lateral acceleration now, per row the wanted realized
increment (`target_*`, `NaN` for a row out), what the allocation achieves (`achieved_*`) and the row's authority at
full span (`authority_*`), the lateral force and the pitch/yaw torque by family (gimbals, throttles, RCS), the
throttle commands' range, the largest gimbal share of its range, the largest ctrlState command, the RCS channels in
the dead zone, the free and model authorities, and `cost_us` (the snapshot and the solves of this step). Frames:
the same fields after `protocol, schema, attitude_tick, ut, persistent_id`, then per engine `flight_id,
command_realized, command, realized_change, phi, slope_n`, per gimbal module `flight_id, ordinal, realized_x_deg,
realized_y_deg, command_x_deg, command_y_deg, phi, force_per_deg_n`, the ctrlState served and commanded (pitch, roll,
yaw, X, Y), the master tick. Law frames carry capability bit 23 on the steps it solved. The pure part is
`Model/EngineAllocation.cs` (`build/tests/EngineAllocationTests.cs`).

### Engine-by-engine allocation, writing (step 2)

**Born closed**: option 8192 of `attitude_options_v1` (implies 4096; supported options 16383). On every physics step
where the pitch/yaw channel writes and the allocation's own solve of THIS step is sound, the allocation above WRITES in
place of the law's allocation and of the lateral-force layer:

* at Earlyish, every gimbal module of the allocation leased at its command (the loop's own authority and pivots, as the
  law's write); the ctrlState pitch / roll / yaw through the law's own fly-by-wire path (frozen axes of option 1 not
  written, the roll only when the loop writes it); the layer does not write (translation reason 20
  `served_by_allocation`; its return and published authority unchanged);
* at the fly-by-wire, after option 512's main throttle and before the layer: the throttle of every engine it drives,
  independent under the loop's lease, at `main + kappa (c - main)` (`main` the main throttle served this step, `kappa`
  keeping every engine within [0, 1]), and ctrlState `X` / `Y`.

Its solve when writing is the shadow's (horizon `H`) plus: the ctrlState axes the loop may not write held where they
are (option 1's frozen axes; the roll column and row when the loop does not write the roll), and ModuleRCS's DEAD ZONE
in the command -- an RCS-only channel (X / Y always, the rotation channels when no wheel or surface shares their
column) starts from what the RCS realizes of its served command (`0` inside `EPSILON`), and a command strictly inside
the zone is snapped to `0` (below `EPSILON / 2`) or `+-EPSILON`, held, and the allocation solved again so the other
actuators take the rest (`dead_zone_snapped`, allocation reason 4096). Every second step with a live demand it also
computes the free authority ALONG the demand (`free_demand_ms2`: the largest lateral acceleration along the demand's
direction with the axial force and the law's pitch/yaw torque held, plus the realized one along it), which the
autopilot's PF reads in place of an earlier change's while the allocation writes.

**Fallback without a jump**: a solve not solved, not converged, axial- or pitch/yaw-limited (a saturation), not of
this step, a lease refused at its last write, a gimbal the law drives missing from it, or an exception: the law and the
layer write that step, from the realized state. What they do not write themselves is handed back by decay (the
allocation's throttle offsets and `X` / `Y` written `exp(-1/H)` smaller each step, given back below `TargetTolerance`;
at once when the layer writes them). After a fallback the allocation writes again after `resume_steps` = ceil(`H`)
sound solves in a row. Releasing the authority, the contact hold, a missed fly-by-wire, option 8192 set or taken off:
every lease of its own given back at once.

The block's schema 2 appends after `ut` (the frames' schema 2, after the fields in their header): `write_state` (0 off
-- the option off or the channel not writing --, 1 written, 2 fallback), `fallback_reasons`
(`bits_v1("attitude_allocation.fallbacks")`: 1 not_solved, 2 not_converged, 4 saturated, 8 stale, 16 lease, 32
gimbal_missing, 64 exception, 128 resuming), `write_streak`, `resume_steps`, `write_count`, `fallback_count`,
`dead_zone_snapped`, `free_demand_ms2`, `free_demand_age_steps`, `fbw_kappa` (the last fly-by-wire's), `lease_failures`,
`decay_steps`, `missed_writes` (`write_state` 0 and `NaN` without option 8192). Law frames carry capability bit 24 on
the steps it wrote. The rule is `EngineAllocation.AllocationWriteRule` (pure; `build/tests/EngineAllocationWriteTests.cs`,
golden vectors `build/tests/golden/attitude_v1_golden_allocation.json`); the replay's variant `d264w` exercises the
write, a forced saturation, the decay and the resume.

### The RCS as ModuleRCS fires it

**Born closed**: option 16384 of `attitude_options_v1` (supported options 32767). Without it nothing below runs and every
frame, column and command is the one of before, bit for bit; the law (`AttitudeMath.Step`), its B, its alpha and its
allocation are never touched, with or without it.

`ModuleRCS` (KSP 1.12.5, decompiled; `ModuleRCSFX` inherits both methods) fires every nozzle of a module on ONE rotation
vector, `inputRot = rotation x (pitch, roll, yaw)` (each component zero unless enabled and below `EPSILON`), along
`inputRot x unit(ProjectOnPlane(r, inputRot))`, bounded at 1, nothing at a fraction `<= EPSILON` (`CalculateThrust`):
a nozzle fires at `|inputRot|` times its alignment with the tangent of the rotation about the commanded axis through
the CoM. The torque of a combined command is NOT the sum of the per-axis columns the law (and an earlier change's in-flight torque)
use. On the heavy booster (ring of RCS ~23 radii above the CoM, coasts of five flights) a pure roll gives its column
(0.2486 rad/s^2 measured and predicted), pitch/yaw alone theirs, but a roll beside pitch/yaw above the dead zone gives
0.07 of its column and the pitch/yaw 1.5-1.7 times theirs: the law's pitch/yaw chattered at the period of two steps
whenever the roll commanded, its roll overshot.

With the option, at every step: the nozzles of every RCS module of the cache are read (the conditions of
`AddRcsColumns`; not in precision mode, which the rule does not carry); option 32's in-flight torque is the combined
rule's (`Torque(next) - Torque(fired)` per module); and at the roll's write the ctrlState command is the one, of the
law's command, the same with its roll held and the same with its pitch/yaw held (the latter only when the loop writes
pitch/yaw this step), whose torque by the combined rule (plus the linear rest of the ctrlState columns: wheels) is
nearest, in the law's own metric (`sum_a (Wv_a / I_a x error_a)^2`), the torque the law's INDI expects: the served
command's by the combined rule plus the increment through its columns. The cost of holding a part again is counted for
every step it has already waited (`1 + steps held in a row`: no axis starves); the law's command on a tie, then pitch/yaw
held. A held part is written just under the RCS dead zone (the smallest `EPSILON` of the modules that enable it, less
1e-5): the RCS ignores it, the wheels and the other ctrlState users still get it (capability bit 26: the roll held, 27:
the pitch/yaw held). Capability bit 25: the nozzles were modelled. `RcsCombined.cs` (pure; golden vectors
`build/tests/golden/attitude_v1_golden_rcs.json`), `AttitudeV1RcsCombined.cs`. A combination the RCS answers smoothly is
kept; one that jumps (the heavy booster's) is not. On a vessel whose roll is a wheel's and whose RCS cannot roll but
sprays pitch/yaw when a roll is combined (the replay's radial quad, variant `d267`) the RCS is kept for pitch/yaw and the
wheel gets the roll under the dead zone only: the option is for vessels whose RCS holds the roll.

### Effector registry (refactor R1, born closed)

```text
attitude_effectors_v1(token, mode) -> list[float]
attitude_effectors_read_v1(persistent_id) -> list[float]
```

**Born closed**: every arming resets it to 0, and with 0 every frame, return and write is the one
of the build before (proven by the maintainer's replay harness). `mode` 1 arms it for this arming, 0
disarms it; other modes are refused. The reply is `accepted (1), table protocol (1), mode now,
attitude tick`.

The registry gives every column of the allocation a **model status** and sanctions a family of
actuators only on its own columns, never the vessel (Simplex/RTA per actuator, audit C §3.3,
§4.2):

| Status | Meaning | Action |
|---|---|---|
| `0` exact | the column models what the actuator does: gimbals, RCS and reaction wheels outside the cases below, the differential motifs. RCS in **precision mode without `useLever`** is exact too: KSP multiplies each nozzle's thrust by `precisionFactor` after the same clamp, so the column is scaled by it | allocated |
| `1` measured | a scale measured in this flight (reserved; SurfaceModelV1's scale is a guard, not a measured column) | allocated |
| `2` approximate | an upper bound of the real effectiveness on its own axis: RCS in precision mode **with** `useLever` (thrust divided by the lever distance when above 1) | allocated (`action` 2, bounded), under the per-axis residual guard |
| `3` unmodeled | no model, or not a bound: control surfaces (`GetPotentialTorque` is a torque times a lever), RCS with `fullThrust`, and the ctrlState write path while the fly-by-wire order is not verified | the effector is neutralized while the loop writes an axis it answers (surfaces: `deflectionDirection = 0` for the physics step, as option 1); when it cannot be, **only the ctrlState axes it answers** are frozen (B = 0, bounds at the served u0, not written); all three for the write path |

The registry implies the mechanics of option 1 (frames carry capability bits 11 and 14, the
motifs 13, 14 and 20 are informational, the surfaces leave B and are neutralized), with these
decisions instead of option 1's "13 or 20 freezes the three ctrlState axes".

**Authority per family**, computed every step from the columns, never a threshold:
`A_f,a = Σ_j |B_a,j| · (u_max,j − u_min,j)/2` over the family's columns (0 for a frozen one), in
N·m on body axis `a`, and `α_f,a = A_f,a / I_a` in rad/s². The surfaces' is published from
`GetPotentialTorque` (dynamic pressure and Mach dependent, status unmodeled), for comparison only.

`attitude_effectors_read_v1(persistent_id)` returns the table of the last physics step, in one
layout whatever the mode (`attitude_effectors_v1`, protocol 1, schema 1): NaN and no column rows
while the registry is off or the vessel is not armed.

| Part | Fields |
|---|---|
| header (10) | `protocol`, `schema`, `enabled`, `attitude_tick`, `family_count` (5), `family_stride` (12), `column_count`, `column_stride` (10), `frozen_axes` (bit 0 pitch, 1 roll, 2 yaw), `surfaces_neutralized` |
| family row (12), families 0 `gimbal`, 1 `rcs`, 2 `wheel`, 3 `surface`, 4 `diff_motif` | `family`, `status` (−1 absent), `modules`, `scale` (the RCS precision factor applied, else 1), `authority_x/y/z_nm`, `alpha_x/y/z_rad_s2`, `columns`, `frozen_columns` |
| column row (10), one per allocation column | `column`, `kind` (1 gimbal, 3 ctrlState, 4 differential motif), `family`, `axis`, `status`, `action` (0 allocated, 1 frozen, 2 bounded), `b_x`, `b_y`, `b_z` (N·m per unit), `half_span` |

## Engagement only on the axes the loop owns

Armed, a surface is engaged only when the loop **owns every axis it needs**: each body axis its
column contributes to (`SurfaceModel.ContributedAxes`, an earlier change's) and each ctrlState axis its
command answers (`CommandedAxes`: the linear coefficients of its command law, pitch, roll, yaw,
above 1e-3 of their norm) — bit 0 pitch x, 1 roll y, 2 yaw z for both. An axis is owned when the
loop's own fly-by-wire link **wrote it at the previous physics step** and it is still in the arm
mask and the client's write mask now (`AttitudeWrite.LoopOwnedAxes`; none while that mask
carries bit 4 under option 16, `AttitudeWrite.SurfaceOwnedAxes`); `sanctions` bits
32768/65536/131072 say which are not (armed only). The previous step's writes are the only ones
known in time: the engagement feeds the law (its columns, its M, M_free), and this step's write
decision comes after the law. A surface is so never engaged before the loop has written its axes
— one written step of proof, during which option 1 holds it neutral if the loop writes pitch/yaw
— and a write the loop refuses at the same step (law not computed, an axis guard, contact,
authority) costs that one physics step at most: the surface moves at most `actuatorSpeed × dt`
toward the other regulator's command, then it is out from the next step.

Why (a recorded flight): armed with κ proven, the four grid fins of a test booster
were engaged through the whole coast while the kRPC AutoPilot wrote pitch/yaw and the loop only
the roll. The engagement lifted the roll gate of option 1 (the loop wrote the roll in the coast)
and the law counted as its own actuator a torque the AutoPilot commanded. Out, a surface is stock
again — it follows the served ctrlState, the roll gate and the neutralization of option 1 apply —
so the coast is the shadow's. In the descent, where the loop writes the three axes, the fins
engage one step after the loop's first write.

At an engagement or a disengagement the law's M changes **definition** (the surface's realized
torque, which acted all along, enters or leaves it): `AttitudeLawState.ShiftTorque` moves the
torque filter's memory and the previous filtered torque by the change (H(z) has a unit DC gain), so
the allocation target M_d − M and the INDI residual take no step; the published residual's filter
(the surfaces outside M) moves by the opposite change. Without it the target would jump by minus
the surfaces' torque (0.04-0.25 MN.m for a test booster's fins at the PDI of the shadow flights)
and relax over H(z)'s time.
