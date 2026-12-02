# SurfaceModelV1: the control surfaces as a modeled actuator

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

The exact replica of KSP's control surfaces (command law, deflection, lift and drag) for AttitudeV1: in shadow, or as an actuator of the law; with its physical slope κ and a roll excitation that proves κ on roll.

## At a glance

| | |
|---|---|
| **What it does** | Models every `ModuleControlSurface` of a vessel as KSP computes it, publishes the replica against the game (`surface_model_v1`), the slope κ (`surface_kappa_v1`), and lets the law allocate the surfaces (`attitude_surfaces_v1` mode 2). |
| **Procedures** | The [table](#procedures) below: `attitude_surfaces_v1`, `surface_model_v1`, `surface_kappa_v1`, `attitude_surfaces_roll_v1`. |
| **Writes in game** | Only `attitude_surfaces_v1` mode 2 (armed: the surfaces become an actuator of the law, written through `ctrlState`; arm it with the flag 4) and the roll window of `attitude_surfaces_roll_v1`; `surface_model_v1` and `surface_kappa_v1` read. |
| **Layouts** | `surface_model_v1`, `attitude_surfaces_v1`, `surface_kappa_v1`, `attitude_surfaces_roll_v1`. |
| **Born closed** | Mode 0 at every arming; no roll window before the first `attitude_surfaces_roll_v1` call, and every arming closes it. |
| **Refusals** | `[UNSUPPORTED_MODE]` (a mode this build lacks), the token codes of AttitudeV1. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `SurfaceTests`, `SurfaceLoopTests`, `SurfaceKappaTests`, `SurfaceKappaRollTests`, `SurfaceOwnershipTests`; the maintainer's replay harness (not shipped) (surface modes, reads, κ). |

```python
pid = conn.ident.vessel_ids(conn.space_center.active_vessel).split("\t")[0]
model = conn.control.surface_model_v1(pid)       # read-only; decode with conn.bridge.layout_v1("surface_model_v1")
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `attitude_surfaces_v1(token, mode)` / `surface_model_v1(persistent_id)` / `surface_kappa_v1(persistent_id)` | `list[float]` | Lot 3 (3.1), born closed (0 at every arming): SurfaceModelV1, the exact replica of the stock control surfaces, in shadow (1) or as an actuator of the law (2); (mode flag 8): its physical slope kappa, [below](#surfacemodelv1-control-surfaces-as-a-modeled-actuator-lot-3-31-born-closed). |
| `attitude_surfaces_roll_v1(token, ut_until)` | `list[float]` | born closed (no window before the first call, every arming closes it): the client's window for the roll excitation that proves κ on roll, and its state, [below](#roll-excitation-of-born-closed). |

## SurfaceModelV1: control surfaces as a modeled actuator (lot 3, 3.1, born closed)

```text
attitude_surfaces_v1(token, mode) -> list[float]
surface_model_v1(persistent_id) -> list[float]
```

**Born closed**: every arming resets it to 0, its response-lag evidence to none and its scale
guard to k = 1 with no evidence (mono-flight: nothing carries over to the next arming, let alone
the next flight); with 0 every frame, return and write is the one of the build before (proven by
the maintainer's replay harness). Other modes are refused (`[UNSUPPORTED_MODE]`). The reply is
`accepted (1), protocol (1), mode now, surfaces answering a ctrlState axis, of which modeled,
attitude tick` (NaN counts while the vessel is not loaded).

**Units, the mode flag 4 (born closed).** The replica works in KSP's own force unit, the
**kilonewton**: the module's `Qlift`/`Qdrag` are in Pa, but `liftForce`/`dragForce` go to the
part's rigidbody, whose mass is in tonnes, as engine thrust (`finalThrust`, kN) does. Every
other torque of the law is converted to N.m (engines, RCS, wheels: × 1000). Up to `ad35d85` the
surfaces' realized torque, sub-columns, free torque, authority and residual input entered the
law — and the publication — in kN.m, **1000 times too small**: in the first armed flight
(a recorded flight) the measured angular acceleration is RCS + wheel + 870-1030 ×
the replica's fin torque, and the loop's roll, written in the coast once the fins were engaged,
fell into a saturated 3 Hz cycle as soon as the true-to-modeled ratio of the ctrlState column
passed 2 (q ≈ 7 kPa). Mode 1 or 2 **ORed with 4** (5 shadow, 6 armed) multiplies them by 1000 where
they enter the law (`SurfaceModel.LawTorqueScale`) and in the publication (forces in N, torques,
columns, free torque and authority in N.m); `mode` (reply and header) carries the flag. The
replica, its identity and its scale guard are unit-free and unchanged. Without the flag every
answer is the build before's, bit for bit (the `surfaces`, `surfaces,d161` and
`surfaces,scale04` replays compared with the build before). A client must not arm mode 2 without it.

**The replica.** For every `ModuleControlSurface` of the vessel that is EXACTLY that class, not a
rotor blade (`displaceVelocity`), without node lift, with its protected members found, the plugin
reproduces what the module's own `FixedUpdate` does (KSP 1.12.5, decompiled): the command law of
`FixedCtrlSurfaceUpdate` (projection of `R_ref (pitch, 0, yaw)` on the hinge, sign flip when the
CoM is below the surface, the roll heuristic, `deflectionDirection`, `ctrlSurfaceRange`,
`authorityLimiter`, the deploy term, the clamps), the actuator (`MoveTowards`, or `Lerp` with
`useExponentialSpeed`, at `actuatorSpeed`), and the forces (`GetLiftVector` on the fixed part
`1 − ctrlSurfaceArea` and on the moving part turned by the deflection about the hinge,
`GetDragVector` likewise, `perpendicularOnly`; a surface with mission adjusters is not modeled). The module's
`deflectionLiftCoeff` and `ctrlSurfaceRange` are read live: KRE's `ModuleDeployableAero` sets them
to 0.0001 while the fins are folded.

**When.** At the end of every physics step (`BetterLateThanNever`, after every part's
`FixedUpdate`, before the physics moves anything) the plugin reads each module's own values of
the step (`deflection`, `action`, `nVel`, `Qlift`, `Qdrag`, `liftForce`, `dragForce`; Mach as the
module read it, kept at `Earlyish` because FlightIntegrator rewrites `part.machNumber` after the
parts) and computes:

- the **identity** of the replica: `(|L_model − L_real| + |D_model − D_real|) / (|L_real| + |D_real|)`,
  judged above 1 N; a surface off by more than 1e-3 for 5 judged steps is sanctioned for the
  arming (a mod or a patch that does not follow the stock module). The replica's moving part is
  turned or not (`rotated`) as the module has it: the module's own test
  `ctrlSurface.localRotation != neutral`, evaluated by Unity's own operator (`Quaternion.Dot`,
  a float32 method, then `> 0.999999f`; not turned below about 0.16°). An inline copy of that
  test, compared without the float rounding of `Dot`'s return, disagreed with the module in the
  half-ulp band above the threshold (3 one-step identities of 0.19-0.37 in recorded
  flight);
- the **command law**: the module's `action` against the replica's target from this step's
  ctrlState and from the previous step's, and whether this step's surface answered this step's
  fly-by-wire (open point: the parts' `FixedUpdate` against `FlightInputHandler.FixedUpdate`). A
  surface held neutral answers nothing, so with the loop armed the fly-by-wire callback also notes
  each module's `liftForce`: equal to this step's value, the module ran before the callback;
  equal to the previous one while the force moved, after it;
- per surface, body frame: the realized torque about the CoM (lift at `CoLOffset`, drag at
  `CoPOffset`), the exact **column** dM/dδ (central differences ±0.1° of the same replica) and the
  **command gain** dδ_target/d(pitch, roll, yaw);
- the **scale guard** per body axis: `k = Σ ΔM_real ΔM_pred / Σ ΔM_pred²` (forgetting 0.995 per
  step), ΔM_pred the model's torque increment over the step (predicted deflection minus the
  previous one, at this step's flow), ΔM_real the realized torque minus the model at the previous
  deflection; each model torque in the state the module has at that deflection (the previous
  capture's `rotated`, and the module's test on the rotation it would set for the predicted one:
  — always turned, a fin resting under the threshold added −column × δ to every ΔM_real; a
  surface the step leaves at the same float deflection keeps its state). **A step counts on an
  axis only when it is predicted to the replica's precision**: its uncertainty U, the sum
  over the surfaces of the replica's measured mismatch at the realized state (realized torque
  minus the model at the realized deflection and `rotated`), of |column| × the deflection's
  resolution (the module's float `action` against the replica's target, plus one float spacing
  of the deflections), and, for a surface that moves within Unity's **rotation band**, of its
  whole turned-state jump (the model turned minus not turned), must be below 1e-3 (the identity
  tolerance) of |ΔM_pred|. The rotation band is computed from Unity's test (`Dot > 0.999999f`) and
  the float spacing below 1 (2⁻²⁴): the exact flip is at 0.1607°, and four float roundings of
  unit quaternions (the stored neutral, `AngleAxis`, the product, the transform's own storage of
  `localRotation`) put it anywhere in **0.1399-0.1791°** — there the module's turned state is not
  a function of δ, and the bare rotation `AngleAxis(δ) * neutral` the guard can test need not
  answer as the rotation the transform stored (a recorded flight, k_y
  1.000 → 0.503 on the roll axis's only counted step, two fins at ±0.157°; every move of k above
  0.003 in that flight fell on steps with a fin inside the band). No excitation share, no floor:
  a weakly excited axis simply gathers no evidence (k = 1, `scale_steps` 0). The increments and U
  are rotated to the body frame in double. After 25 counted steps, k outside [0.5, 2] trips the
  axis for the arming; with 25 counted steps and no trip the axis is **proven** (k = 1
  without evidence is not a proof; the armed mode engages nothing on an axis before). It is a
  **guard**, never an adaptation: B is not scaled by k. The column
  stays the turned replica's (a secant over the usual increments): under the threshold the
  module's force does not move with δ, and steps by about column × 0.16° (0.5 % of a 35° fin's
  authority) when it is crossed. Diagnostic (KSP.log only, the first three of an arming): a
  surface captured inside the band whose bare rotation tests otherwise than the stored one
  (`SurfaceModelV1: part … at … deg: the stored rotation tests …`).

**Mode 1 (shadow)**: all of this is published; nothing enters the law, nothing is written. The
law's residual is published next to the residual with the surfaces' realized torque taken off
(same filter, same increment form).

**Mode 2 (armed)** implies the family mechanics of `attitude_options_v1` bit 1. A surface is
**engaged** in a step when the same-step response is established (25 answers at least, 20 times
more than every other outcome), no scale axis is tripped, its replica holds (no strike in the
last capture), it was captured in the previous step and is not shielded, and **every body
axis its column contributes to is proven** in this arming: the axes whose column component (last
capture) is above 1e-3 (the identity tolerance) of the column's norm — whatever the command, a
surface's torque increment lies along its column, and below that share it is within the
replica's own precision. A surface is engaged as a whole (`deflectionDirection` is per module and
it answers every ctrlState axis at once), so an axis without proof keeps out every surface that
would act on it — held neutral exactly as with bit 1 — while the others are engaged: a grid fin
off the roll axis (its lift across the radius) has a roll share and waits for the roll proof; a
flap whose lift stays along the radius (hinge across it) has none. The guard counts its steps
whether the surfaces are engaged or not (shadow, the slews of a held surface back to neutral,
the steps the AutoPilot flies them): the proof is gathered in the same arming before the
engagement, and a held surface at rest adds none. An engaged surface
leaves the neutralization and the roll gate of bit 1; its sub-columns (column × gain, one per
ctrlState axis) are ADDED to the ctrlState columns of the allocation (the surfaces read the same
ctrlState as the RCS and the wheels: they are sub-columns of that variable, with their own status,
guard and publication), its realized torque joins the law's M, and the torque it adds anyway
while slewing toward the target of the served command (M_free) is taken off the allocation
target (`AttitudeInput.UseTorqueFree`, born false). Every other surface is held neutral exactly as
with bit 1. Frames carry capability bit 15 (`surface_model`) and the informational motifs 37
(`surfaces_engaged`) and 38 (`surface_sanction`: a family condition holds surfaces back, armed
an axis not proven yet included); the effector registry, when armed, gives the engaged surfaces
the status exact and their static authority.

`surface_model_v1(persistent_id)` returns the last capture, one layout whatever the mode
(`surface_model_v1`, protocol 1, schema 1): NaN and no rows while the model is off or the vessel
not armed. SI units except the authority limiter (%) — with the mode flag 4 only: without it the
forces (`*_n_*`) are KSP's kN and the torques, columns and authority (`*_nm_*`, `column_nm_rad_*`)
kN.m.

| Part | Fields |
|---|---|
| header (50) | `protocol`, `schema`, `enabled`, `mode`, `attitude_tick`, `ut`, `physics_dt`, `vessel_persistent_id`, `surface_count`, `row_stride` (48), `modeled`, `engaged`, `neutralized`, `lag_same`, `lag_previous`, `lag_neither`, `lag_established`, `identity_max`, `identity_judged`, `sanctions` (bits 1/2/4 scale x/y/z, 8 lag, 16 identity, 32 not armed, 64/128/256 scale x/y/z not proven — fewer than 25 counted steps, armed only; 262144/524288/1048576 a surface's command pushes against the other effectors on pitch/roll/yaw, mode flag 64 armed only; 2097152 at least one surface held neutral by that verdict at this step, mode flag 512), `scale_k_x/y/z`, `scale_steps_x/y/z`, `torque_realized_nm_x/y/z`, `torque_free_nm_x/y/z`, `residual_law_rad_s2_x/y/z`, `residual_surfaces_rad_s2_x/y/z`, `residual_surfaces_f_rad_s2_x/y/z`, `authority_nm_x/y/z` (static, per unit of command), `ctrl_pitch`, `ctrl_roll`, `ctrl_yaw` (the captured step's), `earlyish_tick`, `probe_same`, `probe_previous` |
| row (48), one per control surface | `part_persistent_id`, `module_index`, `status` (0 exact, 3 unmodeled), `reasons` (bits 1 subclass, 2 rotor, 4 adjusters, 8 reflection, 16 no transform, 32 node lift, 64 shielded, 128 identity, 256 not captured), `axes`, `engaged`, `neutralized`, `shielded`, `deflection_rad`, `deflection_previous_rad`, `action_rad`, `target_same_rad`, `target_previous_rad`, `target_nominal_rad`, `predicted_same_rad`, `predicted_previous_rad`, `lag_outcome` (−1 not told, 0 same step, 1 previous step, 2 neither), `rate_rad_s`, `range_rad`, `authority_limiter_pct`, `deflection_direction`, `q_lift_pa`, `q_drag_pa`, `mach`, `rotated`, `force_realized_n_x/y/z`, `force_model_n_x/y/z`, `identity`, `torque_realized_nm_x/y/z`, `column_nm_rad_x/y/z`, `gain_pitch_rad`, `gain_roll_rad`, `gain_yaw_rad`, `identity_strikes`, `mach_source` (1 Earlyish, 2 after FlightIntegrator), `lift_coeff`, `area`, `drag_model`, `exponential`, `deploy_term_rad` |
| clock (1) | `master_tick` |

Validation, in three steps (plan 3.1): the identity below 1e-3 (replay, then every flight in
shadow); the command law on the ground (impulses of ctrlState, `action` against `target_same`,
the slope at `actuatorSpeed`, which step answered); the column in shadow in flight (ΔM over
consecutive steps against the column, the scale guard at 1). To verify in game:
`tools/sol_surfaces_v1.py` (autopilot repository).

**The physical slope κ, the mode flag 8 (born closed).** The identity and the scale guard
compare the replica with the module *in the same unit*: they could not see (k = 1.000 and
an identity of 2.6e-7 in the armed flight that took kN.m for N.m). κ asks the vessel itself:
per body axis, the slope of what the **measured** angular acceleration attributes to the
surfaces' deflections over the torque the law is given for them — 1 when the law's unit, levers
and frames are right, 1000 for an earlier change. Mode 1 or 2 ORed with 8 (with or without 4: 9, 10, 13, 14)
turns it on; `mode` carries the flag; 8 with mode 0 is refused. Per counted physics step, aligned
with the INDI (the same raw ω̇ and the same H(z) as the law, the same realized torques):

```text
y   = I (ω̇(t) − ω̇(t−1)) + Δ(ω_m × I ω_m) − ΔM_engines+RCS+wheels   (N.m, the law's realized torques)
x_δ = law scale × Σ over the modeled surfaces [T_i(t) − T_i(δ(t−1), flow(t))]   (law's unit)
x_n = 1000 × [ΔT_aero − Σ (the same deflection increments)]                     (N.m)
H(y) = κ H(x_δ) + c H(x_n) + e        (one regression per axis, H the law's low-pass, zero state)
```

`T_i` is a modeled surface's realized torque (its `liftForce` at the part's `CoLOffset`,
`dragForce` at `CoPOffset`), `T_i(δ(t−1), flow(t))` the replica at the previous deflection and
this step's flow (what the law's columns predict for the move), `T_aero` the whole vessel's
aerodynamic torque as the game applied it, read at the capture like kRPC's
`Flight.aerodynamic_torque` (every part's cube drag `−dragVectorDir × dragScalar` at its CoP, body
lift, every lifting surface's forces, the rigidbody angular drag), all body frame, double.
**Why these regressors** (a shadow flight, 50 Hz frames, the captures
and the kRPC aerodynamic torque of `dynamics_v3`): the fins' torque alone, in levels, has a slope
of 2.5 (x) / 3.5 (z) on I ω̇ − M — the hull's aerodynamic torque is correlated 0.80-0.87 with
it (both follow q and the angle of attack, and the AutoPilot's deflections follow them); with
the hull's torque as a regressor the fins' slope is 0.89 / 0.975 and the hull's 1.01-1.02. In
filtered increments the fins' total torque alone still gives 1.9-2.0 (2.2-4.1 while the RCS
maneuvers in the coast); with the hull, 1.025 ± 0.036 (x), 0.973 ± 0.025 (y), 1.005 ± 0.007 (z).
The fins' own flow-driven increment is the hull's twin (folded fins, range 1e-4°, gave slopes of
−5e5), hence the deflection-driven regressor for κ and everything else aerodynamic as one
nuisance with a free slope `c` (published: the readout's own scale, ≈ 1).

**The gyroscopic torque.** The vessel obeys Euler's equation, I ω̇ = M − ω × I ω: in the
FLIP of the a shadow flight (yaw rate up to 1.18 rad/s, roll rate
±0.05 rad/s) the pitch term (I_z − I_y) ω_y ω_z was 138 kN.m rms; regressing the measured I ω̇
on the realized RCS + wheel torque and the aerodynamic readout leaves 131 kN.m rms on x without
it and 3.6 kN.m with it (slope −0.998). Its increments followed the AutoPilot's pitch answers,
which the fins' deflections follow too: without the term κ_x read −0.69 after 4 batches and the
axis was declared out of tolerance for the whole arming. `y` adds the increment of the
gyroscopic torque at the step's mid rate ω_m = (ω(t) + ω(t−1)) / 2 (the rate the measured ω̇
spans; the flight's best fit), diagonal inertia, the law's own ω and I; a step needs the rates of
three consecutive ticks. Replayed offline on that flight's 50 Hz trace, κ_x is 1.000 ± 0.001.
The rms of its filtered increment is published (`rms_gyro_nm`).

What counts: a step whose ω̇ is valid (consecutive ticks, no warp, no topology change) and whose
capture of the previous step brought both increments, **once no engine torque has been in the
filter's memory for a batch** (the engines' realized torque is 10-100 times the fins' and its
error follows the same commands: its free slope was 1.06-1.13 in that flight), and, on an axis,
only while the modeled surfaces' static authority there is at least 1e-3 (the identity
tolerance) of the loop's whole authority on it (folded fins are 1e-8 of the RCS). The RCS and
the wheels stay at their realized torque.

Uncertainty and verdict, all computed: batches of `batch_steps` = ⌈ln(1000) / (ζ ω_c dt)⌉
counted steps (28 with the plan R2 gains: the time H(z) takes to forget an input to 1e-3);
κ's standard error is the **delete-one-batch jackknife** (exact from the batch sums; a batch that
alone carries the estimate makes its own deletion move κ); `tolerance` = t × SE, t Student's at
1 − 0.0005 with batches − 1 degrees of freedom (a decision is wrong once in a thousand). An axis
is **proven** while `[κ − t SE, κ + t SE]` lies inside the proof band [0.707, 1.414] (the scale
guard's band [0.5, 2] narrowed by a gain margin of √2; published as `band_min`/`band_max`
since schema 2). **Out of tolerance** — sticky for the arming, so that a real defect seen
once cannot hide behind later evidence — is judged on its own interval `[out_low, out_high]` =
κ ± t(ν) SE, entirely outside the band, with ν (`out_dof`) the jackknife's own degrees of freedom
its Satterthwaite (Bell-McCaffrey) count for one regressor and independent batches,
ν = (Σ p/(1−p))² / (Σ p²(1−2p)/(1−p)⁴ + (Σ p²/(1−p)²)²), p each batch's share of the deflection
regressor partialled out of the nuisance — batches − 1 for equal shares, down to 1 as one batch
carries everything. In flight 191445 the trip rested on 1.3 effective batches (the grid fins'
deployment slew) judged with 3 degrees of freedom; with unequal weights the t(batches − 1) rule
is wrong 2-6 times more often than 1e-3 (Monte Carlo), t(ν) is not. A proof is re-judged at every
batch and engages only while it holds, inside the margin of an earlier change: it keeps t(batches − 1)
(with ν, a test booster's weakly excited roll — 2.7 effective batches over a whole flight — would
never be proven). Since ν ≤ batches − 1 the out interval contains the proof interval: an axis is
never both. Both need 3 batches. A
strict `|κ − 1| ≤ t SE` is published (`consistent_with_one`) as a diagnostic only: with 10⁴
steps it would reject the flight's own 1-3 % physics residue. Reset at every arming, whenever
the model is switched on with the flag or its unit flag changes (a shadow → armed change keeps
it). Armed with the flag, a surface is engaged only when, besides **every axis its column
contributes to has κ proven** (`sanctions` bits 512/1024/2048 while not, 4096/8192/16384 out of
tolerance — an engaged surface then returns to the neutralization, for the arming). Armed, the
surfaces not engaged are held neutral and give no deflection: **prove κ in shadow first** (mode
13), then arm (14). A guard, never an adaptation: nothing is scaled by κ. Cost: one pass over the
vessel's parts per capture (published, `aero_cost_us_*`), nothing allocated per step.

**The leak gate of the counted steps, the mode flag 16 (born closed).** The measured
side subtracts the engines', RCS' and wheels' torque at its realized value and multiplies by the
inertia: a proportional error of either (ε on the realized torque, δ on the inertia) is collinear
with whatever moves together with the surfaces' deflections and reads as a bias, not as noise:
κ̂ = κ (1 + δ) + (δ + ε) β, β = Σ d m / Σ d² over the counted steps (d the filtered deflection
regressor, m the filtered increment of the non-surface realized torque; an earlier change's formula, where β
was the column ratio r of a roll command). A command excites the surfaces AND the RCS and wheels;
where the surfaces are weak — the flip, the low q of the coast — |β| is large: (in the
emulator, x/z of the coast alone out of tolerance with 1 % of inertia error), (the roll proven
at the flip on steps the surfaces barely carry). Mode 1 or 2 ORed with 8 **and** 16 (25, 26, 29, 30;
16 without 8 is refused) counts a step on an axis only while `|m| ≤ LeakMax |d|`, `LeakMax` =
1 / GainMargin² = 1/2 — the surfaces carry at least two thirds of the excited increment, an earlier change's
threshold — so that `|β| ≤ 1/2` by construction. Computed on the **realized** increments (the RCS
dead zone, the wheels' lag, every module's actual share), not on the columns: a test booster's
RCS + wheel roll column is 122 kN.m per unit while a command inside the RCS dead zone moves the
wheels' 30 kN.m only. `d` is compared in physical N.m (×1000 without the unit flag 4): the gate
must not depend on the very unit κ judges, or an earlier change's unit would refuse nearly every step and delay
its own detection. Replayed on ten flights of a test booster (07/10-09/10, the emulator), the
errors on four of them: RCS +10 % moves κ_x by 0.009-0.066 without the gate, by 0.001-0.006 with
it; wheels +10 % moves κ_y by 0.006-0.036 without it, 0.002-0.008 with it; x and z are still proven in the flip on all ten flights,
the roll on eight; every mutant (×1.5, ×0.6, ×2.5, ×0.4) stays out of tolerance or
unproven. The inertia's own error is multiplicative (κ (1 + δ)) and is no leak: κ_y stays at
0.92-0.98 with the gate. Changing the flag starts a fresh estimator. The roll excitation of an earlier change
counts as counted only the roll the gate let through. Published per axis since schema 3, flag or
not: `leak_gate`, `leak_refused` (steps the gate refused), `leak_beta` (β of the counted steps,
physical).

**Surfaces whose command pushes against the vessel, the mode flag 64 (born closed).** The gain
of a surface (`gain_*_rad`, the command law) is geometry only; its column follows the flow and changes sign between
nose first and engines first. Engaged, a surface mounted for the other flow is an actuator answering a command of the
wrong sign: its sub-column in the ctrlState column it shares with the RCS and the wheels cancels theirs. Mode 1 or 2
ORed with 64 (with or without the other flags; 64 with mode 0 is refused; `mode` carries it): armed, at every
engagement, a surface whose torque per command on a ctrlState axis (its column of the last capture on the body axis
times the **linear** gain of its command law, `TargetGradient` at zero command: never cut by a clamp of the served
command) has the sign opposite to the non-surface ctrlState column of that axis at the last tick (RCS and wheels:
option 1 keeps the surfaces out of them; the stock sign −1 when there is none) is **not engaged**: it stays held
neutral as every surface out, and the sanction bits 262144/524288/1048576 (pitch/roll/yaw, per surface, never a family
block) say on which axes. A torque per command within 1e-3 of the surface's largest says nothing. The gain itself is
not changed: it is KSP's command law, which the replica's identity and lag checks verify against the module at every
step; turning it would make the replica lie about what the module does. Without the flag every frame, return and
write is the one of the build before.

**Surfaces engaged on their proven axes, the mode flag 128 (born closed).** Without it a surface whose column
contributes to a body axis not proven yet (scale guard, or kappa) is not engaged at all, and option 1 holds
it neutral while the loop writes pitch/yaw: a test vessel (a recorded flight), kappa proven on pitch and yaw, not on
roll, flew its whole descent with the four grid fins neutral. Mode 1 or 2 ORed with 128 (128 with mode 0 is refused;
`mode` carries it): armed, such a surface is engaged on its proven ROWS — its sub-columns, its realized torque in the
law's M and its free torque on those body axes only; the torque it puts on the row left out is a disturbance the law
measures (and the published residual keeps). Only the roll row may be left out (nothing hands pitch or yaw back to
another regulator); a contributed axis out of tolerance keeps the surface out as before; the loop must own the axes
the surface needs less the roll; and the surfaces so engaged must not push pitch or yaw through the roll command
more than 0.25 of what they push them through their own (`SurfaceModel.CrossBounded`: a symmetric set cancels, a lost
fin does not), since whoever writes the roll moves them. Their roll response is not in the roll column: the roll gate
holds the loop's roll back (motif 36, the AutoPilot rolls) unless that unmodeled roll effectiveness — the replica's,
per unit of roll, linear gain, summed in absolute value — is within **0.25** of the vessel's roll column without the
surfaces (RCS and wheels), the loop's roll then moving the vessel by 1 ± 0.25 of what its law expects. At 104414's
54 kPa the four fins give 196 kN·m per unit of roll for 59 of RCS and wheels: the roll goes to the AutoPilot; at
0.9 kPa, 3.6: the loop keeps it (up to about 3.5 kPa on that flight). A surface engaged on its rows reads `engaged` 1, with the kappa sanction of its row
left out (bit 1024 for roll) in the header. Row changes move the law's M without a step (as an earlier change's engagements).
Without the flag every frame, return and write is the one of the build before.

**Surfaces whose command pushes against the vessel held neutral, the mode flag 512 (born closed).** With 64
alone a surface found opposed is kept out of the law, and out it is a stock surface again: it follows the served
ctrlState, held neutral by option 1 only at the steps option 1 neutralizes (the loop writing pitch/yaw now or at the
last fly-by-wire, or a roll they answer without 256). At the other steps — the loop writing the roll alone under 256,
the kRPC AutoPilot flying — whoever writes the roll moves a fin that pushes against it: a test booster's fins
piloted by KSP in a recorded flight gave corr(ctrl_roll, fins' torque) = +0.96, the roll from −2 to
+8.7 deg/s under a saturated command. Mode 1 or 2 ORed with 64 **and** 512 (512 without 64 is refused, as with mode
0; `mode` carries it): armed, with option 1 active, the loop armed, at every Earlyish, each surface whose last verdict
of the mount check is opposed on any axis gets `deflectionDirection` = 0 for the step — option 1's own hold, put back
at BetterLateThanNever, nothing persisted, no KSPField written (`ignorePitch/Yaw/Roll` stay the client's) — whoever
writes. The verdict is the `OpposedAxes` of the surface's last capture: kept between its captures (no flicker),
released when a capture judges it with the other effectors again (the flow turned), reset at every arming. A held
surface answers no ctrlState axis at that step: option 1's own decision, the roll gate (motif 36) and the roll share of
256 no longer count it, so the loop keeps the roll that the fins alone handed to the AutoPilot. The price is option 1's:
the whole surface, pitch and yaw with the roll (the field is per module). A hold that cannot be written writes no
ctrlState at that step (as option 1's). The header's `sanctions` carries 2097152 at a step where the hold held at
least one surface; each held surface reads `neutralized` 1 in its row. Without the flag every frame, return and write
is the one of the build before.

**A roll written alone frees the surfaces, the mode flag 256 (born closed).** Option 1 neutralizes the surfaces
at every step where the loop wrote, at the last fly-by-wire, a roll they answer: after the boostback the coast's roll
kept them neutral to the contact (a lock, which the client lifts by withdrawing the roll permission, or works around). Mode 1 or 2 ORed with 256 (256 with mode 0 is refused; `mode` carries it): only pitch/yaw, written now or at the
last fly-by-wire, neutralizes; and the roll gate lets the loop's roll through un-neutralized surfaces when their
unmodeled roll effectiveness is within 0.25 of the vessel's other roll column (as above; unknown — a surface answering
the roll without a fresh replica — holds it back). Otherwise the roll goes to the AutoPilot and the surfaces follow the
served ctrlState. Without the flag every frame, return and write is the one of the build before.

**The physical inertia of the measured side, the mode flag 32 (born closed).** κ_y of a
test booster stayed at 0.967-0.981 with the leak gate (flights of 09/10 19h48 and 23h04, 10/10 09h29
and 12h11) while κ_x and κ_z read 0.998-1.001, and the nuisance slope of y — the game's own
aerodynamic torque, not the replica — read the same 0.968-0.979: a factor common to every roll
regressor, the left-hand side's. The inertia there is `Vessel.MOI` (`VesselPrecalculate.
CalculatePhysicsStats`, KSP 1.12.5, decompiled): the rotated rigidbody tensors plus
m (|r|² E − r rᵀ) with r = `rb.position` − CoM, the part's **origin**, whereas the physics has the
mass at `rb.worldCenterOfMass` = origin + R `CoMOffset` (`FlightIntegrator.UpdateMassStats` sets
`rb.centerOfMass = part.CoMOffset` at every step; the CoM itself is summed from
`worldCenterOfMass`). A test booster's four KRE titanium grid fins (0.7 t, `CoMOffset` 0.6 m along
the radius: 1.81 → 2.41 m) and four structural wings (0.1 t, `CoMOffset` (−0.7, −0.6, 0):
1.90 → 2.60 m) leave 8 349 kg.m² of roll inertia out of `Vessel.MOI` (6 234 on pitch and yaw,
0.07 % of theirs): I_y is served 2.6 % low at the flip, 3.3 % in the coast. Identified on the same
four flights, one at a time, from the realized torques alone (I ω̇ + ω × Iω regressed on the
wheels', RCS', engines' and the aerodynamic readout's torques over the flip and the boostback):
I_true / I_served 1.022-1.027 on roll, 0.998-1.009 on pitch and yaw. Mode 1 or 2 ORed with 8
**and** 32 (41, 42, 45, 46, 57, 58, 61, 62; 32 without 8 is refused) multiplies the measured side
by `Vessel.MOI` plus those parallel-axis terms, computed at every attitude tick of κ from the
vessel's parts (`SurfaceKappa.AddInertiaOffset`: m [(|c|² − c_a²) − (|o|² − o_a²)], c and o the
mass centre and the origin about the CoM in the reference frame, `rb.mass` as the stock sum). The
law's own inertia is untouched. Changing the flag starts a fresh estimator. Published per axis
since schema 4, flag or not: `inertia_physical` (1 with the flag), `inertia_offset_kg_m2` (the
terms `Vessel.MOI` leaves out on the axis).

`surface_kappa_v1(persistent_id)` (`surface_kappa_v1`, protocol 1, schema 4; NaN while the flag
is off; schema 3, d190-dba3ad0: 30 values per axis; schema 2, d171-d188: 27 values per axis; schema 1, up to 6015f9c: 22 values per axis and
`band_min`/`band_max` = [0.5, 2], the scale band, while the decision used the proof band —):

| Part | Fields |
|---|---|
| header (26) | `protocol`, `schema`, `enabled`, `mode`, `attitude_tick` (of the last step), `ut`, `vessel_persistent_id`, `batch_steps` (doubled at each merge of the 512-batch store), `batch_steps_base`, `batch_capacity`, `false_alarm` (1e-3), `band_min`, `band_max` (the proof band, [0.707, 1.414]), `steps_seen`, `steps_counted`, `restarts` (filter restarts), `engine_quiet_steps`, `aero_parts`, `aero_lifting_modules`, `aero_cost_us_last`, `aero_cost_us_max`, `axes_now` (bits: the surfaces' authority counts on that axis this step), `proven_axes`, `out_axes`, `axis_count` (3), `axis_stride` |
| axes (32), one per body axis | `axis`, `state` (0 not proven, 1 proven, 2 out of tolerance), `proven`, `out`, `consistent_with_one`, `kappa`, `kappa_se`, `t_quantile`, `tolerance`, `kappa_low`, `kappa_high`, `z_from_one`, `nuisance_slope`, `nuisance_se`, `regressors`, `steps`, `batches`, `effective_batches` (Kish, on the deflection regressor), `rms_y_nm`, `rms_fins_nm` (the law's unit), `rms_nuisance_nm`, `rms_residual_nm`, then (schema 2) `out_dof` (ν), `out_t_quantile`, `out_low`, `out_high` (the out-of-tolerance interval), `rms_gyro_nm` (the filtered gyroscopic increment `y` includes), then (schema 3) `leak_gate` (1 with the mode flag 16), `leak_refused` (steps the gate refused), `leak_beta` (Σ d m / Σ d² of the counted steps, physical), then (schema 4) `inertia_physical` (1 with the mode flag 32), `inertia_offset_kg_m2` (what `Vessel.MOI` leaves out on the axis, kg.m²) |
| clock (1) | `master_tick` |

## Roll excitation of κ (born closed)

Every grid fin of a test booster has a roll column at 12 % of its norm, so armed with the κ flag a
fin is engaged only once κ is proven on roll too. Roll is the axis the trajectory excites least:
in the coast the AutoPilot damps the roll rate (`target_roll` NaN) and its roll command stays at
1e-5..1e-4. A recorded flight never proved it (κ_y 0.908 ± 0.086, all from the
flip), `_191445` did only because its flip excited the roll twice as much.

`attitude_surfaces_roll_v1(token, ut_until)` opens (or with a past time closes) the window until
the game time `ut_until` (finite, else refused). While it is open, the model is in shadow with the
κ flag (mode 13), the loop owns its fly-by-wire link (roll armed) with the per-family rules (option
1), it does not write the roll nor hold the surfaces neutral this step, roll is neither proven nor
any axis out of tolerance, the estimator counted roll this step, and the leak ratio
`|B_y| / |F_y|` (the wheels' and RCS' roll torque per unit of `ctrlState.roll` over the surfaces',
physical N.m) is at most `leak_max` = 1/GainMargin² = 1/2, the loop adds to the AutoPilot's
`ctrlState.roll`, in its fly-by-wire link, a square wave ±A switching at the start and the middle of
every κ batch (zero mean per batch). It stops at once (that step) when any of these fails; an
engine torque stops the estimator's counting, hence the excitation.

Computed, nothing tuned (`Model/SurfaceKappaRoll.cs`): the **leak gate** keeps the bias a
proportional error of the non-surface torque (ε) or of the inertia (δ) makes on κ —
κ̂ = κ (1 + δ) + (δ + ε) r, collinear with the regressor, not noise — within the inertia's own
error; the **plan** is the information still missing for the roll interval to fit in the proof
band with the quantile in force (`D_now max(ρ² − 1, GainMargin² − 1)`, ρ = t SE / margin), spread
over `horizon_batches` N_h = the smallest K with t(K − 1) ≤ GainMargin · t(511) (11) and held N_h
batches; the **bound** is the slowest surface's travel in one physics step (`2 |∂target/∂roll| A ≤
actuatorSpeed dt`: every switch answered within the step) and the command headroom. Reset with the
estimator, at every arming.

Reply (`attitude_surfaces_roll_v1`, protocol 1, schema 1, 26 values): `accepted`, `protocol`,
`schema`, `state` (0 off, 1 waiting, 2 exciting, 3 roll proven, 4 out of tolerance), `reasons`
(bits: 1 no window, 2 not shadow with κ, 4 loop without its link, 8 option 1 off, 16 the loop writes
the roll or holds the surfaces, 32 roll proven, 64 an axis out of tolerance, 128 roll not counted,
256 no surface answers the roll, 512 exponential actuator, 1024 leak ratio above `leak_max`),
`until`, `ut`, `attitude_tick` (of the last decision), `command` (added at that step),
`amplitude`, `amplitude_torque_nm` (the law's unit), `plan_torque_nm` (NaN: the bound),
`horizon_batches`, `batch_information` (one batch of a unit square wave through H(z)),
`surface_per_unit_nm` (F_y, the law's unit), `non_surface_per_unit_nm` (B_y, N.m), `leak_ratio`,
`leak_max`, `steps`, `episodes`, `plans`, `writes`, `last_written`, `window_calls`, `batch_seconds`
and `plan_seconds` (the estimator's batch and N_h of them, game seconds: the client closes its window
a plan, a batch, the window's lifetime and PDG2's ignition guard before the predicted ignition).
