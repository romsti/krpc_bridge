# Lateral force: differential thrust and common-gimbal translation

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

A pre-allocation in front of AttitudeV1's law: a common gimbal deflection pushes the vessel sideways, differential thrust cancels its torque, optionally with the RCS.

## At a glance

| | |
|---|---|
| **What it does** | Turns a lateral acceleration request into common gimbal tilt, differential throttle and RCS translation on an armed vessel, and publishes the authority it has (free authority, evidence). |
| **Procedures** | The [table](#procedures) below: `attitude_translation_v1` (legacy return), `attitude_translation_v2` (one layout), `attitude_translation_config_v1`, `attitude_translation_frames_v1`. |
| **Writes in game** | Yes, through AttitudeV1's writes (gimbals, independent throttles, RCS translation), only on a vessel armed on pitch/yaw with the reference's permission. `attitude_translation_frames_v1` reads. |
| **Layouts** | `attitude_translation_v1` (legacy, mode-dependent), `attitude_translation_v2`, `attitude_translation_frames_v1`, `translation_evidence`, `translation_free`, `attitude_translation_config_v1`. |
| **Born closed** | Nothing runs until `attitude_translation_v1`/`v2` is called for an armed vessel; mode 0 stops; the computed levers (bit 4), the honest translation (bits 16, 32) and the wanted nose (bit 64, only on top of 23, 39 or 55) are opt-in bits of `mode`, each refused by a DLL that predates it. |
| **Refusals** | `[UNSUPPORTED_MODE]` for a mode or bit this build lacks (mode 2 alone is refused); the token codes of AttitudeV1. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `TranslationTests`, `FamilyEvidenceTests`, `ProvenRowsTests`, the golden vectors of option 256 (`attitude_v1_golden_free.json`); the maintainer's replay harness (not shipped) (translation requests, config, the evidence layout). |

```python
def names(conn, layout):
    """The field names of a layout whose sections are all read once, in order (conn.bridge.layout_v1)."""
    return [r.split("\t")[2] for r in conn.bridge.layout_v1(layout)[1:] if not r.startswith("#section")]

frame = conn.space_center.active_vessel.surface_reference_frame
ut = conn.space_center.ut
reply = conn.control.attitude_translation_v2(token, 1, frame, 0.0, 0.5, 0.0, ut, ut + 0.3, 1)
r = dict(zip(names(conn, "attitude_translation_v2"), reply))     # NaN where the mode does not fill
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `attitude_translation_v1(token, sequence, frame, ax, ay, az, ut_stamp, ut_valid_until, mode)` | `list[float]` | The lateral acceleration request (m/s², in `frame`) of an armed vessel; `mode` 0 stops, 1 differential thrust in the attitude allocation, 3 differential + common gimbal deflection, plus the opt-in bits [below](#lateral-force-differential-thrust-and-common-gimbal-translation). Its return length depends on the mode (layout `attitude_translation_v1`, legacy): prefer `attitude_translation_v2`. |
| `attitude_translation_config_v1(token, frac_gimbal, frac_diff, diff_priority)` | `list[float]` | Tunables of the layer for one armed vessel, reset at every arming (share of the gimbal range, share of the throttle margin, WLS priority of the motif columns); returns the effective values then the fixed ones. Layout `attitude_translation_config_v1`. |
| `attitude_translation_frames_v1(persistent_id, since_tick=0, max_frames=64)` | `list[float]` | The lateral-force frames of one armed vessel newer than `since_tick`, in the history layout (`history_v1` of `attitude_translation_frames_v1`); empty when never requested. Read-only. |
| `attitude_translation_v2(token, sequence, frame, ax, ay, az, ut_stamp, ut_valid_until, mode)` | `list[float]` | Refactor R1: `attitude_translation_v1` with a return in one layout whatever the mode (46 values, NaN where the mode does not fill), [below](#lateral-force-differential-thrust-and-common-gimbal-translation). |

## Lateral force: differential thrust and common-gimbal translation

Work item 19, continued. At hover (main throttle ~0.1) the attitude has only the gimbals, and
every gimbal torque also pushes the vessel sideways the wrong way (the unstable zero of a
translation through the body): the precise final phase hunts. This layer uses the engines
**separately from the body**: a COMMON gimbal deflection (the same body tilt on every
nozzle) makes a lateral force T sin δ in ~0.12 s, and its torque is cancelled in advance
by **differential thrust** at constant total thrust. It is a pre-allocation in front of
the unchanged law (`AttitudeMath.cs`, its golden vectors and its Python mirror do not
move): two extra columns and shifted bounds for the weighted least squares.

**Born closed.** Nothing runs until `attitude_translation_v1` is called for an armed
vessel. A vessel that is not armed (mode 1) on pitch/yaw, a pitch/yaw channel without
permission (`write_mask` bit 2), a direction older than 0.3 s, physics warp, the watcher
fallback stage, a vessel that is not the active one, or a request past its validity (once
wound down) leave the tick exactly as `c03d5de`: same columns (2 per gimbal + 3), same
bounds, same writes, no ring frame.

```
attitude_translation_v1(token, sequence, frame, ax, ay, az, ut_stamp, ut_valid_until, mode)
    -> list of 17 doubles (25 while the stored mode has bit 4: modes 5 and 7; 32 with bit 16 or 32)
attitude_translation_v2(token, sequence, frame, ax, ay, az, ut_stamp, ut_valid_until, mode)
    -> list of 46 doubles, whatever the mode and the options (refactor R1)
```

`attitude_translation_v2` takes the same request and has the same effect; only its return
differs: ONE layout (`attitude_translation_v2`, protocol 1, schema 1, names from
`conn.bridge.layout_v1("attitude_translation_v2")`): the 32 values of layout 3 (a value the
stored mode does not fill is `NaN`; offset 4 still says which part it fills, 1, 2 or 3), then
the evidence block `protocol (1), schema (1), n (11)` and its 11 values (`NaN` without option 2
of `attitude_options_v1`). The return of `attitude_translation_v1`, whose length depends on the
mode, is unchanged.

- `(ax, ay, az)`: the TOTAL horizontal acceleration wanted from the engines (nose × thrust
  plus translation), m/s², in `frame` (the frame of the V2 reference; converted with
  `ReferenceFrame.DirectionToWorldSpace` of its unit vector times its norm, then to the
  body frame). Its vertical part is ignored. With bit 64 of `mode` it is instead the
  horizontal part of the unit nose the client wants, without unit ([below](#wanted-nose-bit-64-modes-87-103-119)).
- `sequence` must increase (an older or equal one is not stored: `accepted` = 0, the
  state is still returned). `ut_valid_until >= ut_stamp`, finite values, else an error.
- `mode`: `0` stop (wind down now), `1` differential thrust as two motif columns of the
  attitude allocation, `3` differential + translation by common gimbal deflection. `2`
  alone is refused with an error: the translation needs the differential to cancel its
  torque. Bit 4, "computed levers" (born closed, [below](#computed-levers-bit-4-modes-5-and-7)):
  `5` = `1` and `7` = `3` with a computed lever criterion, the RCS translation as a lever, a
  joint allocation and the torque-free authority; `4` and `6` are refused like `2`. A DLL
  older than this one refuses `5` and `7` (`ArgumentOutOfRangeException`): a client falls
  back on `1` / `3`. Bits 16 and 32 ([honest translation](#honest-translation-bits-16-and-32-modes-2123-3739-5355))
  only on top of `5` or `7`; bit 64 ([wanted nose](#wanted-nose-bit-64-modes-87-103-119)) only on top of
  `23`, `39` or `55` (modes `87`, `103`, `119`). A request does not renew the arming lease.

Return (the values of the LAST physics step; the RPC runs between steps):

| Offset | Meaning |
|---:|---|
| 0 | accepted (1: stored, 0: sequence not newer) |
| 1 | lateral authority available now, m/s² (0 when unavailable: state not 1/2, or the pitch/yaw channel did not write): (ΣT/m) · sin(range) · min(frac_gimbal, frac_diff · diff authority / full common torque) |
| 2 | differential torque authority, N·m: the torque the motifs guarantee in ANY pitch/yaw direction with the symmetric throttle box (inradius; e.g. barge at hover 90 kN·m, about 180 on one axis alone). 0 when unavailable |
| 3 | realized common gimbal fraction: max over gimbals of \|realized common deflection\| / directional range (lease-ramp model, after the last step) |
| 4 | layout version of this return (`1`; `2` while the stored mode has bit 4, eight values appended below) |
| 5 | state: `0` idle (nothing added), `1` motif columns, `2` motifs + common deflection, `3` winding down, `4` requested but unavailable this step |
| 6 | reason bits (below) |
| 7 | wanted lateral acceleration \|gap\|, m/s², before the bounds |
| 8 | lateral acceleration commanded by the common deflection, m/s² (after the bounds) |
| 9 | lateral acceleration of the realized common deflection (model), m/s² |
| 10 | torque of the full common deflection (all gimbals at their smallest directional range), N·m (barge at hover ~38 kN·m) |
| 11 | pitch/yaw torque of the realized common deflection that the feed-forward cancels, N·m |
| 12 | engines in the motifs |
| 13 | main throttle read at `Earlyish` (the previous fly-by-wire's) |
| 14–15 | attitude tick and UT of these values |
| 16 | throttle writes (cumulative) |
| 17 | *(layout 2)* lateral authority of the differential + common tilt alone, m/s²: the formula of offset 1 in modes 1/3, without the 0.25 m lever threshold (0 when unavailable) |
| 18 | *(layout 2)* lateral authority with every lever, m/s² (= offset 1) |
| 19–20 | *(layout 2)* `ctrlState.X` and `ctrlState.Y` this step writes (the joint solution × the realized share of the common deflection; 0 when nothing is written) |
| 21 | *(layout 2)* RCS translation force capacity, N: the smallest along-axis force of the four commands X = ±1, Y = ±1 (full command; the translation uses at most `frac_rcs` of it) |
| 22 | *(layout 2)* motif lever, m: the smaller of the two motifs' largest levers (max \|z − z̄\|, max \|x − x̄\|), the value the lever criterion tests |
| 23 | *(layout 2)* pitch/yaw torque left after the feed-forward, N·m (realized tilt + RCS written + feed-forward amplitudes) |
| 24 | *(layout 2)* `frac_rcs` (0.5) |

Reason bits: 0 no request, 1 not armed on pitch/yaw, 2 pitch/yaw not permitted (write
mask, reference older than 0.3 s, warp, stage), 3 the pitch/yaw channel fell back this step
(nothing written; everything handed back), 4 stale request, 5 stop requested (mode 0),
6 no differential authority (fewer than two engines, or a motif lever below 0.25 m: the big
booster's centroids sit 0.13 m from the axis), 7 no throttle margin (main throttle below
0.005 or above 0.995), 8 no translation geometry (no thrusting gimbal, singular tilt matrix,
no mass, frame conversion failed), 9 nose more than 60° from the local vertical,
10 translation capped at `frac_gimbal`, 11 capped by what `frac_diff` of the throttle
margin can cancel, 12 feed-forward clamped (realized common torque above the throttle box),
13 the last throttle decision never reached the fly-by-wire chain (throttles given back at
once), 14 wind-down ended by time, 15 not the active vessel. Bit 4 only: 16 no torque-free
lateral authority (the joint allocation reaches a numerically null one: no translation this
step, the motifs stay in the attitude allocation), 17 translation capped at `frac_rcs` of
`ctrlState.X/Y`, 18 RCS model approximate (precision mode or `fullThrust` on a module with a
translation column). Bit 16 only: 19 the law's RCS pitch/yaw left out (combined rotation
nonlinear). With bit 4, 6 means a DEGENERATE geometry only (fewer than two engines,
a motif lever at or below the criterion, or singular motif columns), 10/11/17 are set only
when the force target is missed by more than 0.1 % and that bound holds.

**Differential thrust (modes 1 and 3).** Engines that may be driven: ignited, operational,
not flamed out, throttle not locked (solids), thrust limiter above 0, and not in an
independent throttle set by someone else. For each: the nozzle centroid (thrust-transform
multipliers as weights), its torque per newton r × dir (body), and the slope
s = dT/d(throttle command) from `ModuleEngines.UpdateThrottle` and
`RequiredPropellantMass`: thrust = K · `currentThrottle`, `currentThrottle` =
Lerp(`throttleMin`, 1, command · `thrustPercentage`%) at steady state, so
s = K (1 − `throttleMin`) `thrustPercentage`%, K = `finalThrust` / `currentThrottle`
(`maxThrust` when not thrusting). Two MOTIFS rather than one column per engine:
motif_pitch,i = (z_i − z̄)/max|z − z̄|, motif_yaw,i = (x_i − x̄)/max|x − x̄|, (x̄, z̄) the
slope-weighted mean, so Σ s_i motif_i = 0 (total thrust conserved). Engine i is commanded
`independentThrottlePercentage` = 100 · (main + d_p motif_p,i + d_y motif_y,i), which is the
stock `requestedThrottle` of the main throttle when d = 0 (the limiter and `throttleMin`
apply the same way). Column of motif k: Σ_i motif_k,i s_i (r_i × dir_i), N·m per unit
amplitude (barge: 1.8 MN·m). Box: every point of |d_p| ≤ h_p, |d_y| ≤ h_y keeps every
engine within [0, 1] around the main throttle (margin min(main, 1 − main)); the feed-forward
is reserved first, the same attitude share r is left to both motifs. Realized amplitudes:
slope-weighted least squares of the engines' realized commands (from `currentThrottle`), so
the law's u0 is realized, as for the gimbals. Priority 0.5 (gimbals 1, ctrlState 3: the
"1 against 2" of the bench without changing any other ratio); tunable.

**Translation (mode 3).** Each step: gap = horiz(demand) − (ΣT/m) · horiz(nose), horiz
= projection orthogonal to the local vertical (CoM − body centre); the body lateral
acceleration (x, z) whose horizontal projection is the gap (exact 2×2; refused beyond 60°
of tilt); the body tilt φ = K⁻¹ m a with K = Σ_g (force columns × rotation axes) of every
usable gimbal (the same derivation as the torque columns, at the realized deflection); φ
bounded at `frac_gimbal` (0.8) of every gimbal's directional range AND so that the
differential needs at most `frac_diff` (0.8) of every engine's throttle margin to cancel its
torque; converted into each gimbal's own x/y axes (δx = φ·axisX, δy = φ·axisY).

**Feed-forward and the law.** The realized common deflection is modelled with the lease's
own ramp (Lerp by `gimbalResponseSpeed` · Δt per step, QW5): the feed-forward amplitudes
cancel the pitch/yaw torque of the realized common deflection AFTER this step's ramp (in
advance of the gimbal lag, not of the engine lag). The law then allocates the ATTITUDE
part only: gimbal column u0 = realized − realized common of the previous step, bounds
shifted by the commanded common (common + attitude stays within the range); motif column
u0 = realized amplitude − previous feed-forward, bounds [−h − d_ff, h − d_ff]. Commands:
gimbal = common + u0 + du (leased at `Earlyish`, as M4); motif = d_ff + u0 + du, turned into
per-engine offsets. The throttles are written in the fly-by-wire callback, after the kRPC
AutoPilot served THIS step's main throttle: throttle_i = main + κ · offset_i, κ ∈ [0, 1]
scaling the offsets so every engine stays within [0, 1] around that main throttle (a cut
main throttle cuts them all; zero sum and direction kept). Because the shifted bounds are
asymmetric, the law's authority α (max of |bounds| × column) grows with the common offset
and the motifs: the law itself is unchanged.

**Validity, wind-down, leases.** The request is live while `ut <= ut_valid_until` (game
time) and mode ≠ 0. Stale or stopped: the common target goes to 0 at once, the realized
common decays at the gimbal ramp, the feed-forward keeps cancelling it, the motifs lose
their attitude share (bounds [0, 0]: the law compensates with the gimbals in the same
step); when the realized common is back under 0.01° after at least one such step, or after
1 s of game time, the throttle leases are given back and the layer is idle. The throttles
use the Actuators lease (`independentThrottle`/`independentThrottlePercentage`, original
values captured at the first write and restored): renewed at every write for 0.25 s of
real time, restored when the pitch/yaw channel falls back (the authority is handed back
with every lease), at disarming, lease expiry, topology change, scene change, a refused
step (state 4), a missed fly-by-wire write, or the end of the wind-down. Any fallback of
the pitch/yaw channel also resets the layer's offsets (the next step starts from the
realized deflections).

`attitude_translation_config_v1(token, frac_gimbal, frac_diff, diff_priority)` sets the
tunables of one armed vessel (reset at every arming): `frac_gimbal` and `frac_diff` in
[0, 0.95] (default 0.8), `diff_priority` in [0.1, 10] (default 0.5). Returns `frac_gimbal,
frac_diff, diff_priority, min_lever_m (0.25), min_throttle_margin (0.005),
min_projection_det (0.25 = cos² 60°), wind_down_done_deg (0.01), wind_down_max_s (1),
throttle_lease_s (0.25)`. Unchanged by bit 4: `frac_rcs` (0.5) is fixed, reset at every
arming and published at return offset 24; `min_lever_m` is the criterion of modes 1/3 only.

**Journal.** The AttitudeV1 frames keep schema 3 and their strides: while the motifs are
in the allocation they carry two more rows (kind 4, axis 0 pitch motif, 2 yaw motif; u in
throttle amplitude, `b_pos` = `b_neg` = the column), and the gimbal rows then carry the
ATTITUDE part (u0, bounds shifted by the common offset). The layer's own record is a
separate ring, `attitude_translation_frames_v1(persistent_id, since_tick, max_frames)` (v3
history layout, protocol `1`, schema `1`, one frame per tick once a request was received
since the arming): a 56-double header, then 6 doubles per gimbal module and 10 per motif
engine.

| Header offset | Meaning |
|---:|---|
| 0–4 | protocol (`1`), schema (`1`), attitude tick, UT, persistent id |
| 5–6 | state, reason bits |
| 7–10 | mode, sequence, request age (UT − `ut_stamp`), validity left (`ut_valid_until` − UT) |
| 11–13 | ΣT (N), mass (kg), main throttle |
| 14–16, 17–19 | demand and local vertical in the body frame |
| 20–21, 22–23 | wanted, commanded lateral acceleration (body x, z; m/s²) |
| 24–26 | body tilt φ (x, z; deg), bound scale applied |
| 27–29 | lateral authority (m/s²), differential authority, full common torque (N·m) |
| 30–31 | common fraction commanded, realized |
| 32–34 | torque of the realized common deflection (N·m, body) |
| 35–36, 37–38 | feed-forward, realized motif amplitudes (pitch, yaw) |
| 39–40 | box half widths |
| 41–42 | motif command written this step (NaN if the channel did not write) |
| 43 | attitude share r |
| 44–46 | fly-by-wire record of the PREVIOUS step: its attitude tick, the main throttle it saw, κ |
| 47 | throttle leases held |
| 48 | wind-down elapsed (s, NaN outside) |
| 49–50 | lateral acceleration of the realized common deflection (body x, z) |
| 51–52 | smallest directional gimbal range (deg), symmetric motif half width |
| 53–55 | gimbal module count, motif engine count, throttle writes |

Gimbal rows: `flight_id, ordinal, common_x, common_y` (commanded, deg) `,
realized_common_x, realized_common_y` (model after this step). Engine rows: `flight_id,
slope (N per unit throttle), motif_pitch, motif_yaw, centroid_x, centroid_z (body, m),
realized command, offset decided this step (NaN if not written), percentage written by the
previous fly-by-wire (NaN if none), leased (0/1)`.

**Limits.** The feed-forward anticipates the gimbal ramp, not the engine throttle response
(`useEngineResponseTime`): the INDI loop absorbs that lag, as it does for the gimbals. The
gap does not include the lateral force of the gimbals' ATTITUDE part (the trim of a
disturbance): the outer guidance loop sees it. The throttle box assumes every motif engine
shares the main throttle. Measured only on the pure-maths bench (build/tests): never flown.

## Computed levers (bit 4, modes 5 and 7)

Precision of the heavy booster (a recorded flight). Its 8 AR-1
Cluster parts have their nozzle centroids 0.13 m from the axis: the fixed 0.25 m lever
threshold refused the whole layer (state 4, bit 6, every step), and even accepted, the
differential alone cancels the torque of only ~0.035 m/s² of common tilt at throttle 0.08.
But its 8 RCS modules sit 37 m ABOVE the CoM while the nozzles are 10.8 m below: a lateral
force from the RCS and a common tilt in the same direction have opposite torques. **Born
closed**: modes 0, 1 and 3 are unchanged bit for bit (golden vectors unchanged); nothing
below runs without bit 4.

- **Lever criterion.** A motif is refused only for a degenerate geometry: its largest lever
  at or below `1e-5 × max |r|` (r: the engines' nozzle centroids from the CoM, x, y and z;
  float3 levers rotated in float are known to about 1.2e-7 |r|, so 1e-5 |r| is ~80 times
  their rounding), fewer than two engines, or singular motif columns (inradius 0). The heavy
  booster: 0.133 m against 1.1e-4 m, accepted. While winding down, the criterion of the mode
  that engaged the layer is kept (a stop after mode 7 winds down like mode 7).
- **RCS translation lever.** Per RCS module (the conditions of the rotation columns, plus
  `enableX` for `ctrlState.X` and `enableY` for `ctrlState.Y`): `ModuleRCS.Update` makes
  `inputLin = ReferenceTransform.rotation × (X, Z or throttle, Y)`, `FixedUpdate` gives nozzle i
  the fraction max(v·inputLin, 0) (plus the rotation's, the sum bounded at 1) and the force
  −v · power · fraction at its position (v = thruster up, forward with `useZaxis`). So
  `ctrlState.X` acts along body x, `ctrlState.Y` along body z; `ctrlState.X = +1` pushes along
  −v of the nozzles whose v·x > 0. Columns: force and torque (about the CoM, body) per unit of
  +1 and per unit of a negative command, their mean (as the rotation columns). Heavy booster:
  X = +1 gives −39.3 kN along x and +1.464 MN·m about z (37.25 m above the CoM).
- **Joint allocation** (`JointTranslation`, the law's own bounded least squares
  `AttitudeMath.SolveBoxLeastSquares`, unchanged, its work space preallocated). Variables:
  φx, φz (common body tilt, deg: force K φ, torque Kt φ, included), rX, rY (`ctrlState.X`,
  `.Y`), dP, dY (motif amplitudes: torque only). Rows: Fx, Fz with target m·(ax, az) (the gap
  of mode 3), τx, τz with target 0, weighted 1e3 at the gimbals' lever L = σ(Kt)/σ(K) (the
  torque comes first: a conflict is shared in the ratio of the squared weights, 1e-6), τy
  (roll) weight 0 (no lever of the translation can cancel roll; a lexicographic or even
  force-weighted roll row bent the tilt step to step on the heavy booster model, the law's
  roll channel takes it as in mode 3), then one regularization row per variable, 1e-3 of its
  own effect at full span (force/m, torque/(m L)); the motifs' is multiplied by
  1 / `diff_priority` (2): the law favours the differential for the attitude, so the
  translation spares it and balances with the RCS first. Bounds: |φ| ≤ `frac_gimbal` × the
  smallest gimbal range, |r| ≤ `frac_rcs` (0.5: a nozzle is shared by rotation and
  translation, fraction sum bounded at 1; half leaves the attitude's own RCS command linear
  up to 0.5), |d| ≤ `frac_diff` × the symmetric motif half width. Then the whole solution is
  scaled so that the worst usable gimbal stays within `frac_gimbal` of its directional range
  (the tilt box is on body axes, a gimbal's on its own).
- **Motif columns (modes 5 and 7).** Each engine's torque per newton is taken along the
  engines' COMMON thrust direction (slope-weighted mean of their nozzle directions,
  `CommonDirectionTorques`), not along its own nozzles. A zero-sum motif keeps only its
  geometric lever from a shared direction; an engine's own tilt adds L × its gimbal deflection
  per newton (0.41 m per degree on the heavy stack, against its 0.133 m motif lever), i.e. the
  torque of that gimbal, which the law re-decides every step. Read in the motif columns it tied
  the differential to the gimbals' attitude part (third ground check, 28/09: throttles swinging
  0 / 0.16 every step, the law's modelled gimbal torque +2 303 kN·m against −1 255 realized,
  2 033 kN·m of total torque at −e, engines not reversed). Bench, the stack in the clamps with
  the measured open-loop drift: 2 097 kN·m before, the drift's 442 after (421 with the columns
  at rest); in flight (PF, 1 MN·m of steady torque held by the gimbals) throttle jumps 0.146 →
  0, attitude excursion 0.038° → 0.019°.
- **Feed-forward (mode 7).** The gimbals ramp, the RCS does not: the RCS written this step is
  the solution × κ, κ ∈ [−1, 1] the share of the commanded common deflection the gimbals
  realize after this step's ramp (the realized projected on the commanded; 1 when no tilt is
  commanded). Negative through a reversal: the RCS keeps balancing the old tilt the gimbals
  still hold (bounded at 0 before: reversal transient 254 kN·m on the bench, 11 signed). The differential then cancels the pitch/yaw torque of the realized tilt AND of
  the RCS written (`CancelTorque`, `BoxHalfWidths` as in mode 3); its part of the solution
  only sized the others. The law allocates the attitude part as in mode 3.
- **Write.** `ctrlState.X` and `.Y` are written by the fly-by-wire callback (after the kRPC
  AutoPilot) only in mode 7 with a live request, a vessel with an RCS translation column, and
  the pitch/yaw channel writing in that same callback; otherwise they are not touched (the
  pilot's or kRPC's). The step after our last write, X or Y still holding exactly what we
  wrote (a `ctrlState` nobody refreshed, e.g. a non-active vessel) are set to 0 once; also at
  unhooking. Fallback, guards, stale request: no write from that step on.
- **Pitch/yaw fallback** (second ground check, 28/09). A fallback hands the gimbals to the
  stock Lerp while they still hold the common tilt. Before, the realized common dropped to 0
  at once: the next writing step counted the tilt still held as the law's ATTITUDE part
  (u0 = realized − realized common) and kept it (in the launch clamps ω̇ stays 0: the INDI law
  only sees torque changes; bench, the stack of the check, one-step fallback every 12 steps at
  −e: tilt −1.61° for −0.33° modelled, 1 529 kN·m of total torque, κ 0.65). Once a bit-4 step
  has committed a common deflection, a release makes the realized common follow the Lerp, ×
  (1 − f) per physics step (f the module's ramp factor; `ReleasedCommonFollows`, once per
  step); the law writing with the layer off ends it at 0 (its u0 is then the whole deflection,
  as without bit 4). Same bench: 65 kN·m, κ 0.94.
- **Authority** (offset 1 in modes 5 and 7): the largest lateral acceleration WITHOUT torque
  the same allocation reaches, the smallest over the body directions +x, −x, +z, −z (each
  solved with a target 10 × the force upper bound Σ \|force column\| × span along the
  direction; the component reached along it, after the gimbal scale). Numerically null
  (below 1e-6 of that bound): 0, reason 16, no translation that step. Mode 5 publishes it
  and runs as mode 1 (no tilt, no RCS).
- **Ring.** Same layout (schema 1). In modes 5/7: offset 27 is the authority above, 22–23 and
  49–50 the commanded / realized lateral acceleration of the tilt AND the RCS, 32–34 the torque
  of the realized tilt AND the RCS written, 26 the gimbal-fraction scale of the joint solution.

Pure-maths bench (`build/tests`, heavy booster model: centroids of flight 170027, nozzles
10.83 m below the CoM, 2.5 MN at throttle 0.08, 260 t, 2°, RCS ring as above): authority
0.0348 m/s² for the differential + tilt, 0.3355 for the RCS + tilt, **0.3441 for all three**
at throttle 0.08 (0.1304 / 0.3355 / 0.4660 at 0.3); barge and medium (no RCS translation):
the same as modes 1/3 (0.2739). Closed loop through the unchanged law: 0.2 m/s² asked,
0.193 delivered, attitude within 0.001°, RCS X/Y 0.28, differential throttles 0.059–0.101.
Never flown: a ground check first.

## Wanted nose (bit 64, modes 87, 103, 119)

Born closed: no client sent the bit before, and a DLL before it refuses the mode (`UnsupportedMode`). Only on
top of an honest mode that asks a translation (23, 39 or 55).

With the bit, `(ax, ay, az)` is the horizontal part of the unit NOSE the client wants (the nose its descent
law counts on), not an acceleration. At every physics step the total acceleration asked of the engines is that
vector times the thrust acceleration of the step (`AttitudeTranslation.DemandScale`), so the gap of
`LateralFromGap` is `thrustAccel × (wanted nose − nose)`, on the thrust and the nose of the step. The layer
and the engine-by-engine allocation read the same scaled demand; a step whose lateral comes from the
dated-reference ring keeps the ring's acceleration. Nothing else changes: same return, same states, same
reasons, same authority.

Why: a total acceleration computed by the client carries the thrust and the nose of the client's tick. While
braking (4 to 15° of tilt, a throttle that moves at every tick) a request one tick late (20 ms) is wrong by
0.12 to 0.38 m/s² at the 95th percentile, three ticks late (60 to 80 ms) by 0.25 to 0.8 m/s², for a
translation of the same size (four recorded flights). In the final phase (1 to 3°) the total demand stays
fine and is unchanged.

Proof: `TranslationTests` (modes, the scale, the gap on the step's thrust); the replay against the build before:
identical (no replayed request carries the bit).

Source: the bit, `src/Plugins/Model/AttitudeTranslation.cs:160` (`BitNose`); the modes it accepts,
`AttitudeTranslation.ValidMode` (`:195`, the bit's branch first: bit 2 and bit 16 or 32 required under it); the
factor, `AttitudeTranslation.DemandScale` (`:234`: the thrust acceleration of the step with the bit and no ring, 1
otherwise), read by the layer (`src/Plugins/Control/AttitudeV1TranslationLayer.cs:217`) and by the engine-by-engine
allocation (`src/Plugins/Control/AttitudeV1Allocation.cs:579`); the procedure's text,
`src/Plugins/Control/AttitudeService.cs:197` (`attitude_translation_v1`; `attitude_translation_v2`, `:220`, takes the
same request).

## Honest translation (bits 16 and 32, modes 21/23, 37/39, 53/55)

The heavy booster's translation had no effect on its centre of mass (three recorded
flights: two tower captures and one on the pad). Measured in flight, the body's lateral force
(engines + external residual + aero, `dynamics_v3`) along the announced realized translation:
**−0.12×** (183740), 0.43× (172225), 0.94× (142810); the two smaller boosters 0.56–1.05×. The
gimbals hold −0.17 / 0.62 / 1.04 of the common tilt (realized deflection projected on the
realized common: INDI's attitude part −1.17× the common on 183740). Cause, in the capture
only: the AutoPilot aligns the ROLL (`ctrlState.roll` ±1, mean |roll| 0.92 on 183740; the law
writes pitch/yaw only), and `ModuleRCS` combines (pitch, roll, yaw) into ONE rotation vector:
`rot = inputRot × unit(ProjectOnPlane(r, inputRot))`. On the heavy booster's ring (37 m above
the CoM) the slightest pitch/yaw turns the lever and the ring answers with its WHOLE torque:
roll served ≥ 0.9, pitch/yaw 0.05–0.3: 1.73–1.76 MN·m realized for 0.36 modelled (×4.8;
roll ~0: 0.215 for 0.207). The law's RCS becomes a bang-bang (RCS ±1.45 MN·m step to step,
saturation 0.83, pitch/yaw fallback 22 %), the X/Y translation share is clipped on the nozzles
the rotation fills, the common tilt's torque is left unbalanced and INDI cancels the tilt with
the gimbals. **Born closed**: modes 0–7 are unchanged bit for bit; bits 16/32 are refused
alone, with 1/3, or with 8; with 64 they are accepted only as modes 87, 103 and 119
([wanted nose](#wanted-nose-bit-64-modes-87-103-119)).

- **Bit 16, shared RCS.** (1) The RCS translation columns count only the nozzles the
  translation drives LINEARLY over its span: nozzle i with ρᵢ + `frac_rcs`·fᵢ ≤ 1, ρᵢ its
  rotation fraction under the served (pitch, roll, yaw) by `ModuleRCS`'s combined rule, held
  0.5 s (linear decay), fᵢ = \|v·axis\|; each channel then keeps the weaker of its + and −
  columns. Exact for the nozzles counted, the others can only add. (2) The law's RCS pitch /
  yaw column is left out (bounds [0, 0]: it writes 0; reason 19) while `ModuleRCS` answers a
  0.1 command, at the served point, with more than 2× what the column predicts. (3) While the
  law does not write the roll and someone else commands it (\|ctrlState.roll\| held 0.5 s above
  0.05), the gimbal and motif columns carry no roll (B roll entries 0): the allocation no
  longer fights, with the gimbals, the roll the AutoPilot commands with the RCS; without a
  commanded roll the law keeps damping it with its gimbals. Calm (no roll commanded, small
  pitch/yaw), bit 16 = bit 4 (bench: bit for bit).
- **Bit 32, measured authority.** At each step following a step the law wrote with this layer,
  the realized gimbal deflection (u0 before the shift) is projected on the realized common of
  that step; forgetting means (1 s of steps with a common) of Σ u·c and Σ c² give the measured
  share. Offsets 1 and 18 publish the model's authority × the share bounded to [0, 1] once the
  mean of Σ c² reaches (0.05°)² per gimbal column (before: × 1). The layer itself runs on the
  model's authority (it keeps translating, so the share keeps being measured). Mono-vol: reset
  at every arming.
- **Return layout 3** (`3` at offset 4, while the stored mode has bit 16 or 32): layout 2 and

| Offset | Meaning |
|---:|---|
| 25 | the model's authority, m/s² (offset 1 before the bit-32 factor) |
| 26 | measured share of the common the gimbals hold (NaN before any evidence) |
| 27 | its evidence, deg² (forgetting mean of Σ c² over the gimbal columns) |
| 28 | RCS translation capacity without the headroom, N (offset 21 is with it under bit 16) |
| 29 | bit 16: weaker / stronger sign kept, the smaller of X and Y (1 when symmetric) |
| 30 | bit 16: the largest held rotation fraction of a nozzle |
| 31 | bit 16: 1 the law's RCS pitch left out, 2 yaw, 4 the gimbal/motif roll rows dropped |

Pure-maths bench (`build/tests`, heavy booster model at throttle 0.08, the RCS of the plant at
nozzle level with `ModuleRCS`'s combined rule): roll 1 + pitch 0.1 answers 1.470 MN·m for 0.147
(×10). Closed loop, 0.2 m/s² asked: calm, bit 4 and bit 16 deliver 0.193 (gimbals hold 0.95);
the AutoPilot's roll at +1, bit 4 delivers 0.059 for 0.203 announced (gimbals hold 0.30), bit
16 delivers 0.193 for 0.200 (0.94); roll ±1 every 0.3 s, bit 4 0.046 for 0.198 (0.18), bit 16
announces 0.064 and delivers 0.053 (0.55). Never flown.
