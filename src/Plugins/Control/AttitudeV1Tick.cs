using System;
using System.Diagnostics;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// AttitudeV1, one tick: TickEntry, the work of one armed vessel at one Earlyish (or at the Actuators pump when
    /// Earlyish is dead), and its sections, each a private method called once per tick in TickEntry's order (:
    /// extracted verbatim, nothing reordered). In order: the decisions of the previous step never consumed are
    /// dropped; the vessel is resolved and its topology checked; the rotational state and the realized torques are
    /// measured; the columns of the allocation are built (ctrlState channel, gimbals, lateral force, frozen
    /// families, mapped authority); the reference is taken into the body frame; the law runs; each armed channel
    /// decides whether it writes (pitch/yaw, then roll, then the surfaces held neutral); the frame is published.
    /// Any exception falls the vessel back for this step, and nothing escapes. Each section takes the tick's locals
    /// it reads, and by ref those it writes (the motif by ref everywhere: a section that throws leaves it as the
    /// inline code did, for the fallback's frame).
    /// </summary>
    internal static partial class AttitudeV1
    {
        // ------------------------------------------------------------------ one tick

        static void TickEntry (Entry e, int stage)
        {
            long t0 = Stopwatch.GetTimestamp ();
            long motif = stage == StagePumpFallback ? MotifEarlyishDead : 0L;
            long caps = 0;
            // Refactor lot 1 (born closed: false, 0 and nothing restored without options).
            // Refactor R1: the effector registry implies the family mechanics of option 1;
            // without it, rules == e.Options and nothing below changes.
            bool registry = e.EffectorRegistry;
            int rules = RuleOptions (e);
            bool families = (rules & AttitudeWrite.OptionFamilyBlocking) != 0;
            caps |= OptionCaps (e);
            if (registry) {
                caps |= CapFamilyBlocking | CapEffectorRegistry;
                e.Effectors.Begin (ownTick);
            }
            // a hold BetterLateThanNever did not put back is put back first; and the
            // ctrlState axes the last fly-by-wire wrote (published, then cleared, below).
            RestoreSurfaces (e);
            int ctrlLastAxes = !families ? 0 : (!double.IsNaN (e.FbwWrittenPitch) ? 1 : 0) |
                (!double.IsNaN (e.FbwWrittenRoll) ? 2 : 0) | (!double.IsNaN (e.FbwWrittenYaw) ? 4 : 0);
            // the axes our own fly-by-wire link wrote at the previous physics step (its
            // callback ran then: FbwTick is that step's attitude tick), for the engagement of the
            // control surfaces below, which must precede the law and so this step's own decision.
            int lastWrittenAxes = AttitudeWrite.WrittenAxes (e.FbwTick == ownTick - 1, e.FbwWrittenPitch,
                e.FbwWrittenRoll, e.FbwWrittenYaw);
            DropUnconsumed (e, ref motif);
            e.LastWriteStateRoll = AttitudeWrite.WriteShadow;
            e.LastWriteStatePitchYaw = AttitudeWrite.WriteShadow;
            try {
                var vessel = Resolve (e);
                if (vessel == null) {
                    e.Loaded = false;
                    e.HavePrevious = false;
                    e.Law.Reset ();
                    ReleaseAuthority (e);
                    e.LastMotif = motif | MotifUnloaded |
                        (e.Mode == ModeArmed ? MotifWriteFallback : 0L);
                    return;
                }
                e.Loaded = true;
                var reference = vessel.ReferenceTransform;
                if (reference == null) {
                    e.HavePrevious = false;
                    e.Law.Reset ();
                    ReleaseAuthority (e);
                    e.LastMotif = motif | MotifUnloaded |
                        (e.Mode == ModeArmed ? MotifWriteFallback : 0L);
                    return;
                }

                // Topology: the actuator vector and every cached module belong to one layout.
                ulong hash = Actuation.ComputeTopologyHash (vessel);
                if (e.VesselId != vessel.id || e.TopologyHash != hash) {
                    Rebuild (e, vessel, hash);
                    motif |= MotifTopologyChanged;
                }

                double dt = TimeWarp.fixedDeltaTime;
                bool warp = TimeWarp.CurrentRate != 1f || Math.Abs (dt - 0.02) > 1e-5;
                if (warp)
                    motif |= MotifWarp;

                bool surfaceModel = SurfacesEngage (e, stage, rules, lastWrittenAxes, ref motif, ref caps);

                var inp = e.Input;
                int nGimbalColumns = 2 * e.Gimbals.Count;
                inp.Dt = dt;

                // ------------------------------------------------ rotational state
                MeasureRotation (e, vessel, inp, dt, warp, ref motif);

                // ------------------------------------------------ realized torques
                Vector3 com = vessel.CurrentCoM;
                RealizedTorques (e, com, reference, ref caps, out Vector3 engineBody, out Vector3 rcsBody);

                var wheelBody = e.Scratch;
                bool precision = CtrlStateColumns (e, com, reference, registry, families, wheelBody, ref motif,
                    ref caps);
                bool rcsCombined = RcsCombinedBegin (e, com, reference, precision, ref caps);
                inp.Torque [0] = engineBody.x + rcsBody.x + wheelBody [0];
                inp.Torque [1] = engineBody.y + rcsBody.y + wheelBody [1];
                inp.Torque [2] = engineBody.z + rcsBody.z + wheelBody [2];
                if (surfaceModel) {
                    // (born closed): the non-surface torques, before the engaged surfaces join M.
                    SurfacesKappaNonFin (e, inp.Torque, engineBody);
                    // (born closed): the inertia Vessel.MOI leaves out, for kappa's measured side.
                    SurfacesKappaInertia (e, vessel, reference, com);
                    SurfacesTorque (e, inp);
                }

                // (born closed: option 2048): the reference ring's value at this step's UT, read by the
                // lateral force, the reference and the main throttle below.
                caps |= RingStep (e);

                // Lateral force: two motif columns after the ctrlState ones, only when the
                // client asked for them (born closed: n = 2 x gimbals + 3 otherwise).
                bool planned = PlanTranslation (e, vessel, reference, com, vessel.ctrlState,
                    stage, warp);
                int n = nGimbalColumns + 3 + (planned ? 2 : 0);
                inp.Resize (n);

                // (born closed: option 128): each gimbal's engines at the thrust of its horizon, and
                // the torque that spool adds (AttitudeV1GimbalTrim.cs). Without it: finalThrust, as before.
                bool gimbalTrim = (e.Options & AttitudeWrite.OptionGimbalTrim) != 0;
                if (gimbalTrim)
                    caps |= GimbalTrimPrepare (e, com, reference, dt);

                // ------------------------------------------------------- B columns
                BuildGimbalColumns (e, inp, com, reference, gimbalTrim, planned, dt, ref caps);
                double[] served = CtrlChannelColumns (e, vessel, inp, com, reference, precision, hash, stage, n,
                    nGimbalColumns, dt, surfaceModel, gimbalTrim, ref caps);
                // (born closed: option 4096): the shadow allocation's snapshot, before the lateral-force layer
                // shifts the gimbal bounds. Reads only; its own failure never reaches the loop.
                bool allocation = AttitudeWrite.AllocationOn (e.Options);
                if (allocation)
                    AllocationPrepareSafe (e, vessel, reference, com, inp, n, nGimbalColumns, dt, served, precision,
                        surfaceModel, caps);
                if (planned)
                    TranslationColumnsStep (e, vessel, reference, com, inp, n, nGimbalColumns, dt, served, ref caps);
                // (born closed): a doubtful family freezes its ctrlState columns BEFORE the
                // law -- no authority (B = 0), bounds at the served u0, not written: the leased
                // gimbals are allocated alone. The fly-by-wire order (motif 20) is read here, armed.
                long hookMotif = 0;
                bool hooked = false;
                e.FrozenAxes = 0;
                if (families)
                    FreezeFamilies (e, vessel, inp, n, nGimbalColumns, registry, ref motif, ref hookMotif, ref hooked);
                // R1: statuses, actions and computed authority of every column (published).
                if (registry)
                    FillEffectorTable (e, inp, n, nGimbalColumns, planned);
                MappedAuthority (e, inp, n, ref caps);

                // --------------------------------------------------------- reference
                inp.ReferenceValid = false;
                double ut = Planetarium.GetUniversalTime ();
                ReferenceStep (e, reference, inp, warp, ut, ref motif, ref caps);

                // --------------------------------------------------------------- law
                var o = e.Output;
                RunLaw (e, inp, o, surfaceModel, allocation, ut, ref motif, ref caps);

                // ------------------------------------------------ M3/M4: write or not
                // Guards are published on the axes of the arm mask (in shadow, what WOULD
                // fall back); each armed CHANNEL decides on its own axes: roll = body y,
                // pitch/yaw = body x and z.
                long common = motif;
                long armedGuards = AttitudeWrite.ArmedAxisGuardMotifs (o.AxisGuardMask, e.AxesMask);
                long rollGuards = AttitudeWrite.ArmedAxisGuardMotifs (o.AxisGuardMask,
                    e.AxesMask & AttitudeWrite.ArmRoll);
                long pitchYawGuards = AttitudeWrite.ArmedAxisGuardMotifs (o.AxisGuardMask,
                    e.AxesMask & AttitudeWrite.ArmPitchYaw);
                motif |= armedGuards;
                double rho = AttitudeWrite.RollCoupling (inp.B, inp.UMin, inp.UMax, n,
                    nGimbalColumns);
                int jPitch = nGimbalColumns, jRoll = nGimbalColumns + 1, jYaw = nGimbalColumns + 2;
                double rollCommand = double.NaN;
                bool scalarOk = o.Computed && AttitudeWrite.RollCommand (inp.U0 [jRoll],
                    o.TorqueAllocTarget [1], inp.B [1 * n + jRoll], out rollCommand);
                int writeState = AttitudeWrite.WriteShadow;
                int writeStatePitchYaw = AttitudeWrite.WriteShadow;
                bool contact = false;
                int ctrlNowAxes = 0;
                bool allocationWrote = false;
                if (e.Mode == ModeArmed)
                    ArmedWrite (e, vessel, inp, o, n, nGimbalColumns, stage, rules, families, registry, planned,
                        rcsCombined, served, ut, hooked, hookMotif, common, pitchYawGuards, rollGuards, rho, scalarOk,
                        jPitch, jRoll, jYaw, ctrlLastAxes, ctrlNowAxes, ref motif, ref caps, ref rollCommand,
                        ref writeState, ref writeStatePitchYaw, ref contact, ref allocationWrote);
                e.LastWriteStateRoll = writeState;
                e.LastWriteStatePitchYaw = writeStatePitchYaw;
                AfterWriteDecision (e, vessel, reference, com, ut, dt, stage, warp, nGimbalColumns, surfaceModel,
                    families, allocation, motif, ref caps);

                // ------------------------------------------------------------- frame
                long end = Stopwatch.GetTimestamp ();
                e.CostMicrosLast = (end - t0) * 1e6 / Stopwatch.Frequency;
                if (e.CostMicrosLast > e.CostMicrosMax)
                    e.CostMicrosMax = e.CostMicrosLast;
                WriteFrame (e, vessel, stage, ut, dt, motif, caps, served, engineBody, rcsBody,
                    wheelBody, rho, writeState, rollCommand, writeStatePitchYaw, contact);
                WriteTranslationFrame (e, n, nGimbalColumns,
                    planned && writeStatePitchYaw == AttitudeWrite.WriteWriting && !allocationWrote);
                // (born closed): the named evidence block of this step.
                UpdateEvidenceBlock (e, ut, planned);
                e.LastMotif = motif;
            } catch (Exception exc) {
                TickFailed (e, motif, exc);
            }
        }

        // TickEntry: a decision of the previous step that the fly-by-wire never consumed is dropped, and said.
        static void DropUnconsumed (Entry e, ref long motif)
        {
            // M3/M4: a decision of the previous step that the fly-by-wire callback never
            // consumed (hook lost, vessel not fed): dropped, and said.
            if (e.WriteRoll || e.WritePitchYaw) {
                e.WriteRoll = false;
                e.WritePitchYaw = false;
                motif |= MotifFlyByWireMissed;
            }
            if (e.T.WriteThrottle) {
                // Lateral force: throttles decided but never written. Back to the main
                // throttle at once rather than held at a stale offset.
                e.T.WriteThrottle = false;
                e.T.MissedThrottle = true;
                ReleaseDiffThrottles (e);
            }
            // Computed levers: an X/Y write decided but never done (same step as the
            // throttles, same reason bit) is dropped.
            e.T.WriteRcs = false;
            // (option 512): a main throttle decided but never written is dropped, and counted.
            if (e.Th.Write) {
                e.Th.Write = false;
                e.Th.Missed++;
            }
            // (option 8192): an allocation write decided but never written is dropped, its throttles back to
            // the main throttle at once (as the layer's).
            if (e.Al.Write) {
                e.Al.Write = false;
                e.Al.Missed++;
                AllocationReleaseThrottles (e);
            }
        }

        // TickEntry: SurfaceModelV1's step begins (engagement, shift); returns whether the model is on.
        static bool SurfacesEngage (Entry e, int stage, int rules, int lastWrittenAxes, ref long motif,
            ref long caps)
        {
            // Lot 3, 3.1 (born closed): SurfaceModelV1's records, the Mach the surfaces will
            // read, and the surfaces engaged in this step (from the last capture). only on
            // axes the loop owns -- written by its own link at the previous step and still
            // permitted now -- and the law's M changing definition without a step.
            bool surfaceModel = e.Sm.Mode != SurfaceModel.ModeOff;
            // (born closed: option 16): the client's write mask may hold the surfaces out of the
            // law for this reference -- none of the loop's axes is owned for their engagement.
            bool surfacesHeldOut = e.Mode == ModeArmed && (AttitudeWrite.EffectiveWriteMask (e.WriteMask,
                e.Options) & AttitudeWrite.WriteSurfacesOut) != 0;
            if (surfacesHeldOut)
                motif |= AttitudeWrite.MotifSurfacesHeldOut;
            // (attitude_surfaces_v1 flag 512, born closed): the opposed surfaces held neutral at this step,
            // decided before the surfaces are classified (they answer nothing then). False without the flag.
            e.Sm.HoldOpposedNow = surfaceModel && AttitudeWrite.HoldOpposedSurfaces (rules, e.Mode, stage,
                e.Sm.Opposed && e.Sm.OpposedHeldFlag && e.Sm.Mode == SurfaceModel.ModeArmed);
            if (surfaceModel) {
                SurfacesBegin (e, stage, AttitudeWrite.SurfaceOwnedAxes (e.Mode, e.AxesMask, e.WriteMask,
                    e.Options, stage, lastWrittenAxes));
                SurfacesShift (e);
                caps |= CapSurfaceModel;
            }
            return surfaceModel;
        }

        // TickEntry: omega, the inertia and the measured omega-dot.
        static void MeasureRotation (Entry e, Vessel vessel, AttitudeInput inp, double dt, bool warp,
            ref long motif)
        {
            Vector3 omega = vessel.angularVelocity;
            Vector3 moi = vessel.MOI;
            inp.Omega [0] = omega.x;
            inp.Omega [1] = omega.y;
            inp.Omega [2] = omega.z;
            inp.Inertia [0] = moi.x * Frames.TonneToKilogram;
            inp.Inertia [1] = moi.y * Frames.TonneToKilogram;
            inp.Inertia [2] = moi.z * Frames.TonneToKilogram;
            bool consecutive = e.HavePrevious && ownTick == e.PreviousTick + 1 && !warp &&
                (motif & MotifTopologyChanged) == 0;
            if (consecutive) {
                inp.OmegaDotMeasured [0] = (omega.x - e.PreviousOmega.x) / dt;
                inp.OmegaDotMeasured [1] = (omega.y - e.PreviousOmega.y) / dt;
                inp.OmegaDotMeasured [2] = (omega.z - e.PreviousOmega.z) / dt;
            } else {
                inp.OmegaDotMeasured [0] = 0.0;
                inp.OmegaDotMeasured [1] = 0.0;
                inp.OmegaDotMeasured [2] = 0.0;
                motif |= MotifTickGap;
            }
            inp.OmegaDotValid = consecutive;
            e.HavePrevious = true;
            e.PreviousTick = ownTick;
            e.PreviousOmega = omega;
        }

        // TickEntry: the realized engine and RCS torques, in the body frame.
        static void RealizedTorques (Entry e, Vector3 com, Transform reference, ref long caps,
            out Vector3 engineBody, out Vector3 rcsBody)
        {
            var engineWorld = new Vector3 (0f, 0f, 0f);
            for (int i = 0; i < e.Engines.Count; i++) {
                var engine = e.Engines [i];
                if (engine != null)
                    engineWorld = AttitudeGeometry.Add (engineWorld,
                        AttitudeGeometry.EngineTorqueWorld (engine, com));
            }
            caps |= CapEngineTorque;
            var rcsWorld = new Vector3 (0f, 0f, 0f);
            for (int i = 0; i < e.Rcs.Count; i++) {
                var rcs = e.Rcs [i];
                if (rcs != null)
                    rcsWorld = AttitudeGeometry.Add (rcsWorld,
                        AttitudeGeometry.RcsTorqueWorld (rcs, com));
            }
            caps |= CapRcsTorque;
            engineBody = reference.InverseTransformDirection (engineWorld);
            rcsBody = reference.InverseTransformDirection (rcsWorld);
        }

        // TickEntry: the ctrlState channel's half-columns and the wheel torque; returns the precision mode.
        static bool CtrlStateColumns (Entry e, Vector3 com, Transform reference, bool registry, bool families,
            double[] wheelBody, ref long motif, ref long caps)
        {
            // ctrlState channel columns (RCS + wheels + surfaces), plus wheel torque.
            for (int k = 0; k < 9; k++) {
                e.BPos [k] = 0.0;
                e.BNeg [k] = 0.0;
            }
            wheelBody [0] = 0.0;
            wheelBody [1] = 0.0;
            wheelBody [2] = 0.0;
            bool precision = FlightInputHandler.fetch != null &&
                FlightInputHandler.fetch.precisionMode;
            for (int i = 0; i < e.Rcs.Count; i++) {
                var rcs = e.Rcs [i];
                if (rcs == null)
                    continue;
                if (registry) {
                    // R1: the module's columns, scaled when its status is exact-scaled.
                    if (!AddRcsRegistry (e, rcs, com, reference, precision))
                        motif |= MotifRcsModelApprox;
                } else if (!AttitudeGeometry.AddRcsColumns (rcs, com, reference, precision, e.BPos, e.BNeg))
                    motif |= MotifRcsModelApprox;
                caps |= CapRcsColumns;
            }
            for (int i = 0; i < e.Wheels.Count; i++) {
                var wheel = e.Wheels [i];
                if (wheel != null && AttitudeGeometry.AddWheel (wheel, wheelBody,
                        registry ? e.Effectors.WheelPos : e.BPos, registry ? e.Effectors.WheelNeg : e.BNeg)) {
                    caps |= CapWheelTorque | CapWheelColumns;
                    if (registry)
                        e.Effectors.Family (EffectorRegistry.FamilyWheel, EffectorRegistry.StatusExact, 1);
                }
            }
            if (registry) {
                // R1: the ctrlState columns are the sum of the families' sub-columns.
                for (int k = 0; k < 9; k++) {
                    e.BPos [k] = e.Effectors.RcsPos [k] + e.Effectors.WheelPos [k];
                    e.BNeg [k] = e.Effectors.RcsNeg [k] + e.Effectors.WheelNeg [k];
                }
            }
            if (families) {
                // the surfaces leave B (unmodelled); motif 14 stays, informational.
                motif |= ClassifySurfaces (e);
            } else {
                for (int i = 0; i < e.Surfaces.Count; i++) {
                    var surface = e.Surfaces [i];
                    if (surface != null && AttitudeGeometry.AddSurface (surface, e.BPos, e.BNeg)) {
                        motif |= MotifSurfaceApprox;
                        caps |= CapSurfaceColumns;
                    }
                }
            }
            return precision;
        }

        // TickEntry: an earlier change's nozzles (option 16384); returns whether they are modelled this step.
        static bool RcsCombinedBegin (Entry e, Vector3 com, Transform reference, bool precision, ref long caps)
        {
            // (born closed: option 16384): the nozzles of every RCS module as ModuleRCS fires them, and the
            // rest of the ctrlState columns. Without the option nothing is read.
            bool rcsCombined = false;
            if (RcsCombinedOn (e)) {
                rcsCombined = RcsCombinedPrepare (e, com, reference, precision);
                if (rcsCombined)
                    caps |= CapRcsCombined;
            } else {
                e.Rc.Modelled = false;
            }
            return rcsCombined;
        }

        // TickEntry: the gimbals' columns, deflections and bounds.
        static void BuildGimbalColumns (Entry e, AttitudeInput inp, Vector3 com, Transform reference,
            bool gimbalTrim, bool planned, double dt, ref long caps)
        {
            for (int g = 0; g < e.Gimbals.Count; g++) {
                var gr = e.Gimbals [g];
                var gimbal = gr.Gimbal;
                int jx = 2 * g, jy = 2 * g + 1;
                bool leased = gimbal != null && Actuation.GimbalIsLeased (gimbal);
                bool usable = gimbal != null && gimbal.moduleIsEnabled &&
                    (leased || (gimbal.gimbalActive && !gimbal.gimbalLock));
                float dx = gimbal == null || (!leased && gimbal.gimbalLock) ? 0f : gimbal.actuationLocal.x;
                float dy = gimbal == null || (!leased && gimbal.gimbalLock) ? 0f : gimbal.actuationLocal.y;
                // (born closed): a module with several non-parallel pivots, mapped per
                // pivot; its deflection is the module's, in the frame of pivot 0.
                gr.PivotsMapped = GimbalPivots.Mapped (e.PivotMode) && gimbal != null &&
                    AttitudeGeometry.RefreshPivots (gimbal, gr.Pivots);
                if (gr.PivotsMapped) {
                    if (!leased && !gimbal.gimbalLock)
                        AttitudeGeometry.PivotZeroDeflection (gimbal, gr.Pivots, out dx, out dy);
                    gr.Pivots.StartX = dx;
                    gr.Pivots.StartY = dy;
                    caps |= CapGimbalPivots;
                }
                Vector3 colX = new Vector3 (0f, 0f, 0f), colY = new Vector3 (0f, 0f, 0f);
                double[] spool = gimbalTrim ? gr.SpoolThrust : null;
                if (gimbal != null && gr.PivotsMapped)
                    AttitudeGeometry.GimbalColumnsPivots (gimbal, gr.PartEngines, com,
                        reference, gr.Pivots, dx, dy, spool, out colX, out colY, out gr.FreeX,
                        out gr.FreeY);
                else if (gimbal != null)
                    AttitudeGeometry.GimbalColumns (gimbal, gr.PartEngines, com, reference,
                        dx, dy, spool, out colX, out colY);
                SetColumn (inp, jx, colX);
                SetColumn (inp, jy, colY);
                inp.U0 [jx] = dx;
                inp.U0 [jy] = dy;
                float limiter = gimbal == null ? 0f
                    : Math.Min (100f, Math.Max (0f, gimbal.gimbalLimiter)) * 0.01f;
                if (usable) {
                    inp.UMin [jx] = -Math.Abs (gimbal.gimbalRangeXN) * limiter;
                    inp.UMax [jx] = Math.Abs (gimbal.gimbalRangeXP) * limiter;
                    inp.UMin [jy] = -Math.Abs (gimbal.gimbalRangeYN) * limiter;
                    inp.UMax [jy] = Math.Abs (gimbal.gimbalRangeYP) * limiter;
                } else {
                    inp.UMin [jx] = dx;
                    inp.UMax [jx] = dx;
                    inp.UMin [jy] = dy;
                    inp.UMax [jy] = dy;
                }
                inp.UPref [jx] = 0.0;
                inp.UPref [jy] = 0.0;
                inp.Priority [jx] = 1.0;
                inp.Priority [jy] = 1.0;
                if (planned)
                    RecordGimbalGeometry (e, g, gimbal, gr.PartEngines, reference, dx,
                        usable, dt, gr.PivotsMapped ? gr.Pivots : null, dy);
            }
            if (e.Gimbals.Count > 0)
                caps |= CapGimbalColumns;
        }

        // TickEntry: the served command, the ctrlState columns of the QP and what joins them (surfaces, RCS
        // in flight, gimbal trim); returns the served command.
        static double[] CtrlChannelColumns (Entry e, Vessel vessel, AttitudeInput inp, Vector3 com,
            Transform reference, bool precision, ulong hash, int stage, int n, int nGimbalColumns, double dt,
            bool surfaceModel, bool gimbalTrim, ref long caps)
        {
            var ctrl = vessel.ctrlState;
            double[] served = e.Served;
            served [0] = ctrl == null ? 0.0 : ctrl.pitch;
            served [1] = ctrl == null ? 0.0 : ctrl.roll;
            served [2] = ctrl == null ? 0.0 : ctrl.yaw;
            // (born closed: option 32): the RCS torque in flight -- the served command's, which the
            // RCS fires one render frame later, minus that of the command the measured torque came from.
            if ((e.Options & AttitudeWrite.OptionRcsInFlight) != 0)
                RcsInFlightStep (e, com, reference, precision, served, hash, stage);
            else
                e.RcsFlight.Reset ();
            for (int a = 0; a < 3; a++) {
                int j = nGimbalColumns + a;
                // The QP sees the mean of the two half-columns; both are published.
                for (int r = 0; r < 3; r++)
                    inp.B [r * n + j] = 0.5 * (e.BPos [3 * a + r] + e.BNeg [3 * a + r]);
                inp.U0 [j] = served [a];
                inp.UMin [j] = -1.0;
                inp.UMax [j] = 1.0;
                inp.UPref [j] = 0.0;
                inp.Priority [j] = 3.0;
            }
            // Lot 3, 3.1: the engaged surfaces' sub-columns and their free torque (armed only).
            if (surfaceModel)
                SurfacesColumns (e, inp, n, nGimbalColumns, served, dt);
            else
                inp.UseTorqueFree = false;
            // (born closed: option 32): what the RCS will fire anyway is not asked again.
            if ((e.Options & AttitudeWrite.OptionRcsInFlight) != 0 && RcsInFlightApply (e, inp))
                caps |= CapRcsInFlight;
            // (born closed: option 128): the spool's torque is not asked again, and a gimbal
            // column without effect is regularized for real toward neutral (the law's TrimNullColumns).
            if (gimbalTrim)
                GimbalTrimApply (e, inp);
            inp.TrimNullColumns = gimbalTrim ? nGimbalColumns : 0;
            return served;
        }

        // TickEntry: the shadow allocation's snapshot, its failure kept in the allocation.
        static void AllocationPrepareSafe (Entry e, Vessel vessel, Transform reference, Vector3 com,
            AttitudeInput inp, int n, int nGimbalColumns, double dt, double[] served, bool precision,
            bool surfaceModel, long caps)
        {
            try {
                AllocationPrepare (e, vessel, reference, com, inp, n, nGimbalColumns, dt, served, precision,
                    !surfaceModel && (caps & (CapWheelColumns | CapSurfaceColumns)) == 0);
            } catch (Exception exc) {
                AllocationFailed (e, exc);
            }
        }

        // TickEntry: the lateral force's columns, when it is planned this step.
        static void TranslationColumnsStep (Entry e, Vessel vessel, Transform reference, Vector3 com,
            AttitudeInput inp, int n, int nGimbalColumns, double dt, double[] served, ref long caps)
        {
            // Honest translation (bits 16/32) reads the step's dt and the served rotation;
            // nothing else does.
            e.T.StepDt = dt;
            e.T.Served [0] = served [0];
            e.T.Served [1] = served [1];
            e.T.Served [2] = served [2];
            ApplyTranslationColumns (e, vessel, reference, com, inp, n, nGimbalColumns);
            // (born closed: option 256): the free authority was computed this step.
            if (e.T.FreeComputed)
                caps |= CapTranslationFree;
        }

        // TickEntry: the doubtful families' ctrlState columns frozen before the law.
        static void FreezeFamilies (Entry e, Vessel vessel, AttitudeInput inp, int n, int nGimbalColumns,
            bool registry, ref long motif, ref long hookMotif, ref bool hooked)
        {
            long pre = motif;
            if (e.Mode == ModeArmed) {
                hookMotif = EnsureHook (e, vessel);
                hooked = true;
                if (!AttitudeWrite.OrderVerified (e.ChainOwnIndex, e.ChainKrpcIndex, e.ChainLength))
                    pre |= MotifFlyByWireOrder;
            }
            e.FrozenAxes = registry
                ? EffectorRegistry.FrozenAxes ((pre & MotifFlyByWireOrder) != 0,
                    e.Effectors.RcsUnmodeledAxes, e.SurfaceAxesUnneutralizable)
                : AttitudeWrite.FrozenCtrlAxes (e.Options, pre, e.SurfaceAxesUnneutralizable);
            for (int a = 0; a < 3; a++) {
                if ((e.FrozenAxes & (1 << a)) == 0)
                    continue;
                int j = nGimbalColumns + a;
                for (int r = 0; r < 3; r++)
                    inp.B [r * n + j] = 0.0;
                inp.UMin [j] = inp.U0 [j];
                inp.UMax [j] = inp.U0 [j];
            }
            motif |= AttitudeWrite.FrozenMotifs (e.FrozenAxes);
        }

        // TickEntry: the authority columns of the mapped gimbal modules.
        static void MappedAuthority (Entry e, AttitudeInput inp, int n, ref long caps)
        {
            // the authority of a mapped module = its unclamped columns (false, and alpha
            // from B, unless a module is mapped this step: born closed).
            inp.UseBAuthority = false;
            for (int g = 0; g < e.Gimbals.Count; g++) {
                var gr = e.Gimbals [g];
                if (!gr.PivotsMapped || gr.Gimbal == null)
                    continue;
                if (!inp.UseBAuthority) {
                    Array.Copy (inp.B, inp.BAuthority, 3 * n);
                    inp.UseBAuthority = true;
                }
                SetColumn (inp.BAuthority, n, 2 * g, gr.FreeX);
                SetColumn (inp.BAuthority, n, 2 * g + 1, gr.FreeY);
                // (mode 2, born closed): the free columns scaled per axis so that
                // sum |B| span gives the module's EXACT largest realized torque over the
                // law's span (+16 % on the heavy booster's engines with the free columns).
                if (e.PivotMode == GimbalPivots.ModeExactAuthority && gr.Pivots.TorqueColsValid &&
                        ExactAuthorityColumns (inp, n, g, gr))
                    caps |= CapGimbalExactAuthority;
            }
        }

        // TickEntry: the reference in the body frame, the roll target and the feed-forward.
        static void ReferenceStep (Entry e, Transform reference, AttitudeInput inp, bool warp, double ut,
            ref long motif, ref long caps)
        {
            e.RefBody [0] = double.NaN;
            e.RefBody [1] = double.NaN;
            e.RefBody [2] = double.NaN;
            e.FfBody [0] = 0.0;
            e.FfBody [1] = 0.0;
            e.FfBody [2] = 0.0;
            if (!e.HaveReference) {
                motif |= MotifNoReference;
            } else if (ut > e.UtValidUntil) {
                motif |= MotifReferenceStale;
            } else {
                try {
                    // (option 2048): the ring's direction of this step when it serves one, never with
                    // the standing reference's omega_ff; else the standing reference, as before.
                    var dFrame = e.Frame;
                    double dX = e.DirX, dY = e.DirY, dZ = e.DirZ;
                    bool ringDir = RingDirection (e, ref dFrame, ref dX, ref dY, ref dZ);
                    Vector3d dWorld = dFrame.DirectionToWorldSpace (new Vector3d (dX, dY, dZ));
                    Vector3 dBody = reference.InverseTransformDirection (
                        new Vector3 ((float)dWorld.x, (float)dWorld.y, (float)dWorld.z));
                    Vector3d ffWorld = e.Frame.DirectionToWorldSpace (new Vector3d (e.FfX, e.FfY, e.FfZ));
                    Vector3 ffBody = reference.InverseTransformDirection (
                        new Vector3 ((float)ffWorld.x, (float)ffWorld.y, (float)ffWorld.z));
                    if (ringDir)
                        ffBody = new Vector3 (0f, 0f, 0f);
                    e.RefBody [0] = dBody.x;
                    e.RefBody [1] = dBody.y;
                    e.RefBody [2] = dBody.z;
                    e.FfBody [0] = ffBody.x;
                    e.FfBody [1] = ffBody.y;
                    e.FfBody [2] = ffBody.z;
                    if (AttitudeMath.PointingError (dBody.x, dBody.y, dBody.z, inp.Error)) {
                        inp.ReferenceValid = true;
                        caps |= CapReference;
                    }
                } catch {
                    motif |= MotifFrameConversion;
                }
            }
            // (born closed: option 1024 and a roll mode 1 reference): the roll error into the law. Roll
            // mode 2 (shadow): the same error into Error[1] for the frame only, RollTargetValid left false: the
            // law ignores Error[1] then (AttitudeMath, RollTargetTests' born-closed draws), bit for bit mode 0.
            inp.RollTargetValid = false;
            if (inp.ReferenceValid && e.RollTargetOn && (e.Options & AttitudeWrite.OptionRollTarget) != 0 &&
                    RollTargetStep (e, reference, inp)) {
                caps |= CapRollTarget;
                if (e.RollTargetShadow)
                    inp.RollTargetValid = false;
            }
            inp.OmegaFf [0] = e.FfBody [0];
            inp.OmegaFf [1] = e.FfBody [1];
            inp.OmegaFf [2] = e.FfBody [2];
            inp.OmegaDotFf [0] = 0.0;
            inp.OmegaDotFf [1] = 0.0;
            inp.OmegaDotFf [2] = 0.0;
            inp.OmegaMax = e.HaveReference ? e.OmegaMax : 0.0;
            inp.OmegaMaxAxis [0] = e.HaveReference ? e.OmegaMaxX : 0.0;
            inp.OmegaMaxAxis [1] = e.HaveReference ? e.OmegaMaxY : 0.0;
            inp.OmegaMaxAxis [2] = e.HaveReference ? e.OmegaMaxZ : 0.0;
            if (warp) {
                // Physics warp: a real loop would fall back; the shadow restarts.
                inp.OmegaDotValid = false;
            }
        }

        // TickEntry: the law, then what reads its output before the write decision.
        static void RunLaw (Entry e, AttitudeInput inp, AttitudeOutput o, bool surfaceModel, bool allocation,
            double ut, ref long motif, ref long caps)
        {
            AttitudeMath.Step (e.Gains, inp, e.Law, e.Work, o);
            if (o.NullColumnsTrimmed > 0)
                caps |= CapGimbalTrimNull;
            if (o.Computed) {
                caps |= CapLaw;
                e.Computed++;
                e.ConsumedSequence = e.Sequence;
                e.ConsumedUtStamp = e.UtStamp;
                if (!o.Converged)
                    motif |= MotifNotConverged;
            }
            if (o.ResidualGuard)
                motif |= MotifResidualGuard;
            if (o.OmegaGuard)
                motif |= MotifOmegaGuard;
            if (o.SaturationGuard)
                motif |= MotifSaturationGuard;
            if (surfaceModel) {
                SurfacesResidual (e, inp, o);
                // (born closed): one step of the physical slope kappa.
                SurfacesKappaStep (e, inp, o);
                motif |= SurfaceMotifs (e);
            }
            // (born closed: option 4096): the shadow allocation of this step, after the law. Writes nothing.
            if (allocation) {
                try {
                    caps |= AllocationSolve (e, o, ut);
                } catch (Exception exc) {
                    AllocationFailed (e, exc);
                }
            }
        }

        // TickEntry, armed (mode 1): the fly-by-wire hook, the contact, then each armed channel decides whether it
        // writes (pitch/yaw, roll), and the surfaces are held neutral. common and ctrlNowAxes are the tick's values,
        // not read after this.
        static void ArmedWrite (Entry e, Vessel vessel, AttitudeInput inp, AttitudeOutput o, int n,
            int nGimbalColumns, int stage, int rules, bool families, bool registry, bool planned, bool rcsCombined,
            double[] served, double ut, bool hooked, long hookMotif, long common, long pitchYawGuards,
            long rollGuards, double rho, bool scalarOk, int jPitch, int jRoll, int jYaw, int ctrlLastAxes,
            int ctrlNowAxes, ref long motif, ref long caps, ref double rollCommand, ref int writeState,
            ref int writeStatePitchYaw, ref bool contact, ref bool allocationWrote)
        {
            common |= hooked ? hookMotif : EnsureHook (e, vessel);
            if (!AttitudeWrite.OrderVerified (e.ChainOwnIndex, e.ChainKrpcIndex, e.ChainLength))
                common |= MotifFlyByWireOrder;
            // Contact: on the ground or in the water (PRELAUNCH, the pad before any
            // flight, is not a touchdown), or a demand no actuator can meet. the first
            // half alone is the MEASURED contact a hold may follow (option 8).
            bool measuredContact = (vessel.Landed && vessel.situation != Vessel.Situations.PRELAUNCH) ||
                vessel.Splashed;
            contact = measuredContact || AttitudeWrite.ImpossibleDemand (o.Unrealized, e.AxesMask);
            if (contact)
                common |= MotifContact;

            // ---- pitch/yaw (M4): gimbals leased under the loop's own authority,
            // RCS by ctrlState after the AutoPilot (fly-by-wire callback).
            bool pitchYawWritten = false;
            if ((e.AxesMask & AttitudeWrite.ArmPitchYaw) != 0)
                pitchYawWritten = PitchYawChannel (e, vessel, inp, o, n, nGimbalColumns, stage, rules, families,
                    planned, ut, common, pitchYawGuards, measuredContact, jPitch, jYaw, ref motif, ref caps,
                    ref ctrlNowAxes, ref allocationWrote, ref writeStatePitchYaw);

            // (born closed): the surfaces are held neutral this step when the loop
            // writes ctrlState pitch/yaw now, or wrote pitch/yaw (or a roll they answer)
            // at the last fly-by-wire.
            // (attitude_surfaces_v1 flag 256): a roll written alone no longer starts it.
            bool neutralize = AttitudeWrite.NeutralizeSurfaces (rules, e.Mode, stage,
                ctrlNowAxes, ctrlLastAxes, e.SurfaceAxes & ~e.SurfaceAxesUnneutralizable,
                SurfacesRollAloneFree (e));

            // ---- roll (M3). When the loop owns the gimbals this step, no stock
            // mixing is left: the roll command is the allocation's own.
            if ((e.AxesMask & AttitudeWrite.ArmRoll) != 0)
                RollChannel (e, inp, o, stage, rules, families, neutralize, rcsCombined, served, ut, common,
                    rollGuards, rho, scalarOk, pitchYawWritten, allocationWrote, jRoll, ref rollCommand,
                    ref writeState, ref motif, ref caps);
            motif |= common;

            // hold the answering surfaces neutral until BetterLateThanNever. If
            // the field cannot be written, no ctrlState is written this step (the
            // leased gimbals are).
            // (flag 512): at a step option 1 does not neutralize, the surfaces held by their opposed
            // verdict are held all the same (with option 1's hold they are among the held ones), and a hold
            // that cannot be done writes no ctrlState, as option 1's. Without the flag: exactly.
            bool holdOpposed = !neutralize && e.Sm.HoldOpposedNow;
            if (neutralize || holdOpposed)
                HoldSurfacesStep (e, registry, neutralize, holdOpposed, ref writeState, ref motif);
        }

        // TickEntry, armed: the pitch/yaw channel (M4); returns whether it writes this step.
        static bool PitchYawChannel (Entry e, Vessel vessel, AttitudeInput inp, AttitudeOutput o, int n,
            int nGimbalColumns, int stage, int rules, bool families, bool planned, double ut, long common,
            long pitchYawGuards, bool measuredContact, int jPitch, int jYaw, ref long motif, ref long caps,
            ref int ctrlNowAxes, ref bool allocationWrote, ref int writeStatePitchYaw)
        {
            bool pitchYawWritten = false;
            long py = common | pitchYawGuards;
            double age = e.HaveReference ? ut - e.UtStamp : double.PositiveInfinity;
            // (born closed: option 16): bit 8 of the client's write mask holds the
            // reference past 0.3 s, up to its own validity (motif 2 still ends it).
            if (AttitudeWrite.PitchYawReferenceOld (age, e.WriteMask, e.Options))
                py |= MotifPitchYawReferenceOld;
            else if (AttitudeWrite.PitchYawReferenceHeld (age, e.WriteMask, e.Options))
                motif |= AttitudeWrite.MotifPitchYawReferenceHeld;
            if ((e.WriteMask & AttitudeWrite.ArmPitchYaw) == 0)
                py |= MotifPitchYawWriteOff;
            if (pitchYawGuards != 0)
                e.PitchYawHoldUntil = ut + AttitudeWrite.GuardHoldSeconds;
            else if (ut < e.PitchYawHoldUntil)
                py |= MotifPitchYawGuardHold;
            // (born closed: option 64): bit 16 of the client's write mask -- pitch/yaw only while
            // the gimbals lead the ctrlState channel (the law's alpha rule on body x and z), never again
            // under the bit once they stopped leading after a write (motifs 42, 43). Without the bit in
            // effect the latch clears and nothing else changes.
            bool leadBit = (AttitudeWrite.EffectiveWriteMask (e.WriteMask, e.Options) &
                AttitudeWrite.WriteGimbalsLead) != 0;
            long leadMotifs = 0;
            if (leadBit || e.LeadLatched) {
                bool lead = leadBit && AttitudeWrite.GimbalsLead (
                    inp.UseBAuthority && inp.BAuthority.Length >= 3 * n ? inp.BAuthority : inp.B,
                    inp.UMin, inp.UMax, n, nGimbalColumns);
                e.LeadLatched = AttitudeWrite.LeadLatch (e.LeadLatched, leadBit,
                    e.LeadWritten && e.WritePitchYawTick == ownTick - 1, lead);
                leadMotifs = AttitudeWrite.LeadMotifs (leadBit, lead, e.LeadLatched);
                py |= leadMotifs;
            }
            bool write = AttitudeWrite.MayWritePitchYaw (e.Mode, e.AxesMask, stage,
                o.Computed, py, rules) && leadMotifs == 0;
            if (write && !HoldAuthority (e, vessel)) {
                py |= MotifGimbalAuthority;
                write = false;
            }
            // a write made under bit 16 (the latch's "wrote at the previous step").
            e.LeadWritten = leadBit && write;
            if (write) {
                // (born closed: option 8192): the engine-by-engine allocation writes in place of
                // the law's allocation and the layer when its solve of this step is sound.
                allocationWrote = (e.Options & AttitudeWrite.OptionEngineAllocationWrite) != 0 &&
                    AllocationDecide (e, inp);
                int leased = 0;
                if (allocationWrote)
                    leased = AllocationCommandGimbals (e);
                for (int g = 0; g < e.Gimbals.Count && !allocationWrote; g++) {
                    int jx = 2 * g, jy = 2 * g + 1;
                    var gimbal = e.Gimbals [g].Gimbal;
                    var pivots = e.Gimbals [g].PivotsMapped ? e.Gimbals [g].Pivots : null;
                    if (gimbal == null ||
                            !(inp.UMax [jx] > inp.UMin [jx] || inp.UMax [jy] > inp.UMin [jy]))
                        continue;
                    float tx, ty;
                    if (planned) {
                        // Common offset + the allocation's attitude part.
                        tx = (float)(e.T.Common [jx] + inp.U0 [jx] + o.DeltaU [jx]);
                        ty = (float)(e.T.Common [jy] + inp.U0 [jy] + o.DeltaU [jy]);
                    } else {
                        tx = (float)(inp.U0 [jx] + o.DeltaU [jx]);
                        ty = (float)(inp.U0 [jy] + o.DeltaU [jy]);
                    }
                    try {
                        // pivots null (every V1 module) = the V1 overload.
                        if (Actuation.CommandGimbalForAttitude (e.AuthorityToken,
                                gimbal, tx, ty, pivots)) {
                            leased++;
                            // what a contact hold would command again (bookkeeping).
                            e.Gimbals [g].HeldX = tx;
                            e.Gimbals [g].HeldY = ty;
                            e.Gimbals [g].HeldTick = ownTick;
                        }
                    } catch (Exception exc) {
                        // Transforms not ready: this gimbal stays stock this step.
                        if (++e.FbwExceptions <= 5)
                            BridgeLog.Error ("AttitudeV1 bail cardan: " + exc.Message);
                    }
                }
                e.GimbalsLeased = leased;
                if (allocationWrote)
                    AllocationTakesLayer (e, planned);
                else if (planned)
                    CommitTranslation (e, inp, o, nGimbalColumns);
                else if (e.T.CommonComputed)
                    ClearReleasedCommon (e);
                if (allocationWrote) {
                    e.WritePitchValue = Clamp1 (e.Al.CmdRot [0]);
                    e.WriteYawValue = Clamp1 (e.Al.CmdRot [2]);
                    caps |= CapEngineAllocationWrite;
                } else {
                    e.WritePitchValue = Clamp1 (inp.U0 [jPitch] + o.DeltaU [jPitch]);
                    e.WriteYawValue = Clamp1 (inp.U0 [jYaw] + o.DeltaU [jYaw]);
                }
                if (families) {
                    // a frozen ctrlState axis is not written (NaN), the
                    // gimbals are; the callback writes each axis on its own.
                    if ((e.FrozenAxes & 1) != 0)
                        e.WritePitchValue = double.NaN;
                    if ((e.FrozenAxes & 4) != 0)
                        e.WriteYawValue = double.NaN;
                    ctrlNowAxes = (!double.IsNaN (e.WritePitchValue) ? 1 : 0) |
                        (!double.IsNaN (e.WriteYawValue) ? 4 : 0);
                }
                e.WritePitchYaw = true;
                e.WritePitchYawTick = ownTick;
                writeStatePitchYaw = AttitudeWrite.WriteWriting;
                pitchYawWritten = true;
            } else if (AttitudeWrite.ContactHold (rules, e.Mode, e.AxesMask, stage, measuredContact,
                    e.GimbalsLeased > 0 && e.AuthorityToken != null, py) && HoldAtContact (e, vessel)) {
                // (option 8): the measured contact while the client still allows
                // pitch/yaw: the gimbals stay leased at their last deflection, not
                // handed to the AutoPilot; no ctrlState written, the differential
                // throttles already back to the main throttle (HoldAtContact).
                if (planned)
                    e.T.Reasons |= AttitudeTranslation.ReasonNotWriting;
                py |= MotifPitchYawFallback | AttitudeWrite.MotifPitchYawContactHold;
                e.PitchYawFallbackSteps++;
                e.ContactHoldSteps++;
                writeStatePitchYaw = AttitudeWrite.WriteFallback;
            } else {
                // Bumpless: the stock Lerp resumes from where the gimbals are,
                // toward the AutoPilot's ctrlState.
                ReleaseAuthority (e);
                if (planned)
                    e.T.Reasons |= AttitudeTranslation.ReasonNotWriting;
                py |= MotifPitchYawFallback;
                e.PitchYawFallbackSteps++;
                writeStatePitchYaw = AttitudeWrite.WriteFallback;
            }
            motif |= py;
            return pitchYawWritten;
        }

        // TickEntry, armed: the roll channel (M3).
        static void RollChannel (Entry e, AttitudeInput inp, AttitudeOutput o, int stage, int rules,
            bool families, bool neutralize, bool rcsCombined, double[] served, double ut, long common,
            long rollGuards, double rho, bool scalarOk, bool pitchYawWritten, bool allocationWrote, int jRoll,
            ref double rollCommand, ref int writeState, ref long motif, ref long caps)
        {
            long r = common | rollGuards;
            bool commandOk = scalarOk;
            if (pitchYawWritten) {
                // the allocation's roll when it wrote (its roll column free only when the loop
                // writes the roll).
                rollCommand = !o.Computed ? double.NaN : allocationWrote ? Clamp1 (e.Al.CmdRot [1])
                    : Clamp1 (inp.U0 [jRoll] + o.DeltaU [jRoll]);
                commandOk = o.Computed && !double.IsNaN (rollCommand);
                // a frozen roll column is not written (its u0 is not ours).
                if (families && (e.FrozenAxes & 2) != 0)
                    commandOk = false;
            } else if (!(rho <= AttitudeWrite.RollCouplingMax)) {
                r |= MotifRollChannelUnmodeled;
            }
            if (o.Computed && !commandOk)
                r |= MotifRollChannelUnmodeled;
            // a surface that answers the roll and is not held neutral this
            // step would add a roll effectiveness the column does not have.
            // (flags 128, 256): and an engaged surface without its roll row likewise,
            // unless the roll effectiveness left out stays within RollShareMax of the column.
            if (SurfacesRollGate (e, rules, neutralize))
                r |= MotifRollChannelUnmodeled | AttitudeWrite.MotifRollSurfaceGate;
            if (rollGuards != 0)
                e.GuardHoldUntil = ut + AttitudeWrite.GuardHoldSeconds;
            else if (ut < e.GuardHoldUntil)
                r |= MotifGuardHold;
            if ((e.WriteMask & AttitudeWrite.ArmRoll) == 0)
                r |= MotifClientWriteOff;
            if (commandOk && AttitudeWrite.MayWrite (e.Mode, e.AxesMask, stage,
                    o.Computed, r, rules)) {
                // (born closed: option 16384): the command the RCS answers -- the law's, its roll held,
                // or its pitch/yaw held (only when the loop writes both this step): written just under the RCS
                // dead zone, which the RCS ignores and the wheels still get.
                if (rcsCombined) {
                    bool pyOwn = pitchYawWritten && e.WritePitchYawTick == ownTick &&
                        !double.IsNaN (e.WritePitchValue) && !double.IsNaN (e.WriteYawValue);
                    double pw = pyOwn ? e.WritePitchValue : served [0];
                    double yw = pyOwn ? e.WriteYawValue : served [2];
                    int decision = RcsCombinedDecide (e, inp, pw, rollCommand, yw, pyOwn);
                    if (decision == RcsCombined.RollHeld) {
                        rollCommand = RcsCombined.HeldValue (e.Rc.Set, 1, rollCommand);
                        caps |= CapRcsRollHeld;
                    } else if (decision == RcsCombined.PitchYawHeld) {
                        e.WritePitchValue = RcsCombined.HeldValue (e.Rc.Set, 0, e.WritePitchValue);
                        e.WriteYawValue = RcsCombined.HeldValue (e.Rc.Set, 2, e.WriteYawValue);
                        caps |= CapRcsPitchYawHeld;
                    }
                }
                e.WriteRoll = true;
                e.WriteRollValue = rollCommand;
                e.WriteTick = ownTick;
                writeState = AttitudeWrite.WriteWriting;
            } else {
                r |= MotifWriteFallback;
                e.FallbackSteps++;
                writeState = AttitudeWrite.WriteFallback;
            }
            motif |= r;
        }

        // TickEntry, armed: the answering surfaces held neutral, or no ctrlState written.
        static void HoldSurfacesStep (Entry e, bool registry, bool neutralize, bool holdOpposed,
            ref int writeState, ref long motif)
        {
            if (HoldSurfacesNeutral (e, holdOpposed)) {
                if (holdOpposed && e.Neutralized.Count > 0)
                    e.Sm.Sanctions |= SurfaceModel.SanctionOpposedHeld;
                if (neutralize)
                    motif |= AttitudeWrite.MotifSurfacesNeutralized;
                if (registry)
                    e.Effectors.NeutralizedSurfaces = e.Neutralized.Count;
            } else {
                e.WritePitchValue = double.NaN;
                e.WriteYawValue = double.NaN;
                if (e.WriteRoll) {
                    e.WriteRoll = false;
                    e.FallbackSteps++;
                    writeState = AttitudeWrite.WriteFallback;
                    motif |= MotifWriteFallback;
                }
                motif |= AttitudeWrite.MotifCtrlFrozenPitch |
                    AttitudeWrite.MotifCtrlFrozenRoll | AttitudeWrite.MotifCtrlFrozenYaw;
            }
        }

        // TickEntry: after the write decision, the main throttle, the roll excitation and the allocation's block.
        static void AfterWriteDecision (Entry e, Vessel vessel, Transform reference, Vector3 com, double ut,
            double dt, int stage, bool warp, int nGimbalColumns, bool surfaceModel, bool families,
            bool allocation, long motif, ref long caps)
        {
            // (born closed: option 512): the main throttle of this step, written at its fly-by-wire.
            if ((e.Options & AttitudeWrite.OptionMainThrottle) != 0)
                caps |= ThrottleStep (e, vessel, reference, com, ut, dt, stage, warp, nGimbalColumns);
            // (a) (born closed: nothing without the client's window): the roll excitation of
            // this step, added to the AutoPilot's roll by our fly-by-wire link -- never while the
            // loop writes the roll itself or holds the surfaces neutral.
            if (surfaceModel)
                SurfacesRollExcitation (e, ut, dt, families, (e.WriteRoll && e.WriteTick == ownTick) ||
                    (motif & AttitudeWrite.MotifSurfacesNeutralized) != 0);

            // (option 4096 or 8192): the allocation's block and frame, after the write decision.
            if (allocation) {
                try {
                    AllocationPublish (e, ut);
                } catch (Exception exc) {
                    AllocationFailed (e, exc);
                }
            }
        }

        // TickEntry: a tick that threw falls the vessel back (nothing escapes).
        static void TickFailed (Entry e, long motif, Exception exc)
        {
            e.WriteRoll = false;
            e.WritePitchYaw = false;
            e.Th.Write = false;            // no main throttle from a failed tick
            e.Al.Write = false;            // no allocation write from a failed tick
            e.Sm.Roll.ValueTick = -1;      // no excitation from a failed tick
            e.LastWriteStateRoll = AttitudeWrite.WriteShadow;
            e.LastWriteStatePitchYaw = AttitudeWrite.WriteShadow;
            try {
                ReleaseAuthority (e);
            } catch {
                // Nothing may escape the tick.
            }
            RestoreSurfaces (e);
            e.Exceptions++;
            e.Law.Reset ();
            e.HavePrevious = false;
            e.LastMotif = motif | MotifException |
                (e.Mode == ModeArmed ? MotifWriteFallback : 0L);
            if (e.Exceptions <= 5)
                BridgeLog.Error ("AttitudeV1 tick: " + exc);
        }
    }
}
