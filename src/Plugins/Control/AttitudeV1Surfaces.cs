using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using System.Reflection.Emit;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// AttitudeV1, lot 3 capacity 3.1: SurfaceModelV1, the control surfaces as a MODELED actuator.
    /// The replica is pure (Model/SurfaceModel.cs); this file reads the game into it and wires it
    /// into the loop.
    ///
    /// BORN CLOSED: AttitudeSurfacesV1 (mode 1 shadow, 2 armed) sets it for one arming; every
    /// arming resets it to 0 (and the scale guard to k = 1 with no evidence: mono-flight only),
    /// and with 0 nothing below runs: every frame, return and write is the build before's.
    ///
    /// When it runs (KSP 1.12.5 order, decompiled; ksp_knowledge):
    ///   * Earlyish (the attitude tick, before the parts): part.machNumber of each modeled surface
    ///     is kept -- the module reads it in its FixedUpdate, and FlightIntegrator rewrites it after
    ///     the parts; in the armed mode, the last capture is turned into the law's inputs.
    ///   * BetterLateThanNever (after every part's FixedUpdate, before the physics integration; the
    ///     transforms have not moved since the module ran): the CAPTURE. For each surface, the
    ///     module's own fields of this step (deflection, action, nVel, Qlift, Qdrag, liftForce,
    ///     dragForce) against the replica fed with the same inputs:
    ///       - identity of the force: |F_model - F_real| / |F_real| (plan 3.1 step 1, below 1e-3);
    ///       - the command law: the module's target (action) against the replica's target from this
    ///         step's ctrlState AND from the previous step's (which one the surface answered is the
    ///         open point C 6.2; counted, the armed mode needs the same-step answer established). A
    ///         surface held neutral answers nothing (its target is 0), so with the loop armed the
    ///         fly-by-wire callback also notes each module's liftForce: equal to this step's capture,
    ///         the module ran BEFORE the callback (it read the previous step's ctrlState); equal to
    ///         the previous capture while the force moved, AFTER it (same step);
    ///       - the realized torque about the CoM (lift at CoLOffset, drag at CoPOffset), the exact
    ///         column dM/d(deflection) (central differences of the same replica), the command gain
    ///         d(target)/d(ctrlState), body frame;
    ///       - the mono-flight scale guard per body axis: the realized torque increment of the step
    ///         against the model's predicted one, both at this step's flow, counted only when the
    ///         step is predicted to the replica's precision (its uncertainty, the turned-state
    ///         jump of a surface in Unity's rotation band included, below IdentityTolerance of it).
    ///     Captured BEFORE the lot-1 restore of deflectionDirection (same callback), so a surface
    ///     held neutral in this step is known as such.
    ///
    /// Shadow (1): computed and published (SurfaceModelV1), nothing in the law, nothing written.
    /// Armed (2): implies the family mechanics of option 1. While the family is engageable (the
    /// same-step response established, no scale axis out of [0.5, 2], the surface's replica within
    /// tolerance, captured in the previous step, not shielded), each such surface whose column
    /// contributes only to body axes whose scale is PROVEN in this arming (the guard's
    /// ScaleEvidenceSteps counted steps, not tripped; SurfaceModel.ContributedAxes) is ENGAGED: it
    /// leaves the neutralization and the roll gate of option 1, its exact sub-columns (column x
    /// gain, per ctrlState axis) are added to the ctrlState columns of the WLS, its realized torque
    /// to the law's M, and the torque it will add anyway while slewing toward the target of the
    /// served command (M_free) is taken off the allocation target (AttitudeMath.UseTorqueFree).
    /// Every other surface stays neutralized exactly as with option 1. The guard counts its steps
    /// whether a surface is engaged or not (shadow, neutralized slews, steps the AutoPilot flies
    /// them): the proof is gathered before the engagement. The surfaces share the
    /// ctrlState variable with the RCS and the wheels (FixedCtrlSurfaceUpdate reads it): their
    /// columns are separate SUB-columns of that variable, as the effector registry's RCS and wheel
    /// ones, with their own status, guard and publication.
    ///
    /// (born closed, mode flag 4, SurfaceModel.ModeFlagNewtonMetres): the replica works in
    /// KSP's own force unit, the kilonewton (the module's liftForce/dragForce: Qlift is in Pa, the
    /// force goes to the part's rigidbody, whose mass is in tonnes). Every other torque of the law
    /// is converted to N.m (engines, RCS, wheels: x 1000); without the flag the surfaces' realized
    /// torque, sub-columns, free torque, authority and residual input entered the law in kN.m,
    /// 1000 times too small (a recorded flight, the measured angular
    /// acceleration is RCS + wheel + 870-1030 x the replica's fin torque; the loop's roll, written
    /// in the coast once the fins were engaged, went into a saturated 3 Hz cycle). With the flag
    /// they enter the law -- and the publication: torques, columns and authority in N.m, forces in
    /// N -- multiplied by SurfaceModel.LawTorqueScale. The replica, its identity and its scale guard
    /// are unit-free and stay in KSP's unit. Without the flag nothing changes, to the bit.
    ///
    /// (born closed, mode flag 8, SurfaceModel.ModeFlagKappa): the PHYSICAL validation that
    /// would have caught in the first shadow flight (Model/SurfaceKappa.cs). The capture adds,
    /// per step, the deflection-driven torque increment of the modeled surfaces (the realized
    /// torque minus the replica at the previous deflection and this step's flow, body, double) and
    /// the whole vessel's aerodynamic torque as the game applied it (every part's cube drag at its
    /// CoP, body lift, every lifting surface's forces, the rigidbody angular drag: kRPC's
    /// Flight.AerodynamicTorque, read the same way); the attitude tick regresses the measured
    /// I x d(omega_dot) minus the engines', RCS' and wheels' realized increments on them, per body
    /// axis, through the law's own H(z). kappa is published (surface_kappa_v1); armed, a surface is
    /// engaged only when, besides every axis its column contributes to has kappa PROVEN
    /// within the proof band [0.707, 1.414] (sanction bits 9-11 while not proven), and an
    /// axis found out of tolerance keeps every surface acting on it out for the arming (bits
    /// 12-14). the measured side includes the gyroscopic torque omega x I omega (the body
    /// rate is passed with the measurement), and out of tolerance is judged on the jackknife's
    /// own degrees of freedom. Without the flag nothing changes, to the bit.
    ///
    /// (born closed, mode flag 16 with 8, SurfaceModel.ModeFlagKappaLeak): the estimator counts
    /// a step on an axis only while the surfaces carry at least 2/3 of the excited torque increment there
    /// (Model/SurfaceKappa.cs, the leak gate; the realized increments of the engines', RCS' and wheels'
    /// torque against the surfaces' deflection-driven one, through the same H(z)). Switching it starts a
    /// fresh estimator. The roll excitation of an earlier change counts as counted only the roll the gate let through.
    /// The leak slope of the counted steps (leak_beta) and the refused steps are published whatever the
    /// flag (surface_kappa_v1 schema 3). Without the flag nothing else changes, to the bit.
    ///
    /// (born closed, mode flag 32 with 8, SurfaceModel.ModeFlagKappaInertia): the estimator's measured
    /// side multiplies by the PHYSICAL inertia, Vessel.MOI plus the parallel-axis terms its stock sum leaves
    /// out: it takes each rigidbody's mass at rb.position, the physics at rb.worldCenterOfMass (the part's
    /// CoMOffset; Model/SurfaceKappa.cs, AddInertiaOffset). The offset is computed at every attitude tick of
    /// kappa from the vessel's parts and published per axis whatever the flag (surface_kappa_v1 schema 4);
    /// switching the flag starts a fresh estimator. The law's own inertia is untouched. Without the flag
    /// nothing else changes, to the bit.
    ///
    /// (armed only): a surface is engaged only when the loop OWNS every axis it needs -- each
    /// body axis its column contributes to and each ctrlState axis its command answers
    /// (SurfaceModel.EngagementAxes; bit 0 pitch x, 1 roll y, 2 yaw z). Owned (AttitudeWrite.
    /// LoopOwnedAxes): written by the loop's own fly-by-wire link at the previous physics step and
    /// still in its arm and write masks now. The decision cannot wait for this step's own write
    /// decision, which comes after the law the engagement feeds (the order of TickEntry: engagement,
    /// columns and M, the law, then the writes); a surface is so never engaged before the loop has
    /// written its axes, and a write the loop refuses at the same step costs that one physics step
    /// at most (the surface moves at most actuatorSpeed x dt toward the other regulator's command),
    /// disengaged from the next. A recorded flight: engaged through the coast while
    /// the kRPC AutoPilot wrote pitch/yaw and the loop the roll only -- the roll gate of option 1
    /// lifted by the engagement, the law counting as its own the fins' torque the AutoPilot
    /// commanded. Out, a surface is stock again (the roll gate and the neutralization of option 1
    /// apply), and the coast is the shadow's. Sanction bits 15-17 say which axes are not owned. At
    /// an engagement or a disengagement the law's M changes definition: its torque filter is moved
    /// by the change (AttitudeLawState.ShiftTorque), so the allocation target takes no step.
    ///
    /// Mount check (born closed, mode flag 64, SurfaceModel.ModeFlagOpposed; armed only): a
    /// surface whose torque per command on a ctrlState axis (its column on the body axis times the linear gain
    /// of its command law, SurfaceModel.OpposedAxes) has the sign opposite to the vessel's non-surface
    /// ctrlState column there (the last tick's, before the surfaces' sub-columns; the stock sign without one)
    /// is not engaged: held neutral as every surface out, sanction bits 18-20. KSP's command law is geometry
    /// only, the column follows the flow: a fin mounted for the other flow (gain +0.74 kept while the
    /// roll column went from -216 to +406 kN.m/rad) would be allocated as an actuator of the wrong sign. The
    /// gain is not turned: the replica must stay what the module does. The read-only side is mount_check_v1
    /// (AttitudeV1MountCheck.cs). Without the flag nothing changes, to the bit.
    ///
    /// (born closed, mode flags 128 and 256; SurfaceModel.ModeFlagProvenRows, ModeFlagRollAloneFree): with 128,
    /// armed, a surface is engaged on its PROVEN body rows (SurfaceModel.EngagedRows): its sub-columns, its torque in
    /// the law's M and its free torque on those rows only, the roll row alone may be left out, the loop need not own the
    /// roll then, and the cross terms of the roll command are bounded (PartialAdmissible, NeededAxes, CrossBounded);
    /// the roll gate holds the loop's roll back unless the roll effectiveness left out of the roll column stays within
    /// AttitudeWrite.RollShareMax of it (SurfacesRollShare, SurfacesRollGate). With 256, a roll written alone no longer
    /// holds the surfaces neutral (AttitudeWrite.NeutralizeSurfaces, the overload), with the same gate. Without
    /// the flags nothing changes, to the bit.
    ///
    /// No allocation per physics step: the records, their arrays and the curve adapters are built
    /// when the vessel's layout changes; the protected fields are read by compiled getters
    /// (DynamicMethod), and fall back to FieldInfo (boxing) only if the runtime refuses them.
    /// </summary>
    internal static partial class AttitudeV1
    {
        // Capability bit of the frame header (offset 23) and informational motifs (offset 12),
        // set only while SurfaceModelV1 is on.
        internal const long CapSurfaceModel = 1L << 15;
        internal const long MotifSurfacesEngaged = 1L << 37;
        internal const long MotifSurfaceSanction = 1L << 38;

        // ---------------------------------------------------------------- state

        /// <summary>The curves of one module, read live (a mod may swap them).</summary>
        internal sealed class SurfaceCurves : ISurfaceCurves
        {
            internal ModuleControlSurface Module;

            public double Lift (double absDot)
            {
                var c = Module.liftCurve;
                return c == null ? 0.0 : c.Evaluate ((float)absDot);
            }

            public double LiftMach (double mach)
            {
                var c = Module.liftMachCurve;
                return c == null ? 0.0 : c.Evaluate ((float)mach);
            }

            public double Drag (double absDot)
            {
                var c = Module.dragCurve;
                return c == null ? 0.0 : c.Evaluate ((float)absDot);
            }

            public double DragMach (double mach)
            {
                var c = Module.dragMachCurve;
                return c == null ? 0.0 : c.Evaluate ((float)mach);
            }
        }

        /// <summary>One surface of an armed vessel: its constant classification and its last capture.</summary>
        internal sealed class SurfaceRecord
        {
            internal ModuleControlSurface Module;
            internal Part Part;
            internal uint PartPersistentId;
            internal int ModuleIndex;
            internal int StaticReasons;          // classification that does not move in a layout
            internal int Reasons;                // this capture's (static + dynamic + sanctions)
            internal int Sanctions;              // sticky for the arming (identity)
            internal int Axes;
            internal bool Engaged;               // this step (decided at Earlyish)
            // (flag 128): the body rows its column enters the law on (7 when engaged without the flag, 0 out),
            // and those its LawTorque carried at the last tick.
            internal int Rows;
            internal int InLawRows;
            internal bool PartialCandidate;      // engageable on rows with the roll row left out (scratch)
            // what the law's M carried for this surface at the last tick (engaged then), law unit.
            internal bool InLaw;
            internal readonly double[] LawTorque = new double[3];
            internal int EngagementAxes;         // the axes the loop must own (last capture)
            internal int OpposedAxes;            // mount check (flag 64): axes its command pushes against
            // (flag 512): the last verdict of the mount check (OpposedAxes of its last capture, kept between its
            // captures; 0 at every arming), and whether it is held neutral by it this step (decided at Earlyish).
            internal int OpposedVerdict;
            internal bool OpposedHeld;
            internal bool Neutralized;           // held neutral in the captured step
            internal bool Shielded;
            internal readonly SurfaceCurves Curves = new SurfaceCurves ();
            internal readonly SurfaceFlow Flow = new SurfaceFlow ();
            internal readonly SurfaceCommand Command = new SurfaceCommand ();       // as the step saw it
            internal readonly SurfaceCommand Nominal = new SurfaceCommand ();       // deflectionDirection restored
            internal double MachEarlyish = double.NaN;
            // The fly-by-wire probe: liftForce when our callback ran, and the previous capture's.
            internal readonly double[] FbwLift = new double[3];
            internal long FbwTick = -1;
            internal readonly double[] LiftPrevious = new double[3];
            internal bool HaveLiftPrevious;
            internal bool MachFromEarlyish;
            internal bool MachUsedFromEarlyish;
            // Last capture.
            internal long CaptureTick = -1;
            internal bool HavePrevious;
            internal double Deflection = double.NaN, DeflectionPrevious = double.NaN;   // deg
            internal double Action = double.NaN;
            internal double TargetSame = double.NaN, TargetPrevious = double.NaN, TargetNominal = double.NaN;
            internal double PredictedSame = double.NaN, PredictedPrevious = double.NaN;
            internal int LagOutcome = -1;
            internal bool Rotated;
            internal double Identity = double.NaN;
            internal int IdentityStrikes;
            internal readonly double[] Lift = new double[3], Drag = new double[3];             // realized, world
            internal readonly double[] LiftModel = new double[3], DragModel = new double[3];   // replica, world
            internal readonly double[] ForceBody = new double[3], ForceModelBody = new double[3];
            internal readonly double[] TorqueBody = new double[3];        // realized, N.m
            internal readonly double[] ColumnBody = new double[3];        // N.m per degree
            internal readonly double[] Gain = new double[3];              // deg per unit (pitch, roll, yaw)
            internal double Exact { get { return Reasons == 0 ? 1.0 : 0.0; } }
        }

        /// <summary>SurfaceModelV1 of one armed vessel. Reset at every arming (born closed, mono-flight).</summary>
        internal sealed class SurfaceState
        {
            internal int Mode;                   // 0 off, 1 shadow, 2 armed (without the flags)
            internal bool NewtonMetres;          // flag: the law and the publication in N.m
            internal double LawScale = 1.0;      // SurfaceModel.LawTorqueScale (NewtonMetres)
            // flag (SurfaceModel.ModeFlagKappa): the physical slope kappa, published and, armed,
            // a condition of every engagement. Its estimator and the capture's increments.
            internal bool Kappa;
            // flag (SurfaceModel.ModeFlagKappaLeak, with the kappa flag only): the leak gate of
            // the estimator's counted steps.
            internal bool KappaLeak;
            // flag (SurfaceModel.ModeFlagKappaInertia, with the kappa flag only): the measured side on
            // the physical inertia; the offset (kg.m^2, body) Vessel.MOI leaves out, the tick's, and the
            // inertia the estimator was given.
            internal bool KappaInertia;
            // Mount check (flag SurfaceModel.ModeFlagOpposed, born closed): a surface whose torque per
            // command opposes the other effectors' ctrlState column is not engaged. The diagonal of the
            // non-surface ctrlState columns of the last tick (law unit), its reference.
            internal bool Opposed;
            // (flag 512 with 64, born closed): the opposed surfaces held neutral at every armed step, and this
            // tick's decision (AttitudeWrite.HoldOpposedSurfaces; set at every tick start).
            internal bool OpposedHeldFlag;
            internal bool HoldOpposedNow;
            internal readonly double[] OpposedReference = new double[3];
            // (flags 128 and 256, born closed): engaged on the proven axes; a roll written alone frees the
            // surfaces. What the roll gate reads, from this tick's SurfacesColumns (RollShareTick): the roll
            // effectiveness left out of the roll column by the un-engaged surfaces (RollFreeUnmodeled; unknown when
            // one answering the roll has no fresh replica) and by the engaged ones without their roll row
            // (RollPartialUnmodeled, PartialRoll), and the vessel's roll column without the surfaces.
            internal bool ProvenRows;
            internal bool RollAloneFree;
            internal bool PartialRoll;
            internal long RollShareTick = -1;
            internal bool RollFreeKnown;
            internal double RollFreeUnmodeled, RollPartialUnmodeled, RollColumnReference;
            internal readonly double[] CrossScratch = new double[3], DiagonalScratch = new double[3];
            internal readonly double[] GainScratch = new double[3];
            internal readonly double[] OpposedGain = new double[3];
            internal readonly double[] KappaInertiaOffset = { double.NaN, double.NaN, double.NaN };
            internal readonly double[] KappaInertiaUsed = new double[3];
            internal readonly SurfaceKappaEstimator KappaEstimator = new SurfaceKappaEstimator ();
            internal readonly double[] KappaDeflection = new double[3];   // last capture, kN.m, body
            internal readonly double[] KappaAero = new double[3];         // last capture, kN.m, body
            internal readonly double[] KappaNuisance = new double[3];     // last capture, N.m, body
            internal readonly double[] KappaDeflectionLaw = new double[3]; // the tick's, law unit
            internal long KappaAeroTick = -1;          // capture tick of KappaAero (valid)
            internal long KappaIncrementTick = -1;     // capture tick whose increments are valid
            internal int KappaAxes;                     // the tick's axes the surfaces can act on
            internal readonly double[] KappaNonFin = new double[3];        // the tick's, N.m, body
            internal bool KappaEngine;
            internal bool KappaCounted;                 // the estimator counted this tick's step
            // born closed: the roll excitation (window, plan, command of the step), and what
            // the surfaces answer a unit of ctrlState.roll with at this tick (SurfacesColumns).
            internal readonly SurfaceKappaRollState Roll = new SurfaceKappaRollState ();
            internal double RollPerCommand;             // the law's unit per unit of roll, body y
            internal double RollGainMax;                // the steepest |d(target)/d(roll)|, deg per unit
            internal double RollSpeedMin = double.NaN;  // the slowest actuator among them, deg/s
            internal bool RollExponential;              // one of them has an exponential actuator
            // The lifting modules of the vessel (layout cache).
            internal readonly List<ModuleLiftingSurface> KappaLifting = new List<ModuleLiftingSurface> ();
            internal long KappaGeneration = -1;
            internal int KappaParts;
            internal double KappaCostLast = double.NaN, KappaCostMax = double.NaN;
            internal long Generation = -1;
            internal readonly List<SurfaceRecord> Records = new List<SurfaceRecord> ();
            internal long CaptureTick = -1;
            internal double CaptureUt = double.NaN;
            internal double CaptureDt = double.NaN;
            internal long CaptureMasterTick = -1;
            internal readonly double[] Ctrl = new double[3];           // ctrlState of the captured step
            internal readonly double[] CtrlPrevious = new double[3];
            internal bool HaveCtrlPrevious;
            internal long LagSame, LagPrevious, LagNeither;
            internal long ProbeSame, ProbePrevious;     // the fly-by-wire probe's answers
            internal readonly SurfaceScaleGuard Guard = new SurfaceScaleGuard ();
            internal double IdentityMax = double.NaN;
            internal int IdentityJudged;
            internal int Modeled, Engaged, NeutralizedCount;
            internal int Sanctions;
            internal long EarlyishTick = -1;
            // the axes the loop owned for this tick's engagement (AttitudeWrite.LoopOwnedAxes),
            // and the change of definition of the law's M this tick (surfaces entering minus leaving,
            // law unit), which AttitudeLawState.ShiftTorque absorbs; its opposite for the published
            // residual's own filter (the surfaces outside M).
            internal int OwnedAxes;
            internal readonly double[] LawShift = new double[3];
            internal readonly double[] PublishedShift = new double[3];
            internal bool HaveShift;
            internal long EngagementChanges;      // engagements and disengagements in the arming
            internal readonly double[] TorqueBody = new double[3];      // modeled surfaces, last capture
            internal readonly double[] TorqueFree = new double[3];      // last Earlyish
            internal readonly double[] Authority = new double[3];
            internal readonly double[] ResidualLaw = new double[3];
            internal readonly double[] ResidualSurfaces = new double[3];
            internal readonly double[] ResidualSurfacesF = new double[3];
            internal bool HaveResidualF;
            internal readonly Biquad3 Filter = new Biquad3 ();
            internal readonly double[] FilterIn = new double[3], FilterOut = new double[3];
            internal readonly double[] FilterPrevious = new double[3];
            internal bool HaveFilterPrevious;
            // Scale guard scratch.
            internal readonly double[] Predicted = new double[3], Realized = new double[3];
            internal readonly double[] Uncertainty = new double[3];
            // diagnostic (KSP.log only): captures of a surface inside the rotation band, and
            // how many of them the bare rotation AngleAxis(deflection) * neutral tests otherwise
            // than the rotation the module stored.
            internal long BandCaptures, BareDisagreements;

            /// <summary>The mode as the wire says it: the base mode and its flags.</summary>
            internal int WireMode {
                get {
                    return Mode | (NewtonMetres ? SurfaceModel.ModeFlagNewtonMetres : 0) |
                        (Kappa ? SurfaceModel.ModeFlagKappa : 0) | (Kappa && KappaLeak ? SurfaceModel.ModeFlagKappaLeak : 0) |
                        (Kappa && KappaInertia ? SurfaceModel.ModeFlagKappaInertia : 0) |
                        (Opposed ? SurfaceModel.ModeFlagOpposed : 0) |
                        (Opposed && OpposedHeldFlag ? SurfaceModel.ModeFlagOpposedHeld : 0) |
                        (ProvenRows ? SurfaceModel.ModeFlagProvenRows : 0) |
                        (RollAloneFree ? SurfaceModel.ModeFlagRollAloneFree : 0);
                }
            }

            /// <summary>a fresh estimator (every arming, model on, unit or flag change).</summary>
            internal void ResetKappa ()
            {
                KappaEstimator.Reset ();
                KappaAeroTick = -1;
                KappaIncrementTick = -1;
                KappaEngine = false;
                KappaCounted = false;
                KappaAxes = 0;
                KappaGeneration = -1;
                // a fresh estimator, a closed window (the client reopens it).
                Roll.Reset ();
                RollPerCommand = 0.0;
                RollGainMax = 0.0;
                RollSpeedMin = double.NaN;
                RollExponential = false;
                KappaLifting.Clear ();
                KappaParts = 0;
                KappaCostLast = KappaCostMax = double.NaN;
                for (int a = 0; a < 3; a++) {
                    KappaDeflection [a] = KappaAero [a] = KappaNuisance [a] = 0.0;
                    KappaDeflectionLaw [a] = KappaNonFin [a] = 0.0;
                    KappaInertiaOffset [a] = double.NaN;    // computed again at the next tick
                    KappaInertiaUsed [a] = 0.0;
                }
            }

            internal void Reset ()
            {
                Mode = SurfaceModel.ModeOff;
                NewtonMetres = false;
                LawScale = 1.0;
                Kappa = false;
                KappaLeak = false;
                KappaInertia = false;
                Opposed = false;
                OpposedHeldFlag = false;
                HoldOpposedNow = false;
                for (int a = 0; a < 3; a++)
                    OpposedReference [a] = 0.0;
                ProvenRows = false;
                RollAloneFree = false;
                PartialRoll = false;
                RollShareTick = -1;
                RollFreeKnown = false;
                RollFreeUnmodeled = RollPartialUnmodeled = RollColumnReference = 0.0;
                ResetKappa ();
                Generation = -1;
                Records.Clear ();
                CaptureTick = -1;
                CaptureUt = double.NaN;
                CaptureDt = double.NaN;
                CaptureMasterTick = -1;
                HaveCtrlPrevious = false;
                LagSame = LagPrevious = LagNeither = 0;
                ProbeSame = ProbePrevious = 0;
                Guard.Reset ();
                BandCaptures = BareDisagreements = 0;
                IdentityMax = double.NaN;
                IdentityJudged = 0;
                Modeled = Engaged = NeutralizedCount = 0;
                Sanctions = 0;
                EarlyishTick = -1;
                OwnedAxes = 0;
                HaveShift = false;
                EngagementChanges = 0;
                for (int a = 0; a < 3; a++) {
                    LawShift [a] = 0.0;
                    PublishedShift [a] = 0.0;
                    TorqueBody [a] = 0.0;
                    TorqueFree [a] = 0.0;
                    Authority [a] = 0.0;
                    ResidualLaw [a] = double.NaN;
                    ResidualSurfaces [a] = double.NaN;
                    ResidualSurfacesF [a] = double.NaN;
                }
                HaveResidualF = false;
                Filter.Reset ();
                HaveFilterPrevious = false;
            }
        }

        // ---------------------------------------------------------------- reflection

        // KSP 1.12.5 members (decompiled Assembly-CSharp sha256 d9e42483..., ksp_knowledge
        // get_member / ilspycmd): ModuleControlSurface: protected float deflection, action,
        // deflectionDirection; protected Transform ctrlSurface; protected Quaternion neutral;
        // protected List<AdjusterControlSurfaceBase> adjusterCache. ModuleLiftingSurface: protected
        // Vector3 nVel; protected double Qlift, Qdrag; protected Transform baseTransform; private
        // List<AdjusterLiftingSurfaceBase> adjusterCache.
        static bool surfaceReflectionResolved;
        static Func<ModuleControlSurface, float> getDeflection, getAction, getDirection;
        static Func<ModuleControlSurface, Vector3> getNVel;
        static Func<ModuleControlSurface, double> getQLift, getQDrag;
        static Func<ModuleControlSurface, Transform> getBaseTransform, getCtrlSurface;
        static Func<ModuleControlSurface, Quaternion> getNeutral;
        static FieldInfo controlAdjusters, liftAdjusters;
        static int slowGetters;

        static void ResolveSurfaceReflection ()
        {
            if (surfaceReflectionResolved)
                return;
            surfaceReflectionResolved = true;
            var mcs = typeof (ModuleControlSurface);
            var mls = typeof (ModuleLiftingSurface);
            getDeflection = Getter<float> (mcs, "deflection");
            getAction = Getter<float> (mcs, "action");
            getDirection = Getter<float> (mcs, "deflectionDirection");
            getCtrlSurface = Getter<Transform> (mcs, "ctrlSurface");
            getNeutral = Getter<Quaternion> (mcs, "neutral");
            getNVel = Getter<Vector3> (mls, "nVel");
            getQLift = Getter<double> (mls, "Qlift");
            getQDrag = Getter<double> (mls, "Qdrag");
            getBaseTransform = Getter<Transform> (mls, "baseTransform");
            const BindingFlags flags = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic |
                BindingFlags.DeclaredOnly;
            try {
                controlAdjusters = mcs.GetField ("adjusterCache", flags);
                liftAdjusters = mls.GetField ("adjusterCache", flags);
            } catch {
                controlAdjusters = null;
                liftAdjusters = null;
            }
        }

        static bool SurfaceReflectionComplete ()
        {
            ResolveSurfaceReflection ();
            return getDeflection != null && getAction != null && getDirection != null &&
                getCtrlSurface != null && getNeutral != null && getNVel != null && getQLift != null &&
                getQDrag != null && getBaseTransform != null;
        }

        /// <summary>
        /// A typed reader of an instance field declared on `declaring` (public or not), compiled
        /// once (DynamicMethod: no boxing per read); a FieldInfo reader if the runtime refuses it;
        /// null if the field is missing or of another type.
        /// </summary>
        static Func<ModuleControlSurface, T> Getter<T> (Type declaring, string name)
        {
            FieldInfo field;
            try {
                field = declaring.GetField (name, BindingFlags.Instance | BindingFlags.Public |
                    BindingFlags.NonPublic | BindingFlags.DeclaredOnly);
            } catch {
                return null;
            }
            if (field == null || field.FieldType != typeof (T))
                return null;
            try {
                var method = new DynamicMethod ("bridge_get_" + name, typeof (T),
                    new[] { typeof (ModuleControlSurface) }, typeof (ModuleControlSurface), true);
                var il = method.GetILGenerator ();
                il.Emit (OpCodes.Ldarg_0);
                il.Emit (OpCodes.Ldfld, field);
                il.Emit (OpCodes.Ret);
                return (Func<ModuleControlSurface, T>)method.CreateDelegate (typeof (Func<ModuleControlSurface, T>));
            } catch (Exception exc) {
                slowGetters++;
                BridgeLog.Info ("SurfaceModelV1: compiled reader of " + name + " refused (" + exc.Message +
                    "), FieldInfo used");
                return m => (T)field.GetValue (m);
            }
        }

        static int AdjusterCount (FieldInfo field, ModuleControlSurface module)
        {
            if (field == null)
                return 0;
            var list = field.GetValue (module) as ICollection;
            return list == null ? 0 : list.Count;
        }

        // ---------------------------------------------------------------- RPC bodies

        /// <summary>
        /// Sets SurfaceModelV1 of an armed vessel: 0 off, 1 shadow, 2 armed; 1 or 2 ORed with 4
        /// (SurfaceModel.ModeFlagNewtonMetres), the surfaces' torques in N.m in the law and the
        /// publication; ORed with 8 (SurfaceModel.ModeFlagKappa), the physical slope kappa
        /// estimated and published, and, armed, required on every axis an engaged surface acts on;
        /// with 8, ORed with 16 (SurfaceModel.ModeFlagKappaLeak), the leak gate of its counted steps;
        /// with 8, ORed with 32 (SurfaceModel.ModeFlagKappaInertia), its measured side on the physical inertia.
        /// ORed with 64, the opposed surfaces kept out. ORed with 128, a surface engaged on its proven
        /// axes (SurfaceModel.ModeFlagProvenRows); with 256, a roll written alone frees the surfaces
        /// (SurfaceModel.ModeFlagRollAloneFree). with 64, ORed with 512 (SurfaceModel.ModeFlagOpposedHeld), the
        /// opposed surfaces held neutral at every armed step of option 1; 512 without 64 is refused.
        /// Returns [accepted (1), protocol, mode now (with its flags), surfaces answering
        /// a ctrlState axis, of which modeled (exact class, members found), attitude tick]; the counts
        /// are NaN while the vessel is not loaded.
        /// </summary>
        internal static IList<double> SurfacesConfig (string token, int mode)
        {
            if (!SurfaceModel.ValidMode (mode))
                throw new ArgumentOutOfRangeException (nameof (mode), BridgeErrors.Tag (
                    BridgeErrors.UnsupportedMode, "0 off, 1 shadow, 2 armed (ORed with 4 N.m, 8 kappa, 16 leak gate with 8, " +
                    "32 physical inertia with 8, 64 opposed surfaces kept out, 128 engaged on the proven axes, " +
                    "256 a roll written alone frees the surfaces, 512 the opposed surfaces held neutral, with 64)"));
            var entry = RequireToken (token);
            var sm = entry.Sm;
            int baseMode = SurfaceModel.BaseMode (mode);
            if (baseMode == SurfaceModel.ModeOff) {
                // Option 1 (if any) keeps its own neutralization; the surfaces engaged by the armed
                // mode were never held, so nothing to put back. they leave the law's M.
                SurfacesLeaveLaw (entry);
                sm.Reset ();
            } else {
                if (sm.Mode == SurfaceModel.ModeOff)
                    sm.Reset ();
                bool newtonMetres = (mode & SurfaceModel.ModeFlagNewtonMetres) != 0;
                bool kappa = (mode & SurfaceModel.ModeFlagKappa) != 0;
                bool leak = kappa && (mode & SurfaceModel.ModeFlagKappaLeak) != 0;
                bool inertia = kappa && (mode & SurfaceModel.ModeFlagKappaInertia) != 0;
                bool opposed = (mode & SurfaceModel.ModeFlagOpposed) != 0;
                bool opposedHeld = opposed && (mode & SurfaceModel.ModeFlagOpposedHeld) != 0;
                bool provenRows = (mode & SurfaceModel.ModeFlagProvenRows) != 0;
                bool rollAloneFree = (mode & SurfaceModel.ModeFlagRollAloneFree) != 0;
                if (newtonMetres != sm.NewtonMetres) {
                    // the law's M changes unit for the engaged surfaces: they leave it in the
                    // old one, and enter again in the new one at the next tick.
                    SurfacesLeaveLaw (entry);
                    // the residual filter holds torques of the other unit.
                    sm.Filter.Reset ();
                    sm.HaveFilterPrevious = false;
                    sm.HaveResidualF = false;
                }
                // kappa is the slope on the law's unit: a fresh estimator when it is switched
                // on or the unit changes (a mode change within the same flags keeps its evidence).
                // and when the leak gate changes (the evidence it counts changes). and when
                // the inertia of the measured side changes.
                if (kappa && (!sm.Kappa || newtonMetres != sm.NewtonMetres || leak != sm.KappaLeak ||
                        inertia != sm.KappaInertia))
                    sm.ResetKappa ();
                sm.Mode = baseMode;
                sm.NewtonMetres = newtonMetres;
                sm.Kappa = kappa;
                sm.KappaLeak = leak;
                sm.KappaInertia = inertia;
                // Mount check: the reference is the last tick's (no reference yet: the stock convention).
                if (opposed != sm.Opposed)
                    for (int a = 0; a < 3; a++)
                        sm.OpposedReference [a] = 0.0;
                sm.Opposed = opposed;
                // the verdicts go back to 0 at the next engagement when 64 goes off (SurfacesBegin).
                sm.OpposedHeldFlag = opposedHeld;
                // switched at the next tick's engagement (SurfacesBegin moves the law's M by any row change).
                sm.ProvenRows = provenRows;
                sm.RollAloneFree = rollAloneFree;
                sm.LawScale = SurfaceModel.LawTorqueScale (newtonMetres);
                RegisterLate ();
            }
            double answering = double.NaN, modeled = double.NaN;
            var vessel = Resolve (entry);
            if (vessel != null) {
                answering = modeled = 0.0;
                bool complete = SurfaceReflectionComplete ();
                for (int i = 0; i < entry.Surfaces.Count; i++) {
                    var s = entry.Surfaces [i];
                    if (s == null || AttitudeGeometry.SurfaceAnsweredAxes (s) == 0)
                        continue;
                    answering++;
                    if (complete && StaticReasons (s) == 0)
                        modeled++;
                }
            }
            return new List<double> (SurfaceModel.ConfigReplyLength) {
                1.0, SurfaceModel.Protocol, sm.WireMode, answering, modeled, ownTick
            };
        }

        static readonly SurfaceState emptySurfaceState = new SurfaceState ();

        /// <summary>The SurfaceModelV1 table of the last captured step (same layout when off or absent).</summary>
        internal static IList<double> SurfacesRead (string persistentId)
        {
            uint pid = VesselLookup.ParsePersistentId (persistentId);
            Entry entry;
            if (!entries.TryGetValue (pid, out entry))
                return SurfaceReply (null, emptySurfaceState);
            return SurfaceReply (entry, entry.Sm);
        }

        static List<double> SurfaceReply (Entry e, SurfaceState sm)
        {
            bool on = e != null && sm.Mode != SurfaceModel.ModeOff && sm.CaptureTick >= 0;
            int rows = on ? sm.Records.Count : 0;
            var output = new List<double> (SurfaceModel.HeaderStride + rows * SurfaceModel.RowStride +
                SurfaceModel.ClockStride);
            output.Add (SurfaceModel.Protocol);
            output.Add (SurfaceModel.Schema);
            output.Add (on ? 1.0 : 0.0);
            output.Add (e == null ? double.NaN : sm.WireMode);
            output.Add (on ? sm.CaptureTick : double.NaN);
            output.Add (on ? sm.CaptureUt : double.NaN);
            output.Add (on ? sm.CaptureDt : double.NaN);
            output.Add (e == null ? double.NaN : e.PersistentId);
            output.Add (rows);
            output.Add (SurfaceModel.RowStride);
            output.Add (on ? sm.Modeled : double.NaN);
            output.Add (on ? sm.Engaged : double.NaN);
            output.Add (on ? sm.NeutralizedCount : double.NaN);
            output.Add (on ? sm.LagSame : double.NaN);
            output.Add (on ? sm.LagPrevious : double.NaN);
            output.Add (on ? sm.LagNeither : double.NaN);
            output.Add (on ? (LagEstablished (sm) ? 1.0 : 0.0) : double.NaN);
            output.Add (on ? sm.IdentityMax : double.NaN);
            output.Add (on ? sm.IdentityJudged : double.NaN);
            output.Add (on ? sm.Sanctions : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.Guard.K (a) : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.Guard.Steps [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.TorqueBody [a] * sm.LawScale : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.TorqueFree [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.ResidualLaw [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.ResidualSurfaces [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.ResidualSurfacesF [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.Authority [a] : double.NaN);
            for (int a = 0; a < 3; a++)
                output.Add (on ? sm.Ctrl [a] : double.NaN);
            output.Add (on ? sm.EarlyishTick : double.NaN);
            output.Add (on ? sm.ProbeSame : double.NaN);
            output.Add (on ? sm.ProbePrevious : double.NaN);
            for (int i = 0; i < rows; i++)
                SurfaceRow (sm.Records [i], output, sm.LawScale);
            output.Add (on ? sm.CaptureMasterTick : double.NaN);
            return output;
        }

        /// <summary>One surface's row; forces, torques and the column times `scale` (1000, in N and N.m).</summary>
        static void SurfaceRow (SurfaceRecord r, List<double> output, double scale)
        {
            const double rad = Math.PI / 180.0;
            double degPerRad = 180.0 / Math.PI;
            output.Add (r.PartPersistentId);
            output.Add (r.ModuleIndex);
            output.Add (r.Reasons == 0 ? SurfaceModel.StatusExact : SurfaceModel.StatusUnmodeled);
            output.Add (r.Reasons);
            output.Add (r.Axes);
            output.Add (r.Engaged ? 1.0 : 0.0);
            output.Add (r.Neutralized ? 1.0 : 0.0);
            output.Add (r.Shielded ? 1.0 : 0.0);
            output.Add (r.Deflection * rad);
            output.Add (r.DeflectionPrevious * rad);
            output.Add (r.Action * rad);
            output.Add (r.TargetSame * rad);
            output.Add (r.TargetPrevious * rad);
            output.Add (r.TargetNominal * rad);
            output.Add (r.PredictedSame * rad);
            output.Add (r.PredictedPrevious * rad);
            output.Add (r.LagOutcome);
            output.Add (r.Command.Speed * rad);
            output.Add (r.Command.Range * rad);
            output.Add (r.Command.Authority);
            output.Add (r.Command.Direction);
            output.Add (r.Flow.QLift);
            output.Add (r.Flow.QDrag);
            output.Add (r.Flow.Mach);
            output.Add (r.Rotated ? 1.0 : 0.0);
            for (int a = 0; a < 3; a++)
                output.Add (r.ForceBody [a] * scale);
            for (int a = 0; a < 3; a++)
                output.Add (r.ForceModelBody [a] * scale);
            output.Add (r.Identity);
            for (int a = 0; a < 3; a++)
                output.Add (r.TorqueBody [a] * scale);
            for (int a = 0; a < 3; a++)
                output.Add (r.ColumnBody [a] * degPerRad * scale);
            for (int a = 0; a < 3; a++)
                output.Add (r.Gain [a] * rad);
            output.Add (r.IdentityStrikes);
            output.Add (r.MachUsedFromEarlyish ? 1.0 : 2.0);
            output.Add (r.Flow.LiftCoeff);
            output.Add (r.Flow.Area);
            output.Add (r.Flow.UseDrag ? 1.0 : 0.0);
            output.Add (r.Command.Exponential ? 1.0 : 0.0);
            output.Add (r.Command.DeployTerm * rad);
        }

        // ---------------------------------------------------------------- classification

        /// <summary>What keeps a surface out of the replica for the whole layout (0: modeled).</summary>
        static int StaticReasons (ModuleControlSurface s)
        {
            int reasons = 0;
            if (s.GetType () != typeof (ModuleControlSurface))
                reasons |= SurfaceModel.ReasonSubclass;
            if (s.displaceVelocity)
                reasons |= SurfaceModel.ReasonRotor;
            if (s.nodeEnabled)
                reasons |= SurfaceModel.ReasonNodeLift;
            if (!SurfaceReflectionComplete ())
                reasons |= SurfaceModel.ReasonReflection;
            else if (getBaseTransform (s) == null || getCtrlSurface (s) == null)
                reasons |= SurfaceModel.ReasonNoTransform;
            return reasons;
        }

        /// <summary>The records of the vessel's current layout (built once per layout, aligned with e.Surfaces).</summary>
        static void EnsureSurfaceRecords (Entry e)
        {
            var sm = e.Sm;
            if (sm.Generation == e.TopologyGeneration && sm.Records.Count == e.Surfaces.Count)
                return;
            sm.Records.Clear ();
            sm.Generation = e.TopologyGeneration;
            sm.HaveCtrlPrevious = false;
            sm.HaveFilterPrevious = false;
            sm.Filter.Reset ();
            for (int i = 0; i < e.Surfaces.Count; i++) {
                var s = e.Surfaces [i];
                var r = new SurfaceRecord { Module = s };
                r.Curves.Module = s;
                if (s != null) {
                    r.Part = s.part;
                    r.PartPersistentId = s.part != null ? s.part.persistentId : 0u;
                    r.ModuleIndex = s.part != null ? s.part.Modules.IndexOf (s) : -1;
                    try {
                        r.StaticReasons = StaticReasons (s);
                    } catch {
                        r.StaticReasons = SurfaceModel.ReasonReflection;
                    }
                } else {
                    r.StaticReasons = SurfaceModel.ReasonNoTransform;
                }
                r.Reasons = r.StaticReasons | SurfaceModel.ReasonNotCaptured;
                sm.Records.Add (r);
            }
        }

        /// <summary>The record of e.Surfaces[i] is engaged in this step (false whenever the model is off).</summary>
        static bool SurfaceEngaged (Entry e, int i)
        {
            var sm = e.Sm;
            return sm.Mode == SurfaceModel.ModeArmed && i < sm.Records.Count &&
                sm.Records.Count == e.Surfaces.Count && sm.Records [i].Engaged;
        }

        /// <summary>
        /// (flag 512): e.Surfaces[i] is held neutral at this step by its opposed verdict -- this tick's decision
        /// (HoldOpposedNow), its record held, and a surface option 1 can neutralize. Such a surface answers no ctrlState
        /// axis this step: neither option 1's decision nor the roll gate counts it. False whenever the flag is off.
        /// </summary>
        static bool SurfaceHeldOpposed (Entry e, int i)
        {
            var sm = e.Sm;
            if (!sm.HoldOpposedNow || i >= sm.Records.Count || sm.Records.Count != e.Surfaces.Count ||
                    !sm.Records [i].OpposedHeld)
                return false;
            var surface = e.Surfaces [i];
            return surface != null && CanNeutralize (surface);
        }

        // ---------------------------------------------------------------- the tick (Earlyish)

        /// <summary>
        /// Start of the attitude tick, model on: records of this layout, part.machNumber kept for the
        /// capture, and the engagement of this step decided from the last capture. `owned`, the
        /// axes the loop owns for this engagement (AttitudeWrite.LoopOwnedAxes); and the change of
        /// definition of the law's M this tick brings (sm.LawShift, for AttitudeLawState.ShiftTorque).
        /// </summary>
        static void SurfacesBegin (Entry e, int stage, int owned)
        {
            var sm = e.Sm;
            EnsureSurfaceRecords (e);
            sm.EarlyishTick = ownTick;
            sm.OwnedAxes = owned & 7;
            bool lag = LagEstablished (sm);
            int family = 0;
            if (sm.Mode != SurfaceModel.ModeArmed) {
                family |= SurfaceModel.SanctionNotArmed;
            } else {
                // an axis without the counted steps the guard needs to judge it is not
                // proven (published; shadow unchanged: nothing is engaged there anyway).
                family |= (7 & ~sm.Guard.Judged ()) << SurfaceModel.SanctionUnprovenShift;
                // an axis the loop does not own for this step (published; shadow unchanged).
                family |= (7 & ~sm.OwnedAxes) << SurfaceModel.SanctionNotOwnedShift;
            }
            if (!lag)
                family |= SurfaceModel.SanctionLag;
            family |= sm.Guard.Tripped & 7;
            int proven = sm.Guard.Proven ();
            // the axes whose physical slope kappa is proven now (7: no condition without
            // the flag), and, armed, why the others are not (per surface, as before).
            int kappaProven = 7;
            if (sm.Kappa) {
                kappaProven = sm.KappaEstimator.ProvenAxes ();
                int kappaOut = sm.KappaEstimator.TrippedAxes ();
                if (sm.Mode == SurfaceModel.ModeArmed)
                    family |= ((7 & ~kappaProven & ~kappaOut) << SurfaceModel.SanctionKappaUnprovenShift) |
                        (kappaOut << SurfaceModel.SanctionKappaOutShift);
            }
            bool fresh = sm.CaptureTick >= 0 && sm.CaptureTick == ownTick - 1;
            double scale = sm.LawScale;
            int engaged = 0;
            sm.HaveShift = false;
            for (int a = 0; a < 3; a++) {
                sm.LawShift [a] = 0.0;
                sm.PublishedShift [a] = 0.0;
            }
            int kappaOutAxes = sm.Kappa ? sm.KappaEstimator.TrippedAxes () : 0;
            bool provenRows = sm.ProvenRows && sm.Mode == SurfaceModel.ModeArmed;
            // (flag 128), first pass: the surfaces engageable with their roll row left out, and what they push
            // the proven rows with through the roll command (cross) and through their own (diagonal).
            bool crossBounded = true;
            if (provenRows) {
                for (int a = 0; a < 3; a++) {
                    sm.CrossScratch [a] = 0.0;
                    sm.DiagonalScratch [a] = 0.0;
                }
                int partialRows = 0;
                for (int i = 0; i < sm.Records.Count; i++) {
                    var r = sm.Records [i];
                    r.PartialCandidate = false;
                    int contributed = SurfaceModel.ContributedAxes (r.ColumnBody);
                    int rows = SurfaceModel.EngagedRows (contributed, proven, kappaProven, kappaOutAxes, true);
                    int commanded = SurfaceModel.CommandedAxes (r.Nominal);
                    if ((rows & 2) != 0 || !SurfaceModel.PartialAdmissible (rows, contributed, commanded))
                        continue;
                    r.PartialCandidate = true;
                    if ((commanded & 2) == 0)
                        continue;
                    partialRows |= rows;
                    SurfaceModel.TargetGradient (r.Nominal, 0.0, 0.0, 0.0, sm.GainScratch);
                    for (int k = 0; k < 3; k += 2) {
                        sm.CrossScratch [k] += r.ColumnBody [k] * sm.GainScratch [1];
                        sm.DiagonalScratch [k] += r.ColumnBody [k] * sm.GainScratch [k];
                    }
                }
                crossBounded = SurfaceModel.CrossBounded (sm.CrossScratch, sm.DiagonalScratch, partialRows);
            }
            bool partialRoll = false;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                if (r.Sanctions != 0)
                    family |= SurfaceModel.SanctionIdentity;
                if (r.Module != null && r.Part != null && stage == StageEarlyish) {
                    r.MachEarlyish = r.Part.machNumber;
                    r.MachFromEarlyish = true;
                } else {
                    r.MachFromEarlyish = false;
                }
                // engaged only when the scale of every body axis its column (last capture)
                // contributes to is proven in this arming. A surface can only be engaged as a whole
                // (deflectionDirection is per module and it answers every ctrlState axis at once),
                // so an axis without proof keeps out each surface that would act on it: held
                // neutral exactly as before, while the others are engaged.
                // and, with the kappa flag, only when every one of those axes has its physical
                // slope proven (an axis out of tolerance never is again in the arming).
                // and only when the loop OWNS every axis the surface needs -- each body axis
                // its column contributes to and each ctrlState axis its command answers
                // (SurfaceModel.EngagementAxes): otherwise another regulator (the kRPC AutoPilot,
                // writing the axes the loop does not) moves it there while the law counts it as its
                // own actuator (a recorded flight: engaged in the coast, the loop
                // writing the roll only). Out, it is stock again: it follows the served ctrlState,
                // and the roll gate and the neutralization of option 1 apply to it.
                // (flag 128, armed): engaged on its proven rows, the roll row alone may be left out
                // (SurfaceModel.EngagedRows, PartialAdmissible, NeededAxes, CrossBounded); without the
                // flag the rows are all of them or none, and the condition is the scale guard's and the proven kappa's.
                int contributed = SurfaceModel.ContributedAxes (r.ColumnBody);
                r.EngagementAxes = SurfaceModel.EngagementAxes (r.ColumnBody, r.Nominal);
                int rowsNow = SurfaceModel.EngagedRows (contributed, proven, kappaProven, kappaOutAxes, provenRows);
                bool rowsOk = rowsNow == 7 || (provenRows && r.PartialCandidate && crossBounded);
                // Mount check (flag 64, armed only): a surface whose torque per command (its column
                // on the body axis times the linear gain of its command law, from the last capture) pushes
                // against the vessel's other effectors on a ctrlState axis stays out: held neutral by option 1
                // as every other surface out. Without the flag: 0, nothing changes.
                r.OpposedAxes = sm.Opposed && sm.Mode == SurfaceModel.ModeArmed && r.CaptureTick == sm.CaptureTick
                    ? SurfaceModel.OpposedAxes (r.ColumnBody, r.Nominal, sm.OpposedReference, sm.OpposedGain) : 0;
                family |= r.OpposedAxes << SurfaceModel.SanctionOpposedShift;
                r.Engaged = stage == StageEarlyish &&
                    (family & ~SurfaceModel.SanctionPerSurface) == 0 && fresh &&
                    r.Module != null && r.Reasons == 0 && r.CaptureTick == sm.CaptureTick && !r.Shielded &&
                    r.Axes != 0 && r.IdentityStrikes == 0 && rowsOk &&
                    SurfaceModel.Owned (SurfaceModel.NeededAxes (r.EngagementAxes, rowsNow, provenRows), sm.OwnedAxes) &&
                    r.OpposedAxes == 0;
                // (flag 512 with 64, armed): the verdict of the last capture of this surface, and the hold it asks
                // for (done after the write decision, HoldSurfacesNeutral). Without the flag: false, nothing changes.
                bool judging = sm.Opposed && sm.Mode == SurfaceModel.ModeArmed;
                r.OpposedVerdict = !judging ? 0 :
                    SurfaceModel.OpposedVerdict (r.OpposedVerdict, r.CaptureTick == sm.CaptureTick, r.OpposedAxes);
                r.OpposedHeld = SurfaceModel.OpposedHeld (judging && sm.OpposedHeldFlag, sm.Mode, r.OpposedVerdict,
                    r.Engaged);
                int rowsIn = r.Engaged ? rowsNow : 0;
                if (r.Engaged && (rowsIn & 2) == 0 && (SurfaceModel.CommandedAxes (r.Nominal) & 2) != 0)
                    partialRoll = true;
                // a surface entering the law's M brings its realized torque of the last
                // capture (what SurfacesTorque adds now); one leaving takes away what M carried
                // for it at the last tick. The law's torque filter absorbs the sum (ShiftTorque);
                // the published residual's filter (the surfaces outside M) the opposite change.
                // row by row (a row entering or leaving while the surface stays engaged moves M
                // the same way); without the flag the rows are all of them or none: the same sums.
                if (r.Engaged != r.InLaw || rowsIn != r.InLawRows) {
                    sm.HaveShift = true;
                    if (r.Engaged != r.InLaw)
                        sm.EngagementChanges++;
                    bool inPublished = fresh && r.CaptureTick == sm.CaptureTick;
                    for (int a = 0; a < 3; a++) {
                        bool was = (r.InLawRows & (1 << a)) != 0, now = (rowsIn & (1 << a)) != 0;
                        if (was == now)
                            continue;
                        double torque = r.TorqueBody [a] * scale;
                        if (now) {
                            sm.LawShift [a] += torque;
                            sm.PublishedShift [a] -= torque;
                        } else {
                            sm.LawShift [a] -= r.LawTorque [a];
                            if (inPublished)
                                sm.PublishedShift [a] += torque;
                        }
                    }
                }
                r.InLaw = r.Engaged;
                r.Rows = rowsIn;
                r.InLawRows = rowsIn;
                for (int a = 0; a < 3; a++)
                    r.LawTorque [a] = (rowsIn & (1 << a)) != 0 ? r.TorqueBody [a] * scale : 0.0;
                if (r.Engaged)
                    engaged++;
            }
            sm.PartialRoll = partialRoll;
            sm.Sanctions = family;
            sm.Engaged = engaged;
        }

        /// <summary>
        /// the change of definition of the law's M this tick (surfaces entering or leaving it),
        /// absorbed by the law's torque filter and, opposite, by the published residual's: neither the
        /// allocation target nor the residuals take a step at an engagement or a disengagement.
        /// </summary>
        static void SurfacesShift (Entry e)
        {
            var sm = e.Sm;
            if (!sm.HaveShift)
                return;
            e.Law.ShiftTorque (sm.LawShift);
            sm.Filter.Shift (sm.PublishedShift);
            if (sm.HaveFilterPrevious)
                for (int a = 0; a < 3; a++)
                    sm.FilterPrevious [a] += sm.PublishedShift [a];
        }

        /// <summary>
        /// SurfaceModelV1 turned off (or reset) while surfaces were in the law's M: they leave
        /// it with the records, the law's torque filter moved by what M carried for them.
        /// </summary>
        static void SurfacesLeaveLaw (Entry e)
        {
            var sm = e.Sm;
            bool any = false;
            for (int a = 0; a < 3; a++)
                sm.LawShift [a] = 0.0;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                if (!r.InLaw)
                    continue;
                any = true;
                for (int a = 0; a < 3; a++)
                    sm.LawShift [a] -= r.LawTorque [a];
                r.InLaw = false;
                r.InLawRows = 0;
            }
            if (any)
                e.Law.ShiftTorque (sm.LawShift);
        }

        /// <summary>Armed and engaged: the engaged surfaces' realized torque (last capture) joins the law's M.</summary>
        static void SurfacesTorque (Entry e, AttitudeInput inp)
        {
            var sm = e.Sm;
            if (sm.Mode != SurfaceModel.ModeArmed || sm.Engaged == 0)
                return;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                if (!r.Engaged)
                    continue;
                // exactly what SurfacesBegin recorded as the law's M for this surface.
                inp.Torque [0] += r.LawTorque [0];
                inp.Torque [1] += r.LawTorque [1];
                inp.Torque [2] += r.LawTorque [2];
            }
        }

        static readonly double[] surfaceGainScratch = new double[3];

        /// <summary>
        /// After the ctrlState columns: the free torque of every modeled surface toward the target of
        /// the served command (published), its static authority; armed and engaged, the engaged
        /// surfaces' sub-columns added to the ctrlState columns and M_free taken off the target.
        /// </summary>
        static void SurfacesColumns (Entry e, AttitudeInput inp, int n, int nGimbalColumns, double[] served,
            double dt)
        {
            var sm = e.Sm;
            bool armed = sm.Mode == SurfaceModel.ModeArmed && sm.Engaged > 0;
            for (int a = 0; a < 3; a++) {
                sm.TorqueFree [a] = 0.0;
                sm.Authority [a] = 0.0;
                inp.TorqueFree [a] = 0.0;
            }
            sm.RollPerCommand = 0.0;
            sm.RollGainMax = 0.0;
            sm.RollSpeedMin = double.NaN;
            sm.RollExponential = false;
            bool fresh = sm.CaptureTick >= 0 && sm.CaptureTick == ownTick - 1;
            double scale = sm.LawScale;
            // Mount check (flag 64): the non-surface ctrlState columns of this tick (RCS and wheels; option 1
            // keeps the surfaces out of them), before the engaged surfaces' sub-columns are added: the reference
            // of the next tick's engagement.
            if (sm.Opposed)
                for (int a = 0; a < 3; a++) {
                    double b = inp.B [a * n + nGimbalColumns + a];
                    sm.OpposedReference [a] = double.IsNaN (b) || double.IsInfinity (b) ? 0.0 : b;
                }
            // (flags 128, 256): what the roll gate reads this tick (SurfacesRollShare).
            if (sm.ProvenRows || sm.RollAloneFree)
                SurfacesRollShare (e, inp.B [n + nGimbalColumns + 1], fresh, scale);
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                if (!fresh || r.Reasons != 0 || r.CaptureTick != sm.CaptureTick || r.Shielded)
                    continue;
                double target = SurfaceModel.Target (r.Nominal, served [0], served [1], served [2]);
                SurfaceModel.TargetGradient (r.Nominal, served [0], served [1], served [2], surfaceGainScratch);
                double free = SurfaceModel.Step (r.Nominal, r.Deflection, target, dt) - r.Deflection;
                bool engaged = armed && r.Engaged;
                // what the surfaces that answer now (a held one does not) give a unit of
                // ctrlState.roll on body y, the steepest roll gain and the slowest actuator among them.
                if (!r.Neutralized || engaged) {
                    double rollGain = Math.Abs (surfaceGainScratch [1]);
                    if (rollGain > 0.0) {
                        sm.RollPerCommand += r.ColumnBody [1] * surfaceGainScratch [1] * scale;
                        if (rollGain > sm.RollGainMax)
                            sm.RollGainMax = rollGain;
                        if (double.IsNaN (sm.RollSpeedMin) || r.Nominal.Speed < sm.RollSpeedMin)
                            sm.RollSpeedMin = r.Nominal.Speed;
                        if (r.Nominal.Exponential)
                            sm.RollExponential = true;
                    }
                }
                for (int k = 0; k < 3; k++) {
                    // Published: what every modeled surface would add on its own if it followed the
                    // served command (a neutralized one does not: its target is 0).
                    if (!r.Neutralized || engaged)
                        sm.TorqueFree [k] += r.ColumnBody [k] * free * scale;
                    for (int a = 0; a < 3; a++)
                        sm.Authority [k] += Math.Abs (r.ColumnBody [k] * surfaceGainScratch [a]) * scale;
                }
                if (!engaged)
                    continue;
                // only its rows enter the law (7 without the flag: every row, as before).
                for (int k = 0; k < 3; k++)
                    if ((r.Rows & (1 << k)) != 0)
                        inp.TorqueFree [k] += r.ColumnBody [k] * free * scale;
                for (int a = 0; a < 3; a++) {
                    int j = nGimbalColumns + a;
                    for (int k = 0; k < 3; k++)
                        if ((r.Rows & (1 << k)) != 0)
                            inp.B [k * n + j] += r.ColumnBody [k] * surfaceGainScratch [a] * scale;
                }
            }
            inp.UseTorqueFree = armed;
        }

        /// <summary>
        /// (flags 128, 256): the roll effectiveness left out of the roll column this tick, per unit of
        /// ctrlState.roll (law unit, the linear gain of the command law, sum of absolute values): by the un-engaged
        /// modeled surfaces whose command answers the roll (RollFreeUnmodeled; RollFreeKnown false when a surface
        /// answering the roll has no fresh replica), and by the engaged ones without their roll row
        /// (RollPartialUnmodeled); and the vessel's roll column without the surfaces (`rollColumn`, before their
        /// sub-columns). Read by the roll gate of this tick (AttitudeWrite.RollShareBounded).
        /// </summary>
        static void SurfacesRollShare (Entry e, double rollColumn, bool fresh, double scale)
        {
            var sm = e.Sm;
            sm.RollShareTick = ownTick;
            sm.RollColumnReference = double.IsNaN (rollColumn) || double.IsInfinity (rollColumn) ? 0.0 : rollColumn;
            sm.RollFreeUnmodeled = 0.0;
            sm.RollPartialUnmodeled = 0.0;
            sm.RollFreeKnown = fresh && sm.Records.Count == e.Surfaces.Count;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                var surface = i < e.Surfaces.Count ? e.Surfaces [i] : null;
                bool answersRoll = surface != null && (AttitudeGeometry.SurfaceAnsweredAxes (surface) & 2) != 0;
                bool engaged = sm.Mode == SurfaceModel.ModeArmed && r.Engaged;
                if (engaged && (r.Rows & 2) != 0)
                    continue;
                if (!engaged && !answersRoll)
                    continue;
                // (flag 512): held neutral this step, it answers no roll.
                if (!engaged && SurfaceHeldOpposed (e, i))
                    continue;
                if (!fresh || r.Reasons != 0 || r.CaptureTick != sm.CaptureTick || r.Shielded) {
                    if (!engaged)
                        sm.RollFreeKnown = false;
                    continue;
                }
                SurfaceModel.TargetGradient (r.Nominal, 0.0, 0.0, 0.0, sm.GainScratch);
                double u = Math.Abs (r.ColumnBody [1] * sm.GainScratch [1] * scale);
                if (double.IsNaN (u) || double.IsInfinity (u)) {
                    if (!engaged)
                        sm.RollFreeKnown = false;
                    else
                        sm.RollPartialUnmodeled = double.PositiveInfinity;
                    continue;
                }
                if (engaged)
                    sm.RollPartialUnmodeled += u;
                else
                    sm.RollFreeUnmodeled += u;
            }
        }

        /// <summary>
        /// the roll gate of this step's write decision, with the flags 128 and 256 (exactly an earlier change's
        /// RollSurfaceGate without them): `neutralize`, this step's neutralization of the un-engaged surfaces.
        /// </summary>
        static bool SurfacesRollGate (Entry e, int rules, bool neutralize)
        {
            var sm = e.Sm;
            bool on = sm.Mode != SurfaceModel.ModeOff;
            bool rollAloneFree = on && sm.RollAloneFree;
            bool partialRoll = on && sm.ProvenRows && sm.Mode == SurfaceModel.ModeArmed && sm.PartialRoll;
            if (!rollAloneFree && !partialRoll)
                return AttitudeWrite.RollSurfaceGate (rules, e.SurfaceAxes, neutralize);
            bool tick = sm.RollShareTick == ownTick;
            bool known = tick && (neutralize || sm.RollFreeKnown);
            double unmodeled = (neutralize ? 0.0 : sm.RollFreeUnmodeled) + (partialRoll ? sm.RollPartialUnmodeled : 0.0);
            bool bounded = AttitudeWrite.RollShareBounded (known, unmodeled, sm.RollColumnReference);
            return AttitudeWrite.RollSurfaceGate (rules, e.SurfaceAxes, neutralize, rollAloneFree, partialRoll, bounded);
        }

        /// <summary>(flag 256): this step's neutralization drops the term of a roll written alone.</summary>
        static bool SurfacesRollAloneFree (Entry e)
        {
            return e.Sm.Mode != SurfaceModel.ModeOff && e.Sm.RollAloneFree;
        }

        /// <summary>
        /// After the law: the INDI residual with the realized torque of the surfaces that are NOT in
        /// the law's M (all of them in shadow), on the law's own filter (published).
        /// </summary>
        static void SurfacesResidual (Entry e, AttitudeInput inp, AttitudeOutput o)
        {
            var sm = e.Sm;
            for (int a = 0; a < 3; a++) {
                sm.ResidualLaw [a] = o.Filtered ? o.Residual [a] : double.NaN;
                sm.FilterIn [a] = 0.0;
            }
            bool fresh = sm.CaptureTick >= 0 && sm.CaptureTick == ownTick - 1;
            double scale = sm.LawScale;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                if (r.CaptureTick != sm.CaptureTick || !fresh)
                    continue;
                // an engaged surface's rows are in the law's M; the others (all three when not engaged)
                // are not. Without the flag an engaged surface has every row: skipped as before.
                int outside = r.Engaged ? 7 & ~r.Rows : 7;
                if (outside == 0)
                    continue;
                for (int a = 0; a < 3; a++)
                    if ((outside & (1 << a)) != 0)
                        sm.FilterIn [a] += r.TorqueBody [a] * scale;
            }
            if (!o.Filtered || !inp.OmegaDotValid) {
                sm.Filter.Reset ();
                sm.HaveFilterPrevious = false;
                sm.HaveResidualF = false;
                for (int a = 0; a < 3; a++) {
                    sm.ResidualSurfaces [a] = double.NaN;
                    sm.ResidualSurfacesF [a] = double.NaN;
                }
                return;
            }
            var g = e.Gains;
            sm.Filter.Configure (inp.Dt, g.FilterOmegaC, g.FilterZeta);
            sm.Filter.Step (sm.FilterIn, sm.FilterOut);
            double beta = inp.Dt / (g.TauResidual + inp.Dt);
            for (int a = 0; a < 3; a++) {
                double d = sm.HaveFilterPrevious ? (sm.FilterOut [a] - sm.FilterPrevious [a]) / inp.Inertia [a] : 0.0;
                sm.ResidualSurfaces [a] = o.Residual [a] - d;
                sm.ResidualSurfacesF [a] = sm.HaveResidualF
                    ? sm.ResidualSurfacesF [a] + beta * (sm.ResidualSurfaces [a] - sm.ResidualSurfacesF [a])
                    : sm.ResidualSurfaces [a];
                sm.FilterPrevious [a] = sm.FilterOut [a];
            }
            sm.HaveFilterPrevious = true;
            sm.HaveResidualF = true;
        }

        /// <summary>
        /// Informational motifs and the capability of this step (0 when the model is off). Motif 38
        /// says a family condition holds surfaces back: a trip, the lag, an identity sanction, and
        /// (armed) an axis not proven yet, an axis the loop does not own.
        /// </summary>
        static long SurfaceMotifs (Entry e)
        {
            var sm = e.Sm;
            if (sm.Mode == SurfaceModel.ModeOff)
                return 0;
            long m = 0;
            if (sm.Mode == SurfaceModel.ModeArmed && sm.Engaged > 0)
                m |= MotifSurfacesEngaged;
            if ((sm.Sanctions & ~SurfaceModel.SanctionNotArmed) != 0)
                m |= MotifSurfaceSanction;
            return m;
        }

        /// <summary>The same-step response, from the targets and the fly-by-wire probe together.</summary>
        static bool LagEstablished (SurfaceState sm)
        {
            return SurfaceModel.LagEstablished (sm.LagSame + sm.ProbeSame, sm.LagPrevious + sm.ProbePrevious,
                sm.LagNeither);
        }

        /// <summary>Our fly-by-wire callback (armed loop only): each module's liftForce at this instant.</summary>
        static void SurfacesFlyByWire (Entry e)
        {
            var sm = e.Sm;
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                var s = r.Module;
                if (s == null)
                    continue;
                Vector3 lift = s.liftForce;
                r.FbwLift [0] = lift.x;
                r.FbwLift [1] = lift.y;
                r.FbwLift [2] = lift.z;
                r.FbwTick = ownTick;
            }
        }
    }
}
