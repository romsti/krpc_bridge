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
    /// AttitudeV1, SurfaceModelV1 (see AttitudeV1Surfaces.cs): the physical slope kappa (the vessel's aerodynamic
    /// torque at the end of the capture, the non-surface torques and the inertia Vessel.MOI leaves out, one step of kappa,
    /// its reply), and the roll excitation of kappa added to the AutoPilot's roll by our fly-by-wire link.
    /// </summary>
    internal static partial class AttitudeV1
    {
        // ---------------------------------------------------------------- kappa

        static readonly double[] capKappa = new double[3], capKappaAero = new double[3];

        /// <summary>
        /// end of the capture: the whole vessel's aerodynamic torque of this step (body, kN.m)
        /// and, against the previous capture's, the nuisance increment: everything aerodynamic that is
        /// not the modeled surfaces' deflection response (N.m). Its cost is published.
        /// </summary>
        static void CaptureKappaAero (Entry e, Vessel vessel, Vector3 com)
        {
            var sm = e.Sm;
            long start = System.Diagnostics.Stopwatch.GetTimestamp ();
            if (KappaAeroTorque (e, vessel, com, capKappaAero)) {
                BodyExact (capKappaAero);
                bool increment = sm.KappaAeroTick >= 0 && sm.KappaAeroTick == sm.CaptureTick - 1;
                for (int k = 0; k < 3; k++) {
                    sm.KappaNuisance [k] = increment ? SurfaceModel.NewtonPerKilonewton *
                        (capKappaAero [k] - sm.KappaAero [k] - sm.KappaDeflection [k]) : 0.0;
                    sm.KappaAero [k] = capKappaAero [k];
                }
                sm.KappaAeroTick = sm.CaptureTick;
                sm.KappaIncrementTick = increment ? sm.CaptureTick : -1;
            } else {
                sm.KappaAeroTick = -1;
                sm.KappaIncrementTick = -1;
            }
            double us = (System.Diagnostics.Stopwatch.GetTimestamp () - start) * 1e6 /
                System.Diagnostics.Stopwatch.Frequency;
            sm.KappaCostLast = us;
            if (double.IsNaN (sm.KappaCostMax) || us > sm.KappaCostMax)
                sm.KappaCostMax = us;
        }

        /// <summary>
        /// The vessel's aerodynamic torque about the CoM (world, kN.m) as the game applied it this
        /// step, read as kRPC's Flight.AerodynamicTorque does (KSP 1.12.5, FlightIntegrator.
        /// ApplyAeroDrag / ApplyAeroLift and ModuleLiftingSurface, decompiled): for every part with a
        /// rigidbody, its cube drag -dragVectorDir x dragScalar at its CoPOffset, its body lift
        /// (bodyLiftLocalVector at bodyLiftLocalPosition, unless the part has a lift module or a
        /// lifting body-lift-only provider), minus its rigidbody's angular drag times the angular
        /// momentum it acts on; and every lifting surface's liftForce at its part's CoLOffset and
        /// dragForce at its CoPOffset (the drag only with the internal drag model, the only case it
        /// is applied). Double sums, no allocation (the lifting modules are listed once per layout).
        /// </summary>
        static bool KappaAeroTorque (Entry e, Vessel vessel, Vector3 com, double[] torque)
        {
            var sm = e.Sm;
            var parts = vessel.parts;
            if (parts == null)
                return false;
            if (sm.KappaGeneration < 0 || sm.KappaGeneration != e.TopologyGeneration) {
                sm.KappaLifting.Clear ();
                for (int i = 0; i < parts.Count; i++) {
                    var p = parts [i];
                    if (p == null || p.Modules == null)
                        continue;
                    for (int k = 0; k < p.Modules.Count; k++) {
                        var m = p.Modules [k] as ModuleLiftingSurface;
                        if (m != null)
                            sm.KappaLifting.Add (m);
                    }
                }
                sm.KappaGeneration = e.TopologyGeneration;
            }
            double tx = 0.0, ty = 0.0, tz = 0.0;
            int counted = 0;
            for (int i = 0; i < parts.Count; i++) {
                var p = parts [i];
                if (p == null || p.Rigidbody == null)
                    continue;
                var pt = p.partTransform;
                if (pt == null)
                    continue;
                counted++;
                float scalar = p.dragScalar;
                if (scalar != 0f) {
                    Vector3 dir = p.dragVectorDir;
                    AddMoment (pt.TransformPoint (p.CoPOffset), com, -(double)dir.x * scalar, -(double)dir.y * scalar,
                        -(double)dir.z * scalar, ref tx, ref ty, ref tz);
                }
                bool liftOnly = p.bodyLiftOnlyUnattachedLiftActual && p.bodyLiftOnlyProvider != null &&
                    p.bodyLiftOnlyProvider.IsLifting;
                if (!p.hasLiftModule && !liftOnly) {
                    Vector3 local = p.bodyLiftLocalVector;
                    if (local.x != 0f || local.y != 0f || local.z != 0f) {
                        Vector3 lift = pt.TransformDirection (local);
                        AddMoment (pt.TransformPoint (p.bodyLiftLocalPosition), com, lift.x, lift.y, lift.z,
                            ref tx, ref ty, ref tz);
                    }
                }
                var rb = p.rb;
                if (rb != null) {
                    float drag = rb.angularDrag;
                    if (drag > 0f) {
                        // kRPC's StockAerodynamics.PartAngularMomentum: the rigidbody's own inertia
                        // tensor (t.m^2) about its principal axes, at its angular velocity.
                        Quaternion q = rb.rotation * rb.inertiaTensorRotation;
                        Vector3 w = Quaternion.Inverse (q) * rb.angularVelocity;
                        Vector3 inertia = rb.inertiaTensor;
                        Vector3 l = q * new Vector3 (inertia.x * w.x, inertia.y * w.y, inertia.z * w.z);
                        tx -= drag * (double)l.x;
                        ty -= drag * (double)l.y;
                        tz -= drag * (double)l.z;
                    }
                }
            }
            for (int j = 0; j < sm.KappaLifting.Count; j++) {
                var m = sm.KappaLifting [j];
                var p = m == null ? null : m.part;
                if (p == null || p.Rigidbody == null || p.partTransform == null)
                    continue;
                Vector3 lift = m.liftForce;
                if (lift.x != 0f || lift.y != 0f || lift.z != 0f)
                    AddMoment (p.partTransform.TransformPoint (p.CoLOffset), com, lift.x, lift.y, lift.z,
                        ref tx, ref ty, ref tz);
                if (!m.useInternalDragModel)
                    continue;
                Vector3 drag = m.dragForce;
                if (drag.x != 0f || drag.y != 0f || drag.z != 0f)
                    AddMoment (p.partTransform.TransformPoint (p.CoPOffset), com, drag.x, drag.y, drag.z,
                        ref tx, ref ty, ref tz);
            }
            torque [0] = tx;
            torque [1] = ty;
            torque [2] = tz;
            sm.KappaParts = counted;
            double sum = tx + ty + tz;
            return !double.IsNaN (sum) && !double.IsInfinity (sum);
        }

        /// <summary>(point - com) x force, added in double.</summary>
        static void AddMoment (Vector3 point, Vector3 com, double fx, double fy, double fz, ref double tx,
            ref double ty, ref double tz)
        {
            double lx = (double)point.x - com.x, ly = (double)point.y - com.y, lz = (double)point.z - com.z;
            tx += ly * fz - lz * fy;
            ty += lz * fx - lx * fz;
            tz += lx * fy - ly * fx;
        }

        /// <summary>the attitude tick before the engaged surfaces join M: the law's engine + RCS + wheel torque.</summary>
        static void SurfacesKappaNonFin (Entry e, double[] torque, Vector3 engineBody)
        {
            var sm = e.Sm;
            if (!sm.Kappa)
                return;
            sm.KappaNonFin [0] = torque [0];
            sm.KappaNonFin [1] = torque [1];
            sm.KappaNonFin [2] = torque [2];
            sm.KappaEngine = engineBody.x != 0f || engineBody.y != 0f || engineBody.z != 0f;
        }

        /// <summary>
        /// the attitude tick (kappa on): the inertia Vessel.MOI leaves out, per body axis (kg.m^2). For
        /// every part with a rigidbody, as VesselPrecalculate.CalculatePhysicsStats sums it (rb.mass, the
        /// reference transform's axes, the vessel's CoM), the parallel-axis term at rb.worldCenterOfMass --
        /// where the physics has the mass, FlightIntegrator setting rb.centerOfMass = CoMOffset -- minus the
        /// one at rb.position, which the stock sum takes (SurfaceKappa.AddInertiaOffset). NaN when a value is
        /// not finite. Published whatever the flag; used by the estimator only with it. No allocation.
        /// </summary>
        static void SurfacesKappaInertia (Entry e, Vessel vessel, Transform reference, Vector3 com)
        {
            var sm = e.Sm;
            if (!sm.Kappa)
                return;
            var offset = sm.KappaInertiaOffset;
            offset [0] = offset [1] = offset [2] = 0.0;
            var parts = vessel.parts;
            bool ok = parts != null && reference != null;
            if (ok) {
                Quaternion inverse = Quaternion.Inverse (reference.rotation);
                for (int i = 0; i < parts.Count; i++) {
                    var p = parts [i];
                    var rb = p == null ? null : p.rb;
                    if (rb == null)
                        continue;
                    Vector3 c = inverse * (rb.worldCenterOfMass - com);
                    Vector3 o = inverse * (rb.position - com);
                    inertiaCentre [0] = c.x;
                    inertiaCentre [1] = c.y;
                    inertiaCentre [2] = c.z;
                    inertiaOrigin [0] = o.x;
                    inertiaOrigin [1] = o.y;
                    inertiaOrigin [2] = o.z;
                    if (!SurfaceKappa.AddInertiaOffset (rb.mass * Frames.TonneToKilogram, inertiaCentre, inertiaOrigin,
                            offset)) {
                        ok = false;
                        break;
                    }
                }
            }
            if (!ok)
                offset [0] = offset [1] = offset [2] = double.NaN;
        }

        static readonly double[] inertiaCentre = new double[3], inertiaOrigin = new double[3];

        /// <summary>
        /// the attitude tick after the law: one step of the estimator, with the law's measured
        /// omega_dot and inertia, the non-surface torques, and the increments of the capture of the
        /// previous physics step (the one this tick's omega_dot measures), the deflection's in the
        /// law's unit (x LawScale: 1000 with an earlier change's flag, 1 as up to ad35d85 -- where kappa reads 1000).
        /// </summary>
        static void SurfacesKappaStep (Entry e, AttitudeInput inp, AttitudeOutput o)
        {
            var sm = e.Sm;
            if (!sm.Kappa)
                return;
            bool increment = sm.CaptureTick >= 0 && sm.CaptureTick == ownTick - 1 &&
                sm.KappaIncrementTick == sm.CaptureTick;
            // The axes the surfaces can act on: their static authority (physical N.m, whatever the
            // law's unit) at least the replica's precision of the loop's whole authority there.
            int axes = 0;
            double physical = sm.LawScale > 0.0 ? SurfaceModel.NewtonPerKilonewton / sm.LawScale : 0.0;
            for (int a = 0; a < 3; a++) {
                sm.KappaDeflectionLaw [a] = sm.KappaDeflection [a] * sm.LawScale;
                double loop = o.Filtered ? o.Alpha [a] * inp.Inertia [a] : double.NaN;
                if (sm.Authority [a] * physical >= SurfaceModel.IdentityTolerance * loop)
                    axes |= 1 << a;
            }
            sm.KappaAxes = axes;
            // with the flag, the measured side on the physical inertia (a NaN offset: the step is not usable).
            double[] inertia = inp.Inertia;
            if (sm.KappaInertia) {
                for (int a = 0; a < 3; a++)
                    sm.KappaInertiaUsed [a] = inp.Inertia [a] + sm.KappaInertiaOffset [a];
                inertia = sm.KappaInertiaUsed;
            }
            // with the body rate, for the gyroscopic torque omega x I omega of the step.
            sm.KappaCounted = sm.KappaEstimator.Step (ownTick, Planetarium.GetUniversalTime (), inp.OmegaDotValid, inp.Dt,
                e.Gains.FilterOmegaC, e.Gains.FilterZeta, inp.Omega, inp.OmegaDotMeasured, inertia, sm.KappaNonFin,
                sm.KappaEngine, increment, sm.KappaDeflectionLaw, sm.KappaNuisance, axes, sm.KappaLeak, physical);
        }

        /// <summary>the kappa table of an armed vessel (same layout when off or absent).</summary>
        internal static IList<double> SurfacesKappaRead (string persistentId)
        {
            uint pid = VesselLookup.ParsePersistentId (persistentId);
            Entry entry;
            if (!entries.TryGetValue (pid, out entry))
                return KappaReply (null, emptySurfaceState);
            return KappaReply (entry, entry.Sm);
        }

        static List<double> KappaReply (Entry e, SurfaceState sm)
        {
            bool on = e != null && sm.Mode != SurfaceModel.ModeOff && sm.Kappa;
            var k = sm.KappaEstimator;
            var output = new List<double> (SurfaceKappa.HeaderStride + SurfaceKappa.AxisCount * SurfaceKappa.AxisStride +
                SurfaceKappa.ClockStride);
            output.Add (SurfaceKappa.Protocol);
            output.Add (SurfaceKappa.Schema);
            output.Add (on ? 1.0 : 0.0);
            output.Add (e == null ? double.NaN : sm.WireMode);
            output.Add (on ? k.LastTick : double.NaN);
            output.Add (on ? k.LastUt : double.NaN);
            output.Add (e == null ? double.NaN : e.PersistentId);
            output.Add (on ? k.BatchSteps : double.NaN);
            output.Add (on ? k.BaseBatchSteps : double.NaN);
            output.Add (SurfaceKappa.BatchCapacity);
            output.Add (SurfaceKappa.FalseAlarm);
            // the band kappa is judged against (an earlier change's proof band; schema 1 published [0.5, 2]).
            output.Add (SurfaceKappa.ProofMin);
            output.Add (SurfaceKappa.ProofMax);
            output.Add (on ? k.StepsSeen : double.NaN);
            output.Add (on ? k.StepsCounted : double.NaN);
            output.Add (on ? k.Restarts : double.NaN);
            output.Add (on ? k.EngineQuietSteps : double.NaN);
            output.Add (on ? sm.KappaParts : double.NaN);
            output.Add (on ? sm.KappaLifting.Count : double.NaN);
            output.Add (on ? sm.KappaCostLast : double.NaN);
            output.Add (on ? sm.KappaCostMax : double.NaN);
            output.Add (on ? sm.KappaAxes : double.NaN);
            output.Add (on ? k.ProvenAxes () : double.NaN);
            output.Add (on ? k.TrippedAxes () : double.NaN);
            output.Add (SurfaceKappa.AxisCount);
            output.Add (SurfaceKappa.AxisStride);
            for (int a = 0; a < SurfaceKappa.AxisCount; a++) {
                var x = k.Axes [a];
                double tol = x.T * x.Se;
                output.Add (a);
                output.Add (on ? x.State : double.NaN);
                output.Add (on ? (x.Proven ? 1.0 : 0.0) : double.NaN);
                output.Add (on ? (x.Tripped ? 1.0 : 0.0) : double.NaN);
                output.Add (on ? (x.Consistent ? 1.0 : 0.0) : double.NaN);
                output.Add (on ? x.Kappa : double.NaN);
                output.Add (on ? x.Se : double.NaN);
                output.Add (on ? x.T : double.NaN);
                output.Add (on ? tol : double.NaN);
                output.Add (on ? x.Kappa - tol : double.NaN);
                output.Add (on ? x.Kappa + tol : double.NaN);
                output.Add (on ? (x.Kappa - 1.0) / x.Se : double.NaN);
                output.Add (on ? x.Nuisance : double.NaN);
                output.Add (on ? x.NuisanceSe : double.NaN);
                output.Add (on ? x.RegressorsUsed : double.NaN);
                output.Add (on ? x.Steps : double.NaN);
                output.Add (on ? x.Count : double.NaN);
                output.Add (on ? x.EffectiveBatches : double.NaN);
                output.Add (on ? x.RmsY : double.NaN);
                output.Add (on ? x.RmsFins : double.NaN);
                output.Add (on ? x.RmsNuisance : double.NaN);
                output.Add (on ? x.RmsResidual : double.NaN);
                // (schema 2): the out-of-tolerance test and the gyroscopic increment.
                output.Add (on ? x.OutDof : double.NaN);
                output.Add (on ? x.OutT : double.NaN);
                output.Add (on ? x.OutLow : double.NaN);
                output.Add (on ? x.OutHigh : double.NaN);
                output.Add (on ? x.RmsGyro : double.NaN);
                // (schema 3): the leak gate, the steps it refused, the leak slope of the counted steps.
                output.Add (on ? (sm.KappaLeak ? 1.0 : 0.0) : double.NaN);
                output.Add (on ? x.LeakRefused : double.NaN);
                output.Add (on ? x.LeakBeta : double.NaN);
                // (schema 4): the measured side on the physical inertia, and the offset Vessel.MOI leaves out.
                output.Add (on ? (sm.KappaInertia ? 1.0 : 0.0) : double.NaN);
                output.Add (on ? sm.KappaInertiaOffset [a] : double.NaN);
            }
            output.Add (on ? sm.CaptureMasterTick : double.NaN);
            return output;
        }

        // ---------------------------------------------------------------- roll excitation

        /// <summary>
        /// the attitude tick after the loop's write decisions: the roll excitation of this
        /// step (Model/SurfaceKappaRoll.cs), added to the AutoPilot's ctrlState.roll by our
        /// fly-by-wire link. Born closed: without a window (attitude_surfaces_roll_v1) nothing is
        /// computed. B_y is the law's ctrlState roll column on body y -- the wheels and RCS only under
        /// option 1, which the excitation requires.
        /// </summary>
        static void SurfacesRollExcitation (Entry e, double ut, double dt, bool families, bool lawRoll)
        {
            var sm = e.Sm;
            var x = sm.Roll;
            if (double.IsNaN (x.Until)) {
                x.Value = 0.0;
                x.ValueTick = -1;
                return;
            }
            bool shadowKappa = sm.Mode == SurfaceModel.ModeShadow && sm.Kappa;
            bool loop = e.Mode == ModeArmed && !e.Dropped && e.FlyByWire != null;
            double physical = sm.LawScale > 0.0 ? SurfaceModel.NewtonPerKilonewton / sm.LawScale : 0.0;
            double nonSurface = 0.5 * (e.BPos [3 * SurfaceKappaRoll.RollAxis + SurfaceKappaRoll.RollAxis] +
                e.BNeg [3 * SurfaceKappaRoll.RollAxis + SurfaceKappaRoll.RollAxis]);
            // the roll the estimator counted at this tick, after the leak gate (without it: the
            // tick was counted and roll was among its axes, as before).
            bool counted = sm.Kappa && sm.KappaCounted &&
                (sm.KappaEstimator.LastCountedAxes & (1 << SurfaceKappaRoll.RollAxis)) != 0;
            x.Step (ownTick, ut, shadowKappa, loop, families, lawRoll, sm.RollExponential, sm.KappaEstimator, counted,
                sm.RollPerCommand, physical, nonSurface, sm.RollGainMax, sm.RollSpeedMin, dt, e.Gains.FilterOmegaC,
                e.Gains.FilterZeta, e.FbwApRoll);
        }

        /// <summary>
        /// our fly-by-wire link, after the loop's own roll write: the excitation decided at
        /// this step's Earlyish added to the AutoPilot's roll -- never when the loop wrote the roll
        /// itself this step, never when the loop does not own its link.
        /// </summary>
        static void SurfacesRollFlyByWire (Entry e, FlightCtrlState state)
        {
            var x = e.Sm.Roll;
            if (x.ValueTick != ownTick || x.Value == 0.0 || e.Mode != ModeArmed || e.Dropped ||
                    !double.IsNaN (e.FbwWrittenRoll))
                return;
            double ap = state.roll;
            double value = ap + x.Value;
            value = value > 1.0 ? 1.0 : (value < -1.0 ? -1.0 : value);
            state.roll = (float)value;
            x.LastWritten = state.roll - ap;
            x.Writes++;
        }

        /// <summary>
        /// the client's window -- the excitation is allowed until the game time `utUntil`
        /// (a past time closes it), then the state. Returns [accepted (1), protocol, schema, state,
        /// reasons, until, ut and attitude tick of the last decision, the command of the last step,
        /// its amplitude (command and torque, the law's unit), the plan's torque, horizon batches,
        /// information of one unit batch, F_y (law unit per unit), B_y (N.m per unit), leak ratio,
        /// leak max, steps, episodes, plans, writes, last written, window calls, the estimator's batch and a
        /// plan of N_h batches in game seconds (the client's margin before the ignition)].
        /// </summary>
        internal static IList<double> SurfacesRollWindow (string token, double utUntil)
        {
            if (double.IsNaN (utUntil) || double.IsInfinity (utUntil))
                throw new ArgumentOutOfRangeException (nameof (utUntil), BridgeErrors.Tag (
                    BridgeErrors.UnsupportedMode, "UT de fin de fenetre fini attendu"));
            var entry = RequireToken (token);
            var x = entry.Sm.Roll;
            x.Until = utUntil;
            x.WindowCalls++;
            return RollReply (x);
        }

        static List<double> RollReply (SurfaceKappaRollState x)
        {
            return new List<double> (SurfaceKappaRoll.ReplyLength) {
                1.0, SurfaceKappaRoll.Protocol, SurfaceKappaRoll.Schema, x.State, x.Reasons, x.Until, x.LastUt,
                x.LastTick, x.Value, x.Amplitude, x.AmplitudeTorque, x.PlanTorque, x.Horizon,
                x.BatchInformationValue, x.SurfacePerUnit, x.NonSurfacePerUnit, x.LeakRatio, SurfaceKappaRoll.LeakMax,
                x.Steps, x.Episodes, x.Plans, x.Writes, x.LastWritten, x.WindowCalls, x.BatchSeconds, x.PlanSeconds
            };
        }
    }
}
