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
    /// AttitudeV1, lot 3 capacity 3.1, SurfaceModelV1: the CAPTURE at BetterLateThanNever (see AttitudeV1Surfaces.cs,
    /// whose class summary describes it) and its geometry helpers: the command and flow coefficients of this step, the
    /// module's own rotation test, the body frame of the scale guard (in double), the rotation band diagnostic.
    /// </summary>
    internal static partial class AttitudeV1
    {
        // ---------------------------------------------------------------- the capture (BetterLateThanNever)

        static void CaptureAllSurfaces ()
        {
            foreach (var pair in entries) {
                var e = pair.Value;
                if (e.Sm.Mode == SurfaceModel.ModeOff || e.Dropped)
                    continue;
                try {
                    CaptureSurfaces (e);
                } catch (Exception exc) {
                    e.Sm.CaptureTick = -1;
                    if (++e.Exceptions <= 5)
                        BridgeLog.Error ("SurfaceModelV1 capture: " + exc);
                }
            }
        }

        static readonly double[] capTorque = new double[3], capPrevTorque = new double[3];
        static readonly double[] capPredTorque = new double[3], capColumn = new double[3];
        static readonly double[] capMismatch = new double[3], capJump = new double[3];
        // The reference's rotation of this capture, inverted, in double (the guard's body frame).
        static double capQx, capQy, capQz, capQw;

        /// <summary>The capture of one armed vessel at the end of the physics step (see the class summary).</summary>
        static void CaptureSurfaces (Entry e)
        {
            var sm = e.Sm;
            var vessel = Resolve (e);
            if (vessel == null || vessel.ReferenceTransform == null) {
                sm.CaptureTick = -1;
                return;
            }
            EnsureSurfaceRecords (e);
            var reference = vessel.ReferenceTransform;
            Vector3 com = vessel.CurrentCoM;
            var ctrl = vessel.ctrlState;
            double dt = TimeWarp.fixedDeltaTime;
            sm.CaptureTick = ownTick;
            sm.CaptureUt = Planetarium.GetUniversalTime ();
            sm.CaptureDt = dt;
            sm.CaptureMasterTick = GameClock.StepTick;
            sm.Ctrl [0] = ctrl == null ? 0.0 : ctrl.pitch;
            sm.Ctrl [1] = ctrl == null ? 0.0 : ctrl.roll;
            sm.Ctrl [2] = ctrl == null ? 0.0 : ctrl.yaw;
            sm.IdentityMax = double.NaN;
            sm.IdentityJudged = 0;
            sm.Modeled = 0;
            sm.NeutralizedCount = 0;
            double liftMultiplier = PhysicsGlobals.LiftMultiplier;
            double dragMultiplier = PhysicsGlobals.LiftDragMultiplier;
            bool guardStep = false;
            SetBodyInverse (reference.rotation);
            for (int a = 0; a < 3; a++) {
                sm.TorqueBody [a] = 0.0;
                sm.Predicted [a] = 0.0;
                sm.Realized [a] = 0.0;
                sm.Uncertainty [a] = 0.0;
                sm.KappaDeflection [a] = 0.0;
            }
            for (int i = 0; i < sm.Records.Count; i++) {
                var r = sm.Records [i];
                var s = r.Module;
                if (s == null || r.Part == null) {
                    r.Reasons = r.StaticReasons | SurfaceModel.ReasonNoTransform;
                    r.CaptureTick = -1;
                    r.HavePrevious = false;
                    continue;
                }
                r.Axes = AttitudeGeometry.SurfaceAnsweredAxes (s);
                r.Neutralized = e.Neutralized.Contains (s);
                if (r.Neutralized)
                    sm.NeutralizedCount++;
                int reasons = r.StaticReasons | r.Sanctions;
                if (AdjusterCount (controlAdjusters, s) + AdjusterCount (liftAdjusters, s) > 0)
                    reasons |= SurfaceModel.ReasonAdjusters;
                if ((r.StaticReasons & (SurfaceModel.ReasonReflection | SurfaceModel.ReasonNoTransform)) != 0) {
                    r.Reasons = reasons;
                    r.CaptureTick = -1;
                    r.HavePrevious = false;
                    continue;
                }
                var baseT = getBaseTransform (s);
                var surfaceT = getCtrlSurface (s);
                if (baseT == null || surfaceT == null) {
                    r.Reasons = reasons | SurfaceModel.ReasonNoTransform;
                    r.CaptureTick = -1;
                    r.HavePrevious = false;
                    continue;
                }
                // ---- command law of this step (FixedCtrlSurfaceUpdate), geometry as the module saw it.
                double direction = getDirection (s);
                FillCommand (r.Command, s, baseT, reference, com, r.Neutralized ? 0.0 : direction);
                r.Nominal.CopyFrom (r.Command);
                r.Nominal.Direction = r.Neutralized ? NeutralizedOriginal (e, s, direction) : direction;
                double deflection = getDeflection (s);
                r.Action = getAction (s);
                r.TargetSame = SurfaceModel.Target (r.Command, sm.Ctrl [0], sm.Ctrl [1], sm.Ctrl [2]);
                r.TargetPrevious = sm.HaveCtrlPrevious
                    ? SurfaceModel.Target (r.Command, sm.CtrlPrevious [0], sm.CtrlPrevious [1], sm.CtrlPrevious [2])
                    : double.NaN;
                r.TargetNominal = SurfaceModel.Target (r.Nominal, sm.Ctrl [0], sm.Ctrl [1], sm.Ctrl [2]);
                SurfaceModel.TargetGradient (r.Nominal, sm.Ctrl [0], sm.Ctrl [1], sm.Ctrl [2], r.Gain);
                bool havePrevious = r.HavePrevious && r.CaptureTick == sm.CaptureTick - 1;
                r.DeflectionPrevious = havePrevious ? r.Deflection : double.NaN;
                r.PredictedSame = havePrevious ? SurfaceModel.Step (r.Command, r.DeflectionPrevious, r.TargetSame, dt)
                    : double.NaN;
                r.PredictedPrevious = havePrevious && sm.HaveCtrlPrevious
                    ? SurfaceModel.Step (r.Command, r.DeflectionPrevious, r.TargetPrevious, dt) : double.NaN;
                r.Deflection = deflection;
                r.LagOutcome = SurfaceModel.LagOutcome (r.Action, r.TargetSame, r.TargetPrevious);
                if ((reasons & (SurfaceModel.ReasonSubclass | SurfaceModel.ReasonRotor)) == 0) {
                    if (r.LagOutcome == 0)
                        sm.LagSame++;
                    else if (r.LagOutcome == 1)
                        sm.LagPrevious++;
                    else if (r.LagOutcome == 2)
                        sm.LagNeither++;
                }
                // ---- flow and forces of this step.
                var part = r.Part;
                r.Shielded = part.ShieldedFromAirstream || part.Rigidbody == null;
                FillFlow (r, s, baseT, part, com, liftMultiplier, dragMultiplier);
                // The module's own test, through Unity's own operator: see RotationTest. The
                // previous capture's state is the module's at the previous deflection.
                bool rotatedPrevious = r.Rotated;
                Quaternion neutral = getNeutral (s);
                r.Rotated = s.alwaysRecomputeLift || RotationTest (surfaceT.localRotation, neutral);
                if (!s.alwaysRecomputeLift && SurfaceModel.InRotationBand (deflection))
                    BandDiagnostic (sm, r, (float)deflection, neutral);
                if (r.Shielded) {
                    reasons |= SurfaceModel.ReasonShielded;
                    r.HaveLiftPrevious = false;
                    for (int k = 0; k < 3; k++) {
                        r.Lift [k] = r.Drag [k] = r.LiftModel [k] = r.DragModel [k] = 0.0;
                        r.ForceBody [k] = r.ForceModelBody [k] = r.TorqueBody [k] = r.ColumnBody [k] = 0.0;
                    }
                    r.Identity = double.NaN;
                } else {
                    CaptureSurfaceForces (sm, r, s, reference, deflection, rotatedPrevious, neutral, havePrevious,
                        reasons, ref guardStep);
                }
                r.Reasons = reasons;
                if (reasons == 0)
                    sm.Modeled++;
                r.MachUsedFromEarlyish = r.MachFromEarlyish;
                r.CaptureTick = sm.CaptureTick;
                r.HavePrevious = true;
            }
            if (guardStep)
                sm.Guard.Update (sm.Predicted, sm.Realized, sm.Uncertainty);
            if (sm.Kappa)
                CaptureKappaAero (e, vessel, com);
            for (int a = 0; a < 3; a++)
                sm.CtrlPrevious [a] = sm.Ctrl [a];
            sm.HaveCtrlPrevious = true;
        }

        /// <summary>
        /// CaptureSurfaces, one surface in the airstream: the module's forces of this step against the replica's,
        /// its force, torque and column in the body frame, the scale guard's increments of the step
        /// and kappa's deflection-driven torque. Extracted verbatim from CaptureSurfaces.
        /// </summary>
        static void CaptureSurfaceForces (SurfaceState sm, SurfaceRecord r, ModuleControlSurface s, Transform reference,
            double deflection, bool rotatedPrevious, Quaternion neutral, bool havePrevious, int reasons,
            ref bool guardStep)
        {
            Vector3 lift = s.liftForce, drag = s.dragForce;
            for (int k = 0; k < 3; k++)
                r.LiftPrevious [k] = r.Lift [k];
            r.Lift [0] = lift.x;
            r.Lift [1] = lift.y;
            r.Lift [2] = lift.z;
            // The fly-by-wire probe (exact float copies of the same field).
            if (r.FbwTick == sm.CaptureTick && r.HaveLiftPrevious &&
                    (reasons & (SurfaceModel.ReasonSubclass | SurfaceModel.ReasonRotor)) == 0) {
                bool moved = r.Lift [0] != r.LiftPrevious [0] || r.Lift [1] != r.LiftPrevious [1] ||
                    r.Lift [2] != r.LiftPrevious [2];
                bool atNow = r.FbwLift [0] == r.Lift [0] && r.FbwLift [1] == r.Lift [1] &&
                    r.FbwLift [2] == r.Lift [2];
                bool atPrevious = r.FbwLift [0] == r.LiftPrevious [0] &&
                    r.FbwLift [1] == r.LiftPrevious [1] && r.FbwLift [2] == r.LiftPrevious [2];
                if (moved && atNow)
                    sm.ProbePrevious++;
                else if (moved && atPrevious)
                    sm.ProbeSame++;
            }
            r.HaveLiftPrevious = true;
            if (r.Flow.UseDrag) {
                r.Drag [0] = drag.x;
                r.Drag [1] = drag.y;
                r.Drag [2] = drag.z;
            } else {
                // Not applied (and not recomputed) without the internal drag model.
                r.Drag [0] = r.Drag [1] = r.Drag [2] = 0.0;
            }
            SurfaceModel.Forces (r.Flow, r.Curves, deflection, r.Rotated, r.LiftModel, r.DragModel);
            r.Identity = SurfaceModel.Identity (r.LiftModel, r.DragModel, r.Lift, r.Drag,
                SurfaceModel.IdentityFloorN);
            if (!double.IsNaN (r.Identity) && (reasons & SurfaceModel.ReasonSubclass) == 0) {
                sm.IdentityJudged++;
                if (double.IsNaN (sm.IdentityMax) || r.Identity > sm.IdentityMax)
                    sm.IdentityMax = r.Identity;
                if (r.Identity > SurfaceModel.IdentityTolerance) {
                    if (++r.IdentityStrikes >= SurfaceModel.IdentityStrikes)
                        r.Sanctions |= SurfaceModel.ReasonIdentity;
                } else {
                    r.IdentityStrikes = 0;
                }
            }
            Body (reference, r.Lift [0] + r.Drag [0], r.Lift [1] + r.Drag [1], r.Lift [2] + r.Drag [2],
                r.ForceBody);
            Body (reference, r.LiftModel [0] + r.DragModel [0], r.LiftModel [1] + r.DragModel [1],
                r.LiftModel [2] + r.DragModel [2], r.ForceModelBody);
            SurfaceModel.Torque (r.Flow, r.Lift, r.Drag, capTorque);
            Body (reference, capTorque [0], capTorque [1], capTorque [2], r.TorqueBody);
            SurfaceModel.Column (r.Flow, r.Curves, deflection, capColumn);
            Body (reference, capColumn [0], capColumn [1], capColumn [2], r.ColumnBody);
            // ---- scale guard: the step's realized increment against the predicted one, both
            // from the model at the previous deflection and THIS step's flow.
            // A surface whose replica is off in this step (before its sanction) stays out.
            // each model torque in the state the module has at that deflection -- the
            // previous capture's for the previous one, the module's own test on the rotation
            // it would set (FixedCtrlSurfaceUpdate: AngleAxis(deflection, right) * neutral)
            // for the predicted one. Always turned, a fin resting below the threshold
            // (|deflection| < ~0.16 deg, moving part not turned) added -column x deflection to
            // the realized increment of every judged step: up to 0.5 % of its authority,
            // enough to drag k out of [0.5, 2] when the other fins' increments are small.
            //
            // (a recorded flight, k_y 1.000 -> 0.503 on the roll axis's
            // first counted step, two fins at +-0.157 deg): the module's turned state at the
            // predicted deflection is not reproducible inside Unity's rotation band -- the
            // test of AngleAxis(predicted) * neutral need not answer as the rotation the
            // module stores. Every move of k above 0.003 in that flight fell on steps with a
            // fin inside the band. So each step brings its uncertainty: the replica's
            // measured mismatch at the realized state (exactly what a surface the step leaves
            // in place adds to realized - predicted, the float rounding of the game's forces
            // included), the float resolution of the deflections, and, for a surface whose
            // step ends inside the band, the whole turned-state jump. An axis counts the step
            // only when that is below IdentityTolerance of the predicted increment
            // (SurfaceScaleGuard.Update).
            // A surface the step leaves where it was (the same float deflection, predicted
            // and realized) keeps its turned state, certain: the module stores the same
            // rotation again. Increments and uncertainty in double (BodyExact): a float
            // rotation would leak 2^-24 of the strong axes into a weakly excited one.
            bool identityOk = double.IsNaN (r.Identity) || r.Identity <= SurfaceModel.IdentityTolerance;
            if (havePrevious && reasons == 0 && identityOk && r.IdentityStrikes == 0 &&
                    !double.IsNaN (r.PredictedSame)) {
                bool resting = (float)r.PredictedSame == (float)r.DeflectionPrevious &&
                    deflection == r.DeflectionPrevious;
                bool rotatedPredicted = resting ? rotatedPrevious : s.alwaysRecomputeLift || RotationTest (
                    Quaternion.AngleAxis ((float)r.PredictedSame, Vector3.right) * neutral, neutral);
                SurfaceModel.TorqueAt (r.Flow, r.Curves, r.DeflectionPrevious, rotatedPrevious, capPrevTorque);
                SurfaceModel.TorqueAt (r.Flow, r.Curves, r.PredictedSame, rotatedPredicted, capPredTorque);
                SurfaceModel.Torque (r.Flow, r.LiftModel, r.DragModel, capMismatch);
                for (int k = 0; k < 3; k++) {
                    capPredTorque [k] -= capPrevTorque [k];
                    capPrevTorque [k] = capTorque [k] - capPrevTorque [k];
                    capMismatch [k] = capTorque [k] - capMismatch [k];
                }
                BodyExact (capPredTorque);
                BodyExact (capPrevTorque);
                BodyExact (capMismatch);
                bool jump = false;
                if (!s.alwaysRecomputeLift && !resting) {
                    bool bandPredicted = SurfaceModel.InRotationBand (r.PredictedSame);
                    if (bandPredicted || SurfaceModel.InRotationBand (deflection)) {
                        SurfaceModel.TurnJump (r.Flow, r.Curves, bandPredicted ? r.PredictedSame : deflection,
                            capJump);
                        BodyExact (capJump);
                        jump = true;
                    }
                }
                double deflections = SurfaceModel.DeflectionResolution (r.Action, r.TargetSame,
                    r.DeflectionPrevious, r.PredictedSame, deflection);
                for (int k = 0; k < 3; k++) {
                    sm.Predicted [k] += capPredTorque [k];
                    sm.Realized [k] += capPrevTorque [k];
                    sm.Uncertainty [k] += Math.Abs (capMismatch [k]) + Math.Abs (r.ColumnBody [k]) * deflections +
                        (jump ? Math.Abs (capJump [k]) : 0.0);
                }
                guardStep = true;
            }
            if (reasons == 0)
                for (int k = 0; k < 3; k++)
                    sm.TorqueBody [k] += r.TorqueBody [k];
            // the deflection-driven torque increment of a modeled surface: its
            // realized torque minus the replica at the previous deflection (in the state the
            // module had there) and THIS step's flow -- what the law's columns predict
            // for its move. The flow-driven rest of its increment (angle of attack, q) stays
            // in the vessel's aerodynamic increment, with the hull's (CaptureKappaAero). A
            // surface without the previous capture leaves its whole increment there.
            if (sm.Kappa && reasons == 0 && havePrevious) {
                SurfaceModel.TorqueAt (r.Flow, r.Curves, r.DeflectionPrevious, rotatedPrevious, capKappa);
                for (int k = 0; k < 3; k++)
                    capKappa [k] = capTorque [k] - capKappa [k];
                BodyExact (capKappa);
                for (int k = 0; k < 3; k++)
                    sm.KappaDeflection [k] += capKappa [k];
            }
        }

        // ---------------------------------------------------------------- the capture's geometry

        /// <summary>deflectionDirection as it was before the lot-1 hold of this step.</summary>
        static double NeutralizedOriginal (Entry e, ModuleControlSurface s, double fallback)
        {
            int k = e.Neutralized.IndexOf (s);
            if (k < 0 || k >= e.NeutralizedOriginal.Count)
                return fallback;
            object o = e.NeutralizedOriginal [k];
            return o is float ? (float)o : fallback;
        }

        /// <summary>
        /// The command coefficients of FixedCtrlSurfaceUpdate for this step's geometry
        /// (direction: deflectionDirection as the step used it).
        /// </summary>
        static void FillCommand (SurfaceCommand c, ModuleControlSurface s, Transform baseT, Transform reference,
            Vector3 com, double direction)
        {
            Quaternion refRotation = reference.rotation;
            Quaternion baseRotation = baseT.rotation;
            Vector3 hinge = baseRotation * Vector3.right;
            Vector3 local = baseT.InverseTransformPoint (com);
            Vector3 px = refRotation * Vector3.right;
            Vector3 pz = refRotation * Vector3.forward;
            c.CPitch = s.ignorePitch ? 0.0 : Dot (px, hinge);
            c.CYaw = s.ignoreYaw ? 0.0 : Dot (pz, hinge);
            c.Flip = local.y < 0f;
            if (s.ignoreRoll) {
                c.KRoll = 0.0;
            } else {
                // rhs = (local.x, 0, local.z); Vector3.normalized is zero below 1e-5.
                double rx = local.x, rz = local.z;
                double norm = Math.Sqrt (rx * rx + rz * rz);
                Vector3 upLocal = Quaternion.Inverse (baseRotation) * reference.up;
                double cosine = norm > 1e-5 ? (rx * upLocal.x + rz * upLocal.z) / norm : 0.0;
                double sideUp = Dot (baseT.up, reference.up);
                c.KRoll = rx * (1.0 - (Math.Abs (cosine) * 0.5 + 0.5)) * SurfaceModel.Sign (sideUp) *
                    SurfaceModel.Sign (s.ctrlSurfaceRange);
            }
            c.Range = s.ctrlSurfaceRange;
            c.Authority = s.authorityLimiter;
            c.Direction = direction;
            c.Speed = s.actuatorSpeed;
            c.Exponential = s.useExponentialSpeed;
            c.DeployTerm = 0.0;
            if (s.deploy) {
                double num;
                if (!s.usesMirrorDeploy) {
                    Vector3 offset = Quaternion.Inverse (refRotation) * (baseT.position - com);
                    num = (s.deployInvert ? -1.0 : 1.0) * SurfaceModel.Sign (offset.x);
                } else {
                    num = (s.deployInvert ? -1.0 : 1.0) * (s.partDeployInvert ? -1.0 : 1.0) *
                        (s.mirrorDeploy ? -1.0 : 1.0);
                }
                c.DeployTerm = -num * s.deployAngle;
            }
        }

        /// <summary>The flow and geometry of this step (the module's own fields), world frame.</summary>
        static void FillFlow (SurfaceRecord r, ModuleControlSurface s, Transform baseT, Part part, Vector3 com,
            double liftMultiplier, double dragMultiplier)
        {
            var f = r.Flow;
            f.Area = s.ctrlSurfaceArea;
            f.LiftCoeff = s.deflectionLiftCoeff;
            f.LiftMultiplier = liftMultiplier;
            f.DragMultiplier = dragMultiplier;
            f.PerpendicularOnly = s.perpendicularOnly;
            f.Omnidirectional = s.omnidirectional;
            f.UseDrag = s.useInternalDragModel;
            f.NodeBlocked = false;      // nodeEnabled surfaces are not modeled (StaticReasons)
            Vector3 n = getNVel (s);
            f.NVel [0] = n.x;
            f.NVel [1] = n.y;
            f.NVel [2] = n.z;
            f.QLift = getQLift (s);
            f.QDrag = getQDrag (s);
            f.Mach = r.MachFromEarlyish ? r.MachEarlyish : part.machNumber;
            Vector3 axis;
            if (s.transformDir == ModuleLiftingSurface.TransformDir.Z)
                axis = baseT.forward;
            else if (s.transformDir == ModuleLiftingSurface.TransformDir.Y)
                axis = baseT.up;
            else
                axis = baseT.right;
            double sign = s.transformSign;
            f.LiftVector0 [0] = axis.x * sign;
            f.LiftVector0 [1] = axis.y * sign;
            f.LiftVector0 [2] = axis.z * sign;
            Vector3 hinge = baseT.rotation * Vector3.right;
            f.Hinge [0] = hinge.x;
            f.Hinge [1] = hinge.y;
            f.Hinge [2] = hinge.z;
            var partT = part.partTransform;
            Vector3 col = partT != null ? partT.TransformPoint (part.CoLOffset) : baseT.position;
            Vector3 cop = partT != null ? partT.TransformPoint (part.CoPOffset) : baseT.position;
            f.LeverLift [0] = col.x - com.x;
            f.LeverLift [1] = col.y - com.y;
            f.LeverLift [2] = col.z - com.z;
            f.LeverDrag [0] = cop.x - com.x;
            f.LeverDrag [1] = cop.y - com.y;
            f.LeverDrag [2] = cop.z - com.z;
        }

        static double Dot (Vector3 a, Vector3 b)
        {
            return (double)a.x * b.x + (double)a.y * b.y + (double)a.z * b.z;
        }

        /// <summary>
        /// The moving part is turned in this step: `ctrlSurface.localRotation != neutral`, the very
        /// expression of ModuleControlSurface.FixedUpdate, evaluated by Unity's own operator.
        ///
        /// (a recorded flight, 3 captures of 461 with an identity of 0.19-0.37,
        /// each on one fin at |deflection| 0.1639-0.1653 deg): Unity's operator is Dot, a method
        /// that returns float32 (its sum is rounded to float there), then `dot &gt; 0.999999f`. A copy
        /// written inline (the sum compared straight off the evaluation stack, no store, no return)
        /// is not rounded when the runtime keeps float arithmetic in double, as KSP's Mono does: in
        /// the half-ulp band just above the threshold (the double sum within 3e-8 above 0.999999f:
        /// about 0.0024 deg of deflection, between 0.160 and 0.167 deg depending on how the fin's
        /// neutral rounds) the copy said "not turned" while the module had turned the moving part,
        /// and the replica was judged against the wrong force for that step. The direction of the
        /// three errors (copy "equal", module "different", never the converse in 121 judged turned
        /// steps) is the signature of that rounding. Calling the same operator rounds where the
        /// module rounds, whatever the JIT does.
        /// </summary>
        static bool RotationTest (Quaternion local, Quaternion neutral)
        {
            return local != neutral;
        }

        static void Body (Transform reference, double x, double y, double z, double[] into)
        {
            Vector3 v = reference.InverseTransformDirection (new Vector3 ((float)x, (float)y, (float)z));
            into [0] = v.x;
            into [1] = v.y;
            into [2] = v.z;
        }

        /// <summary>The capture's body frame for BodyExact: the reference's rotation, normalized and inverted in double.</summary>
        static void SetBodyInverse (Quaternion q)
        {
            double n = Math.Sqrt ((double)q.x * q.x + (double)q.y * q.y + (double)q.z * q.z + (double)q.w * q.w);
            if (!(n > 0.0)) {
                capQx = capQy = capQz = 0.0;
                capQw = 1.0;
                return;
            }
            capQx = -q.x / n;
            capQy = -q.y / n;
            capQz = -q.z / n;
            capQw = q.w / n;
        }

        /// <summary>
        /// World to body in double, in place (InverseTransformDirection without its float
        /// rounding): v' = v + 2w (u x v) + 2 u x (u x v), (u, w) the inverse rotation.
        /// </summary>
        static void BodyExact (double[] v)
        {
            double tx = 2.0 * (capQy * v [2] - capQz * v [1]);
            double ty = 2.0 * (capQz * v [0] - capQx * v [2]);
            double tz = 2.0 * (capQx * v [1] - capQy * v [0]);
            double x = v [0] + capQw * tx + (capQy * tz - capQz * ty);
            double y = v [1] + capQw * ty + (capQz * tx - capQx * tz);
            double z = v [2] + capQw * tz + (capQx * ty - capQy * tx);
            v [0] = x;
            v [1] = y;
            v [2] = z;
        }

        /// <summary>
        /// diagnostic, a surface inside the rotation band: does Unity's test of the bare
        /// rotation the module computed, AngleAxis(deflection, right) * neutral, answer as the
        /// rotation the transform stored? (The guard predicts from the bare one.) The first three
        /// disagreements of an arming go to KSP.log; nothing else is published.
        /// </summary>
        static void BandDiagnostic (SurfaceState sm, SurfaceRecord r, float deflection, Quaternion neutral)
        {
            sm.BandCaptures++;
            bool bare = RotationTest (Quaternion.AngleAxis (deflection, Vector3.right) * neutral, neutral);
            if (bare == r.Rotated)
                return;
            if (++sm.BareDisagreements <= 3)
                BridgeLog.Info ("SurfaceModelV1: part " + r.PartPersistentId + " at " +
                    deflection.ToString ("R", System.Globalization.CultureInfo.InvariantCulture) +
                    " deg: the stored rotation tests " + (r.Rotated ? "turned" : "not turned") +
                    ", the bare AngleAxis(deflection) * neutral the opposite (" + sm.BareDisagreements + " of " +
                    sm.BandCaptures + " captures in the rotation band)");
        }
    }
}
