using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using UnityEngine;
using SCReferenceFrame = KRPC.SpaceCenter.Services.ReferenceFrame;
using KRPC.Bridge.Model;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// AttitudeV1, lateral force (see AttitudeV1Translation.cs, whose class summary describes the layer): after the
    /// columns, the free authority, the RCS shared with the attitude (bit 16), the common deflection alone and
    /// with the computed levers (bit 4: the RCS headroom, the joint allocation), the gap to the target, the commit of a
    /// written step, the RCS and differential-throttle writes, and the translation frame of the ring.
    /// </summary>
    internal static partial class AttitudeV1
    {
        /// <summary>
        /// (option 256): the free authority of this step (see AttitudeWrite.cs). With the computed levers
        /// and the joint allocation prepared: the realized attitude part of every usable gimbal column (u0 before
        /// the shift minus the realized common of the previous written step, the law's own) and of the two
        /// motifs (realized amplitude minus the previous feed-forward), the gap the nose does not give (WantX,
        /// WantZ, set by this step's mode-7 target), and AttitudeTranslation.FreeAuthorityRatio on the
        /// prepared joint (its outputs untouched: a scratch instance). No gap: ratio 1. Called before the
        /// bit-32 factor, so FreeModel is the model's authority.
        /// </summary>
        static void ComputeFreeAuthority (Entry e, AttitudeInput inp, int nGimbalColumns)
        {
            var t = e.T;
            if (!t.Levers || !t.Joint.Prepared)
                return;
            t.FreeComputed = true;
            t.FreeModel = t.LateralAuthority;
            double gimbalMax = 0.0;
            for (int g = 0; g < e.Gimbals.Count; g++) {
                int jx = 2 * g, jy = 2 * g + 1;
                if (jy >= nGimbalColumns || jy >= t.FreeAttitude.Length)
                    break;
                for (int j = jx; j <= jy; j++) {
                    t.FreeAttitude [j] = inp.U0 [j] - t.CommonRealized [j];
                    t.FreeUMin [j] = inp.UMin [j];
                    t.FreeUMax [j] = inp.UMax [j];
                    if (!t.GimbalUsable [g])
                        continue;
                    double a = t.FreeAttitude [j];
                    double range = a >= 0.0 ? inp.UMax [j] : -inp.UMin [j];
                    if (range > 0.0 && Math.Abs (a) / range > gimbalMax)
                        gimbalMax = Math.Abs (a) / range;
                }
            }
            t.FreeGimbalAttitude = gimbalMax;
            double attP = t.DRealP - t.DffPrevP, attY = t.DRealY - t.DffPrevY;
            t.FreeDiffAttitude = t.HalfSymmetric > 0.0
                ? Math.Max (Math.Abs (attP), Math.Abs (attY)) / t.HalfSymmetric : double.NaN;
            double want = Math.Sqrt (t.WantX * t.WantX + t.WantZ * t.WantZ);
            if (!(want > 0.0) || double.IsInfinity (want)) {
                t.FreeSource = AttitudeTranslation.FreeNoDirection;
                t.FreeRatio = 1.0;
            } else {
                double ux = t.WantX / want, uz = t.WantZ / want;
                t.FreeDirX = ux;
                t.FreeDirZ = uz;
                double alongModel, alongFree;
                int source;
                t.FreeRatio = AttitudeTranslation.FreeAuthorityRatio (t.Joint, t.JointFree, ux, uz, t.FreeAttitude,
                    t.FreeUMin, t.FreeUMax, attP, attY, t.HalfSymmetric, out alongModel, out alongFree, out source);
                t.FreeAlongModel = alongModel;
                t.FreeAlongFree = alongFree;
                t.FreeSource = source;
            }
            t.FreeAuthority = t.FreeModel * t.FreeRatio;
        }

        /// <summary>
        /// Honest translation, bit 16: the law's input where the RCS is shared. (1) Its RCS pitch /
        /// yaw column is left out (bounds [0, 0]: it writes 0) while ModuleRCS's combined rotation
        /// answers a small command with more than twice the column at the served point
        /// (PrepareRcsHeadroom): with the AutoPilot's roll saturated, the heavy booster's ring
        /// fired its whole torque for 0.05-0.3 of pitch/yaw (x 4.8), a bang-bang the law cannot
        /// allocate. (2) While the law does not write the roll (pitch/yaw-only write mask: the
        /// roll is the AutoPilot's) AND that roll is commanded (|ctrlState.roll| held above
        /// RollActiveThreshold), the gimbal and motif columns carry no roll: the allocation no
        /// longer fights, with the gimbals, the roll the AutoPilot commands with the RCS (which
        /// saturated the gimbals and cancelled the common tilt, build/tests
        /// TestHeavySharedRcsHover); without a commanded roll the law keeps damping it with its
        /// gimbals, as with bit 4. Nothing else of the law's input changes.
        /// </summary>
        static void ShareRcsWithAttitude (Entry e, AttitudeInput inp, int n, int nGimbalColumns)
        {
            var t = e.T;
            int jPitch = nGimbalColumns, jYaw = nGimbalColumns + 2;
            if (t.RcsPitchNonlinear) {
                inp.UMin [jPitch] = 0.0;
                inp.UMax [jPitch] = 0.0;
            }
            if (t.RcsYawNonlinear) {
                inp.UMin [jYaw] = 0.0;
                inp.UMax [jYaw] = 0.0;
            }
            if (t.RcsPitchNonlinear || t.RcsYawNonlinear)
                t.Reasons |= AttitudeTranslation.ReasonRcsShared;
            bool lawWritesRoll = e.Mode == ModeArmed && (e.AxesMask & AttitudeWrite.ArmRoll) != 0 &&
                (e.WriteMask & AttitudeWrite.ArmRoll) != 0;
            if (!lawWritesRoll && t.RollHeld > AttitudeTranslation.RollActiveThreshold) {
                for (int j = 0; j < n; j++)
                    if (j < nGimbalColumns || j >= nGimbalColumns + 3)
                        inp.B [1 * n + j] = 0.0;
                t.RollRowsDropped = true;
            }
        }

        /// <summary>
        /// The common deflection of this tick: the lateral acceleration the nose does not
        /// give, as a body tilt, bounded by FracGimbal of every gimbal's range and by what
        /// FracDiff of the throttle margins can cancel, converted into each gimbal's axes.
        /// </summary>
        static void ComputeCommon (Entry e, Vessel vessel, Transform reference, Vector3 com,
            AttitudeInput inp, int n, double thrustAccel, double massKg, double range,
            double kxx, double kxz, double kzx, double kzz, double txx, double txz,
            double tzx, double tzz)
        {
            var t = e.T;
            var p = t.Params;
            double ax, az;
            if (!TranslationGap (e, vessel, reference, com, thrustAccel, massKg, range, out ax,
                    out az))
                return;
            double phiX, phiZ;
            t.TiltMatrix [0] = kxx;
            t.TiltMatrix [1] = kxz;
            t.TiltMatrix [2] = kzx;
            t.TiltMatrix [3] = kzz;
            if (!AttitudeTranslation.SolveTilt (t.TiltMatrix, ax * massKg, az * massKg,
                    out phiX, out phiZ)) {
                t.Reasons |= AttitudeTranslation.ReasonNoTranslationGeometry;
                return;
            }
            // Bound 1: FracGimbal of every usable gimbal's directional range.
            double worst = 0.0;
            for (int g = 0; g < e.Gimbals.Count; g++) {
                if (!t.GimbalUsable [g])
                    continue;
                int jx = 2 * g, jy = 2 * g + 1;
                double cx = phiX * t.AxisX [3 * g] + phiZ * t.AxisX [3 * g + 2];
                double cy = phiX * t.AxisY [3 * g] + phiZ * t.AxisY [3 * g + 2];
                worst = Math.Max (worst, AttitudeTranslation.GimbalFraction (cx, cy,
                    -inp.UMin [jx], inp.UMax [jx], -inp.UMin [jy], inp.UMax [jy]));
            }
            double scaleGimbal = worst > p.FracGimbal ? p.FracGimbal / worst : 1.0;
            // Bound 2: the torque of this deflection must stay cancellable by FracDiff of the
            // throttle margins.
            double mx = txx * phiX + txz * phiZ;
            double mz = tzx * phiX + tzz * phiZ;
            double scaleDiff = 1.0;
            double dp, dy;
            if (mx != 0.0 || mz != 0.0) {
                if (AttitudeTranslation.CancelTorque (t.ColumnP, t.ColumnY, mx, mz, out dp, out dy))
                    scaleDiff = AttitudeTranslation.DiffCapacityScale (t.Count, t.MotifP,
                        t.MotifY, t.Margin, dp, dy, p.FracDiff);
                else
                    scaleDiff = 0.0;
            }
            double scale = 1.0;
            if (scaleGimbal < scale) {
                scale = scaleGimbal;
                t.Reasons |= AttitudeTranslation.ReasonLimitedByGimbal;
            }
            if (scaleDiff < scale) {
                scale = scaleDiff;
                t.Reasons |= AttitudeTranslation.ReasonLimitedByDiff;
            }
            if (!(scale >= 0.0) || double.IsInfinity (scale))
                scale = 0.0;
            t.LimitScale = scale;
            phiX *= scale;
            phiZ *= scale;
            t.PhiX = phiX;
            t.PhiZ = phiZ;
            for (int g = 0; g < e.Gimbals.Count; g++) {
                if (!t.GimbalUsable [g])
                    continue;
                t.Common [2 * g] = phiX * t.AxisX [3 * g] + phiZ * t.AxisX [3 * g + 2];
                t.Common [2 * g + 1] = phiX * t.AxisY [3 * g] + phiZ * t.AxisY [3 * g + 2];
            }
        }

        /// <summary>
        /// The lateral acceleration the nose does not give (WantX, WantZ: body x and z, m/s^2),
        /// read from the request, the local vertical and the thrust. False (with its reason)
        /// when the geometry is missing or the nose is too far from the vertical. Shared by
        /// ComputeCommon (modes 3) and ComputeCommonJoint (mode 7), the same arithmetic.
        /// </summary>
        static bool TranslationGap (Entry e, Vessel vessel, Transform reference, Vector3 com,
            double thrustAccel, double massKg, double range, out double ax, out double az)
        {
            var t = e.T;
            var p = t.Params;
            ax = 0.0;
            az = 0.0;
            if (!(massKg > 0.0) || !(thrustAccel > 0.0) || !(range > 0.0) ||
                    vessel.mainBody == null) {
                t.Reasons |= AttitudeTranslation.ReasonNoTranslationGeometry;
                return false;
            }
            try {
                Vector3d body = vessel.mainBody.position;
                Vector3 upWorld = new Vector3 ((float)(com.x - body.x), (float)(com.y - body.y),
                    (float)(com.z - body.z));
                Vector3 upBody = reference.InverseTransformDirection (AttitudeGeometry.Unit (upWorld));
                // (option 2048): the ring's lateral acceleration of this step when it serves one, else the
                // request's, as before.
                var aFrame = t.Frame;
                double rAx = t.Ax, rAy = t.Ay, rAz = t.Az;
                bool ringServed = RingLateral (e, ref aFrame, ref rAx, ref rAy, ref rAz);
                double norm = Math.Sqrt (rAx * rAx + rAy * rAy + rAz * rAz);
                // (bit 64): the request's vector is a nose, in units of this step's thrust acceleration.
                double scale = AttitudeTranslation.DemandScale (t.Mode, ringServed, thrustAccel);
                Vector3 demandBody = new Vector3 (0f, 0f, 0f);
                if (norm > 0.0) {
                    Vector3d dWorld = aFrame.DirectionToWorldSpace (
                        new Vector3d (rAx / norm, rAy / norm, rAz / norm));
                    Vector3 unitWorld = AttitudeGeometry.Unit (new Vector3 ((float)dWorld.x,
                        (float)dWorld.y, (float)dWorld.z));
                    demandBody = reference.InverseTransformDirection (
                        AttitudeGeometry.Scale (unitWorld, (float)(norm * scale)));
                }
                t.UpBody [0] = upBody.x;
                t.UpBody [1] = upBody.y;
                t.UpBody [2] = upBody.z;
                t.DemandBody [0] = demandBody.x;
                t.DemandBody [1] = demandBody.y;
                t.DemandBody [2] = demandBody.z;
            } catch {
                t.Reasons |= AttitudeTranslation.ReasonNoTranslationGeometry;
                return false;
            }
            double det;
            if (!AttitudeTranslation.LateralFromGap (t.DemandBody, t.UpBody, thrustAccel,
                    p.MinProjectionDet, t.Gap, out ax, out az, out det)) {
                t.Reasons |= AttitudeTranslation.ReasonTiltTooLarge;
                return false;
            }
            t.WantX = ax;
            t.WantZ = az;
            return true;
        }

        // Bit 16 scratch (Unity main thread only).
        static readonly double[] fullFPos = new double[6], fullFNeg = new double[6];
        static readonly double[] fullTPos = new double[6], fullTNeg = new double[6];

        /// <summary>
        /// Honest translation, bit 16 (RCS headroom): the RCS translation columns of every module
        /// with each nozzle's share bounded by what the step's ROTATION leaves it
        /// (AttitudeGeometry.AddRcsTranslationColumnsHeadroom: ctrlState pitch/roll/yaw as found,
        /// rotation fractions held RcsHoldSeconds), then each channel kept at its WEAKER sign
        /// (AttitudeTranslation.WeakerSign). Also the capacity without the headroom (the return's
        /// diagnostic) and the largest held fraction. Returns false when a module's columns are
        /// approximate (precision mode, fullThrust), as the bit-4 loop.
        /// </summary>
        static bool PrepareRcsHeadroom (Entry e, Transform reference, Vector3 com, bool precision)
        {
            var t = e.T;
            var p = t.Params;
            bool linear = true;
            double drop = p.RcsHoldSeconds > 0.0 && t.StepDt > 0.0 ? t.StepDt / p.RcsHoldSeconds : 1.0;
            for (int k = 0; k < 6; k++)
                fullFPos [k] = fullFNeg [k] = fullTPos [k] = fullTNeg [k] = 0.0;
            double heldMax = 0.0;
            for (int i = 0; i < e.Rcs.Count; i++) {
                var rcs = e.Rcs [i];
                if (rcs == null)
                    continue;
                AttitudeGeometry.AddRcsTranslationColumns (rcs, com, reference, precision, fullFPos,
                    fullFNeg, fullTPos, fullTNeg);
                double[] hold;
                t.RcsHold.TryGetValue (rcs, out hold);
                if (!AttitudeGeometry.AddRcsTranslationColumnsHeadroom (rcs, com, reference, precision,
                        t.Served, ref hold, drop, p.FracRcs, t.RcsFPos, t.RcsFNeg, t.RcsTPos, t.RcsTNeg))
                    linear = false;
                if (hold != null) {
                    t.RcsHold [rcs] = hold;
                    for (int k = 0; k < hold.Length; k++)
                        if (hold [k] > heldMax)
                            heldMax = hold [k];
                }
            }
            t.RcsCapacityFull = Math.Min (Math.Min (Math.Abs (fullFPos [0]), Math.Abs (fullFNeg [0])),
                Math.Min (Math.Abs (fullFPos [5]), Math.Abs (fullFNeg [5])));
            double sx, sy;
            AttitudeTranslation.WeakerSign (t.RcsFPos, t.RcsFNeg, t.RcsTPos, t.RcsTNeg, out sx, out sy);
            t.RcsShareX = sx;
            t.RcsShareY = sy;
            t.RcsHeldMax = heldMax;
            double roll = Math.Abs (t.Served [1]);
            double rollDecayed = t.RollHeld - drop;
            t.RollHeld = AttitudeTranslation.Finite (roll) && roll > rollDecayed ? roll
                : (AttitudeTranslation.Finite (rollDecayed) ? rollDecayed : 0.0);

            // The law's own RCS pitch / yaw at the served rotation: ModuleRCS's combined rule.
            int modules = 0, largest = 0;
            if (t.NzCounts.Length < e.Rcs.Count) {
                int m = e.Rcs.Count;
                Array.Resize (ref t.NzCounts, m);
                Array.Resize (ref t.NzLever, m);
                Array.Resize (ref t.NzDir, m);
                Array.Resize (ref t.NzPower, m);
                Array.Resize (ref t.NzEnable, 3 * m);
            }
            for (int i = 0; i < e.Rcs.Count; i++) {
                var rcs = e.Rcs [i];
                int count;
                bool ep, er, ey;
                if (rcs == null || !AttitudeGeometry.RcsRotationNozzles (rcs, com, reference, ref t.NzLever [modules],
                        ref t.NzDir [modules], ref t.NzPower [modules], out count, out ep, out er, out ey))
                    continue;
                t.NzCounts [modules] = count;
                t.NzEnable [3 * modules] = ep ? 1.0 : 0.0;
                t.NzEnable [3 * modules + 1] = er ? 1.0 : 0.0;
                t.NzEnable [3 * modules + 2] = ey ? 1.0 : 0.0;
                if (count > largest)
                    largest = count;
                modules++;
            }
            t.NzModules = modules;
            if (t.NzRho.Length < largest)
                t.NzRho = new double[largest];
            t.RcsPitchNonlinear = modules > 0 && AttitudeTranslation.RcsRotationNonlinear (modules, t.NzCounts,
                t.NzLever, t.NzDir, t.NzPower, t.NzEnable, t.Served [0], t.Served [1], t.Served [2], 0, t.NzRho,
                t.NzScratch);
            t.RcsYawNonlinear = modules > 0 && AttitudeTranslation.RcsRotationNonlinear (modules, t.NzCounts,
                t.NzLever, t.NzDir, t.NzPower, t.NzEnable, t.Served [0], t.Served [1], t.Served [2], 2, t.NzRho,
                t.NzScratch);
            return linear;
        }

        /// <summary>
        /// Computed levers (bit 4): fills the joint allocation of this step -- the RCS
        /// translation columns of every RCS module (AttitudeGeometry.AddRcsTranslationColumns,
        /// the mean of the + and - columns as for the rotation columns), the tilt's force and
        /// torque (K, Kt of ApplyTranslationColumns, included), the motif columns, the
        /// bounds (FracGimbal x the smallest range, FracRcs, FracDiff x the symmetric half
        /// width) and every usable gimbal's axes and directional ranges -- and prepares it.
        /// </summary>
        static bool PrepareJoint (Entry e, Transform reference, Vector3 com, AttitudeInput inp,
            double massKg, double range, double kxx, double kxz, double kzx, double kzz,
            double txx, double txz, double tyx, double tyz, double tzx, double tzz)
        {
            var t = e.T;
            var p = t.Params;
            var j = t.Joint;
            j.Clear ();
            for (int k = 0; k < 6; k++) {
                t.RcsFPos [k] = 0.0;
                t.RcsFNeg [k] = 0.0;
                t.RcsTPos [k] = 0.0;
                t.RcsTNeg [k] = 0.0;
            }
            bool precision = FlightInputHandler.fetch != null && FlightInputHandler.fetch.precisionMode;
            bool linear = true;
            if (!t.Headroom) {
                for (int i = 0; i < e.Rcs.Count; i++) {
                    var rcs = e.Rcs [i];
                    if (rcs != null && !AttitudeGeometry.AddRcsTranslationColumns (rcs, com, reference,
                            precision, t.RcsFPos, t.RcsFNeg, t.RcsTPos, t.RcsTNeg))
                        linear = false;
                }
            } else {
                linear = PrepareRcsHeadroom (e, reference, com, precision);
            }
            // Capacity: the along-axis force of X = +1, X = -1, Y = +1, Y = -1 (N), the smallest.
            t.RcsCapacity = Math.Min (Math.Min (Math.Abs (t.RcsFPos [0]), Math.Abs (t.RcsFNeg [0])),
                Math.Min (Math.Abs (t.RcsFPos [5]), Math.Abs (t.RcsFNeg [5])));
            bool rcsPresent = false;
            for (int k = 0; k < 6; k++)
                rcsPresent |= t.RcsFPos [k] != 0.0 || t.RcsFNeg [k] != 0.0 ||
                    t.RcsTPos [k] != 0.0 || t.RcsTNeg [k] != 0.0;
            if (rcsPresent && !linear)
                t.Reasons |= AttitudeTranslation.ReasonRcsModelApprox;
            j.Mass = massKg;
            j.K [0] = kxx;
            j.K [1] = kxz;
            j.K [2] = kzx;
            j.K [3] = kzz;
            j.Kt [0] = txx;
            j.Kt [1] = txz;
            j.Kt [2] = tyx;
            j.Kt [3] = tyz;
            j.Kt [4] = tzx;
            j.Kt [5] = tzz;
            // RCS: column X at [0..2], Y at [3..5] of the + and - arrays; their mean.
            j.Rf [0] = 0.5 * (t.RcsFPos [0] + t.RcsFNeg [0]);
            j.Rf [1] = 0.5 * (t.RcsFPos [3] + t.RcsFNeg [3]);
            j.Rf [2] = 0.5 * (t.RcsFPos [2] + t.RcsFNeg [2]);
            j.Rf [3] = 0.5 * (t.RcsFPos [5] + t.RcsFNeg [5]);
            for (int r = 0; r < 3; r++) {
                j.Rt [2 * r] = 0.5 * (t.RcsTPos [r] + t.RcsTNeg [r]);
                j.Rt [2 * r + 1] = 0.5 * (t.RcsTPos [3 + r] + t.RcsTNeg [3 + r]);
                j.Bd [2 * r] = t.ColumnP [r];
                j.Bd [2 * r + 1] = t.ColumnY [r];
            }
            j.PhiMax = p.FracGimbal * range;
            j.RcsMax = p.FracRcs;
            j.DiffMax = p.FracDiff * t.HalfSymmetric;
            j.DiffWeight = 1.0 / p.DiffPriority;
            j.FracGimbal = p.FracGimbal;
            int gimbals = e.Gimbals.Count;
            j.Resize (gimbals);
            for (int g = 0; g < gimbals; g++) {
                int jx = 2 * g, jy = 2 * g + 1;
                j.GimbalUsable [g] = t.GimbalUsable [g];
                j.GimbalAxes [4 * g] = t.AxisX [3 * g];
                j.GimbalAxes [4 * g + 1] = t.AxisX [3 * g + 2];
                j.GimbalAxes [4 * g + 2] = t.AxisY [3 * g];
                j.GimbalAxes [4 * g + 3] = t.AxisY [3 * g + 2];
                j.GimbalRanges [4 * g] = -inp.UMin [jx];
                j.GimbalRanges [4 * g + 1] = inp.UMax [jx];
                j.GimbalRanges [4 * g + 2] = -inp.UMin [jy];
                j.GimbalRanges [4 * g + 3] = inp.UMax [jy];
            }
            return j.Prepare ();
        }

        /// <summary>
        /// Computed levers (bit 4), mode 7: the common tilt AND the RCS translation of this tick,
        /// allocated jointly with the differential (JointTranslation: the lateral force the nose
        /// does not give, zero torque, then the worst gimbal fraction). The differential part of
        /// the solution only sized the others: the feed-forward recomputes it from the REALIZED
        /// common deflection and the RCS actually written. Not converged: nothing this step.
        /// </summary>
        static void ComputeCommonJoint (Entry e, Vessel vessel, Transform reference, Vector3 com,
            double thrustAccel, double massKg, double range)
        {
            var t = e.T;
            double ax, az;
            if (!TranslationGap (e, vessel, reference, com, thrustAccel, massKg, range, out ax,
                    out az))
                return;
            var j = t.Joint;
            double fx = ax * massKg, fz = az * massKg;
            if (!j.Solve (fx, fz) || !j.Converged) {
                t.Reasons |= AttitudeTranslation.ReasonNoTranslationGeometry;
                return;
            }
            double want = Math.Sqrt (fx * fx + fz * fz);
            double missX = j.Force [0] - fx, missZ = j.Force [1] - fz;
            if (Math.Sqrt (missX * missX + missZ * missZ) > JointTranslation.TargetTolerance * want) {
                if (j.AtPhiBound || j.Scale < 1.0)
                    t.Reasons |= AttitudeTranslation.ReasonLimitedByGimbal;
                if (j.AtDiffBound)
                    t.Reasons |= AttitudeTranslation.ReasonLimitedByDiff;
                if (j.AtRcsBound)
                    t.Reasons |= AttitudeTranslation.ReasonLimitedByRcs;
            }
            t.LimitScale = j.Scale;
            double phiX = j.X [0], phiZ = j.X [1];
            t.PhiX = phiX;
            t.PhiZ = phiZ;
            t.RcsCmdX = j.X [2];
            t.RcsCmdY = j.X [3];
            for (int g = 0; g < e.Gimbals.Count; g++) {
                if (!t.GimbalUsable [g])
                    continue;
                t.Common [2 * g] = phiX * t.AxisX [3 * g] + phiZ * t.AxisX [3 * g + 2];
                t.Common [2 * g + 1] = phiX * t.AxisY [3 * g] + phiZ * t.AxisY [3 * g + 2];
            }
        }

        /// <summary>
        /// The pitch/yaw channel wrote this step: the differential command (feed-forward +
        /// the allocation's attitude part), the per-engine offsets the fly-by-wire callback
        /// will write, and the realized common and feed-forward become the previous ones.
        /// </summary>
        static void CommitTranslation (Entry e, AttitudeInput inp, AttitudeOutput o,
            int nGimbalColumns)
        {
            var t = e.T;
            int jp = nGimbalColumns + 3, jy = nGimbalColumns + 4;
            double dP = t.DffP + inp.U0 [jp] + o.DeltaU [jp];
            double dY = t.DffY + inp.U0 [jy] + o.DeltaU [jy];
            t.DCmdP = dP;
            t.DCmdY = dY;
            AttitudeTranslation.ThrottleDeltas (t.Count, t.MotifP, t.MotifY, dP, dY, t.Delta);
            t.WriteThrottle = true;
            t.WriteThrottleTick = ownTick;
            for (int j = 0; j < t.CommonRealized.Length; j++)
                t.CommonRealized [j] = t.CommonRealizedNext [j];
            if (t.Levers)
                t.CommonComputed = true;
            // Bit 32 reads it at the next step (the realized deflection then holds this commit).
            t.CommitTick = ownTick;
            t.DffPrevP = t.DffP;
            t.DffPrevY = t.DffY;
            if (t.WindDown)
                t.WindDownSteps++;
            // Computed levers, mode 7 with a live request (t.Translate) on a vessel with an RCS
            // translation lever: ctrlState.X / .Y are written by the fly-by-wire callback.
            if (t.Levers && t.Translate && t.Joint.Prepared && (t.Joint.Rf [0] != 0.0 ||
                    t.Joint.Rf [1] != 0.0 || t.Joint.Rf [2] != 0.0 || t.Joint.Rf [3] != 0.0)) {
                t.WriteRcs = true;
                t.WriteRcsTick = ownTick;
            }
        }

        /// <summary>
        /// Fly-by-wire (computed levers): ctrlState.X / .Y = this step's RCS translation, only
        /// when it was decided at this step's Earlyish (bit 4, live request, pitch/yaw written)
        /// and the pitch/yaw channel wrote in this same callback. Otherwise nothing is written
        /// (X/Y stay the pilot's or kRPC's); and if the callback wrote X/Y at its previous call,
        /// ReleaseRcs gives them back.
        /// </summary>
        static void WriteRcsTranslation (Entry e, FlightCtrlState state, bool pitchYawWrote)
        {
            var t = e.T;
            bool write = t.WriteRcs && t.WriteRcsTick == ownTick && pitchYawWrote &&
                e.Mode == ModeArmed && !e.Dropped;
            t.WriteRcs = false;
            double x = Clamp1 (t.RcsWriteX), y = Clamp1 (t.RcsWriteY);
            if (write && !double.IsNaN (x) && !double.IsNaN (y)) {
                float fx = (float)x, fy = (float)y;
                state.X = fx;
                state.Y = fy;
                t.RcsWritten = true;
                t.RcsWrittenX = fx;
                t.RcsWrittenY = fy;
                t.RcsWrites++;
                return;
            }
            ReleaseRcs (t, state);
        }

        /// <summary>
        /// The step after our last X/Y write: the active vessel's ctrlState was reset from the
        /// pilot at the start of the step (FlightInputHandler), so nothing of ours is left; a
        /// ctrlState nobody refreshes (a non-active vessel) would keep our last values,
        /// so X or Y still holding EXACTLY what we wrote is set to 0, once. Also at unhooking.
        /// </summary>
        static void ReleaseRcs (TranslationEntry t, FlightCtrlState state)
        {
            if (!t.RcsWritten)
                return;
            t.RcsWritten = false;
            if (state == null)
                return;
            if (state.X == t.RcsWrittenX)
                state.X = 0f;
            if (state.Y == t.RcsWrittenY)
                state.Y = 0f;
        }

        /// <summary>
        /// Fly-by-wire (after the kRPC AutoPilot, which served this step's main throttle):
        /// throttle_i = main + kappa delta_i, kappa scaling the offsets so that every engine
        /// stays within [0, 1] around THIS main throttle (a cut main throttle cuts them all).
        /// Nothing may escape.
        /// </summary>
        static void WriteDiffThrottles (Entry e, FlightCtrlState state)
        {
            var t = e.T;
            if (!t.WriteThrottle || t.WriteThrottleTick != ownTick || e.Mode != ModeArmed ||
                    e.Dropped)
                return;
            t.WriteThrottle = false;
            double main = state.mainThrottle;
            double kappa = AttitudeTranslation.WriteScale (t.Count, t.Delta, main, 0.0, 1.0);
            t.FbwThrottleTick = ownTick;
            t.FbwMainThrottle = main;
            t.FbwKappa = kappa;
            for (int i = 0; i < t.Count && i < t.Engines.Count; i++) {
                double u = main + kappa * t.Delta [i];
                if (u > 1.0)
                    u = 1.0;
                if (!(u > 0.0))
                    u = 0.0;
                float pct = (float)(100.0 * u);
                var engine = t.Engines [i];
                if (Actuation.CommandThrottleForAttitude (e.AuthorityToken, engine, pct)) {
                    t.Leased.Add (engine);
                    t.WrittenPct [i] = pct;
                } else {
                    t.WrittenPct [i] = double.NaN;
                }
            }
            t.ThrottleWrites++;
        }

        // --------------------------------------------------------------- the ring

        static void WriteTranslationFrame (Entry e, int n, int nGimbalColumns, bool wrote)
        {
            var t = e.T;
            // One frame per tick in which PlanTranslation went past its born-closed fast path
            // (a request received since the arming, or the layer still engaged).
            if (t.LastTick != ownTick)
                return;
            int gimbals = e.Gimbals.Count;
            int engines = t.Count;
            // Core v2: the ring's next buffer, zeroed like the new array it replaces.
            int frameLength = TranslationHeaderStride + gimbals * TranslationGimbalRowStride +
                engines * TranslationEngineRowStride + TranslationClockStride;
            var f = t.History.Reserve (frameLength);
            double ut = double.IsNaN (t.LastUt) ? Planetarium.GetUniversalTime () : t.LastUt;
            int h = 0;
            f [h++] = TranslationProtocolVersion;             // 0
            f [h++] = TranslationSchemaVersion;               // 1
            f [h++] = ownTick;                                // 2
            f [h++] = ut;                                     // 3
            f [h++] = e.PersistentId;                         // 4
            f [h++] = t.State;                                // 5
            f [h++] = t.Reasons;                              // 6
            f [h++] = t.Mode;                                 // 7
            f [h++] = t.Sequence;                             // 8
            f [h++] = t.HaveRequest ? ut - t.UtStamp : double.NaN;        // 9
            f [h++] = t.HaveRequest ? t.UtValidUntil - ut : double.NaN;   // 10
            f [h++] = t.ThrustN;                              // 11
            f [h++] = t.MassKg;                               // 12
            f [h++] = t.MainThrottle;                         // 13
            f [h++] = t.DemandBody [0];                       // 14-16
            f [h++] = t.DemandBody [1];
            f [h++] = t.DemandBody [2];
            f [h++] = t.UpBody [0];                           // 17-19
            f [h++] = t.UpBody [1];
            f [h++] = t.UpBody [2];
            f [h++] = t.WantX;                                // 20-21
            f [h++] = t.WantZ;
            f [h++] = t.CmdX;                                 // 22-23
            f [h++] = t.CmdZ;
            f [h++] = t.PhiX;                                 // 24-25
            f [h++] = t.PhiZ;
            f [h++] = t.LimitScale;                           // 26
            f [h++] = t.LateralAuthority;                     // 27
            f [h++] = t.DiffAuthority;                        // 28
            f [h++] = t.FullCommonTorque;                     // 29
            f [h++] = t.FractionCommanded;                    // 30
            f [h++] = t.FractionRealized;                     // 31
            f [h++] = t.FfTorque [0];                         // 32-34
            f [h++] = t.FfTorque [1];
            f [h++] = t.FfTorque [2];
            f [h++] = t.DffP;                                 // 35-36
            f [h++] = t.DffY;
            f [h++] = t.DRealP;                               // 37-38
            f [h++] = t.DRealY;
            f [h++] = t.HalfP;                                // 39-40
            f [h++] = t.HalfY;
            f [h++] = wrote ? t.DCmdP : double.NaN;           // 41-42
            f [h++] = wrote ? t.DCmdY : double.NaN;
            f [h++] = t.Share;                                // 43
            // Fly-by-wire record of the PREVIOUS step (the callback runs after Earlyish).
            f [h++] = t.FbwThrottleTick >= 0 ? t.FbwThrottleTick : double.NaN;   // 44
            f [h++] = t.FbwMainThrottle;                      // 45
            f [h++] = t.FbwKappa;                             // 46
            f [h++] = t.Leased.Count;                         // 47
            f [h++] = t.WindDown ? ut - t.WindDownStart : double.NaN;   // 48
            f [h++] = t.RealX;                                // 49-50
            f [h++] = t.RealZ;
            f [h++] = t.RangeDeg;                             // 51
            f [h++] = t.HalfSymmetric;                        // 52
            f [h++] = gimbals;                                // 53
            f [h++] = engines;                                // 54
            f [h++] = t.ThrottleWrites;                       // 55
            int r = TranslationHeaderStride;
            for (int g = 0; g < gimbals; g++) {
                var gr = e.Gimbals [g];
                int jx = 2 * g, jy = 2 * g + 1;
                bool sized = jy < t.Common.Length;
                f [r++] = gr.Part != null ? gr.Part.flightID : 0.0;
                f [r++] = gr.Ordinal;
                f [r++] = sized ? t.Common [jx] : 0.0;
                f [r++] = sized ? t.Common [jy] : 0.0;
                f [r++] = sized ? t.CommonRealizedNext [jx] : 0.0;
                f [r++] = sized ? t.CommonRealizedNext [jy] : 0.0;
            }
            for (int i = 0; i < engines; i++) {
                f [r++] = t.FlightIds [i];
                f [r++] = t.Slope [i];
                f [r++] = t.MotifP [i];
                f [r++] = t.MotifY [i];
                f [r++] = t.LeverX [i];
                f [r++] = t.LeverZ [i];
                f [r++] = t.TauReal [i];
                f [r++] = wrote ? t.Delta [i] : double.NaN;
                // What the fly-by-wire callback wrote in the PREVIOUS step (same row order
                // while the engine set does not change), then cleared.
                f [r++] = t.WrittenPct [i];
                t.WrittenPct [i] = double.NaN;
                f [r++] = t.Engines [i] != null && Actuation.ThrottleIsLeased (t.Engines [i]) ? 1.0 : 0.0;
            }
            // Schema 2 (refactor R3): the clock section, after every row.
            f [r] = GameClock.StepTick;
            t.History.Commit (frameLength);
        }
    }
}
