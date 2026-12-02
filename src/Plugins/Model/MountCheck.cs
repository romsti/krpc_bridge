using System;

namespace KRPC.Bridge.Model
{
    /// <summary>
    /// conn.control.mount_check_v1, the PURE part (System only, compiled into build/tests as
    /// SurfaceModel.cs is). Read-only: for each stock control surface of a loaded vessel, the sign of
    /// command -> deflection -> torque for an AXIAL flow nose first and engines first, from the geometry and
    /// KSP's own code, without moving anything.
    ///
    /// Why both flows. KSP's command law (ModuleControlSurface.FixedCtrlSurfaceUpdate, KSP 1.12.5
    /// Assembly-CSharp sha256 d9e42483..., decompiled through ksp_knowledge, decompile_member) is geometry
    /// only: its `vel` argument is never read; the deflection per unit of ctrlState comes from the hinge, the
    /// reference transform, the CoM's side of the surface and ignorePitch/Yaw/Roll (SurfaceModel.Target,
    /// TargetGradient). The force (ModuleLiftingSurface.GetLiftVector) follows the flow: -lv x Q x sign(nVel.lv)
    /// x liftCurve(|nVel.lv|). Near the vessel's axis the column dM/d(deflection) is odd in the axial flow:
    /// reversing nVel reverses the lift increment of a deflection, so the torque per command changes sign
    /// between nose first and engines first while the gain does not (gain +0.74 kept while the roll
    /// column went from -216 to +406 kN.m/rad). The bridge has the geometry: it computes both flows instead of
    /// inferring the descent from the boot's flow.
    ///
    /// Per surface and per flow: the column at zero deflection by the replica's own central differences
    /// (SurfaceModel.Column, the moving part turned), at a dynamic pressure of ONE pascal (the module's forces
    /// are linear in Qlift and Qdrag: any other pressure scales every number, no sign) and the requested Mach;
    /// the torque per unit of command on each ctrlState axis's own body axis (column[a] x gain[a], gain the
    /// linear coefficient of the command law at zero command); its SENSE against the stock convention (a
    /// positive command gives a negative body torque: SurfaceModel.StockCommandSign): +1 with the command, -1
    /// against it, 0 below the replica's precision (IdentityTolerance of the largest of the three).
    /// </summary>
    internal static class MountCheck
    {
        internal const int Protocol = 1;
        internal const int Schema = 1;
        internal const int HeaderStride = 12;
        internal const int RowStride = 38;

        /// <summary>The dynamic pressure of the published columns (Pa): per pascal.</summary>
        internal const double ReferencePressurePa = 1.0;

        // Flows (row blocks): nose first (v.nose &gt; 0, the ascent), engines first (the descent of a booster).
        internal const double SenseNoseFirst = 1.0;
        internal const double SenseEnginesFirst = -1.0;

        /// <summary>
        /// An axial flow: nVel = `sense` x the unit nose (world), Qlift = Qdrag = ReferencePressurePa, `mach`.
        /// Everything else of `f` (the module's constants, the geometry) is left as filled. False (f unchanged)
        /// when the nose has no finite positive norm.
        /// </summary>
        internal static bool SetAxialFlow (SurfaceFlow f, double[] nose, double sense, double mach)
        {
            double n = SurfaceModel.Norm (nose [0], nose [1], nose [2]);
            if (!(n > 0.0) || double.IsInfinity (n))
                return false;
            for (int a = 0; a < 3; a++)
                f.NVel [a] = sense * nose [a] / n;
            f.QLift = ReferencePressurePa;
            f.QDrag = ReferencePressurePa;
            f.Mach = mach;
            return true;
        }

        /// <summary>
        /// The linear gain of the command law (deg per unit of ctrlState pitch, roll, yaw) at zero command,
        /// deflectionDirection taken as 1: the command term goes as its square (FixedCtrlSurfaceUpdate
        /// multiplies by it before and after the clamp), so its sign never inverts the response, and the
        /// neutralizer of option 1 (0 for one physics step) does not hide the geometry. Pure.
        /// </summary>
        internal static void LinearGain (SurfaceCommand c, double[] gain)
        {
            double direction = c.Direction;
            c.Direction = 1.0;
            SurfaceModel.TargetGradient (c, 0.0, 0.0, 0.0, gain);
            c.Direction = direction;
        }

        /// <summary>
        /// Torque per unit of command on each ctrlState axis's own body axis (column[a] x gain[a]) into
        /// `torque`, and its sense against `reference` (the sign a positive command gives there; 0 or NaN: the
        /// stock convention) into `sense`: +1 with the command, -1 against, 0 within IdentityTolerance of the
        /// largest |torque| (or no torque at all). Returns the mask of the axes against (bit 0 pitch, 1 roll,
        /// 2 yaw). Pure.
        /// </summary>
        internal static int Sense (double[] column, double[] gain, double reference, double[] torque, double[] sense)
        {
            double max = 0.0;
            for (int a = 0; a < 3; a++) {
                torque [a] = column [a] * gain [a];
                double t = Math.Abs (torque [a]);
                if (double.IsNaN (t))
                    max = double.NaN;
                else if (t > max)
                    max = t;
            }
            double s = reference > 0.0 ? 1.0 : (reference < 0.0 ? -1.0 : SurfaceModel.StockCommandSign);
            int against = 0;
            for (int a = 0; a < 3; a++) {
                if (!(max > 0.0) || double.IsInfinity (max) || !(Math.Abs (torque [a]) > SurfaceModel.IdentityTolerance * max)) {
                    sense [a] = double.IsNaN (max) ? double.NaN : 0.0;
                    continue;
                }
                sense [a] = torque [a] * s > 0.0 ? 1.0 : -1.0;
                if (sense [a] < 0.0)
                    against |= 1 << a;
            }
            return against;
        }

        /// <summary>The axes (bit 0 pitch, 1 roll, 2 yaw) whose sense is +1 in one flow and -1 in the other.</summary>
        internal static int Flips (double[] senseNose, double[] senseEngines)
        {
            int axes = 0;
            for (int a = 0; a < 3; a++)
                if (senseNose [a] * senseEngines [a] < 0.0)
                    axes |= 1 << a;
            return axes;
        }
    }
}
