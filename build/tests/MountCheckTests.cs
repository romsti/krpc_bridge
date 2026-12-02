// the mount check of the control surfaces. The pure part of mount_check_v1
// (MountCheck.cs: the axial flow, the linear gain of the command law, the sense against the stock
// command sign, the flips between the two flows) and the guard of attitude_surfaces_v1 mode flag 64
// (SurfaceModel.OpposedAxes, its sanction bits, its mode rule).
//
// A recorded flight (a heavy booster, grid fins mounted for the other flow): the roll gain of
// the replica +0.74 rad per unit while the roll column went from -216 to +406 kN.m/rad. KSP's command law
// is geometry only (FixedCtrlSurfaceUpdate never reads its velocity argument); the column follows the
// flow. Writes nothing into the golden vectors.

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class MountCheckTests
    {
        static int checks;
        static int failures;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (mount check): " + what);
            }
        }

        internal static int Run (out int checkCount)
        {
            Bits ();
            Strides ();
            Gain ();
            Sense ();
            Opposed ();
            Flows ();
            checkCount = checks;
            return failures;
        }

        /// <summary>A lifting surface with a linear lift curve and a constant drag (any function would do).</summary>
        sealed class Curves : ISurfaceCurves
        {
            public double Lift (double x) { return 1.8 * x; }
            public double LiftMach (double m) { return 1.0 - 0.1 * m; }
            public double Drag (double x) { return 0.05 + 0.3 * x * x; }
            public double DragMach (double m) { return 1.0; }
        }

        // ------------------------------------------------------------------ the bits and the mode rule

        static void Bits ()
        {
            Check (SurfaceModel.ModeFlagOpposed == 64 && (SurfaceModel.ModeFlags & 64) == 64, "flag 64 among the mode flags");
            Check ((SurfaceModel.ModeFlagOpposed & (SurfaceModel.ModeMask | SurfaceModel.ModeFlagNewtonMetres |
                SurfaceModel.ModeFlagKappa | SurfaceModel.ModeFlagKappaLeak | SurfaceModel.ModeFlagKappaInertia)) == 0,
                "flag 64 is a new bit");
            bool valid = true;
            foreach (int m in new[] { 65, 66, 69, 70, 73, 74, 77, 78, 89, 90, 105, 106, 126 })
                valid &= SurfaceModel.ValidMode (m);
            foreach (int m in new[] { 64, 67, 64 + 16 + 1, 64 + 32 + 2, 512, 513, 576 })
                valid &= !SurfaceModel.ValidMode (m);
            Check (valid, "64 valid with the model on and any valid flags, refused with mode 0, 16/32 without 8, 512 without 64");
            Check (SurfaceModel.ValidMode (1) && SurfaceModel.ValidMode (2) && SurfaceModel.ValidMode (14) &&
                SurfaceModel.ValidMode (62), "the modes without 64 are unchanged");
            int older = SurfaceModel.SanctionScaleX | SurfaceModel.SanctionScaleY | SurfaceModel.SanctionScaleZ |
                SurfaceModel.SanctionLag | SurfaceModel.SanctionIdentity | SurfaceModel.SanctionNotArmed |
                SurfaceModel.SanctionUnproven | SurfaceModel.SanctionKappaUnproven | SurfaceModel.SanctionKappaOut |
                SurfaceModel.SanctionNotOwned;
            Check (SurfaceModel.SanctionOpposed == 7 << 18 && SurfaceModel.SanctionOpposedShift == 18,
                "the opposed bits are 18-20 (262144, 524288, 1048576)");
            Check ((older & SurfaceModel.SanctionOpposed) == 0, "the opposed bits are new bits");
            Check ((SurfaceModel.SanctionPerSurface & SurfaceModel.SanctionOpposed) == SurfaceModel.SanctionOpposed,
                "opposed is a per-surface condition, never a family block");
            Check ((SurfaceModel.SanctionPerSurface & (SurfaceModel.SanctionLag | SurfaceModel.SanctionNotArmed |
                SurfaceModel.SanctionScaleX)) == 0, "the family blocks are unchanged");
            Check (SurfaceModel.StockCommandSign == -1.0, "the stock convention: a positive command, a negative torque");
        }

        static void Strides ()
        {
            // 15 identity and module fields, CoM below, 3 gains, 2 flows of 9, the flips.
            Check (MountCheck.RowStride == 15 + 1 + 3 + 2 * 9 + 1, "row stride 38");
            Check (MountCheck.HeaderStride == 12 && MountCheck.Protocol == 1 && MountCheck.Schema == 1, "header 12, protocol 1, schema 1");
            Check (MountCheck.ReferencePressurePa == 1.0, "columns per pascal");
        }

        // ------------------------------------------------------------------ the command law

        static SurfaceCommand Command (double pitch, double roll, double yaw, double direction)
        {
            return new SurfaceCommand {
                CPitch = pitch, KRoll = roll, CYaw = yaw, Range = 20.0, Authority = 100.0, Direction = direction,
                Speed = 30.0
            };
        }

        static void Gain ()
        {
            var g = new double[3];
            foreach (double d in new[] { 1.0, -1.0, 0.0 }) {
                var c = Command (0.6, 0.5, -0.8, d);
                MountCheck.LinearGain (c, g);
                Check (Math.Abs (g [0] - 12.0) < 1e-12 && Math.Abs (g [1] + 10.0) < 1e-12 && Math.Abs (g [2] + 16.0) < 1e-12,
                    "linear gain whatever deflectionDirection (" + d + "): its square, and 0 while held neutral");
                Check (c.Direction == d, "the command is left as it was (" + d + ")");
            }
            var flip = Command (0.6, 0.5, -0.8, 1.0);
            flip.Flip = true;
            MountCheck.LinearGain (flip, g);
            Check (Math.Abs (g [0] + 12.0) < 1e-12 && Math.Abs (g [1] + 10.0) < 1e-12 && Math.Abs (g [2] - 16.0) < 1e-12,
                "CoM below the surface: pitch and yaw change sign, roll does not");
            var ignored = Command (0.0, 0.0, 0.0, 1.0);
            MountCheck.LinearGain (ignored, g);
            Check (g [0] == 0.0 && g [1] == 0.0 && g [2] == 0.0, "ignorePitch/Roll/Yaw (coefficients 0): no gain");
        }

        // ------------------------------------------------------------------ the sense

        static void Sense ()
        {
            var t = new double[3];
            var s = new double[3];
            int a = MountCheck.Sense (new[] { -2.0, 3.0, 0.0 }, new[] { 1.0, 1.0, 1.0 }, -1.0, t, s);
            Check (s [0] == 1.0 && s [1] == -1.0 && s [2] == 0.0 && a == 2, "with, against, none (reference -1)");
            a = MountCheck.Sense (new[] { -2.0, 3.0, 0.0 }, new[] { 1.0, 1.0, 1.0 }, 1.0, t, s);
            Check (s [0] == -1.0 && s [1] == 1.0 && a == 1, "a positive reference turns the judgement");
            a = MountCheck.Sense (new[] { -2.0, 3.0, 0.0 }, new[] { 1.0, 1.0, 1.0 }, 0.0, t, s);
            Check (s [0] == 1.0 && s [1] == -1.0 && a == 2, "reference 0: the stock convention");
            a = MountCheck.Sense (new[] { -2.0, 1e-4, 0.0 }, new[] { 1.0, 1.0, 1.0 }, -1.0, t, s);
            Check (s [1] == 0.0 && a == 0, "below IdentityTolerance of the largest: no sense");
            a = MountCheck.Sense (new double[3], new[] { 1.0, 1.0, 1.0 }, -1.0, t, s);
            Check (a == 0 && s [0] == 0.0 && s [1] == 0.0 && s [2] == 0.0, "no torque at all: no sense");
            a = MountCheck.Sense (new[] { double.NaN, 1.0, 0.0 }, new[] { 1.0, 1.0, 1.0 }, -1.0, t, s);
            Check (a == 0 && double.IsNaN (s [0]) && double.IsNaN (s [1]), "a NaN column: NaN senses, nothing against");
            Check (MountCheck.Flips (new[] { 1.0, -1.0, 0.0 }, new[] { -1.0, -1.0, 1.0 }) == 1, "flips: only + to - or - to +");
        }

        // ------------------------------------------------------------------ the guard of flag 64

        static void Opposed ()
        {
            var g = new double[3];
            // an earlier change's roll: gain +0.74 rad per unit (42.4 deg), the column per degree -216 (boot) then +406 (descent).
            var c = Command (0.0, -0.74 * 180.0 / Math.PI / 20.0, 0.0, 1.0);
            var reference = new[] { -5.0e4, -3.0e4, -5.0e4 };
            Check (SurfaceModel.OpposedAxes (new[] { 0.0, -216.0, 0.0 }, c, reference, g) == 0,
                "at the boot (column -216): with the RCS, engaged as before");
            Check (Math.Abs (g [1] - 0.74 * 180.0 / Math.PI) < 1e-9, "the gain used is the linear one (42.4 deg per unit)");
            Check (SurfaceModel.OpposedAxes (new[] { 0.0, 406.0, 0.0 }, c, reference, g) == 2,
                "in the descent (column +406): roll against the RCS, out");
            Check (SurfaceModel.OpposedAxes (new[] { 0.0, 406.0, 0.0 }, c, new double[3], g) == 2,
                "no reference: the stock convention, roll against");
            Check (SurfaceModel.OpposedAxes (new[] { 0.0, 406.0, 0.0 }, c, new[] { 0.0, 3.0e4, 0.0 }, g) == 0,
                "a vessel whose other effectors give a positive torque: the surface goes with them");
            // Held neutral (the capture's command Direction 0 is not the nominal; the nominal keeps the module's).
            var held = Command (0.0, -0.74 * 180.0 / Math.PI / 20.0, 0.0, 0.0);
            Check (SurfaceModel.OpposedAxes (new[] { 0.0, 406.0, 0.0 }, held, reference, g) == 0,
                "a command with Direction 0 answers nothing: nothing opposed");
            // Saturated: the linear gain does not depend on the served command.
            var three = Command (0.6, 0.5, -0.8, 1.0);
            int axes = SurfaceModel.OpposedAxes (new[] { 1.0, 1.0, 1.0 }, three, reference, g);
            Check (axes == 1, "pitch +12 x +1 against, roll -10 x +1 with, yaw -16 x +1 with");
            Check (SurfaceModel.OpposedAxes (new double[3], three, reference, g) == 0, "no column: nothing opposed");
            Check (SurfaceModel.OpposedAxes (new[] { 1.0, 1e-6, 1.0 }, Command (0.0, 0.5, 0.0, 1.0), reference, g) == 0,
                "a roll torque alone and below nothing else: judged (only one axis), with");
            Check (SurfaceModel.OpposedAxes (new[] { -1.0, -1e-9, 0.0 }, Command (1.0, -0.5, 0.0, 1.0), reference, g) == 0,
                "a roll torque per command within IdentityTolerance of the pitch one: not judged");
        }

        // ------------------------------------------------------------------ the two flows on the replica

        static void Flows ()
        {
            var curves = new Curves ();
            // Body = world; nose +y; a fin 1.5 m out on +x, 10 m below the CoM, its lift normal z, hinge x.
            var f = new SurfaceFlow {
                Area = 0.8, LiftCoeff = 0.6, LiftMultiplier = 1.0, DragMultiplier = 1.0, PerpendicularOnly = false,
                Omnidirectional = true, UseDrag = true
            };
            f.LiftVector0 [2] = 1.0;
            f.Hinge [0] = 1.0;
            f.LeverLift [0] = 1.5;
            f.LeverLift [1] = -10.0;
            f.LeverDrag [0] = 1.5;
            f.LeverDrag [1] = -10.0;
            var nose = new[] { 0.0, 2.0, 0.0 };
            Check (!MountCheck.SetAxialFlow (f, new double[3], 1.0, 0.5), "a nose without norm is refused");
            Check (MountCheck.SetAxialFlow (f, nose, MountCheck.SenseNoseFirst, 0.5) && f.NVel [1] == 1.0 &&
                f.QLift == 1.0 && f.QDrag == 1.0 && f.Mach == 0.5, "nose first: unit nVel along the nose, 1 Pa, the Mach");
            var cn = new double[3];
            SurfaceModel.Column (f, curves, 0.0, cn);
            MountCheck.SetAxialFlow (f, nose, MountCheck.SenseEnginesFirst, 0.5);
            Check (f.NVel [1] == -1.0, "engines first: nVel against the nose");
            var ce = new double[3];
            SurfaceModel.Column (f, curves, 0.0, ce);
            double norm = SurfaceModel.Norm (cn [0], cn [1], cn [2]);
            Check (norm > 0.0, "a column nose first");
            bool odd = true;
            for (int a = 0; a < 3; a++)
                odd &= Math.Abs (cn [a] + ce [a]) <= 1e-12 * norm;
            Check (odd, "the column at zero deflection is odd in the axial flow (the drag cancels in the central difference)");
            // A command answering pitch (hinge along x: a pitch deflection), the CoM above the fin (Flip).
            var c = Command (1.0, 0.0, 0.0, 1.0);
            c.Flip = true;
            var g = new double[3];
            MountCheck.LinearGain (c, g);
            var tn = new double[3];
            var sn = new double[3];
            var te = new double[3];
            var se = new double[3];
            int an = MountCheck.Sense (cn, g, SurfaceModel.StockCommandSign, tn, sn);
            int ae = MountCheck.Sense (ce, g, SurfaceModel.StockCommandSign, te, se);
            Check (sn [0] != 0.0 && sn [0] == -se [0], "the pitch sense flips between the two flows, the gain does not");
            Check ((an | ae) == 1 && (an ^ ae) == 1 && MountCheck.Flips (sn, se) == 1,
                "against in exactly one flow, and the flip is published");
        }
    }
}
