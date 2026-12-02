// B-1: the pure part of conn.control.authority_v1 (Model/Authority.cs). What these tests pin: the two senses of a
// ctrlState column set (an asymmetric RCS block stays asymmetric, a wheel stays symmetric, a mount that answers both
// commands in the same sense has no authority the other way), the RCS and wheels taken on their ONE shared command,
// the box corner of a gimbal module against a brute force over the box (asymmetric boxes, boxes without 0, the
// cross-coupling carried in the vector), the Isp scale, and the row lengths of the layout.
// Writes nothing into the golden vectors.

using System;
using System.Collections.Generic;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class AuthorityTests
    {
        static int checks;
        static int failures;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (authority): " + what);
            }
        }

        static bool Near (double a, double b, double tol)
        {
            return Math.Abs (a - b) <= tol * Math.Max (1.0, Math.Max (Math.Abs (a), Math.Abs (b)));
        }

        internal static int Run (out int checkCount)
        {
            Constants ();
            CtrlAsymmetric ();
            CtrlSameSense ();
            CtrlWheelAndShared ();
            CtrlNonFinite ();
            GimbalCorner ();
            GimbalBoxWithoutZero ();
            GimbalBruteForce ();
            GimbalNoThrust ();
            IspScale ();
            Rows ();
            checkCount = checks;
            return failures;
        }

        static void Constants ()
        {
            Check (Authority.Protocol == 1 && Authority.Schema == 1, "protocol 1, schema 1");
            Check (Authority.HeaderStride == 22 && Authority.FamilyStride == 28 && Authority.ModuleStride == 15,
                "strides 22, 28, 15");
            Check (Authority.FamilyCount == 5 && Authority.FamilyTotal == 4 && Authority.FamilyNames.Length == 5,
                "five families, the total last");
            Check (Authority.VectorCount == 18 && Authority.Index (0, 0) == 0 && Authority.Index (0, 1) == 3 &&
                Authority.Index (1, 0) == 6 && Authority.Index (2, 1) == 15, "vector index (axis, sense)");
        }

        // An RCS block that answers pitch +1 with -100 N.m (and 5 of roll) and pitch -1 with +80 N.m (and 3 of yaw).
        static void CtrlAsymmetric ()
        {
            var bPos = new double[9];
            var bNeg = new double[9];
            bPos [0] = -100.0;
            bPos [1] = 5.0;
            // Command -1 gives -bNeg = (+80, 0, +3).
            bNeg [0] = -80.0;
            bNeg [2] = -3.0;
            var v = new double[18];
            Authority.AddCtrl (bPos, bNeg, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            Check (pos [0] == 80.0 && neg [0] == 100.0, "asymmetric pitch: +80 / -100");
            int kp = Authority.Index (0, 0), kn = Authority.Index (0, 1);
            Check (v [kp] == 80.0 && v [kp + 1] == 0.0 && v [kp + 2] == 3.0, "the positive sense's vector is -bNeg (cross yaw 3)");
            Check (v [kn] == -100.0 && v [kn + 1] == 5.0 && v [kn + 2] == 0.0, "the negative sense's vector is bPos (cross roll 5)");
            Check (pos [1] == 0.0 && neg [1] == 0.0 && pos [2] == 0.0 && neg [2] == 0.0, "no roll or yaw command: nothing");
        }

        // A mount whose both commands push the same way (the kind): one sense only.
        static void CtrlSameSense ()
        {
            var bPos = new double[9];
            var bNeg = new double[9];
            bPos [4] = 50.0;     // roll +1 -> +50 on y
            bNeg [4] = -30.0;    // roll -1 -> +30 on y
            var v = new double[18];
            Authority.AddCtrl (bPos, bNeg, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            Check (pos [1] == 50.0 && neg [1] == 0.0, "both commands positive: +50, nothing negative");
            Check (v [Authority.Index (1, 1) + 1] == 0.0, "the negative sense's vector is zero");
        }

        // A wheel (symmetric, AddWheel's columns) and an RCS block on the shared ctrlState command.
        static void CtrlWheelAndShared ()
        {
            var wPos = new double[9];
            var wNeg = new double[9];
            for (int a = 0; a < 3; a++) {
                wPos [3 * a + a] = -1000.0 * (a + 1);
                wNeg [3 * a + a] = -1000.0 * (a + 1);
            }
            var v = new double[18];
            Authority.AddCtrl (wPos, wNeg, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            bool symmetric = true;
            for (int a = 0; a < 3; a++)
                symmetric &= pos [a] == 1000.0 * (a + 1) && neg [a] == 1000.0 * (a + 1);
            Check (symmetric, "wheel: symmetric, its limiter's torque");

            // RCS that answers pitch +1 with +20 and -1 with -20 (a reversed block) next to the wheel: on the shared
            // command the combination is -980 for +1 and +980 for -1. The sum of the two families' maxima would
            // claim 20 more each way than the one command realizes.
            var rPos = new double[9];
            var rNeg = new double[9];
            rPos [0] = 20.0;
            rNeg [0] = 20.0;     // -1 -> -20
            var sumPos = new double[9];
            var sumNeg = new double[9];
            Authority.AddScaled (wPos, 1.0, sumPos);
            Authority.AddScaled (rPos, 1.0, sumPos);
            Authority.AddScaled (wNeg, 1.0, sumNeg);
            Authority.AddScaled (rNeg, 1.0, sumNeg);
            var shared = new double[18];
            Authority.AddCtrl (sumPos, sumNeg, shared);
            Authority.Senses (shared, pos, neg);
            Check (pos [0] == 980.0 && neg [0] == 980.0, "shared command: 1000 - 20 each way");
            var apart = new double[18];
            Authority.AddCtrl (wPos, wNeg, apart);
            Authority.AddCtrl (rPos, rNeg, apart);
            Authority.Senses (apart, pos, neg);
            Check (pos [0] == 1020.0 && neg [0] == 1020.0,
                "families apart: each sense picks its own command, 20 too many each way (why the total sums columns)");
            Check (Authority.FamilyStride == 4 + 6 + Authority.VectorCount, "family row: 4 + 6 + 18");
        }

        static void CtrlNonFinite ()
        {
            var bPos = new double[9];
            var bNeg = new double[9];
            bPos [0] = double.NaN;
            bNeg [0] = -40.0;
            bPos [8] = double.PositiveInfinity;
            var v = new double[18];
            Authority.AddCtrl (bPos, bNeg, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            Check (pos [0] == 40.0 && neg [0] == 0.0 && pos [2] == 0.0 && neg [2] == 0.0, "NaN and infinity count as zero");
            bool finite = true;
            for (int k = 0; k < 18; k++)
                finite &= !double.IsNaN (v [k]) && !double.IsInfinity (v [k]);
            Check (finite, "every vector finite");
        }

        static void GimbalCorner ()
        {
            // colX per degree per kN: yaw 10 (and a pitch coupling 1); colY: pitch 3. Box x [-2, 5], y [-4, 4], 100 kN.
            var colX = new[] { 1.0, 0.0, 10.0 };
            var colY = new[] { 3.0, 0.0, 0.0 };
            var v = new double[18];
            Authority.AddGimbal (colX, colY, -2.0, 5.0, -4.0, 4.0, 100.0, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            Check (Near (pos [2], 5000.0, 1e-12) && Near (neg [2], 2000.0, 1e-12), "yaw: 100 x 10 x 5 and 100 x 10 x 2");
            Check (Near (pos [0], 100.0 * (1.0 * 5.0 + 3.0 * 4.0), 1e-12) && Near (neg [0], 100.0 * (2.0 + 12.0), 1e-12),
                "pitch: both columns at their corners");
            int k = Authority.Index (2, 0);
            Check (Near (v [k], 500.0, 1e-12) && v [k + 1] == 0.0 && Near (v [k + 2], 5000.0, 1e-12),
                "the yaw + vector carries the pitch coupling (x 5 deg -> 500)");
            Check (pos [1] == 0.0 && neg [1] == 0.0, "no roll column: no roll");
        }

        static void GimbalBoxWithoutZero ()
        {
            var colX = new[] { 10.0, 0.0, 0.0 };
            var colY = new[] { 0.0, 0.0, 0.0 };
            var v = new double[18];
            Authority.AddGimbal (colX, colY, 1.0, 3.0, 0.0, 0.0, 2.0, v);
            var pos = new double[3];
            var neg = new double[3];
            Authority.Senses (v, pos, neg);
            Check (Near (pos [0], 60.0, 1e-12) && neg [0] == 0.0, "box [1, 3]: +60, no negative torque reachable");
        }

        // The formula against the box sampled on a grid (corners included): the extreme of a linear function.
        static void GimbalBruteForce ()
        {
            var rng = new Random (25);
            int bad = 0;
            for (int trial = 0; trial < 400; trial++) {
                var colX = new double[3];
                var colY = new double[3];
                for (int r = 0; r < 3; r++) {
                    colX [r] = rng.NextDouble () * 40.0 - 20.0;
                    colY [r] = rng.NextDouble () * 40.0 - 20.0;
                }
                double xMin = -rng.NextDouble () * 8.0, xMax = rng.NextDouble () * 8.0;
                double yMin = -rng.NextDouble () * 8.0, yMax = rng.NextDouble () * 8.0;
                if (trial % 7 == 0) {
                    xMin = 0.5;      // a box without 0 on x
                    xMax = xMin + rng.NextDouble () * 8.0;
                }
                double thrust = 1.0 + rng.NextDouble () * 900.0;
                var v = new double[18];
                Authority.AddGimbal (colX, colY, xMin, xMax, yMin, yMax, thrust, v);
                var pos = new double[3];
                var neg = new double[3];
                Authority.Senses (v, pos, neg);
                for (int a = 0; a < 3; a++) {
                    double best = 0.0, worst = 0.0;
                    for (int i = 0; i <= 20; i++)
                        for (int j = 0; j <= 20; j++) {
                            double x = xMin + (xMax - xMin) * i / 20.0, y = yMin + (yMax - yMin) * j / 20.0;
                            double t = thrust * (colX [a] * x + colY [a] * y);
                            best = Math.Max (best, t);
                            worst = Math.Min (worst, t);
                        }
                    if (!Near (pos [a], best, 1e-9) || !Near (neg [a], -worst, 1e-9))
                        bad++;
                }
            }
            Check (bad == 0, "gimbal corner = brute force over the box, 400 boxes x 3 axes (" + bad + " off)");
        }

        static void GimbalNoThrust ()
        {
            var colX = new[] { 10.0, 10.0, 10.0 };
            var colY = new[] { 10.0, 10.0, 10.0 };
            var v = new double[18];
            Authority.AddGimbal (colX, colY, -5, 5, -5, 5, 0.0, v);
            Authority.AddGimbal (colX, colY, -5, 5, -5, 5, double.NaN, v);
            Authority.AddGimbal (colX, colY, -5, 5, -5, 5, double.PositiveInfinity, v);
            bool zero = true;
            for (int k = 0; k < 18; k++)
                zero &= v [k] == 0.0;
            Check (zero, "no thrust (0, NaN, infinity): nothing");
        }

        static void IspScale ()
        {
            Check (Authority.IspScale (240.0, double.NaN) == 1.0, "pressure now: 1");
            Check (Near (Authority.IspScale (240.0, 180.0), 0.75, 1e-15), "Isp(p) / realISP");
            Check (Authority.IspScale (0.0, 180.0) == 1.0 && Authority.IspScale (double.NaN, 180.0) == 1.0,
                "realISP not positive: columns kept");
            Check (Authority.IspScale (240.0, -1.0) == 1.0, "Isp at p negative: columns kept");
            var src = new double[9];
            var dst = new double[9];
            src [3] = 10.0;
            src [7] = double.NaN;
            Authority.AddScaled (src, 0.5, dst);
            Authority.AddScaled (src, 0.5, dst);
            Check (dst [3] == 10.0 && dst [7] == 0.0, "AddScaled adds, NaN as zero");
        }

        static void Rows ()
        {
            var rows = new List<double> ();
            var v = new double[18];
            v [Authority.Index (1, 0) + 1] = 7.0;
            Authority.ModuleRow (rows, Authority.FamilyRcs, 11, 22, 3, true, EffectorRegistry.StatusExact, v, 1, 2, 3);
            Check (rows.Count == Authority.ModuleStride, "module row = ModuleStride");
            Check (rows [0] == Authority.FamilyRcs && rows [1] == 11 && rows [2] == 22 && rows [3] == 3 && rows [4] == 1 &&
                rows [7] == 7.0 && rows [12] == 1 && rows [14] == 3, "module row fields in order");
            rows.Clear ();
            Authority.FamilyRow (rows, Authority.FamilyWheel, 0, 0, EffectorRegistry.StatusExact, new double[18]);
            Check (rows.Count == Authority.FamilyStride && rows [3] == EffectorRegistry.StatusAbsent,
                "family row = FamilyStride; no module: absent");
            rows.Clear ();
            Authority.FamilyRow (rows, Authority.FamilyGimbal, 2, 1, EffectorRegistry.StatusApproximate, v);
            Check (rows [3] == EffectorRegistry.StatusApproximate && rows [5] == 7.0 && rows [10 + 7] == 7.0,
                "family row: status, the authority, the vector");
            Check (Authority.Worse (EffectorRegistry.StatusAbsent, EffectorRegistry.StatusExact) == EffectorRegistry.StatusExact &&
                Authority.Worse (EffectorRegistry.StatusApproximate, EffectorRegistry.StatusExact) ==
                EffectorRegistry.StatusApproximate, "worse status");
        }
    }
}
