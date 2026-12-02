// B-5: the pure part of conn.control.mass_properties_v1 (Model/MassProperties.cs). What these tests pin: the
// centre of mass and the tensor about it (two point masses by hand, the parallel-axis identity), a principal tensor
// turned into the body frame (identity, a quarter turn, invariants under a random rotation), the first-order drain
// rates against a finite difference of the exact sums (own tensors scaled with the mass), the parts that leave at a
// decoupler (KSP's rule: the attached part, or the decoupler when the node holds its parent, or the omni decoupler's
// whole subtree), the rates between two reads, and the bounded memory.
// Writes nothing into the golden vectors.

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class MassPropertiesTests
    {
        static int checks;
        static int failures;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (mass properties): " + what);
            }
        }

        static bool Near (double a, double b, double tol)
        {
            return Math.Abs (a - b) <= tol * Math.Max (1.0, Math.Max (Math.Abs (a), Math.Abs (b)));
        }

        internal static int Run (out int checkCount)
        {
            Constants ();
            TwoMasses ();
            ParallelAxis ();
            Rotation ();
            DrainAgainstDifference ();
            Decouplers ();
            RatesBetweenReads ();
            MemoryBound ();
            checkCount = checks;
            return failures;
        }

        static void Constants ()
        {
            Check (MassProperties.Protocol == 1 && MassProperties.Schema == 1, "protocol 1, schema 1");
            Check (MassProperties.HeaderStride == 66 && MassProperties.DecouplerStride == 29 &&
                MassProperties.PartStride == 12, "strides 66, 29, 12");
            Check (MassProperties.DecouplerStride == 9 + 2 * (1 + 3 + 6), "decoupler row: 9 + two sides of 10");
            Check (MassProperties.ModePartRows == 1 && MassProperties.ModeMask == 1, "mode bit 1: part rows");
        }

        static void TwoMasses ()
        {
            var b = new MassProperties.Body ();
            b.Add (1000.0, 0, 0, 0, null);
            b.Add (3000.0, 0, 4, 0, null);
            double m;
            var c = new double[3];
            Check (MassProperties.Com (b, null, out m, c) && m == 4000.0 && c [0] == 0.0 && c [1] == 3.0 && c [2] == 0.0,
                "CoM (0, 3, 0), 4 t");
            var t = new double[6];
            MassProperties.Inertia (b, null, c, t);
            Check (Near (t [0], 12000.0, 1e-15) && t [1] == 0.0 && Near (t [2], 12000.0, 1e-15) && t [3] == 0.0 &&
                t [4] == 0.0 && t [5] == 0.0, "xx = zz = 1000 x 9 + 3000 x 1, yy 0, no product");
            var include = new[] { false, true };
            Check (MassProperties.Com (b, include, out m, c) && m == 3000.0 && c [1] == 4.0, "a subset: the second mass");
            include [1] = false;
            Check (!MassProperties.Com (b, include, out m, c) && m == 0.0 && double.IsNaN (c [0]), "empty: NaN");
            MassProperties.Inertia (b, include, c, t);
            Check (double.IsNaN (t [0]), "tensor about a NaN point: NaN");
        }

        static MassProperties.Body RandomBody (Random rng, int n)
        {
            var b = new MassProperties.Body ();
            var own = new double[6];
            for (int i = 0; i < n; i++) {
                double m = 100.0 + rng.NextDouble () * 5000.0;
                double qx = rng.NextDouble () - 0.5, qy = rng.NextDouble () - 0.5, qz = rng.NextDouble () - 0.5,
                    qw = rng.NextDouble () - 0.5;
                MassProperties.RotateDiagonal (qx, qy, qz, qw, m * (0.5 + rng.NextDouble ()), m * (0.5 + rng.NextDouble ()),
                    m * (0.5 + rng.NextDouble ()), own);
                b.Add (m, rng.NextDouble () * 6 - 3, rng.NextDouble () * 40 - 20, rng.NextDouble () * 6 - 3, own);
            }
            return b;
        }

        static void ParallelAxis ()
        {
            var rng = new Random (5);
            var b = RandomBody (rng, 12);
            double m;
            var c = new double[3];
            MassProperties.Com (b, null, out m, c);
            var aboutC = new double[6];
            var aboutO = new double[6];
            MassProperties.Inertia (b, null, c, aboutC);
            MassProperties.Inertia (b, null, new double[3], aboutO);
            // I_O = I_C + M (|c|^2 E - c c^T)
            MassProperties.AddPointMass (m, c, 1.0, aboutC);
            bool ok = true;
            for (int k = 0; k < 6; k++)
                ok &= Near (aboutO [k], aboutC [k], 1e-11);
            Check (ok, "parallel-axis identity on 12 random parts with products");
        }

        static void Rotation ()
        {
            var t = new double[6];
            MassProperties.RotateDiagonal (0, 0, 0, 1, 1, 2, 3, t);
            Check (t [0] == 1 && t [1] == 2 && t [2] == 3 && t [3] == 0 && t [4] == 0 && t [5] == 0, "identity: the diagonal");
            double h = Math.Sqrt (0.5);
            MassProperties.RotateDiagonal (0, 0, h, h, 1, 2, 3, t);   // a quarter turn about z
            Check (Near (t [0], 2, 1e-15) && Near (t [1], 1, 1e-15) && Near (t [2], 3, 1e-15) && Math.Abs (t [3]) < 1e-15,
                "quarter turn about z: x and y swap");
            MassProperties.RotateDiagonal (0, 0, 0, 2, 1, 2, 3, t);
            Check (Near (t [0], 1, 1e-15) && Near (t [2], 3, 1e-15), "a quaternion not unit is normalized");
            var rng = new Random (7);
            bool ok = true;
            for (int i = 0; i < 50; i++) {
                double a = 1 + rng.NextDouble () * 9, bb = 1 + rng.NextDouble () * 9, cc = 1 + rng.NextDouble () * 9;
                MassProperties.RotateDiagonal (rng.NextDouble () - 0.5, rng.NextDouble () - 0.5, rng.NextDouble () - 0.5,
                    rng.NextDouble () - 0.5, a, bb, cc, t);
                double trace = t [0] + t [1] + t [2];
                double det = t [0] * (t [1] * t [2] - t [5] * t [5]) - t [3] * (t [3] * t [2] - t [5] * t [4]) +
                    t [4] * (t [3] * t [5] - t [1] * t [4]);
                ok &= Near (trace, a + bb + cc, 1e-12) && Near (det, a * bb * cc, 1e-11);
            }
            Check (ok, "trace and determinant kept under 50 random rotations");
        }

        // The analytic rates against (exact sums after a small drain - before) / h.
        static void DrainAgainstDifference ()
        {
            var rng = new Random (11);
            var b = RandomBody (rng, 8);
            var mdot = new double[b.Count];
            for (int i = 0; i < b.Count; i++)
                mdot [i] = i % 3 == 0 ? double.NaN : -(rng.NextDouble () * 200.0);     // NaN: unknown (counted 0)
            double m;
            var c = new double[3];
            var t = new double[6];
            MassProperties.Com (b, null, out m, c);
            MassProperties.Inertia (b, null, c, t);
            double dmdt;
            var dcdt = new double[3];
            var didt = new double[6];
            int known = MassProperties.DrainRates (b, mdot, c, m, out dmdt, dcdt, didt);
            Check (known == b.Count - 3, "known rates counted (NaN left out)");

            double hStep = 1e-4;
            var after = new MassProperties.Body ();
            var own = new double[6];
            double sum = 0.0;
            for (int i = 0; i < b.Count; i++) {
                double rate = double.IsNaN (mdot [i]) ? 0.0 : mdot [i];
                sum += rate;
                double mi = b.Mass [i], mn = mi + rate * hStep;
                for (int k = 0; k < 6; k++)
                    own [k] = b.Own [6 * i + k] * mn / mi;
                after.Add (mn, b.Position [3 * i], b.Position [3 * i + 1], b.Position [3 * i + 2], own);
            }
            double m2;
            var c2 = new double[3];
            var t2 = new double[6];
            MassProperties.Com (after, null, out m2, c2);
            MassProperties.Inertia (after, null, c2, t2);
            Check (Near (dmdt, sum, 1e-14) && Near ((m2 - m) / hStep, dmdt, 1e-6), "dM/dt");
            bool okC = true, okI = true;
            var fd = new double[3];
            MassProperties.Difference (c, c2, hStep, fd);
            for (int r = 0; r < 3; r++)
                okC &= Math.Abs (fd [r] - dcdt [r]) <= 1e-4 * Math.Abs (dcdt [r]) + 1e-8;
            var fdT = new double[6];
            MassProperties.Difference (t, t2, hStep, fdT);
            for (int k = 0; k < 6; k++)
                okI &= Math.Abs (fdT [k] - didt [k]) <= 1e-4 * Math.Max (1.0, Math.Abs (didt [k]));
            Check (okC, "dCoM/dt = finite difference of the exact CoM (" + dcdt [0] + ", " + dcdt [1] + ", " + dcdt [2] +
                " against " + fd [0] + ", " + fd [1] + ", " + fd [2] + ")");
            Check (okI, "dI/dt = finite difference of the exact tensor (own tensors scaled with the mass)");
            var per = new double[3];
            MassProperties.PerKilogram (dcdt, dmdt, per);
            Check (Near (per [1] * dmdt, dcdt [1], 1e-12), "per kilogram drained");
            MassProperties.PerKilogram (dcdt, 0.0, per);
            Check (double.IsNaN (per [0]), "per kilogram without a flow: NaN");
        }

        // Tree: 0 root (capsule), 1 decoupler (child of 0), 2 tank (child of 1), 3 engine (child of 2), 4 radial
        // decoupler (child of 2), 5 booster (child of 4).
        static void Decouplers ()
        {
            int[] parent = { -1, 0, 1, 2, 2, 4 };
            var leaving = new bool[6];
            int s = MassProperties.Separated (parent, 1, 2, false, false);
            Check (s == 2 && MassProperties.Leaving (parent, s, leaving) == 4 && !leaving [1] && leaving [2] && leaving [5],
                "stack, node holds the child: the child's subtree leaves, the decoupler stays");
            s = MassProperties.Separated (parent, 1, 0, false, false);
            Check (s == 1 && MassProperties.Leaving (parent, s, leaving) == 5 && leaving [1] && !leaving [0],
                "stack, node holds the parent: the decoupler and below leave");
            s = MassProperties.Separated (parent, 4, 5, false, false);
            Check (s == 5 && MassProperties.Leaving (parent, s, leaving) == 1 && leaving [5] && !leaving [4],
                "radial: the booster alone leaves");
            s = MassProperties.Separated (parent, 1, -1, true, false);
            Check (s == 1 && MassProperties.Leaving (parent, s, leaving) == 5, "omni: its whole subtree leaves");
            Check (MassProperties.Separated (parent, 1, 2, false, true) == -1, "already decoupled: nothing");
            Check (MassProperties.Separated (parent, 1, -1, false, false) == -1 &&
                MassProperties.Leaving (parent, -1, leaving) == 0 && !leaving [2], "nothing attached: nothing leaves");
            int[] cycle = { 1, 0 };
            var two = new bool[2];
            Check (MassProperties.Leaving (cycle, 5, two) == 0, "separated out of range: nothing");
            MassProperties.Leaving (cycle, 0, two);
            Check (two [0] && two [1], "a cycle ends (bounded walk)");

            // Masses of the two sides.
            var b = new MassProperties.Body ();
            double[] masses = { 500, 100, 4000, 1500, 50, 2000 };
            for (int i = 0; i < 6; i++)
                b.Add (masses [i], 0, -i, 0, null);
            s = MassProperties.Separated (parent, 1, 2, false, false);
            MassProperties.Leaving (parent, s, leaving);
            double ml, mr;
            var cl = new double[3];
            var cr = new double[3];
            MassProperties.Com (b, leaving, out ml, cl);
            var rest = new bool[6];
            for (int i = 0; i < 6; i++)
                rest [i] = !leaving [i];
            MassProperties.Com (b, rest, out mr, cr);
            Check (ml == 7550 && mr == 600 && Near (cl [1], -(4000.0 * 2 + 1500 * 3 + 50 * 4 + 2000 * 5) / 7550.0, 1e-14) &&
                Near (cr [1], -100.0 / 600.0, 1e-14), "the two sides' mass and CoM");
        }

        static void RatesBetweenReads ()
        {
            var before = new MassProperties.Snapshot ();
            before.Ut = 100.0;
            before.PartMass [1] = 1000.0;
            before.PartMass [2] = 500.0;
            var mdot = new double[2];
            double dt;
            int st = MassProperties.Rates (before, 102.0, new uint[] { 1, 2 }, new[] { 990.0, 500.0 }, mdot, out dt);
            Check (st == MassProperties.RatesValid && dt == 2.0 && mdot [0] == -5.0 && mdot [1] == 0.0, "same parts: valid");
            st = MassProperties.Rates (before, 102.0, new uint[] { 1, 3 }, new[] { 990.0, 20.0 }, mdot, out dt);
            Check (st == MassProperties.RatesPartsChanged && mdot [0] == -5.0 && double.IsNaN (mdot [1]),
                "a part came: rates over the common ones");
            mdot = new double[1];
            st = MassProperties.Rates (before, 102.0, new uint[] { 1 }, new[] { 990.0 }, mdot, out dt);
            Check (st == MassProperties.RatesPartsChanged, "a part went: parts changed");
            st = MassProperties.Rates (before, 100.0, new uint[] { 1 }, new[] { 990.0 }, mdot, out dt);
            Check (st == MassProperties.RatesNone && double.IsNaN (mdot [0]), "UT not advanced: none");
            st = MassProperties.Rates (null, 100.0, new uint[] { 1 }, new[] { 990.0 }, mdot, out dt);
            Check (st == MassProperties.RatesNone && double.IsNaN (dt), "first read: none");
            var r = new double[2];
            MassProperties.Difference (new[] { 1.0, 2.0 }, new[] { 2.0, 2.0 }, 0.0, r);
            Check (double.IsNaN (r [0]) && double.IsNaN (r [1]), "difference over no time: NaN");
        }

        static void MemoryBound ()
        {
            var mem = new MassProperties.Memory ();
            for (uint i = 0; i < MassProperties.Memory.Capacity; i++)
                mem.Put (i, new MassProperties.Snapshot ());
            Check (mem.Count == MassProperties.Memory.Capacity && mem.Get (3) != null, "full");
            mem.Put (5, new MassProperties.Snapshot ());
            Check (mem.Count == MassProperties.Memory.Capacity, "a known vessel replaces its own");
            mem.Put (1000, new MassProperties.Snapshot ());
            Check (mem.Count == 1 && mem.Get (3) == null && mem.Get (1000) != null, "past the capacity: starts over");
        }
    }
}
