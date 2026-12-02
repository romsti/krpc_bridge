// the pure part of attitude_gains_v1 (AttitudeGainsLayout.cs): the header, the gains in the order of their
// field names, the born values of AttitudeGains (K_lin 0.75 1/s: the linear zone of the reference answers in
// 1/K_lin = 1.333 s, the autopilot's), and a gain changed on an entry read back as it is. Writes nothing into
// the golden vectors.

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class AttitudeGainsTests
    {
        static int checks;
        static int failures;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (attitude gains): " + what);
            }
        }

        internal static int Run (out int checkCount)
        {
            Strides ();
            Untracked ();
            Tracked ();
            checkCount = checks;
            return failures;
        }

        static void Strides ()
        {
            Check (AttitudeGainsLayout.HeaderFields.Length == AttitudeGainsLayout.HeaderStride,
                "header fields " + AttitudeGainsLayout.HeaderFields.Length);
            Check (AttitudeGainsLayout.GainFields.Length == AttitudeGainsLayout.GainStride,
                "gain fields " + AttitudeGainsLayout.GainFields.Length);
            var names = new System.Collections.Generic.HashSet<string> ();
            foreach (var n in AttitudeGainsLayout.HeaderFields)
                names.Add (n);
            foreach (var n in AttitudeGainsLayout.GainFields)
                names.Add (n);
            Check (names.Count == AttitudeGainsLayout.HeaderStride + AttitudeGainsLayout.GainStride, "names unique");
        }

        static int Gain (string name)
        {
            return AttitudeGainsLayout.HeaderStride + Array.IndexOf (AttitudeGainsLayout.GainFields, name);
        }

        static void Untracked ()
        {
            var g = new AttitudeGains ();
            var o = AttitudeGainsLayout.Pack (g, 4242u, false, 1, 3);
            Check (o.Count == AttitudeGainsLayout.HeaderStride + AttitudeGainsLayout.GainStride, "length " + o.Count);
            Check (o [0] == AttitudeGainsLayout.Protocol && o [1] == AttitudeGainsLayout.Schema, "protocol, schema");
            Check (o [2] == 4242.0 && o [3] == 0.0, "persistent id, tracked");
            Check (o [4] == -1.0 && o [5] == -1.0, "mode, axes untracked: -1");
            Check (o [6] == AttitudeGainsLayout.GainStride, "gain count");
            Check (o [Gain ("k_lin_1_s")] == 0.75, "K_lin born 0.75: " + o [Gain ("k_lin_1_s")]);
            Check (Math.Abs (1.0 / o [Gain ("k_lin_1_s")] - 4.0 / 3.0) < 1e-15, "1/K_lin = 1.333 s");
            // Every gain in the order of its name, against the fields of AttitudeGains.
            double[] want = { g.FilterOmegaC, g.FilterZeta, g.KOmegaPitchYaw, g.KOmegaRoll, g.KLin, g.Eta, g.TauPch,
                g.Gamma, g.EffectFloor, g.WvPitchYaw, g.WvRoll, g.AlphaFloor, g.OmegaMaxDefault, g.TauResidual,
                g.MaxIterations, g.GuardResidualRatio, g.GuardResidualSeconds, g.GuardOmegaRatio, g.GuardOmegaSeconds,
                g.GuardOmegaPeakSeconds, g.GuardSaturationRatio, g.GuardSaturationSeconds };
            Check (want.Length == AttitudeGainsLayout.GainStride, "want length");
            for (int k = 0; k < want.Length; k++)
                Check (o [AttitudeGainsLayout.HeaderStride + k] == want [k], "gain " + AttitudeGainsLayout.GainFields [k]);
            Check (o [Gain ("eta")] == 0.6 && o [Gain ("k_omega_pitch_yaw_1_s")] == 3.0 &&
                o [Gain ("max_iterations")] == 20.0, "eta, K_omega, iterations");
        }

        static void Tracked ()
        {
            var g = new AttitudeGains ();
            g.KLin = 0.5;
            var o = AttitudeGainsLayout.Pack (g, 7u, true, 1, 2);
            Check (o [3] == 1.0 && o [4] == 1.0 && o [5] == 2.0, "tracked, mode, axes");
            Check (o [Gain ("k_lin_1_s")] == 0.5, "a gain changed is read as it is");
        }
    }
}
