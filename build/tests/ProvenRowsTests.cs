// the control surfaces engaged on their PROVEN axes (attitude_surfaces_v1 mode flag 128) and a roll written alone
// that no longer holds them neutral (flag 256). The pure rules: SurfaceModel.EngagedRows, PartialAdmissible, NeededAxes,
// CrossBounded; AttitudeWrite.RollShareBounded and the overloads of NeutralizeSurfaces and RollSurfaceGate.
//
// A recorded flight (a test booster, pad): kappa proven on pitch and yaw, not on roll; the fins neutral
// through the whole descent. Its replica, summed over the four grid fins (kN.m per unit of command, rows body x, y, z;
// columns ctrlState pitch, roll, yaw): at 54.2 kPa [[-915.6, -6.1, 0.8], [0, -196.0, 0], [0.7, 24.2, -931.6]], at
// 0.92 kPa [[-17.0, 0, 0], [0, -3.6, 0], [0, 0.1, -17.0]]. The vessel's ctrlState roll column without the surfaces (RCS
// and wheels, attitude_v1 of the same flight): -59.0 kN.m per unit, -55.8 at 137 s.
// One fin alone: column z -731.4 kN.m/rad, roll gain -0.378 rad per unit. Writes nothing into the golden vectors.

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class ProvenRowsTests
    {
        static int checks;
        static int failures;

        const int Armed = AttitudeWrite.ModeArmed;
        const int Earlyish = AttitudeWrite.StageEarlyish;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (proven rows): " + what);
            }
        }

        internal static int Run (out int checkCount)
        {
            Bits ();
            RowsWithoutFlag ();
            RowsWithFlag ();
            Admissible ();
            Needed ();
            Cross ();
            Share ();
            Neutralize ();
            Gate ();
            CoastSequence ();
            DescentSequence ();
            checkCount = checks;
            return failures;
        }

        // ------------------------------------------------------------------ the bits and the mode rule

        static void Bits ()
        {
            Check (SurfaceModel.ModeFlagProvenRows == 128 && SurfaceModel.ModeFlagRollAloneFree == 256,
                "flags 128 and 256");
            int older = SurfaceModel.ModeMask | SurfaceModel.ModeFlagNewtonMetres | SurfaceModel.ModeFlagKappa |
                SurfaceModel.ModeFlagKappaLeak | SurfaceModel.ModeFlagKappaInertia | SurfaceModel.ModeFlagOpposed;
            Check (((SurfaceModel.ModeFlagProvenRows | SurfaceModel.ModeFlagRollAloneFree) & older) == 0, "new bits");
            Check ((SurfaceModel.ModeFlags & 384) == 384, "among the mode flags");
            bool valid = true;
            foreach (int m in new[] { 129, 130, 257, 258, 385, 386, 62 + 128, 62 + 256, 62 + 384, 126 + 384 })
                valid &= SurfaceModel.ValidMode (m);
            Check (valid, "valid with the model on, alone or with every other flag");
            bool refused = true;
            foreach (int m in new[] { 128, 256, 384, 512, 513, 128 + 16 + 1, 256 + 32 + 2 })
                refused &= !SurfaceModel.ValidMode (m);
            Check (refused, "refused with mode 0, with 16/32 without 8, and 512");
        }

        // ------------------------------------------------------------------ the rows

        static void RowsWithoutFlag ()
        {
            bool same = true, value = true;
            for (int c = 0; c < 8; c++)
                for (int p = 0; p < 8; p++)
                    for (int k = 0; k < 8; k++)
                        for (int o = 0; o < 8; o++) {
                            int rows = SurfaceModel.EngagedRows (c, p, k, o, false);
                            bool before = (c & ~p) == 0 && (c & ~k) == 0;
                            same &= (rows != 0) == before;
                            value &= rows == 0 || rows == 7;
                        }
            Check (same, "without the flag: engaged exactly under an earlier change's condition");
            Check (value, "without the flag: all three rows or none (the column enters whole)");
        }

        static void RowsWithFlag ()
        {
            Check (SurfaceModel.EngagedRows (7, 7, 5, 0, true) == 5, "104414: pitch and yaw proven, roll not: rows 5");
            Check (SurfaceModel.EngagedRows (7, 7, 7, 0, true) == 7, "everything proven: 7, as without the flag");
            Check (SurfaceModel.EngagedRows (7, 7, 5, 2, true) == 0, "a contributed axis out of tolerance: out");
            Check (SurfaceModel.EngagedRows (5, 7, 5, 2, true) == 7,
                "an axis out of tolerance the column does not contribute to: nothing dropped");
            Check (SurfaceModel.EngagedRows (2, 7, 5, 0, true) == 0, "only an unproven axis contributed: out");
            Check (SurfaceModel.EngagedRows (7, 3, 7, 0, true) == 3, "the scale guard's proof counts as kappa's");
            Check (SurfaceModel.EngagedRows (5, 7, 5, 0, true) == 7,
                "a row the column does not contribute to stays in (below the replica's precision)");
            bool superset = true;
            for (int c = 0; c < 8; c++)
                for (int p = 0; p < 8; p++)
                    for (int k = 0; k < 8; k++)
                        if (SurfaceModel.EngagedRows (c, p, k, 0, false) == 7)
                            superset &= SurfaceModel.EngagedRows (c, p, k, 0, true) == 7;
            Check (superset, "every surface engaged without the flag is engaged whole with it");
        }

        static void Admissible ()
        {
            Check (SurfaceModel.PartialAdmissible (5, 7, 7), "the roll row alone left out: admissible");
            Check (!SurfaceModel.PartialAdmissible (6, 7, 7), "pitch left out: nothing hands pitch back");
            Check (!SurfaceModel.PartialAdmissible (3, 7, 7), "yaw left out: nothing hands yaw back");
            Check (!SurfaceModel.PartialAdmissible (0, 7, 7), "no row");
            Check (!SurfaceModel.PartialAdmissible (5, 2, 2), "rows without any contributed axis");
            Check (SurfaceModel.PartialAdmissible (7, 7, 7), "every row: admissible");
            Check (SurfaceModel.PartialAdmissible (5, 5, 7), "a roll commanded, not contributed: admissible");
        }

        static void Needed ()
        {
            bool same = true;
            for (int ax = 0; ax < 8; ax++)
                for (int rows = 0; rows < 8; rows++)
                    same &= SurfaceModel.NeededAxes (ax, rows, false) == ax;
            Check (same, "without the flag: exactly EngagementAxes");
            Check (SurfaceModel.NeededAxes (7, 5, true) == 5, "roll row left out: the roll need not be owned");
            Check (SurfaceModel.NeededAxes (7, 7, true) == 7, "roll row in: the roll must be owned");
            Check (SurfaceModel.Owned (SurfaceModel.NeededAxes (7, 5, true), 5) &&
                !SurfaceModel.Owned (SurfaceModel.NeededAxes (7, 7, true), 5),
                "the loop writing pitch and yaw owns a fin without its roll row, not a whole one");
        }

        static void Cross ()
        {
            double[] cross = { -6.1e3, 0.0, 24.2e3 }, diag = { -915.6e3, 0.0, -931.6e3 };
            Check (SurfaceModel.CrossBounded (cross, diag, 5), "the four fins of 104414: cross terms cancel (2.6 %)");
            double[] one = { 0.0, 0.0, -731.4e3 * -0.378 }, oneDiag = { 0.0, 0.0, -731.4e3 * 0.611 };
            Check (!SurfaceModel.CrossBounded (one, oneDiag, 5), "one fin alone: its roll moves yaw (62 %)");
            Check (SurfaceModel.CrossBounded (one, oneDiag, 1), "a row not engaged is not judged");
            double[] nan = { double.NaN, 0.0, 0.0 };
            Check (!SurfaceModel.CrossBounded (nan, diag, 5), "not finite: false");
            Check (SurfaceModel.CrossBounded (new double[3], new double[3], 5), "nothing either way: bounded");
        }

        // ------------------------------------------------------------------ the roll share

        static void Share ()
        {
            const double rcs = 59.0e3;
            Check (AttitudeWrite.RollShareMax == 0.25, "the share: a quarter of the roll column");
            Check (AttitudeWrite.RollShareBounded (true, 3.6e3, -rcs), "0.92 kPa: 6 % of the roll column, bounded");
            Check (!AttitudeWrite.RollShareBounded (true, 196e3, -rcs), "54 kPa: 332 % of the roll column, not bounded");
            Check (AttitudeWrite.RollShareBounded (true, 0.25 * rcs, rcs) &&
                !AttitudeWrite.RollShareBounded (true, 0.2501 * rcs, rcs), "the bound included");
            Check (!AttitudeWrite.RollShareBounded (false, 0.0, rcs), "unknown: not bounded");
            Check (!AttitudeWrite.RollShareBounded (true, 0.0, 0.0), "no roll column: not bounded");
            Check (!AttitudeWrite.RollShareBounded (true, double.NaN, rcs) &&
                !AttitudeWrite.RollShareBounded (true, double.PositiveInfinity, rcs) &&
                !AttitudeWrite.RollShareBounded (true, -1.0, rcs) &&
                !AttitudeWrite.RollShareBounded (true, 1.0, double.NaN), "not finite or negative: not bounded");
        }

        // ------------------------------------------------------------------ the neutralization and the gate

        static void Neutralize ()
        {
            bool same = true;
            int[] modes = { AttitudeWrite.ModeShadow, Armed, 2 };
            int[] stages = { Earlyish, AttitudeWrite.StageEarlyish + 1 };
            foreach (int o in new[] { 0, 1, 3 })
                foreach (int m in modes)
                    foreach (int st in stages)
                        for (int now = 0; now < 8; now++)
                            for (int last = 0; last < 8; last++)
                                for (int ans = 0; ans < 8; ans++)
                                    same &= AttitudeWrite.NeutralizeSurfaces (o, m, st, now, last, ans, false) ==
                                        AttitudeWrite.NeutralizeSurfaces (o, m, st, now, last, ans);
            Check (same, "without flag 256: exactly an earlier change's rule");
            Check (AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 0, 2, 7) &&
                !AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 0, 2, 7, true),
                "a roll written alone: held neutral before, free with 256");
            Check (AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 5, 2, 7, true) &&
                AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 0, 7, 7, true) &&
                AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 1, 0, 7, true),
                "pitch/yaw written now or at the last fly-by-wire: still neutral");
            Check (!AttitudeWrite.NeutralizeSurfaces (0, Armed, Earlyish, 5, 5, 7, true) &&
                !AttitudeWrite.NeutralizeSurfaces (1, AttitudeWrite.ModeShadow, Earlyish, 5, 5, 7, true) &&
                !AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 5, 5, 0, true),
                "without option 1, in shadow, or nothing answering: never");
        }

        static void Gate ()
        {
            bool same = true;
            foreach (int o in new[] { 0, 1 })
                for (int ans = 0; ans < 8; ans++)
                    foreach (bool n in new[] { false, true })
                        foreach (bool b in new[] { false, true })
                            same &= AttitudeWrite.RollSurfaceGate (o, ans, n, false, false, b) ==
                                AttitudeWrite.RollSurfaceGate (o, ans, n);
            Check (same, "neither flag: exactly an earlier change's gate");
            Check (AttitudeWrite.RollSurfaceGate (1, 7, false, true, false, false),
                "256, surfaces free, share not bounded: the roll goes back to the AutoPilot");
            Check (!AttitudeWrite.RollSurfaceGate (1, 7, false, true, false, true),
                "256, surfaces free, share bounded: the loop keeps its roll");
            Check (AttitudeWrite.RollSurfaceGate (1, 0, true, false, true, false),
                "128, a fin engaged without its roll row, share not bounded: held back even with the others neutral");
            Check (!AttitudeWrite.RollSurfaceGate (1, 0, true, false, true, true), "128, share bounded: written");
            Check (AttitudeWrite.RollSurfaceGate (1, 7, false, false, true, true),
                "128 without 256: an un-neutralized un-engaged surface still holds the roll back");
        }

        // ------------------------------------------------------------------ sequences

        /// <summary>
        /// The coast after the boostback: the AutoPilot writes pitch/yaw, the loop the roll. Option 1, armed loop,
        /// fins answering the three axes. `lastAxes` is what the loop's link wrote at the previous step.
        /// </summary>
        static void CoastSequence ()
        {
            // Before (no flag): the last boostback step wrote pitch/yaw, then the roll alone keeps them neutral.
            int last = 5;
            int neutralSteps = 0;
            for (int step = 0; step < 50; step++) {
                bool n = AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 0, last, 7);
                bool gate = AttitudeWrite.RollSurfaceGate (1, 7, n);
                if (n)
                    neutralSteps++;
                last = gate ? 0 : 2;
            }
            Check (neutralSteps == 50, "without the flags: the lock of an earlier change, neutral at every step");

            // 256, high in the coast (share bounded): one step neutral (pitch/yaw last written), then free, roll kept.
            foreach (bool bounded in new[] { true, false }) {
                last = 5;
                neutralSteps = 0;
                int rollWritten = 0;
                for (int step = 0; step < 50; step++) {
                    bool n = AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 0, last, 7, true);
                    bool gate = AttitudeWrite.RollSurfaceGate (1, 7, n, true, false, bounded);
                    if (n)
                        neutralSteps++;
                    if (!gate)
                        rollWritten++;
                    last = gate ? 0 : 2;
                }
                Check (neutralSteps == 1, "256: neutral only the step after the boostback's pitch/yaw (" +
                    (bounded ? "bounded" : "not bounded") + ")");
                Check (bounded ? rollWritten == 50 : rollWritten == 1,
                    bounded ? "256, share bounded: the loop's roll held at every step (a pointed roll stays held)"
                        : "256, share not bounded: the roll goes back to the AutoPilot, the fins free");
            }
        }

        /// <summary>
        /// The descent of 104414 replayed through the rules: the loop writes the three axes; kappa proven on pitch
        /// and yaw. Without the flag no fin is engaged and all are neutral; with 128 they are engaged on pitch/yaw,
        /// the roll goes to the AutoPilot (share 332 %), and the loop still owns what they need.
        /// </summary>
        static void DescentSequence ()
        {
            int contributed = 7, commanded = 7, proven = 7, kappaProven = 5;
            int rowsBefore = SurfaceModel.EngagedRows (contributed, proven, kappaProven, 0, false);
            Check (rowsBefore == 0 && AttitudeWrite.NeutralizeSurfaces (1, Armed, Earlyish, 5, 7, 7),
                "without the flag: not engaged, neutral (the loop writes pitch/yaw)");
            int rows = SurfaceModel.EngagedRows (contributed, proven, kappaProven, 0, true);
            Check (rows == 5 && SurfaceModel.PartialAdmissible (rows, contributed, commanded), "128: rows 5");
            int owned = 7;
            for (int step = 0; step < 5; step++) {
                bool engaged = SurfaceModel.Owned (SurfaceModel.NeededAxes (commanded | contributed, rows, true), owned);
                bool gate = AttitudeWrite.RollSurfaceGate (1, 0, true, false, engaged, false);
                Check (engaged, "128: engaged at step " + step + " (the loop owns pitch/yaw)");
                Check (gate, "128: the loop's roll held back at step " + step);
                owned = gate ? 5 : 7;
            }
        }
    }
}
