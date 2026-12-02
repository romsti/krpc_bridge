// the control surfaces whose command pushes against the vessel HELD NEUTRAL (attitude_surfaces_v1 mode flag 512,
// with the mount check's flag 64). The pure rules: SurfaceModel.ValidMode, OpposedVerdict, OpposedHeld,
// AttitudeWrite.HoldOpposedSurfaces; and, with them, what option 1's own rules see once the held surfaces answer nothing
// (NeutralizeSurfaces, RollSurfaceGate).
//
// A recorded flight (a heavy booster, fins mounted for the other flow): engaged by the DLL,
// corr(ctrl_roll, fins' torque) = +0.46; piloted by KSP (out, not neutralized), +0.96, the roll from -2 to +8.7 deg/s
// under a saturated command. The replica kept its roll gain +0.74 rad per unit while the roll column went from -216
// (boot) to +406 kN.m/rad (descent). With 64 alone such a fin is kept out of the law, and out it follows the served
// ctrlState whenever option 1 does not neutralize; with 512 it is held at every armed step. Writes nothing into the
// golden vectors.

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class OpposedHeldTests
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
                Console.WriteLine ("FAIL (opposed held): " + what);
            }
        }

        internal static int Run (out int checkCount)
        {
            Bits ();
            Verdict ();
            Held ();
            Step ();
            Descent ();
            checkCount = checks;
            return failures;
        }

        // ------------------------------------------------------------------ the bit and the mode rule

        static void Bits ()
        {
            Check (SurfaceModel.ModeFlagOpposedHeld == 512 && (SurfaceModel.ModeFlags & 512) == 512,
                "flag 512 among the mode flags");
            int older = SurfaceModel.ModeMask | SurfaceModel.ModeFlagNewtonMetres | SurfaceModel.ModeFlagKappa |
                SurfaceModel.ModeFlagKappaLeak | SurfaceModel.ModeFlagKappaInertia | SurfaceModel.ModeFlagOpposed |
                SurfaceModel.ModeFlagProvenRows | SurfaceModel.ModeFlagRollAloneFree;
            Check ((older & SurfaceModel.ModeFlagOpposedHeld) == 0, "flag 512 is a new bit");
            bool valid = true;
            foreach (int m in new[] { 64 + 512 + 1, 64 + 512 + 2, 64 + 512 + 2 + 4 + 8, 64 + 512 + 2 + 128 + 256,
                    1023 - 1 - 16 - 32 + 16 + 32 })
                valid &= SurfaceModel.ValidMode (m);
            Check (valid, "512 valid with 64 and the model on, with any valid flags");
            bool refused = true;
            foreach (int m in new[] { 512, 513, 514, 512 + 2 + 128, 576, 1024 + 64 + 2 })
                refused &= !SurfaceModel.ValidMode (m);
            Check (refused, "512 refused without 64, with mode 0; 1024 still refused");
            Check (SurfaceModel.ValidMode (66) && SurfaceModel.ValidMode (2 + 64 + 128 + 256) && SurfaceModel.ValidMode (14),
                "the modes without 512 are unchanged");
            Check (SurfaceModel.SanctionOpposedHeld == 1 << 21, "the held bit is 21 (2097152)");
            int sanctions = SurfaceModel.SanctionScaleX | SurfaceModel.SanctionScaleY | SurfaceModel.SanctionScaleZ |
                SurfaceModel.SanctionLag | SurfaceModel.SanctionIdentity | SurfaceModel.SanctionNotArmed |
                SurfaceModel.SanctionUnproven | SurfaceModel.SanctionKappaUnproven | SurfaceModel.SanctionKappaOut |
                SurfaceModel.SanctionNotOwned | SurfaceModel.SanctionOpposed;
            Check ((sanctions & SurfaceModel.SanctionOpposedHeld) == 0, "the held bit is a new bit");
            Check ((SurfaceModel.SanctionPerSurface & SurfaceModel.SanctionOpposedHeld) == 0,
                "the held bit is informational: not among the per-surface sanctions");
        }

        // ------------------------------------------------------------------ the verdict between captures

        static void Verdict ()
        {
            Check (SurfaceModel.OpposedVerdict (0, true, 2) == 2, "judged opposed on roll: the verdict is roll");
            Check (SurfaceModel.OpposedVerdict (2, false, 0) == 2, "not captured this time: the last verdict stands");
            Check (SurfaceModel.OpposedVerdict (2, true, 0) == 0, "judged and not opposed (the flow turned): released");
            Check (SurfaceModel.OpposedVerdict (5, true, 2) == 2, "judged again: the new axes replace the old ones");
            Check (SurfaceModel.OpposedVerdict (0, true, 15) == 7, "only the three axes");
            Check (SurfaceModel.OpposedVerdict (9, false, 3) == 1, "the last verdict, three axes only");
        }

        static void Held ()
        {
            Check (SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, 2, false), "flag, armed, roll opposed: held");
            Check (SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, 1, false), "pitch opposed only: held as a whole");
            Check (!SurfaceModel.OpposedHeld (false, SurfaceModel.ModeArmed, 7, false), "no flag: never held");
            Check (!SurfaceModel.OpposedHeld (true, SurfaceModel.ModeShadow, 7, false), "shadow: never held");
            Check (!SurfaceModel.OpposedHeld (true, SurfaceModel.ModeOff, 7, false), "off: never held");
            Check (!SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, 0, false), "not opposed: free");
            Check (!SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, 2, true), "engaged: never held by the verdict");
        }

        // ------------------------------------------------------------------ the step of the hold

        static void Step ()
        {
            int o1 = AttitudeWrite.OptionFamilyBlocking;
            Check (AttitudeWrite.HoldOpposedSurfaces (o1, Armed, Earlyish, true), "option 1, armed, Earlyish, flag: held");
            Check (!AttitudeWrite.HoldOpposedSurfaces (o1, Armed, Earlyish, false), "without the flag: never");
            Check (!AttitudeWrite.HoldOpposedSurfaces (0, Armed, Earlyish, true), "without option 1: never (its mechanics)");
            Check (!AttitudeWrite.HoldOpposedSurfaces (o1, AttitudeWrite.ModeShadow, Earlyish, true), "loop in shadow: never");
            Check (!AttitudeWrite.HoldOpposedSurfaces (o1, Armed, Earlyish + 1, true), "not at Earlyish: never");
            // Born closed: without the flag, for every option, mode and stage, nothing is held.
            bool closed = true;
            for (int options = 0; options < 4; options++)
                for (int mode = 0; mode < 3; mode++)
                    for (int stage = 0; stage < 4; stage++)
                        closed &= !AttitudeWrite.HoldOpposedSurfaces (options, mode, stage, false);
            Check (closed, "flag off: false everywhere");
        }

        // ------------------------------------------------------------------ an earlier change's descent, step by step

        /// <summary>
        /// The four fins of the hyper hope v2 in the descent: roll gain +0.74 rad per unit, column +406 kN.m/rad, the RCS
        /// giving -3e4 per unit. Option 1 on; the loop writes the roll alone (flag 256: no neutralization), then nothing
        /// (AutoPilot), then pitch/yaw. With 64 alone the fins answer the roll at the steps option 1 does not neutralize
        /// and gate the loop's roll; with 512 they answer nothing at any of them.
        /// </summary>
        static void Descent ()
        {
            int o1 = AttitudeWrite.OptionFamilyBlocking;
            var g = new double[3];
            var c = new SurfaceCommand {
                KRoll = -0.74 * 180.0 / Math.PI / 20.0, Range = 20.0, Authority = 100.0, Direction = 1.0, Speed = 30.0
            };
            var reference = new[] { -5.0e4, -3.0e4, -5.0e4 };
            int axesNow = SurfaceModel.OpposedAxes (new[] { 0.0, 406.0, 0.0 }, c, reference, g);
            Check (axesNow == 2, "the descent's verdict: roll opposed");
            int verdict = 0;
            // Steps: (now written axes, last written axes) -- roll alone, nothing, nothing (not captured), pitch/yaw.
            int[][] steps = { new[] { 2, 2 }, new[] { 0, 2 }, new[] { 0, 0 }, new[] { 5, 0 } };
            bool[] captured = { true, true, false, true };
            int answeringAll = 2;                // the fins answer the roll (the only surfaces)
            for (int k = 0; k < steps.Length; k++) {
                verdict = SurfaceModel.OpposedVerdict (verdict, captured [k], axesNow);
                bool held = SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, verdict, false) &&
                    AttitudeWrite.HoldOpposedSurfaces (o1, Armed, Earlyish, true);
                // 64 alone: they answer the roll; with 512 they answer nothing (ClassifySurfaces skips them).
                int answeringOld = answeringAll, answeringNew = held ? 0 : answeringAll;
                bool neutralizeOld = AttitudeWrite.NeutralizeSurfaces (o1, Armed, Earlyish, steps [k][0], steps [k][1],
                    answeringOld, true);
                bool neutralizeNew = AttitudeWrite.NeutralizeSurfaces (o1, Armed, Earlyish, steps [k][0], steps [k][1],
                    answeringNew, true);
                bool freeOld = !neutralizeOld;                       // 64 alone: the fins follow the served roll
                bool freeNew = !neutralizeNew && !held;              // 512: held by the verdict when not by option 1
                Check (held, "step " + k + ": held by the verdict");
                Check (!freeNew, "step " + k + ": with 512 the fins never follow the served ctrlState");
                if (k < 3)
                    Check (freeOld, "step " + k + ": with 64 alone the fins follow the served roll (an earlier change's +0.96)");
                bool gateOld = AttitudeWrite.RollSurfaceGate (o1, answeringOld, neutralizeOld);
                bool gateNew = AttitudeWrite.RollSurfaceGate (o1, answeringNew, neutralizeNew);
                Check (!gateNew, "step " + k + ": with 512 the held fins no longer hold the loop's roll back");
                if (k < 3)
                    Check (gateOld, "step " + k + ": with 64 alone the free fins hold the loop's roll back to the AutoPilot");
            }
            // The flow turns (nose first, column -216): judged again, released at the next capture.
            int ascent = SurfaceModel.OpposedAxes (new[] { 0.0, -216.0, 0.0 }, c, reference, g);
            verdict = SurfaceModel.OpposedVerdict (verdict, true, ascent);
            Check (ascent == 0 && verdict == 0 && !SurfaceModel.OpposedHeld (true, SurfaceModel.ModeArmed, verdict, false),
                "nose first the fins go with the RCS: released");
        }
    }
}
