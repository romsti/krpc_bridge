using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// T-sol-0 order probe: which of the TimingManager stages, the Actuators watcher and
    /// the vessel's fly-by-wire chain run first inside one physics step, and what each of
    /// them sees (tick counters, UT, served ctrlState, first gimbal, first engine thrust,
    /// angular velocity). Read-only: the fly-by-wire hook only reads ctrlState.
    /// </summary>
    internal static class AttitudeProbe
    {
        internal const int StagePrecalc = 1;
        internal const int StageEarlyish = 2;
        internal const int StageNormal = 3;
        internal const int StageFlightIntegrator = 4;
        internal const int StageLate = 5;
        internal const int StageBetterLateThanNever = 6;
        internal const int StagePump = 7;
        internal const int StageFlyByWire = 8;
        internal const int RowStride = 13;
        const int MaxRows = 4000;

        static readonly TimingManager.UpdateAction precalc = () => Stamp (StagePrecalc);
        static readonly TimingManager.UpdateAction earlyish = () => Stamp (StageEarlyish);
        static readonly TimingManager.UpdateAction normal = () => Stamp (StageNormal);
        static readonly TimingManager.UpdateAction integrator = () => Stamp (StageFlightIntegrator);
        static readonly TimingManager.UpdateAction late = () => Stamp (StageLate);
        static readonly TimingManager.UpdateAction lateNever = () => Stamp (StageBetterLateThanNever);
        static readonly FlightInputCallback flyByWire = OnFlyByWire;

        static bool armed;
        static int framesLeft;
        static float lastFixedTime = float.NaN;
        static int frameIndex;
        static int sequenceInFrame;
        static Vessel hooked;
        static readonly List<double> rows = new List<double> ();

        internal static bool Start (int frames)
        {
            if (frames < 1 || frames > 300)
                throw new ArgumentOutOfRangeException (nameof (frames), "1 a 300 pas physiques");
            Stop ();
            rows.Clear ();
            framesLeft = frames;
            frameIndex = 0;
            sequenceInFrame = 0;
            lastFixedTime = float.NaN;
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.Precalc, precalc);
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.Earlyish, earlyish);
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.Normal, normal);
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.FlightIntegrator, integrator);
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.Late, late);
            TimingManager.FixedUpdateAdd (TimingManager.TimingStage.BetterLateThanNever, lateNever);
            var vessel = FlightGlobals.ActiveVessel;
            if (vessel != null) {
                vessel.OnFlyByWire += flyByWire;
                hooked = vessel;
            }
            armed = true;
            return true;
        }

        internal static void Stop ()
        {
            if (!armed)
                return;
            armed = false;
            try {
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.Precalc, precalc);
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.Earlyish, earlyish);
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.Normal, normal);
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.FlightIntegrator, integrator);
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.Late, late);
                TimingManager.FixedUpdateRemove (TimingManager.TimingStage.BetterLateThanNever, lateNever);
            } catch { }
            try {
                if (hooked != null)
                    hooked.OnFlyByWire -= flyByWire;
            } catch { }
            hooked = null;
        }

        static void OnFlyByWire (FlightCtrlState state)
        {
            Stamp (StageFlyByWire);
        }

        /// <summary>One row per stage call; a new Time.fixedTime opens a new physics step.</summary>
        internal static void Stamp (int stage)
        {
            if (!armed)
                return;
            try {
                float fixedTime = Time.fixedTime;
                if (!(fixedTime == lastFixedTime)) {
                    if (!float.IsNaN (lastFixedTime)) {
                        framesLeft--;
                        if (framesLeft <= 0) {
                            Stop ();
                            return;
                        }
                        frameIndex++;
                    }
                    lastFixedTime = fixedTime;
                    sequenceInFrame = 0;
                }
                if (rows.Count >= MaxRows * RowStride)
                    return;
                var vessel = FlightGlobals.ActiveVessel;
                double pitch = double.NaN, gimbalX = double.NaN, thrust = double.NaN,
                    omegaX = double.NaN, rcsSum = double.NaN;
                if (vessel != null && vessel.loaded) {
                    if (vessel.ctrlState != null)
                        pitch = vessel.ctrlState.pitch;
                    omegaX = vessel.angularVelocity.x;
                    FirstActuators (vessel, out gimbalX, out thrust, out rcsSum);
                }
                rows.Add (frameIndex);
                rows.Add (sequenceInFrame++);
                rows.Add (stage);
                rows.Add (fixedTime);
                rows.Add (Planetarium.GetUniversalTime ());
                rows.Add (Actuation.CurrentPhysicsTick);
                rows.Add (Time.frameCount);
                rows.Add (pitch);
                rows.Add (gimbalX);
                rows.Add (thrust);
                rows.Add (omegaX);
                rows.Add (rcsSum);
                rows.Add (Time.realtimeSinceStartup);
            } catch {
                // Pure observability.
            }
        }

        static void FirstActuators (Vessel vessel, out double gimbalX, out double thrust,
            out double rcsSum)
        {
            gimbalX = double.NaN;
            thrust = double.NaN;
            rcsSum = double.NaN;
            for (int p = 0; p < vessel.parts.Count; p++) {
                var part = vessel.parts [p];
                if (part == null)
                    continue;
                for (int m = 0; m < part.Modules.Count; m++) {
                    var module = part.Modules [m];
                    if (double.IsNaN (gimbalX)) {
                        var gimbal = module as ModuleGimbal;
                        if (gimbal != null)
                            gimbalX = gimbal.actuationLocal.x;
                    }
                    if (double.IsNaN (thrust)) {
                        var engine = module as ModuleEngines;
                        if (engine != null)
                            thrust = engine.finalThrust;
                    }
                    if (double.IsNaN (rcsSum)) {
                        var rcs = module as ModuleRCS;
                        if (rcs != null && rcs.thrustForces != null) {
                            double sum = 0.0;
                            for (int i = 0; i < rcs.thrustForces.Length; i++)
                                sum += rcs.thrustForces [i];
                            rcsSum = sum;
                        }
                    }
                }
                if (!double.IsNaN (gimbalX) && !double.IsNaN (thrust) && !double.IsNaN (rcsSum))
                    return;
            }
        }

        internal static IList<double> Read ()
        {
            var output = new List<double> (4 + rows.Count) {
                1.0,
                armed ? 1.0 : 0.0,
                rows.Count / RowStride,
                RowStride
            };
            output.AddRange (rows);
            return output;
        }
    }
}
