using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using KRPC.Service.Attributes;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    public static partial class ControlService
    {
        /// <summary>
        /// born closed: arms NodeGuardV1, the watchdog of a node burn, on the vessel the v2 authority drives.
        /// token: the v2 token (AcquireControl). vesselPersistentId: decimal string, the loaded active vessel the
        /// token drives. dvTarget (m/s, at least 0): the delta-v to integrate before the cut. direction (unit to
        /// 1e-3) in frame 0, the main body's non-rotating frame (the only one). coneDeg: half angle allowed between
        /// the held engines' thrust axis and the direction. deadlineUt: game time limit. heartbeatTicks (1-500):
        /// physics steps without a heartbeat before the cut, also the steps out of the cone. rcsAxesMask (0-7):
        /// translation axes the cut holds at 0 (1 forward, 2 right, 4 up). sequence: strictly increasing per token.
        /// Arming again replaces the contract and releases a hold. Returns [armed, tick_arm, reason] (layout
        /// node_guard_arm_v1): reason 0 armed, 1 sequence not newer (the contract in place unchanged).
        /// </summary>
        [KRPCProcedure]
        public static IList<double> ArmNodeGuardV1 (string token, string vesselPersistentId, double dvTarget,
            double directionX, double directionY, double directionZ, int frame, double coneDeg, double deadlineUt,
            int heartbeatTicks, int rcsAxesMask, int sequence)
        {
            return NodeGuardV1.Arm (token, vesselPersistentId, dvTarget, directionX, directionY, directionZ, frame,
                coneDeg, deadlineUt, heartbeatTicks, rcsAxesMask, sequence);
        }

        /// <summary>
        /// the client's heartbeat for the armed contract of this token and sequence. An accepted v2 frame of
        /// the same token counts as one too. Returns [ok, tick, dv_integrated] (layout node_guard_beat_v1): ok 0
        /// when no contract of that token and sequence is armed (cut, replaced, never armed). Never throws on a
        /// stale token.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> HeartbeatNodeGuardV1 (string token, int sequence)
        {
            return NodeGuardV1.Heartbeat (token, sequence);
        }

        /// <summary>
        /// disarms the contract of this token (no cut: nothing written) and releases the translation hold a
        /// cut left. The token of the contract is enough, even after the v2 authority is gone. Returns [ok, tick,
        /// dv_integrated] (layout node_guard_beat_v1): ok 0 when that token has no contract and no hold.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> DisarmNodeGuardV1 (string token)
        {
            return NodeGuardV1.Disarm (token);
        }

        /// <summary>
        /// read-only: the contract of NodeGuardV1 for this vessel (decimal persistentId; empty: the last
        /// contract whatever its vessel), layout node_guard_state_v1: armed, tick_arm, tick_cut, reason_code (0
        /// armed, 1 dv reached, 2 deadline, 3 cone, 4 heartbeat, 5 vessel, 6 lease, 7 disarmed, -1 none),
        /// dv_integrated, dv_target, ut_cut, max_cone_deg, then the contract and the measurement. Streamable.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> NodeGuardStateV1 (string vesselPersistentId)
        {
            return NodeGuardV1.State (vesselPersistentId);
        }
    }

    /// <summary>
    /// NodeGuardV1, the game side (the pure contract is Model/NodeGuard.cs). One contract at a time, on the
    /// vessel the v2 authority drives (the active one), armed by the client with the v2 token and run by
    /// <see cref="Actuation.Pump"/> at every physics step (after this step's frame, before what observes).
    ///
    /// BORN CLOSED: without a call to ArmNodeGuardV1 every hook returns at once (no read, no write, no hook in the
    /// fly-by-wire chain): the bridge behaves byte for byte as before (proven by a replay against the build before).
    ///
    /// What a cut does, at the step it is decided (never a re-ignition, never a command of attitude or throttle):
    ///   * every engine held by the v2 lease: independent throttle 0 (the lease left as it is);
    ///   * the main throttle at 0 (FlightInputHandler.state and this step's ctrlState) when the vessel is the
    ///     active one: an engine handed back by its lease (expiry, release, topology change) follows it, and kRPC
    ///     only writes it again when the client sets Control.throttle;
    ///   * the v2 frame queued under the token dropped (control_status_v2 result -6): it would re-light;
    ///   * the translation axes of rcs_axes_mask HELD at 0: kRPC re-adds its stored Control.forward/right/up at
    ///     every step (PilotAddon.OnFlyByWire, decompiled through ksp_knowledge), so one write would not last.
    ///     A link of the vessel's fly-by-wire chain, placed right AFTER kRPC's, zeroes those axes until the
    ///     client arms again or disarms (or the vessel is gone, or the scene changes). AttitudeV1's link stays
    ///     last (its own translation writes, under its own lease, come after ours);
    ///   * an event node_guard.cut on the event bus V2 (value: dv_integrated; detail: reason, tick, sequence).
    /// </summary>
    internal static class NodeGuardV1
    {
        internal const string EventKind = "node_guard.cut";

        static NodeGuardContract contract;
        static string contractToken;
        static Vessel contractVessel;
        static CelestialBody contractBody;
        // Sequence rule: strictly increasing per token (a new token starts again).
        static string lastArmToken;
        static int lastArmSequence;

        // The translation hold left by a cut.
        static Vessel holdVessel;
        static int holdMask;
        static long holdWrites;
        static FlightInputCallback holdCallback;
        static Delegate holdChainSeen;

        static readonly NodeGuardSample sample = new NodeGuardSample ();
        static readonly List<ModuleEngines> enginesScratch = new List<ModuleEngines> ();

        // ------------------------------------------------------------------ RPCs

        internal static IList<double> Arm (string token, string vesselPersistentId, double dvTarget,
            double dx, double dy, double dz, int frame, double coneDeg, double deadlineUt, int heartbeatTicks,
            int rcsAxesMask, int sequence)
        {
            Actuation.RequireControllerToken (token);
            uint pid = VesselLookup.ParsePersistentId (vesselPersistentId);
            var vessel = FlightGlobals.ActiveVessel;
            if (vessel == null || !vessel.loaded || vessel.packed || vessel.persistentId != pid ||
                    Actuation.ControllerVesselPid != pid)
                throw new InvalidOperationException (BridgeErrors.Tag (BridgeErrors.NotLoaded,
                    "vessel " + vesselPersistentId + " is not the loaded, unpacked active vessel the v2 token drives"));
            if (frame != NodeGuard.FrameBodyNonRotating)
                throw new ArgumentException (BridgeErrors.Tag (BridgeErrors.UnsupportedMode,
                    "frame " + frame + " : seul 0 (repere non tournant du corps) est servi"), nameof (frame));
            string invalid = NodeGuard.ValidateArm (dvTarget, dx, dy, dz, coneDeg, deadlineUt, heartbeatTicks,
                rcsAxesMask, sequence);
            if (invalid != null)
                throw new ArgumentException (invalid);
            long tick = Actuation.CurrentPhysicsTick;
            if (token == lastArmToken && sequence <= lastArmSequence)
                return NodeGuard.ArmReply (false, tick, NodeGuard.ArmSequenceNotNewer);

            // Arming again replaces the contract (no cut recorded) and releases a hold of an earlier cut.
            ReleaseHold ();
            lastArmToken = token;
            lastArmSequence = sequence;
            contractToken = token;
            contractVessel = vessel;
            contractBody = vessel.mainBody;
            contract = NodeGuard.NewContract (sequence, pid, dvTarget, dx, dy, dz, coneDeg, deadlineUt,
                heartbeatTicks, rcsAxesMask, tick, Ut ());
            // The baseline: the state the vessel has now (the first step integrates from it).
            sample.Ut = Ut ();
            if (ReadState (vessel, sample))
                contract.Integrate (sample);
            return NodeGuard.ArmReply (true, tick, NodeGuard.ArmAccepted);
        }

        internal static IList<double> Heartbeat (string token, int sequence)
        {
            long tick = Actuation.CurrentPhysicsTick;
            bool ok = contract != null && token != null && token == contractToken && contract.Beat (sequence, tick);
            return NodeGuard.BeatReply (ok, tick, contract);
        }

        internal static IList<double> Disarm (string token)
        {
            long tick = Actuation.CurrentPhysicsTick;
            if (contract == null || token == null || token != contractToken)
                return NodeGuard.BeatReply (false, tick, null);
            bool any = contract.Armed || holdVessel != null;
            if (contract.Armed)
                contract.MarkCut (NodeGuard.ReasonDisarmed, tick, Ut ());
            ReleaseHold ();
            return NodeGuard.BeatReply (any, tick, contract);
        }

        internal static IList<double> State (string vesselPersistentId)
        {
            long tick = Actuation.CurrentPhysicsTick;
            var c = contract;
            if (c != null && !string.IsNullOrEmpty (vesselPersistentId) &&
                    VesselLookup.ParsePersistentId (vesselPersistentId) != c.VesselPid)
                c = null;
            return NodeGuard.StateRow (c, tick, holdVessel != null ? holdMask : 0, holdWrites);
        }

        // ------------------------------------------------------------------ hooks of Actuation

        /// <summary>One physics step (Actuation.PumpInWindow). Returns at once without a contract or a hold.</summary>
        internal static void Pump (Vessel vessel, long tick)
        {
            if ((contract == null || !contract.Armed) && holdVessel == null)
                return;
            try {
                if (contract != null && contract.Armed) {
                    Sample (vessel, tick);
                    int reason = contract.Step (sample);
                    if (reason != 0)
                        Cut (reason, vessel, tick);
                }
                MaintainHold ();
            } catch (Exception exc) {
                BridgeLog.Error ("NodeGuardV1: " + exc.Message);
            }
        }

        /// <summary>A v2 frame accepted under this token: a heartbeat of the armed contract.</summary>
        internal static void OnFrameAccepted (string token)
        {
            if (contract == null || !contract.Armed || token == null || token != contractToken)
                return;
            contract.LastBeatTick = Actuation.CurrentPhysicsTick;
        }

        /// <summary>The v2 authority of this token goes (release, expiry, topology, scene): C6 at once.</summary>
        internal static void OnControllerCleared (string token)
        {
            if (contract == null || !contract.Armed || token == null || token != contractToken)
                return;
            try {
                Cut (NodeGuard.ReasonLease, FlightGlobals.ActiveVessel, Actuation.CurrentPhysicsTick);
            } catch (Exception exc) {
                BridgeLog.Error ("NodeGuardV1 (bail): " + exc.Message);
            }
        }

        /// <summary>Leaving the flight: an armed contract ends on C5 (nothing written), the hold is released.</summary>
        internal static void ResetForScene ()
        {
            if (contract == null && holdVessel == null)
                return;
            try {
                if (contract != null && contract.Armed) {
                    contract.MarkCut (NodeGuard.ReasonVessel, Actuation.CurrentPhysicsTick, Ut ());
                    Record (contract);
                }
                ReleaseHold ();
            } catch (Exception exc) {
                BridgeLog.Error ("NodeGuardV1 (scene): " + exc.Message);
            }
            contractVessel = null;
            contractBody = null;
        }

        // ------------------------------------------------------------------ the step

        static void Sample (Vessel vessel, long tick)
        {
            var s = sample;
            s.Tick = tick;
            s.Ut = Ut ();
            s.NominalDt = TimeWarp.fixedDeltaTime;
            s.VesselOk = vessel != null && vessel.loaded && !vessel.packed &&
                vessel.persistentId == contract.VesselPid && ReferenceEquals (vessel.mainBody, contractBody);
            s.LeaseOk = Actuation.ControllerHolds (contractToken);
            s.StateValid = false;
            s.EngineOn = false;
            s.ConeNowDeg = double.NaN;
            if (!s.VesselOk)
                return;
            ReadState (vessel, s);
            ReadThrustAxis (s);
        }

        /// <summary>
        /// The measured state, as kRPC defines it: Vessel.velocity in CelestialBody.non_rotating_reference_frame is
        /// Rotation^-1 (orbit.GetVel() - body velocity), the frame's axes Planetarium.right/up/forward (kRPC 0.7
        /// ReferenceFrame, decompiled); the body's own velocity is a constant of the frame and cancels in the
        /// difference. Position: CoMD - body.position. Dated by OrbitDriver.lastTrackUT, the game time of the state
        /// the orbit was last tracked from (a step without a new state is not integrated).
        /// </summary>
        static bool ReadState (Vessel vessel, NodeGuardSample s)
        {
            s.StateValid = false;
            if (vessel == null)
                return false;
            var body = vessel.mainBody;
            var orbit = vessel.orbit;
            var driver = vessel.orbitDriver;
            if (body == null || orbit == null || driver == null || Planetarium.fetch == null)
                return false;
            if (contractBody == null)
                contractBody = body;
            Vector3d right = Planetarium.right;
            Vector3d up = Planetarium.up;
            Vector3d forward = Planetarium.forward;
            Vector3d v = orbit.GetVel ();
            Vector3d com = vessel.CoMD;
            Vector3d centre = body.position;
            double rx = com.x - centre.x, ry = com.y - centre.y, rz = com.z - centre.z;
            s.V [0] = v.x * right.x + v.y * right.y + v.z * right.z;
            s.V [1] = v.x * up.x + v.y * up.y + v.z * up.z;
            s.V [2] = v.x * forward.x + v.y * forward.y + v.z * forward.z;
            s.R [0] = rx * right.x + ry * right.y + rz * right.z;
            s.R [1] = rx * up.x + ry * up.y + rz * up.z;
            s.R [2] = rx * forward.x + ry * forward.y + rz * forward.z;
            s.Mu = body.gravParameter;
            s.StateUt = driver.lastTrackUT;
            s.StateValid = true;
            return true;
        }

        /// <summary>
        /// The thrust axis of the held engines (KSP: each thrust transform pushes along -forward with
        /// finalThrust x its multiplier, ModuleEngines decompiled), its angle to the direction (world).
        /// </summary>
        static void ReadThrustAxis (NodeGuardSample s)
        {
            Actuation.HeldEngines (enginesScratch);
            double fx = 0.0, fy = 0.0, fz = 0.0, total = 0.0;
            for (int i = 0; i < enginesScratch.Count; i++) {
                var engine = enginesScratch [i];
                if (engine == null || engine.thrustTransforms == null || !(engine.finalThrust > 0f))
                    continue;
                for (int t = 0; t < engine.thrustTransforms.Count; t++) {
                    var transform = engine.thrustTransforms [t];
                    if (transform == null)
                        continue;
                    float multiplier = 1f;
                    if (engine.thrustTransformMultipliers != null && t < engine.thrustTransformMultipliers.Count)
                        multiplier = engine.thrustTransformMultipliers [t];
                    double k = (double)engine.finalThrust * multiplier;
                    Vector3 f = transform.forward;
                    fx -= k * f.x;
                    fy -= k * f.y;
                    fz -= k * f.z;
                    total += k;
                }
            }
            enginesScratch.Clear ();
            if (!(total > 0.0) || Planetarium.fetch == null)
                return;
            var d = contract.Direction;
            Vector3d right = Planetarium.right;
            Vector3d up = Planetarium.up;
            Vector3d forward = Planetarium.forward;
            double wx = d [0] * right.x + d [1] * up.x + d [2] * forward.x;
            double wy = d [0] * right.y + d [1] * up.y + d [2] * forward.y;
            double wz = d [0] * right.z + d [1] * up.z + d [2] * forward.z;
            s.EngineOn = true;
            s.ConeNowDeg = NodeGuard.AngleDeg (fx, fy, fz, wx, wy, wz);
        }

        // ------------------------------------------------------------------ the cut

        static void Cut (int reason, Vessel vessel, long tick)
        {
            var c = contract;
            c.MarkCut (reason, tick, Ut ());
            // Engines: the held throttles at 0, the queued frame of the token dropped.
            c.EnginesCut = Actuation.CutHeldThrottles ();
            Actuation.DropPendingFrame (contractToken);
            // The main throttle at 0 on the CONTRACT's vessel, never another (an engine handed back by its lease
            // follows it): its ctrlState, and FlightInputHandler.state when it is the active vessel.
            var own = contractVessel;
            if (own != null && own.loaded) {
                if (own.ctrlState != null)
                    own.ctrlState.mainThrottle = 0f;
                if (ReferenceEquals (own, FlightGlobals.ActiveVessel) && FlightInputHandler.state != null)
                    FlightInputHandler.state.mainThrottle = 0f;
                c.MainThrottleZeroed = true;
            }
            // Translation: held at 0 on the contract's vessel.
            if (c.RcsAxesMask != 0 && own != null && own.loaded)
                EngageHold (own, c.RcsAxesMask);
            Record (c);
        }

        static void Record (NodeGuardContract c)
        {
            EventBus.RecordV2 (EventKind, -1, c.VesselPid, 0u, 0u, c.DvIntegrated,
                "reason=" + c.Reason + " tick=" + c.TickCut + " seq=" + c.Sequence);
        }

        // ------------------------------------------------------------------ the translation hold

        static void EngageHold (Vessel vessel, int mask)
        {
            if (!ReferenceEquals (holdVessel, vessel))
                ReleaseHold ();
            holdVessel = vessel;
            holdMask = mask;
            if (holdCallback == null)
                holdCallback = new FlightInputCallback (OnHoldFlyByWire);
            ZeroAxes (vessel.ctrlState, mask);
            holdChainSeen = null;
            MaintainHold ();
        }

        /// <summary>
        /// Keeps the hold's link right after kRPC's (AttitudeWrite.IsKrpcPilot) in the hold vessel's chain; the
        /// chain is re-read only when its delegate object changes. Releases the hold when the vessel is gone.
        /// </summary>
        static void MaintainHold ()
        {
            var vessel = holdVessel;
            if (ReferenceEquals (vessel, null))
                return;
            if (vessel == null || !vessel.loaded) {
                ReleaseHold ();
                return;
            }
            Delegate chain = vessel.OnFlyByWire;
            if (chain != null && ReferenceEquals (chain, holdChainSeen))
                return;
            Delegate[] list = chain == null ? new Delegate[0] : chain.GetInvocationList ();
            int own = -1, krpc = -1;
            for (int i = 0; i < list.Length; i++) {
                if (list [i].Equals (holdCallback))
                    own = i;
                else if (AttitudeWrite.IsKrpcPilot (list [i]))
                    krpc = i;
            }
            if (own < 0 || (krpc >= 0 && own < krpc)) {
                var rebuilt = new List<Delegate> (list.Length + 1);
                for (int i = 0; i < list.Length; i++) {
                    if (i == own)
                        continue;
                    rebuilt.Add (list [i]);
                    if (i == krpc)
                        rebuilt.Add (holdCallback);
                }
                if (krpc < 0)
                    rebuilt.Add (holdCallback);
                vessel.OnFlyByWire = (FlightInputCallback)Delegate.Combine (rebuilt.ToArray ());
            }
            holdChainSeen = vessel.OnFlyByWire;
        }

        static void ReleaseHold ()
        {
            var vessel = holdVessel;
            holdVessel = null;
            // A destroyed vessel (Unity null) takes its chain with it: nothing to remove.
            holdMask = 0;
            holdChainSeen = null;
            if (vessel == null || holdCallback == null)
                return;
            try {
                vessel.OnFlyByWire = (FlightInputCallback)Delegate.Remove (vessel.OnFlyByWire, holdCallback);
            } catch (Exception exc) {
                BridgeLog.Error ("NodeGuardV1: retrait du fly-by-wire: " + exc.Message);
            }
        }

        /// <summary>Our link: the held axes at 0. Never throws (an exception would stop the chain).</summary>
        static void OnHoldFlyByWire (FlightCtrlState state)
        {
            try {
                if (state == null || holdVessel == null || holdMask == 0)
                    return;
                ZeroAxes (state, holdMask);
                holdWrites++;
            } catch (Exception) {
            }
        }

        /// <summary>kRPC: forward = -Z, right = -X, up = Y (PilotAddon.ControlInputs, decompiled).</summary>
        static void ZeroAxes (FlightCtrlState state, int mask)
        {
            if (state == null)
                return;
            if ((mask & NodeGuard.RcsForward) != 0)
                state.Z = 0f;
            if ((mask & NodeGuard.RcsRight) != 0)
                state.X = 0f;
            if ((mask & NodeGuard.RcsUp) != 0)
                state.Y = 0f;
        }

        static double Ut ()
        {
            return Planetarium.fetch != null ? Planetarium.GetUniversalTime () : double.NaN;
        }
    }
}
