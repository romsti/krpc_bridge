using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// conn.control.mount_check_v1, the game side: reads every ModuleControlSurface of a
    /// loaded vessel into the replica's inputs (the command law of FillCommand, the module's constants and
    /// geometry of FillFlow) with an AXIAL flow of one pascal instead of the module's own nVel and Q, and
    /// publishes, per surface, the sign of command -> deflection -> torque nose first and engines first
    /// (Model/MountCheck.cs). Read-only: nothing is written, nothing is armed, the vessel need not be the
    /// active one nor armed; the protected members are READ through the same getters as SurfaceModelV1.
    ///
    /// Identity of a surface: the part's flightID (what kRPC's Part is built on, and what conn.ident gives
    /// for a kRPC Part: part_flight_ids) and its persistentId (what surface_model_v1 names; conn.ident
    /// part_persistent_ids gives it for a kRPC Part), plus the module's index in the part's Modules.
    /// </summary>
    internal static partial class AttitudeV1
    {
        static readonly SurfaceCommand mountCommand = new SurfaceCommand ();
        static readonly SurfaceRecord mountRecord = new SurfaceRecord ();
        static readonly double[] mountNose = new double[3], mountGain = new double[3], mountGainRad = new double[3];
        static readonly double[] mountColumn = new double[3], mountTorque = new double[3];
        static readonly double[] mountSenseNose = new double[3], mountSenseEngines = new double[3];

        /// <summary>
        /// The answer (see docs/services/mount_check_v1.md). "" = the active vessel. `mach` NaN or negative: each
        /// part's own machNumber now.
        /// </summary>
        internal static IList<double> MountCheckRead (string persistentId, double mach)
        {
            Vessel v;
            uint pid;
            if (string.IsNullOrEmpty (persistentId)) {
                v = FlightGlobals.ActiveVessel;
                pid = v != null ? v.persistentId : 0u;
                if (v != null && !v.loaded)
                    v = null;
            } else {
                pid = VesselLookup.ParsePersistentId (persistentId);
                v = VesselLookup.FindLoaded (pid);
            }
            var reference = v != null ? v.ReferenceTransform : null;
            var rows = new List<double> ();
            int count = 0, againstNose = 0, againstEngines = 0;
            if (v != null && reference != null) {
                bool complete = SurfaceReflectionComplete ();
                Vector3 com = v.CurrentCoM;
                Vector3 up = reference.up;
                mountNose [0] = up.x;
                mountNose [1] = up.y;
                mountNose [2] = up.z;
                for (int p = 0; p < v.parts.Count; p++) {
                    var part = v.parts [p];
                    if (part == null)
                        continue;
                    for (int m = 0; m < part.Modules.Count; m++) {
                        var s = part.Modules [m] as ModuleControlSurface;
                        if (s == null)
                            continue;
                        int against = MountRow (s, part, m, complete, reference, com, mach, rows);
                        if ((against & 1) != 0)
                            againstNose++;
                        if ((against & 2) != 0)
                            againstEngines++;
                        count++;
                    }
                }
            }
            var o = new List<double> (MountCheck.HeaderStride + rows.Count);
            o.Add (MountCheck.Protocol);
            o.Add (MountCheck.Schema);
            o.Add (pid);
            o.Add (v != null && reference != null ? 1.0 : 0.0);
            o.Add (MountUt ());
            o.Add (double.IsNaN (mach) || mach < 0.0 ? double.NaN : mach);
            o.Add (MountCheck.ReferencePressurePa);
            o.Add (SurfaceModel.StockCommandSign);
            o.Add (count);
            o.Add (MountCheck.RowStride);
            o.Add (againstNose);
            o.Add (againstEngines);
            o.AddRange (rows);
            return o;
        }

        /// <summary>
        /// One surface's row (MountCheck.RowStride values). Returns bit 0 when it pushes against the command
        /// on an axis nose first, bit 1 engines first.
        /// </summary>
        static int MountRow (ModuleControlSurface s, Part part, int moduleIndex, bool complete, Transform reference,
            Vector3 com, double mach, List<double> o)
        {
            int start = o.Count;
            int reasons;
            try {
                reasons = StaticReasons (s);
            } catch {
                reasons = SurfaceModel.ReasonReflection;
            }
            var baseT = complete ? getBaseTransform (s) : null;
            bool geometry = complete && baseT != null && getCtrlSurface (s) != null;
            double direction = complete ? getDirection (s) : double.NaN;
            o.Add (part.flightID);
            o.Add (part.persistentId);
            o.Add (moduleIndex);
            o.Add (reasons == 0 ? SurfaceModel.StatusExact : SurfaceModel.StatusUnmodeled);
            o.Add (reasons);
            o.Add (AttitudeGeometry.SurfaceAnsweredAxes (s));
            o.Add (s.ignorePitch ? 1.0 : 0.0);
            o.Add (s.ignoreRoll ? 1.0 : 0.0);
            o.Add (s.ignoreYaw ? 1.0 : 0.0);
            o.Add (s.moduleIsEnabled ? 1.0 : 0.0);
            o.Add (direction);
            o.Add (s.ctrlSurfaceRange * Math.PI / 180.0);
            o.Add (s.authorityLimiter);
            o.Add (s.deploy ? 1.0 : 0.0);
            o.Add (part.ShieldedFromAirstream ? 1.0 : 0.0);
            int against = 0;
            if (!geometry) {
                o.Add (double.NaN);         // com below
                for (int k = 0; k < 3 + 2 * 9 + 1; k++)
                    o.Add (double.NaN);
                return against;
            }
            double partMach = double.IsNaN (mach) || mach < 0.0 ? part.machNumber : mach;
            FillCommand (mountCommand, s, baseT, reference, com, double.IsNaN (direction) ? 1.0 : direction);
            MountCheck.LinearGain (mountCommand, mountGain);
            o.Add (mountCommand.Flip ? 1.0 : 0.0);
            // The gain in rad of deflection per unit of command (the module's is in degrees).
            for (int a = 0; a < 3; a++) {
                mountGainRad [a] = mountGain [a] * Math.PI / 180.0;
                o.Add (mountGainRad [a]);
            }
            FillMountFlow (mountRecord.Flow, s, baseT, part, com);
            mountRecord.Curves.Module = s;
            SetBodyInverse (reference.rotation);
            if (MountFlow (MountCheck.SenseNoseFirst, partMach, mountSenseNose, o) != 0)
                against |= 1;
            if (MountFlow (MountCheck.SenseEnginesFirst, partMach, mountSenseEngines, o) != 0)
                against |= 2;
            o.Add (MountCheck.Flips (mountSenseNose, mountSenseEngines));
            if (o.Count - start != MountCheck.RowStride)
                throw new InvalidOperationException ("mount_check_v1: row of " + (o.Count - start) + " values");
            return against;
        }

        /// <summary>One flow's block (9 values): column x y z (N.m/rad per Pa, body), torque per command, sense.</summary>
        static int MountFlow (double sense, double mach, double[] senseOut, List<double> o)
        {
            var f = mountRecord.Flow;
            if (!MountCheck.SetAxialFlow (f, mountNose, sense, mach)) {
                for (int k = 0; k < 9; k++)
                    o.Add (double.NaN);
                for (int a = 0; a < 3; a++)
                    senseOut [a] = double.NaN;
                return 0;
            }
            SurfaceModel.Column (f, mountRecord.Curves, 0.0, mountColumn);
            BodyExact (mountColumn);
            // KSP's forces are kN: N.m per degree x 1000, then per radian.
            for (int a = 0; a < 3; a++)
                mountColumn [a] *= SurfaceModel.NewtonPerKilonewton * 180.0 / Math.PI;
            // The column per rad times the gain in rad per unit: N.m per unit of command.
            int against = MountCheck.Sense (mountColumn, mountGainRad, SurfaceModel.StockCommandSign, mountTorque,
                senseOut);
            for (int a = 0; a < 3; a++)
                o.Add (mountColumn [a]);
            for (int a = 0; a < 3; a++)
                o.Add (mountTorque [a]);
            for (int a = 0; a < 3; a++)
                o.Add (senseOut [a]);
            return against;
        }

        /// <summary>FillFlow's constants and geometry (world), the flow left to MountCheck.SetAxialFlow.</summary>
        static void FillMountFlow (SurfaceFlow f, ModuleControlSurface s, Transform baseT, Part part, Vector3 com)
        {
            f.Area = s.ctrlSurfaceArea;
            f.LiftCoeff = s.deflectionLiftCoeff;
            f.LiftMultiplier = PhysicsGlobals.LiftMultiplier;
            f.DragMultiplier = PhysicsGlobals.LiftDragMultiplier;
            f.PerpendicularOnly = s.perpendicularOnly;
            f.Omnidirectional = s.omnidirectional;
            f.UseDrag = s.useInternalDragModel;
            f.NodeBlocked = false;
            Vector3 axis;
            if (s.transformDir == ModuleLiftingSurface.TransformDir.Z)
                axis = baseT.forward;
            else if (s.transformDir == ModuleLiftingSurface.TransformDir.Y)
                axis = baseT.up;
            else
                axis = baseT.right;
            double sign = s.transformSign;
            f.LiftVector0 [0] = axis.x * sign;
            f.LiftVector0 [1] = axis.y * sign;
            f.LiftVector0 [2] = axis.z * sign;
            Vector3 hinge = baseT.rotation * Vector3.right;
            f.Hinge [0] = hinge.x;
            f.Hinge [1] = hinge.y;
            f.Hinge [2] = hinge.z;
            var partT = part.partTransform;
            Vector3 col = partT != null ? partT.TransformPoint (part.CoLOffset) : baseT.position;
            Vector3 cop = partT != null ? partT.TransformPoint (part.CoPOffset) : baseT.position;
            f.LeverLift [0] = col.x - com.x;
            f.LeverLift [1] = col.y - com.y;
            f.LeverLift [2] = col.z - com.z;
            f.LeverDrag [0] = cop.x - com.x;
            f.LeverDrag [1] = cop.y - com.y;
            f.LeverDrag [2] = cop.z - com.z;
        }

        static double MountUt ()
        {
            try {
                return Planetarium.fetch != null ? Planetarium.GetUniversalTime () : double.NaN;
            } catch (Exception) {
                return double.NaN;
            }
        }
    }
}
