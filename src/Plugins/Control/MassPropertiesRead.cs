using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// conn.control.mass_properties_v1 (B-5), the game side: the centre of mass and the full inertia tensor of a
    /// loaded vessel, their rates under draining, and the two sides of every decoupler. The maths is pure
    /// (Model/MassProperties.cs). What is read, per part with a rigidbody (the parts KSP's own sums count,
    /// VesselPrecalculate.CalculatePhysicsStats): Part.physicsMass (t: the part, its resources and its physicsless
    /// children) at rb.worldCenterOfMass, and the rigidbody's own tensor (rb.inertiaTensor about
    /// rb.inertiaTensorRotation, t.m^2) turned into the body frame by rb.rotation. KSP's diagonal is replicated with
    /// its own terms (rb.mass at rb.position about CoMD, part.transform.rotation) to be checked against Vessel.MOI.
    ///
    /// The rates use the memory of the previous read of the same vessel (MassProperties.Memory): mono-flight, read
    /// only, nothing learned. Read-only towards the game: nothing is written, nothing is armed; the vessel need not
    /// be the active one.
    /// </summary>
    internal static class MassPropertiesRead
    {
        static readonly MassProperties.Memory memory = new MassProperties.Memory ();

        /// <summary>The answer (see docs/services/mass_properties_v1.md). "" = the active vessel. mode bit 1: the part rows.</summary>
        internal static IList<double> Read (string persistentId, int mode)
        {
            if ((mode & ~MassProperties.ModeMask) != 0)
                throw new ArgumentOutOfRangeException (nameof (mode), BridgeErrors.Tag (
                    BridgeErrors.UnsupportedMode, "bit 1 lignes par piece"));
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
            bool found = v != null && reference != null && v.parts != null;
            double ut = Ut ();

            var body = new MassProperties.Body ();
            var com = Nan (3);
            var tensor = Nan (6);
            var stockCom = Nan (3);
            var replica = Nan (3);
            double mass = double.NaN, dry = 0.0, resources = 0.0;
            int partCount = 0, physicsCount = 0;
            int ratesStatus = MassProperties.RatesNone;
            double dt = double.NaN, dmdt = double.NaN;
            var dcdt = Nan (3);
            var didt = Nan (6);
            var dcdm = Nan (3);
            var didm = Nan (6);
            var fdCom = Nan (3);
            var fdTensor = Nan (6);
            var decouplers = new List<double> ();
            var partRows = new List<double> ();
            int decouplerCount = 0, partRowCount = 0;
            double controlFlight = double.NaN, rootFlight = double.NaN;

            if (found) {
                var parts = v.parts;
                partCount = parts.Count;
                Quaternion inverse = Quaternion.Inverse (reference.rotation);
                Vector3 origin = reference.position;
                // Every part (the tree), the physical ones into the body.
                var index = new Dictionary<Part, int> ();
                for (int i = 0; i < parts.Count; i++)
                    if (parts [i] != null && !index.ContainsKey (parts [i]))
                        index [parts [i]] = i;
                var parent = new int[parts.Count];
                var bodyRow = new int[parts.Count];
                var own = new double[6];
                var ids = new List<uint> ();
                var massKg = new List<double> ();
                for (int i = 0; i < parts.Count; i++) {
                    var p = parts [i];
                    bodyRow [i] = -1;
                    parent [i] = -1;
                    if (p == null)
                        continue;
                    int k;
                    if (p.parent != null && index.TryGetValue (p.parent, out k))
                        parent [i] = k;
                    dry += p.mass * Frames.TonneToKilogram;
                    resources += p.GetResourceMass () * Frames.TonneToKilogram;
                    var rb = p.rb;
                    if (rb == null)
                        continue;
                    double m = p.physicsMass * Frames.TonneToKilogram;
                    Vector3 r = inverse * (rb.worldCenterOfMass - origin);
                    Quaternion q = inverse * rb.rotation * rb.inertiaTensorRotation;
                    Vector3 principal = rb.inertiaTensor;
                    MassProperties.RotateDiagonal (q.x, q.y, q.z, q.w, principal.x * Frames.TonneToKilogram,
                        principal.y * Frames.TonneToKilogram, principal.z * Frames.TonneToKilogram, own);
                    bodyRow [i] = body.Count;
                    body.Add (m, r.x, r.y, r.z, own);
                    ids.Add (p.flightID);
                    massKg.Add (m);
                    physicsCount++;
                }
                MassProperties.Com (body, null, out mass, com);
                MassProperties.Inertia (body, null, com, tensor);
                StockReplica (v, inverse, replica);
                Vector3 stock = inverse * (new Vector3 ((float)v.CoMD.x, (float)v.CoMD.y, (float)v.CoMD.z) - origin);
                stockCom [0] = stock.x;
                stockCom [1] = stock.y;
                stockCom [2] = stock.z;

                // The rates against the previous read of this vessel.
                var before = memory.Get (pid);
                var idArray = ids.ToArray ();
                var mdot = new double[idArray.Length];
                ratesStatus = MassProperties.Rates (before, ut, idArray, massKg.ToArray (), mdot, out dt);
                if (ratesStatus != MassProperties.RatesNone) {
                    MassProperties.DrainRates (body, mdot, com, mass, out dmdt, dcdt, didt);
                    MassProperties.PerKilogram (dcdt, dmdt, dcdm);
                    MassProperties.PerKilogram (didt, dmdt, didm);
                    if (ratesStatus == MassProperties.RatesValid) {
                        MassProperties.Difference (before.Com, com, dt, fdCom);
                        MassProperties.Difference (before.Tensor, tensor, dt, fdTensor);
                    }
                }
                if (before == null || ut > before.Ut || double.IsNaN (before.Ut)) {
                    var now = new MassProperties.Snapshot ();
                    now.Ut = ut;
                    for (int i = 0; i < idArray.Length; i++)
                        now.PartMass [idArray [i]] = massKg [i];
                    Array.Copy (com, now.Com, 3);
                    Array.Copy (tensor, now.Tensor, 6);
                    memory.Put (pid, now);
                }

                Part control = null;
                try {
                    control = v.GetReferenceTransformPart ();
                } catch (Exception) {
                    control = null;
                }
                int controlIndex = -1;
                if (control != null) {
                    controlFlight = control.flightID;
                    if (!index.TryGetValue (control, out controlIndex))
                        controlIndex = -1;
                }
                if (v.rootPart != null)
                    rootFlight = v.rootPart.flightID;

                decouplerCount = ReadDecouplers (parts, body, index, parent, bodyRow, controlIndex, decouplers);

                // The part rows (mode bit 1).
                if ((mode & MassProperties.ModePartRows) != 0) {
                    partRowCount = ReadPartRows (parts, body, parent, bodyRow, mdot, inverse, origin, partRows);
                }
            }

            var o = new List<double> (MassProperties.HeaderStride + decouplers.Count + partRows.Count);
            o.Add (MassProperties.Protocol);
            o.Add (MassProperties.Schema);
            o.Add (pid);
            o.Add (found ? 1.0 : 0.0);
            o.Add (ut);
            o.Add (mode);
            o.Add (partCount);
            o.Add (physicsCount);
            o.Add (found ? mass : double.NaN);
            o.Add (found ? v.totalMass * Frames.TonneToKilogram : double.NaN);
            o.Add (found ? dry : double.NaN);
            o.Add (found ? resources : double.NaN);
            Add (o, com);
            Add (o, stockCom);
            Add (o, tensor);
            Vector3 moi = found ? v.MOI : new Vector3 (float.NaN, float.NaN, float.NaN);
            o.Add (moi.x * Frames.TonneToKilogram);
            o.Add (moi.y * Frames.TonneToKilogram);
            o.Add (moi.z * Frames.TonneToKilogram);
            Add (o, replica);
            o.Add (ratesStatus);
            o.Add (dt);
            o.Add (dmdt);
            Add (o, dcdt);
            Add (o, didt);
            Add (o, dcdm);
            Add (o, didm);
            Add (o, fdCom);
            Add (o, fdTensor);
            o.Add (controlFlight);
            o.Add (rootFlight);
            o.Add (decouplerCount);
            o.Add (MassProperties.DecouplerStride);
            o.Add (partRowCount);
            o.Add (MassProperties.PartStride);
            o.AddRange (decouplers);
            o.AddRange (partRows);
            return o;
        }

        // Read: one row per decoupler (its two sides: mass, CoM, tensor); returns the count.
        static int ReadDecouplers (List<Part> parts, MassProperties.Body body, Dictionary<Part, int> index,
            int[] parent, int[] bodyRow, int controlIndex, List<double> decouplers)
        {
            int decouplerCount = 0;
            // The decouplers.
            var leaving = new bool[parts.Count];
            var include = new bool[body.Count];
            var side = new double[3];
            var sideTensor = new double[6];
            for (int i = 0; i < parts.Count; i++) {
                var p = parts [i];
                if (p == null)
                    continue;
                for (int m = 0; m < p.Modules.Count; m++) {
                    var dec = p.Modules [m] as ModuleDecouplerBase;
                    if (dec == null)
                        continue;
                    int kind = dec.isOmniDecoupler ? MassProperties.KindOmni
                        : (dec is ModuleAnchoredDecoupler ? MassProperties.KindAnchored : MassProperties.KindStack);
                    int attached = -1;
                    var node = ExplosiveNode (dec, p);
                    int k;
                    if (node != null && node.attachedPart != null && index.TryGetValue (node.attachedPart, out k))
                        attached = k;
                    int separated = MassProperties.Separated (parent, i, attached, dec.isOmniDecoupler,
                        dec.isDecoupled);
                    int leavingCount = MassProperties.Leaving (parent, separated, leaving);
                    decouplers.Add (p.flightID);
                    decouplers.Add (p.persistentId);
                    decouplers.Add (m);
                    decouplers.Add (kind);
                    decouplers.Add (dec.isDecoupled ? 1.0 : 0.0);
                    decouplers.Add (p.inverseStage);
                    decouplers.Add (separated >= 0 && parts [separated] != null ? parts [separated].flightID : double.NaN);
                    decouplers.Add (leavingCount);
                    decouplers.Add (separated < 0 || controlIndex < 0 ? double.NaN : (leaving [controlIndex] ? 1.0 : 0.0));
                    for (int s = 0; s < 2; s++) {
                        bool wantLeaving = s == 0;
                        for (int j = 0; j < parts.Count; j++)
                            if (bodyRow [j] >= 0)
                                include [bodyRow [j]] = separated >= 0 && leaving [j] == wantLeaving;
                        double sideMass;
                        if (separated >= 0 && MassProperties.Com (body, include, out sideMass, side)) {
                            MassProperties.Inertia (body, include, side, sideTensor);
                        } else {
                            sideMass = separated >= 0 ? 0.0 : double.NaN;
                            for (int r = 0; r < 3; r++)
                                side [r] = double.NaN;
                            for (int r = 0; r < 6; r++)
                                sideTensor [r] = double.NaN;
                        }
                        decouplers.Add (sideMass);
                        for (int r = 0; r < 3; r++)
                            decouplers.Add (side [r]);
                        for (int r = 0; r < 6; r++)
                            decouplers.Add (sideTensor [r]);
                    }
                    decouplerCount++;
                }
            }
            return decouplerCount;
        }

        // Read, mode bit 1: one row per part (a physicsless one at its transform); returns the count.
        static int ReadPartRows (List<Part> parts, MassProperties.Body body, int[] parent, int[] bodyRow,
            double[] mdot, Quaternion inverse, Vector3 origin, List<double> partRows)
        {
            int partRowCount = 0;
            for (int i = 0; i < parts.Count; i++) {
                var p = parts [i];
                if (p == null)
                    continue;
                int b = bodyRow [i];
                partRows.Add (p.flightID);
                partRows.Add (p.persistentId);
                partRows.Add (parent [i]);
                partRows.Add (p.inverseStage);
                partRows.Add (b >= 0 ? 1.0 : 0.0);
                partRows.Add (b >= 0 ? body.Mass [b] : 0.0);
                partRows.Add (p.mass * Frames.TonneToKilogram);
                partRows.Add (p.GetResourceMass () * Frames.TonneToKilogram);
                if (b >= 0) {
                    partRows.Add (body.Position [3 * b]);
                    partRows.Add (body.Position [3 * b + 1]);
                    partRows.Add (body.Position [3 * b + 2]);
                } else {
                    // A physicsless part: its transform (its mass is in its parent's physicsMass).
                    Vector3 r = p.partTransform != null ? inverse * (p.partTransform.position - origin)
                        : new Vector3 (float.NaN, float.NaN, float.NaN);
                    partRows.Add (r.x);
                    partRows.Add (r.y);
                    partRows.Add (r.z);
                }
                partRows.Add (b >= 0 ? mdot [b] : double.NaN);
                partRowCount++;
            }
            return partRowCount;
        }

        /// <summary>
        /// The decoupler's explosive node as ModuleDecouplerBase.OnStart finds it (decompiled; its field explosiveNode
        /// is not public): the part's srfAttachNode for the id "srf", else Part.FindAttachNode(explosiveNodeID).
        /// </summary>
        static AttachNode ExplosiveNode (ModuleDecouplerBase dec, Part part)
        {
            try {
                if (dec.explosiveNodeID == "srf")
                    return part.srfAttachNode;
                return string.IsNullOrEmpty (dec.explosiveNodeID) ? null : part.FindAttachNode (dec.explosiveNodeID);
            } catch (Exception) {
                return null;
            }
        }

        /// <summary>
        /// KSP's own diagonal (VesselPrecalculate.CalculatePhysicsStats, decompiled): rb.mass at rb.position about
        /// CoMD, the own tensor turned by part.transform.rotation, in kg.m^2. Checked in game against Vessel.MOI.
        /// </summary>
        static void StockReplica (Vessel v, Quaternion inverse, double[] diagonal)
        {
            var t = new double[6];
            var own = new double[6];
            var d = new double[3];
            var comd = new Vector3 ((float)v.CoMD.x, (float)v.CoMD.y, (float)v.CoMD.z);
            for (int i = 0; i < v.parts.Count; i++) {
                var p = v.parts [i];
                var rb = p == null ? null : p.rb;
                if (rb == null)
                    continue;
                Transform pt = p.transform;
                Quaternion q = inverse * (pt != null ? pt.rotation : rb.rotation) * rb.inertiaTensorRotation;
                Vector3 principal = rb.inertiaTensor;
                MassProperties.RotateDiagonal (q.x, q.y, q.z, q.w, principal.x, principal.y, principal.z, own);
                for (int k = 0; k < 6; k++)
                    t [k] += own [k] * Frames.TonneToKilogram;
                Vector3 r = inverse * (rb.position - comd);
                d [0] = r.x;
                d [1] = r.y;
                d [2] = r.z;
                MassProperties.AddPointMass (rb.mass * Frames.TonneToKilogram, d, 1.0, t);
            }
            diagonal [0] = t [0];
            diagonal [1] = t [1];
            diagonal [2] = t [2];
        }

        static double[] Nan (int n)
        {
            var a = new double[n];
            for (int i = 0; i < n; i++)
                a [i] = double.NaN;
            return a;
        }

        static void Add (List<double> o, double[] values)
        {
            for (int i = 0; i < values.Length; i++)
                o.Add (values [i]);
        }

        static double Ut ()
        {
            try {
                return Planetarium.fetch != null ? Planetarium.GetUniversalTime () : double.NaN;
            } catch (Exception) {
                return double.NaN;
            }
        }
    }
}
