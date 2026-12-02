using System;
using System.Collections.Generic;

namespace KRPC.Bridge.Model
{
    /// <summary>
    /// The pure part of conn.control.mass_properties_v1
    /// (Control/MassPropertiesRead.cs): the centre of mass, the FULL inertia tensor about it, their rates under
    /// the draining of the tanks, and the two sides of every decoupler. System only: compiled as is by build/tests
    /// (MassPropertiesTests.cs).
    ///
    /// WHAT KSP GIVES. VesselPrecalculate.CalculatePhysicsStats (decompiled, KSP 1.12.5): CoMD = sum of
    /// rb.worldCenterOfMass x part.physicsMass over the parts with a rigidbody, over their sum; Vessel.MOI = the
    /// DIAGONAL of sum [R diag(rb.inertiaTensor) R^T + rb.mass (|v|^2 E - v v^T)], R = ReferenceTransform^-1 x
    /// part.transform.rotation x rb.inertiaTensorRotation, v = rb.position - CoMD: the parallel-axis term is taken
    /// at rb.POSITION, not where the physics has the mass (rb.worldCenterOfMass; measured the gap on the
    /// grid fins: 8 349 kg.m^2 of roll). No product of inertia, no rate.
    ///
    /// WHAT THIS ADDS. The tensor about the CoM with every product, the parallel-axis term at worldCenterOfMass
    /// (the physical one), KSP's own diagonal replicated (to check the replica against Vessel.MOI in game), and:
    ///   * the rates under draining, from the per-part mass rates m_dot_p (measured between two reads of the same
    ///     vessel, mono-flight, nothing learned): with d_p = r_p - c and M the mass,
    ///       dM/dt = sum m_dot_p,   dc/dt = sum m_dot_p d_p / M,
    ///       dI/dt = sum m_dot_p (J_p / m_p + |d_p|^2 E - d_p d_p^T)
    ///     (first order; the terms of the CoM's own motion cancel since sum m_p d_p = 0; J_p, the part's own
    ///     tensor, is taken proportional to its mass, as Unity scales an automatic tensor with the mass). The
    ///     same rates per kilogram drained (divided by dM/dt), and the plain finite difference of c and I between
    ///     the two reads, to check the first-order rates in game;
    ///   * per decoupler (ModuleDecouplerBase: ModuleDecouple, ModuleAnchoredDecoupler), the part that leaves
    ///     (ModuleDecouple.OnDecouple / ModuleAnchoredDecoupler.OnDecouple, decompiled: explosiveNode.attachedPart
    ///     decouples, unless it is the decoupler's parent, in which case the decoupler does; an omni decoupler
    ///     cuts all its children and itself from its parent), the mass, CoM and tensor of the leaving subtree
    ///     and of the rest, and whether the control point leaves.
    /// Body frame (ReferenceTransform), lengths from the reference transform's position, kg, m, kg.m^2.
    /// Tensors as 6 values: xx, yy, zz, xy, xz, yz.
    /// </summary>
    internal static class MassProperties
    {
        internal const int Protocol = 1;
        internal const int Schema = 1;

        internal const int HeaderStride = 66;
        internal const int DecouplerStride = 29;
        internal const int PartStride = 12;

        internal const int ModePartRows = 1;
        internal const int ModeMask = 1;

        // Decoupler kinds.
        internal const int KindStack = 0;
        internal const int KindOmni = 1;
        internal const int KindAnchored = 2;

        // Rates status.
        internal const int RatesNone = 0;         // first read of the vessel, or UT not advanced
        internal const int RatesValid = 1;        // same parts at both reads
        internal const int RatesPartsChanged = 2; // parts came or went: rates over the common ones, no difference

        /// <summary>One part as the maths sees it: mass (kg), position (body, m), own tensor (body, 6, kg.m^2).</summary>
        internal sealed class Body
        {
            internal readonly List<double> Mass = new List<double> ();
            internal readonly List<double> Position = new List<double> ();
            internal readonly List<double> Own = new List<double> ();

            internal int Count { get { return Mass.Count; } }

            internal void Clear ()
            {
                Mass.Clear ();
                Position.Clear ();
                Own.Clear ();
            }

            internal void Add (double mass, double x, double y, double z, double[] own)
            {
                Mass.Add (mass);
                Position.Add (x);
                Position.Add (y);
                Position.Add (z);
                for (int k = 0; k < 6; k++)
                    Own.Add (own != null ? own [k] : 0.0);
            }
        }

        /// <summary>
        /// The mass and centre of mass of the parts selected by include (null: all). False (com NaN) when the
        /// mass is not positive or a value is not finite.
        /// </summary>
        internal static bool Com (Body b, bool[] include, out double mass, double[] com)
        {
            double m = 0.0, x = 0.0, y = 0.0, z = 0.0;
            for (int i = 0; i < b.Count; i++) {
                if (include != null && !include [i])
                    continue;
                double mi = b.Mass [i];
                m += mi;
                x += mi * b.Position [3 * i];
                y += mi * b.Position [3 * i + 1];
                z += mi * b.Position [3 * i + 2];
            }
            mass = m;
            if (!(m > 0.0) || !Finite (x + y + z + m)) {
                com [0] = com [1] = com [2] = double.NaN;
                return false;
            }
            com [0] = x / m;
            com [1] = y / m;
            com [2] = z / m;
            return true;
        }

        /// <summary>
        /// The tensor (6) about the point c of the parts selected by include (null: all): sum of own tensors and
        /// m (|d|^2 E - d d^T), d = r - c. NaN when c is not finite.
        /// </summary>
        internal static void Inertia (Body b, bool[] include, double[] c, double[] tensor)
        {
            for (int k = 0; k < 6; k++)
                tensor [k] = 0.0;
            if (!Finite (c [0] + c [1] + c [2])) {
                for (int k = 0; k < 6; k++)
                    tensor [k] = double.NaN;
                return;
            }
            var d = new double[3];
            for (int i = 0; i < b.Count; i++) {
                if (include != null && !include [i])
                    continue;
                for (int r = 0; r < 3; r++)
                    d [r] = b.Position [3 * i + r] - c [r];
                for (int k = 0; k < 6; k++)
                    tensor [k] += b.Own [6 * i + k];
                AddPointMass (b.Mass [i], d, 1.0, tensor);
            }
        }

        /// <summary>Adds scale x m (|d|^2 E - d d^T) into tensor (6).</summary>
        internal static void AddPointMass (double m, double[] d, double scale, double[] tensor)
        {
            double s2 = d [0] * d [0] + d [1] * d [1] + d [2] * d [2];
            double k = scale * m;
            tensor [0] += k * (s2 - d [0] * d [0]);
            tensor [1] += k * (s2 - d [1] * d [1]);
            tensor [2] += k * (s2 - d [2] * d [2]);
            tensor [3] -= k * d [0] * d [1];
            tensor [4] -= k * d [0] * d [2];
            tensor [5] -= k * d [1] * d [2];
        }

        /// <summary>
        /// R diag(principal) R^T as 6 values, R the rotation of the unit quaternion (x, y, z, w) (Unity's
        /// convention: q * v). A principal moment that is not finite gives NaN.
        /// </summary>
        internal static void RotateDiagonal (double qx, double qy, double qz, double qw, double ix, double iy,
            double iz, double[] tensor)
        {
            double n = Math.Sqrt (qx * qx + qy * qy + qz * qz + qw * qw);
            if (n > 0.0) {
                qx /= n;
                qy /= n;
                qz /= n;
                qw /= n;
            }
            // Rotation matrix columns are q * e_x, q * e_y, q * e_z.
            double r00 = 1 - 2 * (qy * qy + qz * qz), r01 = 2 * (qx * qy - qz * qw), r02 = 2 * (qx * qz + qy * qw);
            double r10 = 2 * (qx * qy + qz * qw), r11 = 1 - 2 * (qx * qx + qz * qz), r12 = 2 * (qy * qz - qx * qw);
            double r20 = 2 * (qx * qz - qy * qw), r21 = 2 * (qy * qz + qx * qw), r22 = 1 - 2 * (qx * qx + qy * qy);
            // (R D R^T)_ij = sum_k R_ik D_k R_jk
            tensor [0] = r00 * r00 * ix + r01 * r01 * iy + r02 * r02 * iz;
            tensor [1] = r10 * r10 * ix + r11 * r11 * iy + r12 * r12 * iz;
            tensor [2] = r20 * r20 * ix + r21 * r21 * iy + r22 * r22 * iz;
            tensor [3] = r00 * r10 * ix + r01 * r11 * iy + r02 * r12 * iz;
            tensor [4] = r00 * r20 * ix + r01 * r21 * iy + r02 * r22 * iz;
            tensor [5] = r10 * r20 * ix + r11 * r21 * iy + r12 * r22 * iz;
        }

        /// <summary>
        /// The first-order rates under draining: per part mass rate mdot (kg/s, NaN = unknown, counted as 0), the
        /// body b and its CoM c and mass m. dmdt (kg/s), dcdt (3, m/s), didt (6, kg.m^2/s). Returns the number of
        /// parts whose rate is known.
        /// </summary>
        internal static int DrainRates (Body b, double[] mdot, double[] c, double m, out double dmdt, double[] dcdt,
            double[] didt)
        {
            dmdt = 0.0;
            for (int r = 0; r < 3; r++)
                dcdt [r] = 0.0;
            for (int k = 0; k < 6; k++)
                didt [k] = 0.0;
            int known = 0;
            var d = new double[3];
            for (int i = 0; i < b.Count; i++) {
                double rate = mdot [i];
                if (double.IsNaN (rate) || double.IsInfinity (rate))
                    continue;
                known++;
                if (rate == 0.0)
                    continue;
                dmdt += rate;
                for (int r = 0; r < 3; r++) {
                    d [r] = b.Position [3 * i + r] - c [r];
                    dcdt [r] += rate * d [r];
                }
                double mi = b.Mass [i];
                if (mi > 0.0)
                    for (int k = 0; k < 6; k++)
                        didt [k] += rate * b.Own [6 * i + k] / mi;
                AddPointMass (rate, d, 1.0, didt);
            }
            if (m > 0.0)
                for (int r = 0; r < 3; r++)
                    dcdt [r] /= m;
            else
                for (int r = 0; r < 3; r++)
                    dcdt [r] = double.NaN;
            return known;
        }

        /// <summary>v / dmdt into result (NaN when dmdt is 0 or not finite).</summary>
        internal static void PerKilogram (double[] v, double dmdt, double[] result)
        {
            bool ok = dmdt != 0.0 && Finite (dmdt);
            for (int k = 0; k < v.Length; k++)
                result [k] = ok ? v [k] / dmdt : double.NaN;
        }

        /// <summary>
        /// The parts that leave when a decoupler fires, as a membership of the part list. parent[i]: index of the
        /// parent of part i (-1 for the root); separated: the index of the part that decouples from its parent
        /// (its whole subtree leaves). For an omni decoupler separated is the decoupler itself: its subtree (the
        /// decoupler and its children, which KSP also cuts from one another) leaves the rest. -1: nothing leaves.
        /// Returns the count of leaving parts.
        /// </summary>
        internal static int Leaving (int[] parent, int separated, bool[] leaving)
        {
            int n = parent.Length;
            for (int i = 0; i < n; i++)
                leaving [i] = false;
            if (separated < 0 || separated >= n)
                return 0;
            int count = 0;
            for (int i = 0; i < n; i++) {
                // Walk up from i until the root, the separated part, or a cycle bound.
                int j = i, guard = 0;
                while (j >= 0 && j != separated && guard++ <= n)
                    j = parent [j];
                if (j == separated) {
                    leaving [i] = true;
                    count++;
                }
            }
            return count;
        }

        /// <summary>
        /// Which part separates (index) when the decoupler at index dec fires, from the tree and the part its
        /// explosive node holds (attached, -1 when none): KSP's rule. Omni: the decoupler itself. Otherwise the
        /// decoupler when attached is its parent, else attached. -1: nothing (no attached part, already
        /// decoupled).
        /// </summary>
        internal static int Separated (int[] parent, int dec, int attached, bool omni, bool decoupled)
        {
            if (decoupled || dec < 0)
                return -1;
            if (omni)
                return dec;
            if (attached < 0)
                return -1;
            return attached == parent [dec] ? dec : attached;
        }

        /// <summary>
        /// The derivative by finite difference of the two reads' values (now - before) / dt, into result; NaN
        /// when dt is not positive or a value is not finite.
        /// </summary>
        internal static void Difference (double[] before, double[] now, double dt, double[] result)
        {
            for (int k = 0; k < result.Length; k++) {
                double v = (now [k] - before [k]) / dt;
                result [k] = dt > 0.0 && Finite (v) ? v : double.NaN;
            }
        }

        // ---------------------------------------------------------------- the reads' memory (mono-flight)

        /// <summary>One read of a vessel: UT, every part's mass (by flightID), its CoM and tensor.</summary>
        internal sealed class Snapshot
        {
            internal double Ut = double.NaN;
            internal readonly Dictionary<uint, double> PartMass = new Dictionary<uint, double> ();
            internal readonly double[] Com = new double[3];
            internal readonly double[] Tensor = new double[6];
        }

        /// <summary>
        /// The memory of the last read of each vessel (persistentId), bounded: past Capacity vessels it starts
        /// over. Only the rates read it; nothing of a flight survives a new DLL load, nothing is learned.
        /// </summary>
        internal sealed class Memory
        {
            internal const int Capacity = 32;
            readonly Dictionary<uint, Snapshot> last = new Dictionary<uint, Snapshot> ();

            internal Snapshot Get (uint vessel)
            {
                Snapshot s;
                return last.TryGetValue (vessel, out s) ? s : null;
            }

            internal void Put (uint vessel, Snapshot s)
            {
                if (!last.ContainsKey (vessel) && last.Count >= Capacity)
                    last.Clear ();
                last [vessel] = s;
            }

            internal int Count { get { return last.Count; } }
        }

        /// <summary>
        /// The per-part mass rates (kg/s) of this read against the previous one (same order as ids), and the
        /// status: None (no previous, UT not advanced), Valid (the same parts), PartsChanged (rates over the
        /// common parts, NaN for the new ones).
        /// </summary>
        internal static int Rates (Snapshot before, double ut, uint[] ids, double[] massKg, double[] mdot, out double dt)
        {
            dt = before != null ? ut - before.Ut : double.NaN;
            for (int i = 0; i < mdot.Length; i++)
                mdot [i] = double.NaN;
            if (before == null || !(dt > 0.0) || !Finite (dt))
                return RatesNone;
            int common = 0;
            for (int i = 0; i < ids.Length; i++) {
                double m0;
                if (before.PartMass.TryGetValue (ids [i], out m0)) {
                    mdot [i] = (massKg [i] - m0) / dt;
                    common++;
                }
            }
            return common == ids.Length && common == before.PartMass.Count ? RatesValid : RatesPartsChanged;
        }

        static bool Finite (double v)
        {
            return !double.IsNaN (v) && !double.IsInfinity (v);
        }
    }
}
