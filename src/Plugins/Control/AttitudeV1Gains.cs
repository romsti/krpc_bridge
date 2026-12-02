using System.Collections.Generic;
using KRPC.Bridge.Model;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// AttitudeV1, the gains the loop of a vessel flies with, read-only (conn.control.attitude_gains_v1). The
    /// packing is AttitudeGainsLayout.cs (Model, pure); this file only finds the entry. Nothing is written, nothing is
    /// armed; the vessel need not be loaded, armed nor active.
    /// </summary>
    internal static partial class AttitudeV1
    {
        /// <summary>
        /// The gains of the loop of persistentId ("" = the active vessel, 0 when there is none): its entry's own
        /// gains when the loop tracks it (armed or in shadow), else the born values an arming would give it.
        /// </summary>
        internal static IList<double> ReadGains (string persistentId)
        {
            uint pid;
            if (string.IsNullOrEmpty (persistentId)) {
                var active = FlightGlobals.ActiveVessel;
                pid = active != null ? active.persistentId : 0u;
            } else {
                pid = VesselLookup.ParsePersistentId (persistentId);
            }
            Entry entry;
            if (entries.TryGetValue (pid, out entry))
                return AttitudeGainsLayout.Pack (entry.Gains, pid, true, entry.Mode, entry.AxesMask);
            return AttitudeGainsLayout.Pack (bornGains, pid, false, 0, 0);
        }

        /// <summary>The born values (AttitudeGains' initializers), never written: what an arming gets.</summary>
        static readonly AttitudeGains bornGains = new AttitudeGains ();
    }
}
