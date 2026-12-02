using System.Collections.Generic;

namespace KRPC.Bridge.Model
{
    /// <summary>
    /// The answer of conn.control.attitude_gains_v1, PURE. The gains of the
    /// AttitudeV1 law that a vessel's loop flies with (AttitudeMath.AttitudeGains), packed in the order of the layout
    /// attitude_gains_v1: a client that needs the law's own time constant (the linear zone of the reference,
    /// w_r = K_lin e, answers in 1/K_lin) reads it from the DLL instead of copying 0.75 into its own code.
    ///
    /// Header (HeaderStride): protocol, schema, persistent_id, tracked (1: the loop has an entry for that vessel,
    /// armed or in shadow; 0: no entry, the gains are those an arming would get, AttitudeGains' born values), mode
    /// and axes_mask of the entry (-1 untracked), gain_count (GainStride). Gains (GainStride): GainFields, in order.
    /// Read-only: nothing here writes a gain, and nothing in the bridge writes one today (every entry keeps the born
    /// values of AttitudeGains); the read publishes what the law really uses, so a gain changed later is seen.
    /// </summary>
    internal static class AttitudeGainsLayout
    {
        internal const int Protocol = 1;
        internal const int Schema = 1;
        internal const int HeaderStride = 7;
        internal const int GainStride = 22;

        /// <summary>The header's fields, in order.</summary>
        internal static readonly string[] HeaderFields = {
            "protocol", "schema", "persistent_id", "tracked", "mode", "axes_mask", "gain_count"
        };

        /// <summary>The gains' fields, in order (units in the names; AttitudeGains holds the meaning).</summary>
        internal static readonly string[] GainFields = {
            "filter_omega_c_rad_s", "filter_zeta", "k_omega_pitch_yaw_1_s", "k_omega_roll_1_s", "k_lin_1_s", "eta",
            "tau_pch_s", "gamma", "effect_floor_rad_s2", "wv_pitch_yaw", "wv_roll", "alpha_floor_rad_s2",
            "omega_max_default_rad_s", "tau_residual_s", "max_iterations", "guard_residual_ratio",
            "guard_residual_s", "guard_omega_ratio", "guard_omega_s", "guard_omega_peak_s",
            "guard_saturation_ratio", "guard_saturation_s"
        };

        /// <summary>The whole answer: header then gains (HeaderStride + GainStride values).</summary>
        internal static List<double> Pack (AttitudeGains g, uint persistentId, bool tracked, int mode, int axesMask)
        {
            var o = new List<double> (HeaderStride + GainStride) {
                Protocol,
                Schema,
                persistentId,
                tracked ? 1.0 : 0.0,
                tracked ? mode : -1,
                tracked ? axesMask : -1,
                GainStride
            };
            o.Add (g.FilterOmegaC);
            o.Add (g.FilterZeta);
            o.Add (g.KOmegaPitchYaw);
            o.Add (g.KOmegaRoll);
            o.Add (g.KLin);
            o.Add (g.Eta);
            o.Add (g.TauPch);
            o.Add (g.Gamma);
            o.Add (g.EffectFloor);
            o.Add (g.WvPitchYaw);
            o.Add (g.WvRoll);
            o.Add (g.AlphaFloor);
            o.Add (g.OmegaMaxDefault);
            o.Add (g.TauResidual);
            o.Add (g.MaxIterations);
            o.Add (g.GuardResidualRatio);
            o.Add (g.GuardResidualSeconds);
            o.Add (g.GuardOmegaRatio);
            o.Add (g.GuardOmegaSeconds);
            o.Add (g.GuardOmegaPeakSeconds);
            o.Add (g.GuardSaturationRatio);
            o.Add (g.GuardSaturationSeconds);
            return o;
        }
    }
}
