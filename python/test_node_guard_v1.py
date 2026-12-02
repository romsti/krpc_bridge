"""Tests du client node_guard_v1 (sans KSP) : décodage par nom, drapeau né fermé, arguments envoyés."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import node_guard_v1 as G  # noqa: E402


def etat(**champs):
    v = [math.nan] * len(G.ETAT_CHAMPS)
    v[0], v[3] = 0.0, -1.0
    for nom, val in champs.items():
        v[G.ETAT_CHAMPS.index(nom)] = float(val)
    return v


class FauxControl:
    def __init__(self):
        self.appels = []

    def arm_node_guard_v1(self, *args):
        self.appels.append(("arm",) + args)
        return [1.0, 120.0, 0.0]

    def heartbeat_node_guard_v1(self, *args):
        self.appels.append(("beat",) + args)
        return [1.0, 121.0, 3.5]

    def disarm_node_guard_v1(self, *args):
        self.appels.append(("disarm",) + args)
        return [1.0, 122.0, 3.6]

    def node_guard_state_v1(self, pid):
        self.appels.append(("state", pid))
        return etat(armed=1, reason_code=0, dv_target=20, dv_integrated=3.6)


class DecodageTests(unittest.TestCase):
    def test_etat_par_nom(self):
        d = G.decoder_etat(etat(armed=0, reason_code=4, tick_arm=10, tick_cut=36, dv_integrated=7.25))
        self.assertEqual(d["reason_code"], 4)
        self.assertEqual(d["motif"], "C4 battement")
        self.assertEqual(d["tick_cut"] - d["tick_arm"], 26)
        self.assertEqual(d["dv_integrated"], 7.25)

    def test_queue_toleree_et_trop_court(self):
        self.assertEqual(G.decoder_etat(etat() + [9.0, 9.0])["reason_code"], -1)
        with self.assertRaises(G.GardeIllisible):
            G.decoder_etat([0.0] * 8)

    def test_armement_et_battement(self):
        a = G.decoder_armement([0.0, 50.0, 1.0])
        self.assertEqual((a["armed"], a["reason"]), (0, 1))
        self.assertIn("sequence", a["motif"])
        b = G.decoder_battement([1.0, 51.0, 2.0])
        self.assertEqual(b["ok"], 1)

    def test_bits_miroir_de_la_dll(self):
        # NodeGuard.RcsForward/RcsRight/RcsUp (src/Plugins/Model/NodeGuard.cs), NodeGuardTests.TestValidation.
        self.assertEqual((G.RCS_AVANT, G.RCS_DROITE, G.RCS_HAUT, G.RCS_TOUS), (1, 2, 4, 7))
        self.assertEqual(G.REPERE_NON_TOURNANT, 0)


class GardeTests(unittest.TestCase):
    def test_ne_ferme_rien_envoye(self):
        c = FauxControl()
        g = G.GardeNoeud(c, "jeton", 4242, env={})
        self.assertIsNone(g.armer(20.0, (0, 1, 0), 1000.0))
        self.assertEqual(c.appels, [])
        g2 = G.GardeNoeud(c, "jeton", 4242, env={G.DRAPEAU_ENV: "0"})
        self.assertIsNone(g2.armer(20.0, (0, 1, 0), 1000.0))
        self.assertEqual(c.appels, [])

    def test_arme_avec_le_drapeau(self):
        c = FauxControl()
        g = G.GardeNoeud(c, "jeton", 4242, env={G.DRAPEAU_ENV: "1"})
        r = g.armer(20.0, (0, 2, 0), 1000.0, cone_deg=8.0, battement_ticks=30, axes_rcs=G.RCS_AVANT)
        self.assertEqual(r["armed"], 1)
        appel = c.appels[0]
        self.assertEqual(appel[:3], ("arm", "jeton", "4242"))
        self.assertEqual(appel[4:7], (0.0, 1.0, 0.0))        # normalisée
        self.assertEqual(appel[7], G.REPERE_NON_TOURNANT)
        self.assertEqual(appel[8:], (8.0, 1000.0, 30, 1, 1))
        g.armer(5.0, (1, 0, 0), 1000.0)
        self.assertEqual(c.appels[-1][-1], 2)                # séquence croissante
        self.assertEqual(g.battre()["ok"], 1)
        self.assertEqual(c.appels[-1], ("beat", "jeton", 2))
        self.assertEqual(g.etat()["dv_target"], 20.0)
        self.assertEqual(g.desarmer()["ok"], 1)

    def test_direction_nulle_refusee(self):
        with self.assertRaises(ValueError):
            G.unitaire((0, 0, 0))


if __name__ == "__main__":
    unittest.main()
