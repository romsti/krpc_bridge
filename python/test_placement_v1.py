"""Tests du client placement_v1 (sans KSP) : décodage par nom, drapeau né fermé, mode envoyé."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import placement_v1 as P  # noqa: E402


def reponse(**champs):
    v = [math.nan] * P.LONGUEUR
    v[0], v[1] = 1.0, 1.0
    for nom, val in champs.items():
        v[P.CHAMPS.index(nom)] = float(val)
    for nom in ("kind", "code", "executed", "mode"):
        if math.isnan(v[P.CHAMPS.index(nom)]):
            v[P.CHAMPS.index(nom)] = 0.0
    return v


class FauxControl:
    def __init__(self):
        self.appels = []

    def placement_status_v1(self, pid=""):
        self.appels.append(("status", pid))
        return reponse(vessel_persistent_id=4242)

    def placement_surface_v1(self, *args):
        self.appels.append(("surface",) + args)
        return reponse(kind=1, mode=args[7], executed=args[7] & 1)

    def placement_orbit_v1(self, *args):
        self.appels.append(("orbit",) + args)
        return reponse(kind=2, mode=args[7])

    def placement_surface_body_v1(self, *args):
        self.appels.append(("surface_body",) + args)
        return reponse(kind=1, mode=args[8], executed=args[8] & 1, body_index=3)

    def placement_orbit_body_v1(self, *args):
        self.appels.append(("orbit_body",) + args)
        return reponse(kind=2, mode=args[8], executed=args[8] & 1, body_index=3)


class FauxConn:
    def __init__(self):
        self.control = FauxControl()


class TestPlacementV1(unittest.TestCase):
    def test_disposition(self):
        self.assertEqual(len(P.CHAMPS), 28)
        self.assertEqual(P.CHAMPS[3], "code")
        self.assertEqual(P.CHAMPS[-1], "longitude_deg")

    def test_golden_du_bridge(self):
        golden = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build", "replay",
                              "layouts_golden.txt")
        with open(golden, encoding="utf-8") as f:
            lignes = f.read().splitlines()
        i = lignes.index("layout\tplacement_v1\t1\t1")
        self.assertEqual(lignes[i + 1].split("\t")[2].split(" "), list(P.CHAMPS))

    def test_decodage(self):
        d = P.decoder(reponse(code=5, executed=0) + [9.0])
        self.assertEqual(d["code"], 5)
        self.assertIn("se pose", d["motif"])
        with self.assertRaises(P.PlacementIllisible):
            P.decoder([1.0] * 10)
        with self.assertRaises(P.PlacementIllisible):
            P.decoder([2.0] + [1.0] * 27)

    def test_drapeau_ne_ferme(self):
        self.assertFalse(P.drapeau_arme({}))
        self.assertFalse(P.drapeau_arme({"KSP_PLACEMENT_V1": "0"}))
        self.assertFalse(P.drapeau_arme({"KSP_PLACEMENT_V1": "oui"}))
        self.assertTrue(P.drapeau_arme({"KSP_PLACEMENT_V1": "1"}))

    def test_mode_envoye(self):
        self.assertEqual(P.mode_envoye(True, True, {}), 2)
        self.assertEqual(P.mode_envoye(False, True, {"KSP_PLACEMENT_V1": "1"}), 2)
        self.assertEqual(P.mode_envoye(True, True, {"KSP_PLACEMENT_V1": "1"}), 3)
        self.assertEqual(P.mode_envoye(True, False, {"KSP_PLACEMENT_V1": "1"}), 1)

    def test_appels(self):
        c = FauxConn()
        d = P.placer_surface(c, "4242", 0.0, -94.0, 75000, 2070, -2, 90, executer=True, env={})
        self.assertEqual(d["executed"], 0)
        self.assertEqual(c.control.appels[-1][8], 2)
        d = P.placer_surface(c, 4242, 0.0, -94.0, 75000, 2070, -2, 90, executer=True,
                             env={"KSP_PLACEMENT_V1": "1"})
        self.assertEqual(d["executed"], 1)
        self.assertEqual(c.control.appels[-1][1], "4242")
        P.placer_orbite(c, "4242", 680000, 0.02, 0, 0, 0, 1.0)
        self.assertEqual(c.control.appels[-1][8], 2)
        self.assertEqual(P.statut(c)["vessel_persistent_id"], 4242.0)
        self.assertEqual(len(P.resume(d)), 5)

    # ---- : autour d'un autre corps

    def test_sans_corps_rien_ne_change(self):
        """Sans ``corps`` : la même procédure, les mêmes arguments et le même mode qu'avant l'ajout de ``corps``."""
        for env in ({}, {"KSP_PLACEMENT_V1": "1"}, {"KSP_PLACEMENT_V1": "1", "KSP_PLACEMENT_CORPS": "1"}):
            for executer in (False, True):
                for dense in (False, True):
                    attendu = (2 if dense else 0) | (1 if executer and env.get("KSP_PLACEMENT_V1") == "1" else 0)
                    self.assertEqual(P.mode_envoye(executer, dense, env), attendu)
                    self.assertEqual(P.mode_envoye(executer, dense, env, None), attendu)
                    c = FauxConn()
                    P.placer_surface(c, "7", 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, executer=executer, refus_dense=dense,
                                     q_max_pa=9.0, env=env)
                    self.assertEqual(c.control.appels[-1], ("surface", "7", 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, attendu, 9.0))
                    P.placer_orbite(c, "7", 1.0, 0.5, 3.0, 4.0, 5.0, 6.0, executer=executer, refus_dense=dense,
                                    q_max_pa=9.0, env=env)
                    self.assertEqual(c.control.appels[-1], ("orbit", "7", 1.0, 0.5, 3.0, 4.0, 5.0, 6.0, attendu, 9.0))

    def test_drapeau_corps_ne_ferme(self):
        self.assertFalse(P.drapeau_corps_arme({}))
        self.assertFalse(P.drapeau_corps_arme({"KSP_PLACEMENT_V1": "1"}))
        self.assertFalse(P.drapeau_corps_arme({"KSP_PLACEMENT_CORPS": "oui"}))
        self.assertTrue(P.drapeau_corps_arme({"KSP_PLACEMENT_CORPS": "1"}))

    def test_mode_envoye_corps(self):
        deux = {"KSP_PLACEMENT_V1": "1", "KSP_PLACEMENT_CORPS": "1"}
        # Le bit 4 toujours (l'essai à blanc en a besoin), le bit 1 seulement avec les DEUX drapeaux et la demande.
        self.assertEqual(P.mode_envoye(False, True, {}, "X"), 6)
        self.assertEqual(P.mode_envoye(True, True, {}, "X"), 6)
        self.assertEqual(P.mode_envoye(True, True, {"KSP_PLACEMENT_V1": "1"}, "X"), 6)
        self.assertEqual(P.mode_envoye(True, True, {"KSP_PLACEMENT_CORPS": "1"}, "X"), 6)
        self.assertEqual(P.mode_envoye(False, True, deux, "X"), 6)
        self.assertEqual(P.mode_envoye(True, True, deux, "X"), 7)
        self.assertEqual(P.mode_envoye(True, False, deux, "X"), 5)

    def test_appels_corps(self):
        deux = {"KSP_PLACEMENT_V1": "1", "KSP_PLACEMENT_CORPS": "1"}
        c = FauxConn()
        d = P.placer_orbite(c, 4242, 212000, 0, 0, 0, 0, 0, executer=True, env={"KSP_PLACEMENT_V1": "1"}, corps="X")
        self.assertEqual(c.control.appels[-1], ("orbit_body", "4242", "X", 212000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 6, 500.0))
        self.assertEqual(d["executed"], 0)
        d = P.placer_orbite(c, 4242, 212000, 0, 0, 0, 0, 0, executer=True, env=deux, corps="X")
        self.assertEqual(c.control.appels[-1][9], 7)
        self.assertEqual(d["executed"], 1)
        self.assertEqual(d["body_index"], 3.0)
        d = P.placer_surface(c, "4242", 0.0, 10.0, 12000, 550, 0, 90, executer=True, env=deux, corps="X")
        self.assertEqual(c.control.appels[-1], ("surface_body", "4242", "X", 0.0, 10.0, 12000.0, 550.0, 0.0, 90.0, 7,
                                                500.0))
        self.assertTrue(P.corps_disponible(c))

        class Ancienne:
            control = type("C", (), {"placement_surface_v1": None, "placement_orbit_v1": None})()
        self.assertFalse(P.corps_disponible(Ancienne()))

    def test_trouver_corps(self):
        noms = ["Star", "Home", "Moon", "moon", "Far"]
        self.assertEqual(P.trouver_corps(noms, "Home"), "Home")
        self.assertEqual(P.trouver_corps(noms, "home"), "Home")
        self.assertEqual(P.trouver_corps(noms, "moon"), "moon")
        self.assertIsNone(P.trouver_corps(noms, "MOON"))
        self.assertIsNone(P.trouver_corps(noms, "Nowhere"))
        self.assertIsNone(P.trouver_corps(noms, ""))
        self.assertIsNone(P.trouver_corps(noms, None))
        self.assertIsNone(P.trouver_corps([], "Home"))

    def test_codes_corps(self):
        for code, mot in ((14, "inconnu"), (15, "ferme"), (16, "atmosphere")):
            self.assertIn(mot, P.decoder(reponse(code=code))["motif"])


if __name__ == "__main__":
    unittest.main()
