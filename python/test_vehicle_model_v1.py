"""Tests du client vehicle_model_v1 (sans KSP) : champs identiques au golden du bridge, décodage par nom."""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import vehicle_model_v1 as V  # noqa: E402

GOLDEN = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "build", "replay",
                      "layouts_golden.txt")


def sections(nom):
    with open(GOLDEN, encoding="utf-8") as f:
        lignes = f.read().splitlines()
    i = lignes.index("layout\t%s\t1\t1" % nom)
    out = {}
    for ligne in lignes[i + 1:]:
        c = ligne.split("\t")
        if c[0] != "section":
            break
        out[c[1]] = c[2].split(" ")
    return out


def reponse_autorite(modules=1):
    h = [0.0] * len(V.AUTORITE_ENTETE)
    d = dict(zip(V.AUTORITE_ENTETE, range(len(V.AUTORITE_ENTETE))))
    h[d["protocol"]] = h[d["schema"]] = 1.0
    h[d["found"]] = 1.0
    h[d["family_count"]], h[d["family_stride"]] = 5.0, 28.0
    h[d["module_count"]], h[d["module_stride"]] = float(modules), 15.0
    v = list(h)
    for f in range(5):
        ligne = [0.0] * 28
        ligne[0], ligne[1], ligne[2], ligne[3] = float(f), 1.0, 1.0, 0.0
        ligne[4] = 1000.0 * (f + 1)          # pos x
        ligne[7] = 500.0 * (f + 1)           # neg x
        ligne[10] = 1000.0 * (f + 1)         # vector_x_pos_x
        v += ligne
    for _ in range(modules):
        v += [1.0, 77.0, 88.0, 3.0, 1.0, 0.0, 10, 20, 30, 40, 50, 60, 240.0, 200.0, 0.8]
    return v


class TestVehicleModelV1(unittest.TestCase):
    def test_golden_autorite(self):
        s = sections("authority_v1")
        self.assertEqual(s["header"], list(V.AUTORITE_ENTETE))
        self.assertEqual(s["families"], list(V.AUTORITE_FAMILLE))
        self.assertEqual(s["modules"], list(V.AUTORITE_MODULE))

    def test_golden_masse(self):
        s = sections("mass_properties_v1")
        self.assertEqual(s["header"], list(V.MASSE_ENTETE))
        self.assertEqual(s["decouplers"], list(V.MASSE_DECOUPLEUR))
        self.assertEqual(s["parts"], list(V.MASSE_PIECE))

    def test_decoder_autorite(self):
        a = V.decoder_autorite(reponse_autorite(2))
        self.assertTrue(a["trouve"])
        self.assertEqual(a["familles"]["rcs"]["pos"], [2000.0, 0.0, 0.0])
        self.assertEqual(a["familles"]["total"]["neg"][0], 2500.0)
        self.assertEqual(a["familles"]["gimbal"]["vecteurs"][("x", "pos")], [1000.0, 0.0, 0.0])
        self.assertEqual(len(a["modules"]), 2)
        self.assertEqual(a["modules"][0]["famille"], "rcs")
        self.assertEqual(a["modules"][1]["extra_2"], 0.8)
        self.assertEqual(len(V.resume_autorite(a)), 5)
        with self.assertRaises(V.ReponseIllisible):
            V.decoder_autorite(reponse_autorite(2)[:-3])
        mauvais = reponse_autorite(0)
        mauvais[0] = 2.0
        with self.assertRaises(V.ReponseIllisible):
            V.decoder_autorite(mauvais)

    def test_decoder_masse(self):
        h = [math.nan] * len(V.MASSE_ENTETE)
        d = dict(zip(V.MASSE_ENTETE, range(len(V.MASSE_ENTETE))))
        for k, val in (("protocol", 1), ("schema", 1), ("found", 1), ("rates_status", 1), ("decoupler_count", 2),
                       ("decoupler_stride", 29), ("part_row_count", 1), ("part_row_stride", 12)):
            h[d[k]] = float(val)
        for i, t in enumerate(V.TENSEUR):
            h[d["inertia_%s_kg_m2" % t]] = float(i + 1)
        dec = []
        for stage, masse, tire in ((3, 1000.0, 0.0), (3, 500.0, 0.0)):
            ligne = [0.0] * 29
            ligne[5], ligne[9], ligne[4] = float(stage), masse, tire
            dec += ligne
        piece = [1.0, 2.0, -1.0, 0.0, 1.0, 5000.0, 4000.0, 1000.0, 0.0, 1.0, 0.0, -3.0]
        m = V.decoder_masse(h + dec + piece)
        self.assertTrue(m["derivees_valides"])
        self.assertEqual(m["inertie"], [[1.0, 4.0, 5.0], [4.0, 2.0, 6.0], [5.0, 6.0, 3.0]])
        self.assertEqual(len(m["decoupleurs"]), 2)
        self.assertEqual(m["decoupleurs"][0]["type"], "pile")
        self.assertEqual(m["pieces"][0]["mass_rate_kg_s"], -3.0)
        self.assertEqual(V.masses_par_etage(m), {3: 1500.0})


class FauxControl:
    def __init__(self):
        self.appels = []

    def authority_v1(self, pid, p):
        self.appels.append(("a", pid, p))
        return reponse_autorite(0)

    def mass_properties_v1(self, pid, mode):
        self.appels.append(("m", pid, mode))
        h = [0.0] * 66
        h[0] = h[1] = 1.0
        h[63], h[65] = 29.0, 12.0
        return h


class FauxConn:
    def __init__(self):
        self.control = FauxControl()


class TestAppels(unittest.TestCase):
    def test_appels(self):
        c = FauxConn()
        V.autorite(c, 42, 0.5)
        V.proprietes_masse(c, "42", parties=True)
        V.proprietes_masse(c)
        self.assertEqual(c.control.appels, [("a", "42", 0.5), ("m", "42", 1), ("m", "", 0)])


if __name__ == "__main__":
    unittest.main()
