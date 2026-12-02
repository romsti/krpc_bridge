r"""Client minimal de conn.control.authority_v1 (B-1) et conn.control.mass_properties_v1 (B-5).

Lecture seule des deux côtés : la DLL ne change rien au jeu, et ce client n'envoie aucune commande. Il appelle les
deux services et décode leurs réponses PAR NOM (dispositions ``authority_v1`` et ``mass_properties_v1``, protocole 1,
schéma 1). Une queue plus longue (schéma futur) est tolérée ; un protocole différent est refusé.

    import krpc, vehicle_model_v1 as V
    conn = krpc.connect()
    a = V.autorite(conn)                    # vaisseau actif, pression actuelle
    a["familles"]["total"]["pos"]           # [x, y, z] N.m, sens positif
    m = V.proprietes_masse(conn, parties=True)
    m["inertie"]                            # [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]] kg.m^2

Repère corps (ReferenceTransform : x tangage, y roulis, z lacet). Voir docs/services/authority_v1.md et docs/services/mass_properties_v1.md.
"""

from __future__ import annotations

import math
from typing import Dict, List, Sequence

PROTOCOLE = 1
SCHEMA = 1

AXES = ("x", "y", "z")
SENS = ("pos", "neg")
TENSEUR = ("xx", "yy", "zz", "xy", "xz", "yz")

FAMILLES = ("gimbal", "rcs", "wheel", "surface", "total")
STATUTS = {-1: "absent", 0: "exact", 1: "mesure", 2: "approche", 3: "non modele"}


def _xyz(prefixe: str, suffixe: str = "") -> List[str]:
    return [prefixe + a + suffixe for a in AXES]


def _tenseur(prefixe: str, suffixe: str) -> List[str]:
    return [prefixe + t + suffixe for t in TENSEUR]


AUTORITE_ENTETE = tuple(
    ["protocol", "schema", "persistent_id", "found", "ut", "pressure_atm", "pressure_given", "mach",
     "dynamic_pressure_pa", "precision_mode"] + _xyz("moi_kg_m2_") + _xyz("com_from_reference_m_")
    + ["engine_thrust_full_kn", "engine_thrust_now_kn", "family_count", "family_stride", "module_count",
       "module_stride"])
AUTORITE_FAMILLE = tuple(
    ["family", "modules", "usable", "status"] + _xyz("authority_pos_", "_nm") + _xyz("authority_neg_", "_nm")
    + [n for a in AXES for s in SENS for n in _xyz("vector_%s_%s_" % (a, s))])
AUTORITE_MODULE = tuple(
    ["family", "part_flight_id", "part_persistent_id", "module_index", "usable", "status"]
    + _xyz("authority_pos_", "_nm") + _xyz("authority_neg_", "_nm") + ["extra_0", "extra_1", "extra_2"])

MASSE_ENTETE = tuple(
    ["protocol", "schema", "persistent_id", "found", "ut", "mode", "part_count", "physics_part_count", "mass_kg",
     "vessel_total_mass_kg", "dry_mass_kg", "resource_mass_kg"]
    + _xyz("com_from_reference_m_") + _xyz("stock_com_from_reference_m_") + _tenseur("inertia_", "_kg_m2")
    + _xyz("stock_moi_kg_m2_") + _xyz("stock_moi_replica_kg_m2_")
    + ["rates_status", "rates_dt_s", "mass_rate_kg_s"] + _xyz("com_rate_m_s_")
    + _tenseur("inertia_rate_", "_kg_m2_s") + _xyz("com_per_kg_", "_m_kg") + _tenseur("inertia_per_kg_", "_m2")
    + _xyz("fd_com_rate_m_s_") + _tenseur("fd_inertia_rate_", "_kg_m2_s")
    + ["control_part_flight_id", "root_part_flight_id", "decoupler_count", "decoupler_stride", "part_row_count",
       "part_row_stride"])
MASSE_DECOUPLEUR = tuple(
    ["part_flight_id", "part_persistent_id", "module_index", "kind", "decoupled", "inverse_stage",
     "separated_part_flight_id", "leaving_part_count", "control_leaves", "leaving_mass_kg"]
    + _xyz("leaving_com_m_") + _tenseur("leaving_inertia_", "_kg_m2") + ["remaining_mass_kg"]
    + _xyz("remaining_com_m_") + _tenseur("remaining_inertia_", "_kg_m2"))
MASSE_PIECE = tuple(
    ["part_flight_id", "part_persistent_id", "parent_index", "inverse_stage", "physics", "mass_kg", "dry_mass_kg",
     "resource_mass_kg"] + _xyz("position_m_") + ["mass_rate_kg_s"])

assert (len(AUTORITE_ENTETE), len(AUTORITE_FAMILLE), len(AUTORITE_MODULE)) == (22, 28, 15)
assert (len(MASSE_ENTETE), len(MASSE_DECOUPLEUR), len(MASSE_PIECE)) == (66, 29, 12)

MODE_PIECES = 1
TYPES_DECOUPLEUR = {0: "pile", 1: "omni", 2: "radial"}


class ReponseIllisible(ValueError):
    """Réponse de longueur, protocole ou schéma inattendus."""


def _lignes(v: List[float], debut: int, nombre: int, pas: int, champs: Sequence[str], nom: str) -> List[Dict]:
    if pas < len(champs):
        raise ReponseIllisible("%s : pas %d < %d champs" % (nom, pas, len(champs)))
    if len(v) < debut + nombre * pas:
        raise ReponseIllisible("%s : %d valeurs, %d attendues" % (nom, len(v), debut + nombre * pas))
    return [{c: float(v[debut + i * pas + k]) for k, c in enumerate(champs)} for i in range(nombre)]


def _entete(valeurs: Sequence[float], champs: Sequence[str], nom: str) -> Dict[str, float]:
    v = list(valeurs)
    if len(v) < len(champs):
        raise ReponseIllisible("%s : %d valeurs, au moins %d attendues" % (nom, len(v), len(champs)))
    if int(v[0]) != PROTOCOLE or int(v[1]) < SCHEMA:
        raise ReponseIllisible("%s : protocole %r, schema %r" % (nom, v[0], v[1]))
    return {c: float(v[i]) for i, c in enumerate(champs)}


def decoder_autorite(valeurs: Sequence[float]) -> Dict:
    """La réponse d'authority_v1 par nom ; ``familles`` indexées par nom, avec pos, neg et les vecteurs."""
    v = list(valeurs)
    h = _entete(v, AUTORITE_ENTETE, "authority_v1")
    # L en-tête a la longueur du schéma 1 ; les pas des lignes sont lus dans l en-tête.
    debut = len(AUTORITE_ENTETE)
    nf, pf = int(h["family_count"]), int(h["family_stride"])
    nm, pm = int(h["module_count"]), int(h["module_stride"])
    familles = _lignes(v, debut, nf, pf, AUTORITE_FAMILLE, "authority_v1 familles")
    modules = _lignes(v, debut + nf * pf, nm, pm, AUTORITE_MODULE, "authority_v1 modules")
    par_nom = {}
    for f in familles:
        nom = FAMILLES[int(f["family"])] if 0 <= int(f["family"]) < len(FAMILLES) else str(int(f["family"]))
        par_nom[nom] = {
            "modules": int(f["modules"]), "utilisables": int(f["usable"]), "statut": int(f["status"]),
            "pos": [f["authority_pos_%s_nm" % a] for a in AXES],
            "neg": [f["authority_neg_%s_nm" % a] for a in AXES],
            "vecteurs": {(a, s): [f["vector_%s_%s_%s" % (a, s, r)] for r in AXES] for a in AXES for s in SENS},
        }
    for m in modules:
        m["famille"] = FAMILLES[int(m["family"])] if 0 <= int(m["family"]) < len(FAMILLES) else str(int(m["family"]))
    return {"entete": h, "trouve": h["found"] == 1.0, "familles": par_nom, "modules": modules}


def _matrice(d: Dict[str, float], prefixe: str, suffixe: str) -> List[List[float]]:
    g = lambda t: d[prefixe + t + suffixe]  # noqa: E731
    return [[g("xx"), g("xy"), g("xz")], [g("xy"), g("yy"), g("yz")], [g("xz"), g("yz"), g("zz")]]


def decoder_masse(valeurs: Sequence[float]) -> Dict:
    """La réponse de mass_properties_v1 par nom ; tenseurs aussi en matrices 3x3."""
    v = list(valeurs)
    h = _entete(v, MASSE_ENTETE, "mass_properties_v1")
    debut = len(MASSE_ENTETE)
    nd, pd = int(h["decoupler_count"]), int(h["decoupler_stride"])
    np_, pp = int(h["part_row_count"]), int(h["part_row_stride"])
    decoupleurs = _lignes(v, debut, nd, pd, MASSE_DECOUPLEUR, "mass_properties_v1 decoupleurs")
    pieces = _lignes(v, debut + nd * pd, np_, pp, MASSE_PIECE, "mass_properties_v1 pieces")
    for d in decoupleurs:
        d["type"] = TYPES_DECOUPLEUR.get(int(d["kind"]), "?")
        d["inertie_partante"] = _matrice(d, "leaving_inertia_", "_kg_m2")
        d["inertie_restante"] = _matrice(d, "remaining_inertia_", "_kg_m2")
    return {
        "entete": h, "trouve": h["found"] == 1.0,
        "cdm": [h["com_from_reference_m_%s" % a] for a in AXES],
        "inertie": _matrice(h, "inertia_", "_kg_m2"),
        "derivee_inertie": _matrice(h, "inertia_rate_", "_kg_m2_s"),
        "derivees_valides": int(h["rates_status"]) == 1,
        "decoupleurs": decoupleurs, "pieces": pieces,
    }


def autorite(conn, persistent_id: str = "", pression_atm: float = -1.0) -> Dict:
    """Un appel d'authority_v1 (lecture seule). ``pression_atm`` négative : la pression actuelle."""
    return decoder_autorite(conn.control.authority_v1(str(persistent_id), float(pression_atm)))


def proprietes_masse(conn, persistent_id: str = "", parties: bool = False) -> Dict:
    """Un appel de mass_properties_v1 (lecture seule). Les dérivées demandent deux appels séparés dans le temps."""
    return decoder_masse(conn.control.mass_properties_v1(str(persistent_id), MODE_PIECES if parties else 0))


def masses_par_etage(m: Dict) -> Dict[int, float]:
    """Masse partante (kg) par étage de déclenchement (inverse_stage du découpleur), découpleurs non tirés."""
    out: Dict[int, float] = {}
    for d in m["decoupleurs"]:
        if d["decoupled"] == 1.0 or math.isnan(d["leaving_mass_kg"]):
            continue
        out[int(d["inverse_stage"])] = out.get(int(d["inverse_stage"]), 0.0) + d["leaving_mass_kg"]
    return out


def resume_autorite(a: Dict) -> List[str]:
    """Lignes lisibles : par famille, pos/neg par axe (kN.m)."""
    lignes = []
    for nom in FAMILLES:
        f = a["familles"].get(nom)
        if f is None:
            continue
        txt = "  ".join("%s +%.1f/-%.1f" % (ax, p / 1000.0, n / 1000.0) for ax, p, n in zip(AXES, f["pos"], f["neg"]))
        lignes.append("%-8s %2d/%2d %-10s %s kN.m" % (nom, f["utilisables"], f["modules"],
                                                   STATUTS.get(f["statut"], "?"), txt))
    return lignes
