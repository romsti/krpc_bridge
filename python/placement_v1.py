r"""Client minimal de conn.control.placement_*_v1 (PlacementV1, banc de rentrée du Ship).

Décode la réponse (disposition ``placement_v1``, protocole 1, schéma 1, 28 valeurs) par NOM, et appelle le service.

NÉ FERMÉ des deux côtés :
  * la DLL ne déplace rien sans le bit 1 de ``mode`` (EXÉCUTER) : sans lui, c'est un essai à blanc ;
  * ce client n'envoie le bit 1 que si la variable d'environnement ``KSP_PLACEMENT_V1`` vaut ``1`` ET que l'appelant
    passe ``executer=True``. Sinon il envoie un essai à blanc, quoi qu'on lui demande.

Un appel = au plus un placement ; la DLL refuse le suivant tant que le précédent se pose (code 5). Aucune boucle ici.

AUTRE CORPS : ``placer_surface`` et ``placer_orbite`` acceptent ``corps`` (le nom du corps tel que le jeu le
donne ; aucun nom n'est écrit ici). Ils appellent alors ``placement_surface_body_v1`` / ``placement_orbit_body_v1``
avec le bit 4 de ``mode`` (CHANGER DE CORPS), sans lequel la DLL refuse un corps qui n'est pas celui du vaisseau
(code 15). Né fermé une fois de plus : avec ``corps``, le bit 1 n'est envoyé que si ``KSP_PLACEMENT_V1`` ET
``KSP_PLACEMENT_CORPS`` valent ``1`` et que l'appelant passe ``executer=True``. Sans ``corps``, rien ne change :
mêmes appels, mêmes arguments qu'avant.

Voir docs/services/placement_v1.md.
"""

from __future__ import annotations

import math
import os
from typing import Dict, List, Optional, Sequence

PROTOCOLE = 1
SCHEMA = 1
LONGUEUR = 28

DRAPEAU_ENV = "KSP_PLACEMENT_V1"
DRAPEAU_CORPS_ENV = "KSP_PLACEMENT_CORPS"

MODE_EXECUTER = 1
MODE_REFUS_DENSE = 2
MODE_CHANGER_CORPS = 4

CHAMPS = (
    "protocol", "schema", "kind", "code", "executed", "mode", "ut", "vessel_persistent_id", "body_index",
    "sma_m", "eccentricity", "inclination_deg", "lan_deg", "arg_pe_deg", "mean_anomaly_rad",
    "periapsis_altitude_m", "apoapsis_altitude_m", "altitude_m", "speed_m_s", "terrain_altitude_m",
    "q_target_pa", "q_now_pa", "max_q_pa", "placements", "last_placement_ut", "settling",
    "latitude_deg", "longitude_deg",
)
assert len(CHAMPS) == LONGUEUR

CODES = {
    0: "accepte",
    1: "pas en vol (scene ou FlightGlobals pas pret)",
    2: "pas le vaisseau actif (ou identifiant absent pour executer)",
    3: "entree invalide",
    4: "acceleration du temps active",
    5: "le placement precedent se pose encore",
    6: "cible a moins de 1000 m du terrain",
    7: "pression dynamique actuelle au-dessus du maximum",
    8: "pression dynamique a la cible au-dessus du maximum",
    9: "maximum de pression dynamique absent ou nul",
    10: "trajectoire non elliptique dans la sphere d'influence",
    11: "KSP a leve une exception pendant le placement",
    12: "bits de mode inconnus",
    13: "vaisseau en cours de pose au sol (easing in)",
    14: "corps inconnu du jeu (ou plusieurs de ce nom a la casse pres)",
    15: "changement de corps ferme (bit 4 de mode absent)",
    16: "changement de corps vers un point dans l'atmosphere du nouveau corps",
}


class PlacementIllisible(ValueError):
    """Réponse de longueur, protocole ou schéma inattendus."""


def drapeau_arme(env: Optional[Dict[str, str]] = None) -> bool:
    """Vrai seulement si ``KSP_PLACEMENT_V1`` vaut exactement ``1`` (né fermé)."""
    env = os.environ if env is None else env
    return env.get(DRAPEAU_ENV, "0").strip() == "1"


def drapeau_corps_arme(env: Optional[Dict[str, str]] = None) -> bool:
    """Vrai seulement si ``KSP_PLACEMENT_CORPS`` vaut exactement ``1`` (né fermé)."""
    env = os.environ if env is None else env
    return env.get(DRAPEAU_CORPS_ENV, "0").strip() == "1"


def corps_disponible(conn) -> bool:
    """La DLL déployée sait placer autour d'un corps nommé."""
    return hasattr(conn.control, "placement_surface_body_v1") and hasattr(conn.control, "placement_orbit_body_v1")


def trouver_corps(noms: Sequence[str], demande: Optional[str]) -> Optional[str]:
    """Le nom du jeu qui répond à ``demande``, comme la DLL le cherche (``Placement.FindBody``) : le nom exact, sinon
    le seul qui n'en diffère que par la casse ; ``None`` si aucun, ou plusieurs à la casse près."""
    if not demande:
        return None
    if demande in noms:
        return demande
    proches = [n for n in noms if n is not None and n.lower() == demande.lower()]
    return proches[0] if len(proches) == 1 else None


def decoder(valeurs: Sequence[float]) -> Dict[str, float]:
    """La réponse de la DLL en dictionnaire par nom ; une queue plus longue (schéma futur) est tolérée."""
    v = list(valeurs)
    if len(v) < LONGUEUR:
        raise PlacementIllisible("placement_v1 : %d valeurs, %d attendues" % (len(v), LONGUEUR))
    if int(v[0]) != PROTOCOLE or int(v[1]) < SCHEMA:
        raise PlacementIllisible("placement_v1 : protocole %r, schema %r" % (v[0], v[1]))
    d = {nom: float(v[i]) for i, nom in enumerate(CHAMPS)}
    d["code"] = int(d["code"])
    d["executed"] = int(d["executed"])
    d["kind"] = int(d["kind"])
    d["motif"] = CODES.get(d["code"], "code inconnu %d" % d["code"])
    return d


def mode_envoye(executer: bool, refus_dense: bool, env: Optional[Dict[str, str]] = None,
                corps: Optional[str] = None) -> int:
    """Le mode réellement envoyé : le bit 1 seulement avec le drapeau armé ET la demande explicite.

    Avec ``corps`` : le bit 4 en plus (sans lui la DLL refuse un corps qui n'est pas celui du vaisseau, même à
    blanc), et le bit 1 seulement si ``KSP_PLACEMENT_CORPS`` est armé lui aussi.
    """
    mode = MODE_REFUS_DENSE if refus_dense else 0
    if corps is None:
        if executer and drapeau_arme(env):
            mode |= MODE_EXECUTER
        return mode
    mode |= MODE_CHANGER_CORPS
    if executer and drapeau_arme(env) and drapeau_corps_arme(env):
        mode |= MODE_EXECUTER
    return mode


def statut(conn, persistent_id: str = "") -> Dict[str, float]:
    """Lecture seule : ce que rencontrerait un placement maintenant (et l'identifiant du vaisseau actif)."""
    return decoder(conn.control.placement_status_v1(persistent_id))


def placer_surface(conn, persistent_id: str, latitude: float, longitude: float, altitude: float, vitesse: float,
                   pente: float, cap: float, executer: bool = False, refus_dense: bool = True,
                   q_max_pa: float = 500.0, env: Optional[Dict[str, str]] = None,
                   corps: Optional[str] = None) -> Dict[str, float]:
    """Un appel de placement_surface_v1 ; essai à blanc sauf drapeau armé et ``executer``.

    Avec ``corps`` : placement_surface_body_v1 autour de ce corps (latitude, longitude, altitude : les siennes).
    """
    mode = mode_envoye(executer, refus_dense, env, corps)
    if corps is not None:
        return decoder(conn.control.placement_surface_body_v1(
            str(persistent_id), str(corps), float(latitude), float(longitude), float(altitude), float(vitesse),
            float(pente), float(cap), int(mode), float(q_max_pa)))
    return decoder(conn.control.placement_surface_v1(str(persistent_id), float(latitude), float(longitude),
                                                     float(altitude), float(vitesse), float(pente), float(cap),
                                                     int(mode), float(q_max_pa)))


def placer_orbite(conn, persistent_id: str, demi_grand_axe: float, excentricite: float, inclinaison: float,
                  noeud: float, arg_periapse: float, anomalie_moyenne: float, executer: bool = False,
                  refus_dense: bool = True, q_max_pa: float = 500.0,
                  env: Optional[Dict[str, str]] = None, corps: Optional[str] = None) -> Dict[str, float]:
    """Un appel de placement_orbit_v1 ; essai à blanc sauf drapeau armé et ``executer``.

    Avec ``corps`` : placement_orbit_body_v1, l'ellipse autour de ce corps.
    """
    mode = mode_envoye(executer, refus_dense, env, corps)
    if corps is not None:
        return decoder(conn.control.placement_orbit_body_v1(
            str(persistent_id), str(corps), float(demi_grand_axe), float(excentricite), float(inclinaison),
            float(noeud), float(arg_periapse), float(anomalie_moyenne), int(mode), float(q_max_pa)))
    return decoder(conn.control.placement_orbit_v1(str(persistent_id), float(demi_grand_axe), float(excentricite),
                                                   float(inclinaison), float(noeud), float(arg_periapse),
                                                   float(anomalie_moyenne), int(mode), float(q_max_pa)))


def resume(d: Dict[str, float]) -> List[str]:
    """Lignes lisibles d'une réponse."""
    def f(x, unite="", k=1.0, n=1):
        return "NaN" if x is None or (isinstance(x, float) and math.isnan(x)) else ("%.*f%s" % (n, x / k, unite))

    def i(x):
        return -1 if x is None or (isinstance(x, float) and math.isnan(x)) else int(x)
    return [
        "code %d (%s), execute %d, mode %d" % (d["code"], d["motif"], d["executed"], i(d["mode"])),
        "UT %s, vaisseau %s, corps %d" % (f(d["ut"]), f(d["vessel_persistent_id"], n=0), i(d["body_index"])),
        "cible : alt %s, vitesse %s, lat %s, lon %s, terrain %s" % (
            f(d["altitude_m"], " km", 1000.0, 2), f(d["speed_m_s"], " m/s"), f(d["latitude_deg"], " deg", n=3),
            f(d["longitude_deg"], " deg", n=3), f(d["terrain_altitude_m"], " m", n=0)),
        "orbite : a %s, e %s, i %s, periapse %s, apoapse %s" % (
            f(d["sma_m"], " km", 1000.0, 1), f(d["eccentricity"], n=4), f(d["inclination_deg"], " deg", n=2),
            f(d["periapsis_altitude_m"], " km", 1000.0, 1), f(d["apoapsis_altitude_m"], " km", 1000.0, 1)),
        "q : cible %s, maintenant %s, max %s ; placements %d, se pose %d" % (
            f(d["q_target_pa"], " Pa"), f(d["q_now_pa"], " Pa"), f(d["max_q_pa"], " Pa"), i(d["placements"]),
            i(d["settling"])),
    ]
