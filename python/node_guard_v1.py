r"""Client minimal de NodeGuardV1 (conn.control.*_node_guard_v1), le chien de garde de l'exécution d'un nœud.

Décode les réponses par NOM (dispositions ``node_guard_arm_v1``, ``node_guard_beat_v1``, ``node_guard_state_v1``,
protocole 1, schéma 1) et appelle le service. Voir docs/services/node_guard_v1.md.

NÉ FERMÉ des deux côtés :
  * la DLL ne fait rien tant que ``arm_node_guard_v1`` n'a pas été appelé (aucune lecture, aucune écriture, aucun
    maillon dans la chaîne fly-by-wire) ;
  * ce client n'arme que si la variable d'environnement ``KSP_NODE_GUARD_V1`` vaut ``1`` : sinon ``armer`` ne
    l'appelle pas et rend ``None`` (le battement, le désarmement et la lecture restent permis : ils ne changent rien
    sans contrat).

Le contrat se réarme à chaque replanification (séquence croissante par jeton v2). Le battement : ``battre`` à chaque
tick de la boucle, OU une trame v2 acceptée du même jeton (``apply_control_frame``), l'un des deux suffit.
"""

from __future__ import annotations

import math
import os
from typing import Dict, Optional, Sequence, Tuple

PROTOCOLE = 1
SCHEMA = 1
DRAPEAU_ENV = "KSP_NODE_GUARD_V1"

# frame : le repère non tournant du corps principal (CelestialBody.non_rotating_reference_frame), le seul servi.
REPERE_NON_TOURNANT = 0

# rcs_axes_mask : les axes de translation de kRPC (Control.forward / right / up) tenus à 0 après une coupure.
RCS_AVANT = 1
RCS_DROITE = 2
RCS_HAUT = 4
RCS_TOUS = RCS_AVANT | RCS_DROITE | RCS_HAUT

CONE_DEFAUT_DEG = 10.0
BATTEMENT_DEFAUT_TICKS = 25

ARME_CHAMPS = ("armed", "tick_arm", "reason")
BATTEMENT_CHAMPS = ("ok", "tick", "dv_integrated")
ETAT_CHAMPS = (
    "armed", "tick_arm", "tick_cut", "reason_code", "dv_integrated", "dv_target", "ut_cut", "max_cone_deg",
    "sequence", "vessel_persistent_id", "tick", "last_heartbeat_tick", "heartbeat_ticks", "cone_deg",
    "deadline_ut", "rcs_axes_mask", "accel_along", "cone_now_deg", "out_of_cone_ticks", "dv_abs",
    "steps_integrated", "stale_steps", "state_age", "engines_cut", "rcs_hold_mask", "hold_writes",
    "main_throttle_zeroed", "ut_arm", "direction_x", "direction_y", "direction_z",
)
assert len(ETAT_CHAMPS) == 31

# reason_code de node_guard_state_v1.
RAISONS = {
    -1: "aucun contrat",
    0: "arme",
    1: "C1 dv atteint",
    2: "C2 heure limite",
    3: "C3 cone",
    4: "C4 battement",
    5: "C5 vaisseau",
    6: "C6 bail",
    7: "desarme par le client",
}
# reason de node_guard_arm_v1.
ARME_RAISONS = {0: "arme", 1: "sequence pas plus recente (contrat en place inchange)"}


class GardeIllisible(ValueError):
    """Réponse plus courte que la disposition."""


def drapeau_arme(env: Optional[Dict[str, str]] = None) -> bool:
    """Vrai seulement si ``KSP_NODE_GUARD_V1`` vaut exactement ``1`` (né fermé)."""
    env = os.environ if env is None else env
    return env.get(DRAPEAU_ENV, "0").strip() == "1"


def _decoder(valeurs: Sequence[float], champs: Tuple[str, ...], nom: str) -> Dict[str, float]:
    v = list(valeurs)
    if len(v) < len(champs):
        raise GardeIllisible("%s : %d valeurs, %d attendues" % (nom, len(v), len(champs)))
    return {c: float(v[i]) for i, c in enumerate(champs)}


def decoder_armement(valeurs: Sequence[float]) -> Dict[str, float]:
    d = _decoder(valeurs, ARME_CHAMPS, "node_guard_arm_v1")
    d["armed"] = int(d["armed"])
    d["reason"] = int(d["reason"])
    d["motif"] = ARME_RAISONS.get(d["reason"], "raison inconnue %d" % d["reason"])
    return d


def decoder_battement(valeurs: Sequence[float]) -> Dict[str, float]:
    d = _decoder(valeurs, BATTEMENT_CHAMPS, "node_guard_beat_v1")
    d["ok"] = int(d["ok"])
    return d


def decoder_etat(valeurs: Sequence[float]) -> Dict[str, float]:
    """L'état par nom ; une queue plus longue (schéma futur) est tolérée."""
    d = _decoder(valeurs, ETAT_CHAMPS, "node_guard_state_v1")
    d["armed"] = int(d["armed"])
    d["reason_code"] = int(d["reason_code"])
    d["motif"] = RAISONS.get(d["reason_code"], "raison inconnue %d" % d["reason_code"])
    return d


def unitaire(direction: Sequence[float]) -> Tuple[float, float, float]:
    """La direction normalisée (la DLL exige l'unité à 1e-3 près)."""
    x, y, z = (float(c) for c in direction)
    n = math.sqrt(x * x + y * y + z * z)
    if not (n > 0.0) or math.isinf(n):
        raise ValueError("direction nulle ou non finie")
    return x / n, y / n, z / n


class GardeNoeud:
    """Un contrat par jeton v2 ; ``conn.control`` (ou un faux) suffit. Aucune boucle ici."""

    def __init__(self, control, jeton: str, persistent_id, env: Optional[Dict[str, str]] = None):
        self.control = control
        self.jeton = jeton
        self.pid = str(int(persistent_id))
        self.env = env
        self.sequence = 0

    def armer(self, dv_cible: float, direction: Sequence[float], ut_limite: float,
              cone_deg: float = CONE_DEFAUT_DEG, battement_ticks: int = BATTEMENT_DEFAUT_TICKS,
              axes_rcs: int = 0) -> Optional[Dict[str, float]]:
        """Arme (ou réarme) le contrat ; ``None`` sans le drapeau (rien envoyé)."""
        if not drapeau_arme(self.env):
            return None
        dx, dy, dz = unitaire(direction)
        self.sequence += 1
        r = self.control.arm_node_guard_v1(self.jeton, self.pid, float(dv_cible), dx, dy, dz, REPERE_NON_TOURNANT,
                                           float(cone_deg), float(ut_limite), int(battement_ticks), int(axes_rcs),
                                           self.sequence)
        return decoder_armement(r)

    def battre(self) -> Dict[str, float]:
        return decoder_battement(self.control.heartbeat_node_guard_v1(self.jeton, self.sequence))

    def desarmer(self) -> Dict[str, float]:
        return decoder_battement(self.control.disarm_node_guard_v1(self.jeton))

    def etat(self) -> Dict[str, float]:
        return decoder_etat(self.control.node_guard_state_v1(self.pid))
