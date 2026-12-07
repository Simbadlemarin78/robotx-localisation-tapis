"""
Suiveur : enchaîne les localisations image après image, sans odométrie.

Utilisé par le suivi d'une vidéo (scripts/localiser_video.py) et par la
localisation en direct (scripts/localiser_direct.py). Quand l'OTOS sera
branché (étape 6), l'estimation de départ viendra du filtre de Kalman au
lieu de la vitesse constante ci-dessous ; le reste ne change pas.

Règles :
  - pas encore de pose, ou plus de 0,5 s sans pose acceptée : recherche
    dans TOUTE la carte (plus lente, et on exige plus d'inliers car aucune
    fenêtre ne filtre les leurres) ;
  - sinon : estimation de départ = dernière pose prolongée à vitesse
    constante jusqu'à l'instant de l'image, recherche dans la fenêtre ;
  - une pose trop loin de l'estimation de départ (plus de 150 mm ou 20°)
    est refusée : c'est un saut impossible.
Les temps sont en secondes : les images du direct n'arrivent pas à
intervalle fixe.
"""

import math
from dataclasses import dataclass

from .reperes import ecart_angle_deg, normaliser_angle_deg

SAUT_MAX_MM = 150.0
SAUT_MAX_DEG = 20.0
PERTE_AVANT_RECHERCHE_GLOBALE_S = 0.5
INLIERS_MIN_RECHERCHE_GLOBALE = 20


@dataclass
class Etape:
    """Ce que le suiveur a conclu pour une image."""
    t: float
    mode: str            # "globale" ou "fenêtre"
    accepte: bool
    etat: str            # "mesurée", "prolongée" (pose estimée, pas mesurée) ou "perdue"
    pose: tuple          # pose mesurée si acceptée, sinon estimation de départ (ou None)
    resultat: object     # Resultat du Localisateur (debug compris si demandé)


class Suiveur:
    def __init__(self, localisateur, pose_initiale=None, garder_debug=False):
        self.loc = localisateur
        self.garder_debug = garder_debug
        self.derniere = None          # (t, pose) dernière pose acceptée
        self.avant_derniere = None
        self.pose_initiale = pose_initiale
        self.n_globales = 0

    def estimation(self, t):
        """Estimation de départ à l'instant t, ou None si perdu.
        pose_initiale peut être une fonction de t (la pose du robot prolongée
        avec les vitesses de l'Arduino, en calibration) : tant qu'aucune image
        n'est reconnue, la recherche suit le robot. Une pose fixe ne suit pas :
        une caméra qui ne voit rien d'exploitable au départ cherchait ensuite
        le robot à sa place de départ pendant toute la séquence (calibration
        du 07/12/2026 depuis 1 m du bord jaune : caméra arrière, 0 image)."""
        if self.derniere is None:
            return self.pose_initiale(t) if callable(self.pose_initiale) else self.pose_initiale
        t1, p1 = self.derniere
        if t - t1 > PERTE_AVANT_RECHERCHE_GLOBALE_S:
            return None
        if self.avant_derniere is None:
            return p1
        t0, p0 = self.avant_derniere
        k = (t - t1) / max(t1 - t0, 1e-6)
        return (p1[0] + k * (p1[0] - p0[0]), p1[1] + k * (p1[1] - p0[1]),
                float(normaliser_angle_deg(p1[2] + k * ecart_angle_deg(p1[2], p0[2]))))

    def traiter(self, image, t):
        depart = self.estimation(t)
        mode = "globale" if depart is None else "fenêtre"
        r = self.loc.localiser(image, depart, garder_debug=self.garder_debug)

        accepte = r.succes
        if accepte and mode == "globale" and r.n_inliers < INLIERS_MIN_RECHERCHE_GLOBALE:
            accepte, r.raison = False, "recherche globale peu sûre"
        if accepte and depart is not None:
            saut = math.hypot(r.pose[0] - depart[0], r.pose[1] - depart[1])
            if saut > SAUT_MAX_MM or abs(ecart_angle_deg(r.pose[2], depart[2])) > SAUT_MAX_DEG:
                accepte, r.raison = False, f"saut impossible ({saut:.0f} mm)"

        if accepte:
            self.n_globales += mode == "globale"
            self.avant_derniere, self.derniere = self.derniere, (t, r.pose)
            self.pose_initiale = None
            return Etape(t, mode, True, "mesurée", r.pose, r)
        etat = "prolongée" if depart is not None else "perdue"
        return Etape(t, mode, False, etat, depart, r)
