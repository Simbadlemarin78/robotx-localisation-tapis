"""
Filtre de Kalman (étendu) qui fusionne l'odométrie et les caméras.

Ce qu'il remplace : tapis/pilotage.py, EstimateurPose. Là, chaque pose
caméra ÉCRASAIT l'estimation (recalage complet). Or les deux sources ne se
trompent pas de la même façon :
  - l'odométrie (vitesses appliquées renvoyées par l'Arduino, 50 fois/s) est
    très régulière sur 50 ms, mais elle dérive avec la distance (glissement
    des roues mecanum : quelques % en avant, plus en crabe) ;
  - la caméra ne dérive pas, mais chaque pose est bruitée : ±0,5 mm à l'arrêt,
    ±4 à 7 mm en roulant à 100 mm/s (vibrations : mesuré sur l'essai 3 du
    01/12/2026), et les deux caméras peuvent être en désaccord de ~20 mm.
Le filtre tient une pose ET son incertitude (matrice de covariance P), et
pondère chaque mesure : en roulant, une pose caméra ne déplace l'estimation
que d'une fraction de l'écart ; à l'arrêt, la caméra est très précise et
l'emporte vite. Le bruit des caméras se moyenne au lieu de faire sauter la
pose que suit le régulateur.

Glissement des roues : en plus de la pose, le filtre estime trois facteurs
(avance, crabe, rotation) tels que vitesse vraie = facteur × vitesse
annoncée par l'Arduino. Sans eux, faire moins confiance aux caméras en
roulant laisserait l'estimation en retard d'autant que le glissement (5 à
10 mm en simulation) ; avec, le filtre apprend en quelques dizaines de cm
que le robot fait 4 % de moins que prévu en avant, 10 % en crabe, etc. Ils
complètent config/roues.json (corrections mesurées à la calibration) :
partant de 1, ils corrigent ce qui reste, et suivent l'état du tapis.

Compensation du retard : une pose caméra date de l'instant de la PRISE DE
VUE (tapis/flux.py), 50 à 150 ms avant qu'elle soit calculée. Le filtre
garde 2 s d'historique (instant, vitesse appliquée, état, covariance) :
  1. il revient à l'état qu'il avait à l'instant de la prise de vue ;
  2. il y applique la correction (au bon instant, donc au bon endroit) ;
  3. il rejoue les vitesses reçues depuis, jusqu'à maintenant.
C'est exact (même résultat que si la mesure était arrivée sans retard), et
ça coûte ~10 pas de calcul par pose.

Mesures aberrantes : une mesure trop loin de ce que le filtre attend (au
sens de son incertitude, distance de Mahalanobis) compte moins (sa
covariance est gonflée). Mais si les mesures, ensemble, contredisent
l'odométrie (moyenne des 5 dernières distances de Mahalanobis² au-dessus de
SEUIL_INCOHERENT), c'est le filtre qui se trompe : robot poussé, bloqué
contre un bord ou un adversaire, moteurs sans courant (essai réel du
01/12/2026, 16h12 : l'Arduino annonçait 175 mm/s, les caméras voyaient le
robot immobile). Il « reprend » alors : il gonfle son incertitude (pose et
glissement) et suit les caméras, comme l'ancien estimateur.

Conventions : état (x mm, y mm, cap rad, facteurs avance, crabe, rotation)
en repère table ; vitesses dans le repère du robot (vx vers l'avant, vy vers
la gauche, mm/s ; w rad/s) ; les poses échangées avec le reste du code sont
(x, y, cap en degrés), comme partout ailleurs.
"""

import math
import threading
from collections import deque

import numpy as np

from .reperes import normaliser_angle_deg

# ----------------------------------------------------------------------------
# Réglages (en unités parlantes). Les valeurs viennent de l'essai 3 (01/12) et
# de la simulation (scripts/banc_kalman.py, scripts/piloter.py --simulation).
# ----------------------------------------------------------------------------
# Odométrie : écart-type de l'erreur de vitesse NON systématique (le
# systématique est dans les facteurs de glissement), en fraction de la vitesse.
ODO_AVANT = 0.03
ODO_COTE = 0.05
ODO_ROTATION = 0.04
ODO_PLANCHER_MM_S = 1.0          # même immobile, l'estimation n'est pas parfaite (robot poussé)
ODO_PLANCHER_RAD_S = math.radians(0.3)
ODO_CORRELATION_S = 0.1          # une erreur de vitesse dure ~0,1 s
# Facteurs de glissement : incertitude au départ, et vitesse à laquelle ils
# peuvent changer (marche aléatoire, par √s).
GLISSEMENT_INITIAL = (0.05, 0.12, 0.08)       # avance, crabe, rotation
GLISSEMENT_DERIVE = (0.005, 0.01, 0.008)
# Bornes (avance, crabe, rotation). Crabe plus large : sur le vrai robot (essai du
# 01/12, 16h41), le filtre a appris ~0,75 en crabe, contre ~1,0 en avant et en rotation.
GLISSEMENT_MIN = np.array([0.8, 0.6, 0.8])
GLISSEMENT_MAX = np.array([1.25, 1.25, 1.25])
# Caméras (pose fusionnée) : écart-type à l'arrêt, et ce qui s'ajoute par
# 100 mm/s de vitesse (vibrations) et par rad/s de rotation.
CAM_ARRET_MM = 2.0
CAM_PAR_100MM_S_MM = 4.0
CAM_ARRET_DEG = 0.15
CAM_PAR_100MM_S_DEG = 0.25
CAM_PAR_RAD_S_DEG = 0.8
CAM_MAX_MM = 20.0
CAM_UNE_SEULE = 1.3              # une seule caméra au lieu de deux : un peu moins sûr
# Mesure aberrante : distance de Mahalanobis² au-delà de ce seuil (3 degrés de
# liberté : 11,3 = 1 % de chances pour une mesure normale).
SEUIL_ABERRANTE = 11.3
# Reprise : moyenne des 5 dernières distances² au-dessus de 8 (attendu : 3 ;
# au-delà de 8, une chance sur 2 000 si le filtre a raison).
SEUIL_INCOHERENT = 8.0
MESURES_INCOHERENCE = 5
PLAFOND_D2 = 20.0
INCERTITUDE_INITIALE_MM = 10.0
INCERTITUDE_INITIALE_DEG = 1.0

N = 6                            # x, y, cap, facteur avance, facteur crabe, facteur rotation


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def bruit_mesure(vitesse=(0.0, 0.0, 0.0), n_cameras=1, ecart=None):
    """Covariance (3×3 : mm², mm², rad²) d'une pose caméra fusionnée.
    vitesse : (vx, vy, w) du robot ; ecart : désaccord entre caméras (mm, °)
    renvoyé par tapis/fusion.py, ou None."""
    v = math.hypot(vitesse[0], vitesse[1])
    w = abs(vitesse[2])
    s_xy = min(CAM_MAX_MM, CAM_ARRET_MM + CAM_PAR_100MM_S_MM * v / 100.0)
    s_cap = CAM_ARRET_DEG + CAM_PAR_100MM_S_DEG * v / 100.0 + CAM_PAR_RAD_S_DEG * w
    if n_cameras <= 1:
        s_xy, s_cap = s_xy * CAM_UNE_SEULE, s_cap * CAM_UNE_SEULE
    var_xy, var_cap = s_xy ** 2, s_cap ** 2
    if ecart is not None:
        # Deux caméras en désaccord : la vérité est quelque part entre les deux.
        var_xy += (0.5 * ecart[0]) ** 2
        var_cap += (0.5 * ecart[1]) ** 2
    return np.diag([var_xy, var_xy, math.radians(math.sqrt(var_cap)) ** 2])


class FiltreKalman:
    """Même interface que pilotage.EstimateurPose (initialiser, predire,
    pose_a, corriger, age_mesure, pose, t), utilisable à sa place.
    glissement=False : pas de facteurs de glissement (filtre à 3 états)."""

    def __init__(self, duree_historique_s=2.0, glissement=True):
        self.verrou = threading.Lock()
        self.glissement = glissement
        self.x = None                    # np.array([x, y, cap_rad, ka, kc, kr])
        self.P = None
        self.t = None
        self.u = (0.0, 0.0, 0.0)         # dernière vitesse reçue
        # Historique : (t, vitesse appliquée sur ]t_précédent, t], x, P)
        self.historique = deque()
        self.duree = duree_historique_s
        self.t_derniere_mesure = None
        self.d2_recents = deque(maxlen=MESURES_INCOHERENCE)
        self.reprises = 0
        self.derniere = {}               # diagnostic de la dernière correction

    # ------------------------------------------------------------- outils
    def _propager(self, x, P, u, dt):
        """Avance l'état de dt secondes à la vitesse annoncée u = (vx, vy, w)."""
        if dt <= 0:
            return x, P
        vx, vy, w = u
        ka, kc, kr = x[3], x[4], x[5]
        ax, ay, aw = ka * vx, kc * vy, kr * w          # vitesse vraie estimée
        milieu = x[2] + 0.5 * aw * dt
        c, s = math.cos(milieu), math.sin(milieu)
        dX = (c * ax - s * ay) * dt                     # déplacement en repère table
        dY = (s * ax + c * ay) * dt
        nx = x.copy()
        nx[0] += dX
        nx[1] += dY
        nx[2] = _wrap(x[2] + aw * dt)
        F = np.eye(N)
        F[0, 2], F[1, 2] = -dY, dX
        F[0, 3], F[1, 3] = c * vx * dt, s * vx * dt
        F[0, 4], F[1, 4] = -s * vy * dt, c * vy * dt
        F[0, 5], F[1, 5] = -dY * 0.5 * w * dt, dX * 0.5 * w * dt
        F[2, 5] = w * dt
        # Bruit de l'odométrie : écart-type de vitesse proportionnel à la
        # vitesse, dans le repère du robot, puis tourné dans le repère table.
        sx = ODO_AVANT * abs(vx) + ODO_PLANCHER_MM_S
        sy = ODO_COTE * abs(vy) + ODO_PLANCHER_MM_S
        sw = ODO_ROTATION * abs(w) + ODO_PLANCHER_RAD_S
        k = ODO_CORRELATION_S * dt        # variance de position ~ σ_v² × τ × dt
        R = np.array([[c, -s], [s, c]])
        Q = np.zeros((N, N))
        Q[:2, :2] = R @ np.diag([sx * sx * k, sy * sy * k]) @ R.T
        Q[2, 2] = sw * sw * k
        if self.glissement:
            Q[3:, 3:] = np.diag(np.square(GLISSEMENT_DERIVE) * dt)
        else:
            F[:, 3:] = 0.0
            F[3:, 3:] = np.eye(3)
        return nx, F @ P @ F.T + Q

    @staticmethod
    def _vers_pose(x):
        return (float(x[0]), float(x[1]), float(normaliser_angle_deg(math.degrees(x[2]))))

    # ------------------------------------------------- interface publique
    @property
    def pose(self):
        with self.verrou:
            return None if self.x is None else self._vers_pose(self.x)

    def initialiser(self, t, pose, R=None):
        """Première pose (caméra). Les facteurs de glissement déjà appris
        sont gardés si le filtre est réinitialisé."""
        with self.verrou:
            k = self.x[3:].copy() if self.x is not None else np.ones(3)
            # Réinitialisation (robot perdu puis retrouvé) : on garde les facteurs
            # appris, mais on rouvre leur incertitude (ils ont pu être faussés).
            Pk = np.diag(np.square(GLISSEMENT_INITIAL))
            if self.P is not None:
                Pk = np.maximum(self.P[3:, 3:], Pk)
            x = np.concatenate([[pose[0], pose[1], math.radians(pose[2])], k])
            P = np.zeros((N, N))
            P[:3, :3] = (np.array(R, float) if R is not None else
                         np.diag([INCERTITUDE_INITIALE_MM ** 2, INCERTITUDE_INITIALE_MM ** 2,
                                  math.radians(INCERTITUDE_INITIALE_DEG) ** 2]))
            P[3:, 3:] = Pk if self.glissement else 0.0
            self.x, self.P, self.t = x, P, t
            self.historique.clear()
            self.historique.append((t, (0.0, 0.0, 0.0), x.copy(), P.copy()))
            self.t_derniere_mesure = t
            self.d2_recents.clear()

    def predire(self, t, vx, vy, w):
        with self.verrou:
            if self.x is None:
                return
            u = (float(vx), float(vy), float(w))
            dt = t - self.t
            if dt < 0:
                return
            self.x, self.P = self._propager(self.x, self.P, u, dt)
            self.t, self.u = t, u
            self.historique.append((t, u, self.x.copy(), self.P.copy()))
            while len(self.historique) > 2 and self.historique[1][0] < t - self.duree:
                self.historique.popleft()

    def pose_a(self, t):
        """Pose estimée à l'instant t (interpolée dans l'historique)."""
        with self.verrou:
            if self.x is None:
                return None
            h = self.historique
            if not h or t >= h[-1][0]:
                return self._vers_pose(self.x)
            if t <= h[0][0]:
                return self._vers_pose(h[0][2])
            i = self._indice_apres(t)
            t0, _, x0, _ = h[i - 1]
            t1, _, x1, _ = h[i]
            k = (t - t0) / max(t1 - t0, 1e-9)
            return self._vers_pose(x0[:3] + k * np.array([x1[0] - x0[0], x1[1] - x0[1], _wrap(x1[2] - x0[2])]))

    def _indice_apres(self, t):
        """Indice de la première entrée de l'historique d'instant >= t (>= 1)."""
        h = self.historique
        lo, hi = 1, len(h) - 1
        while lo < hi:
            m = (lo + hi) // 2
            if h[m][0] >= t:
                hi = m
            else:
                lo = m + 1
        return lo

    def incertitude(self):
        """Écarts-types (mm, mm, °) de l'estimation actuelle."""
        with self.verrou:
            if self.P is None:
                return None
            d = np.sqrt(np.maximum(np.diag(self.P)[:3], 0.0))
            return float(d[0]), float(d[1]), float(math.degrees(d[2]))

    def facteurs_glissement(self):
        """(avance, crabe, rotation) : vitesse vraie / vitesse annoncée, appris en roulant."""
        with self.verrou:
            return None if self.x is None else tuple(float(v) for v in self.x[3:])

    def corriger(self, t_image, mesure, R=None):
        """Pose caméra (x, y, cap°) prise à t_image, de covariance R (3×3,
        bruit_mesure() si None). Renvoie un petit diagnostic (dict)."""
        R = bruit_mesure() if R is None else np.asarray(R, float)
        z = np.array([mesure[0], mesure[1], math.radians(mesure[2])], float)
        with self.verrou:
            if self.x is None:
                return {"acceptee": False, "raison": "pas initialisé"}
            h = self.historique
            if t_image < h[0][0] - 1e-6:
                return {"acceptee": False, "raison": "mesure trop vieille"}
            # 1. État à l'instant de la prise de vue.
            if t_image >= h[-1][0]:
                i = len(h)                         # rien à rejouer
                x, P = self._propager(self.x, self.P, self.u, t_image - h[-1][0])
                u_suivant = None
            else:
                i = self._indice_apres(t_image)
                t0, _, x0, P0 = h[i - 1]
                u_suivant = h[i][1]
                x, P = self._propager(x0, P0, u_suivant, t_image - t0)
            # 2. Correction (on mesure x, y, cap : H = [I3 0]).
            nu = z - x[:3]
            nu[2] = _wrap(nu[2])
            S = P[:3, :3] + R
            d2 = float(nu @ np.linalg.solve(S, nu))
            info = {"acceptee": True, "d2": d2, "innovation_mm": float(math.hypot(nu[0], nu[1])),
                    "innovation_deg": float(math.degrees(nu[2])), "age_s": float(self.t - t_image),
                    "reprise": False}
            self.d2_recents.append(min(d2, PLAFOND_D2))     # une fausse pose isolée ne suffit pas
            if (len(self.d2_recents) == MESURES_INCOHERENCE
                    and sum(self.d2_recents) / MESURES_INCOHERENCE > SEUIL_INCOHERENT):
                # Les caméras contredisent l'odométrie depuis plusieurs mesures :
                # c'est le filtre qui se trompe. Il reprend confiance dans les caméras.
                P = P.copy()
                P[:3, :3] += np.diag(nu ** 2)
                if self.glissement:
                    P[3:, 3:] = np.maximum(P[3:, 3:], np.diag(np.square(GLISSEMENT_INITIAL)))
                self.d2_recents.clear()
                self.reprises += 1
                info["reprise"] = True
                S = P[:3, :3] + R
            elif d2 > SEUIL_ABERRANTE:
                R = R * (d2 / SEUIL_ABERRANTE)          # mesure isolée douteuse : elle compte moins
                S = P[:3, :3] + R
            K = P[:, :3] @ np.linalg.inv(S)
            x = x + K @ nu
            x[2] = _wrap(x[2])
            if self.glissement:
                x[3:] = np.clip(x[3:], GLISSEMENT_MIN, GLISSEMENT_MAX)
            IKH = np.eye(N)
            IKH[:, :3] -= K
            P = IKH @ P @ IKH.T + K @ R @ K.T          # forme de Joseph : P reste symétrique positive
            # 3. On rejoue l'historique depuis la prise de vue.
            if u_suivant is None:
                self.x, self.P = x, P
                if t_image > self.t:
                    self.t = t_image
                h.append((t_image, self.u, x.copy(), P.copy()))
            else:
                nouveau = [(t_image, u_suivant, x.copy(), P.copy())]
                t_prec = t_image
                for tj, uj, _, _ in list(h)[i:]:
                    x, P = self._propager(x, P, uj, tj - t_prec)
                    nouveau.append((tj, uj, x.copy(), P.copy()))
                    t_prec = tj
                for _ in range(len(h) - i):
                    h.pop()
                h.extend(nouveau)
                self.x, self.P = x, P
            if self.t_derniere_mesure is None or t_image > self.t_derniere_mesure:
                self.t_derniere_mesure = t_image
            self.derniere = info
            return info

    def age_mesure(self, t):
        return None if self.t_derniere_mesure is None else t - self.t_derniere_mesure
