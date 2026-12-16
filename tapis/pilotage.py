"""
Pilotage de la base : estimation de la pose entre deux images, régulateurs
« aller au point » et « suivi de chemin », liaison série avec l'Arduino,
robot simulé.

Repères : table en mm (voir reperes.py) ; vitesses du robot dans SON repère
(X vers l'avant, Y vers la gauche), en mm/s, rotation en rad/s (positive
vers la gauche).
"""

import math
import random
import threading
import time
from collections import deque

from .reperes import ecart_angle_deg, normaliser_angle_deg


def integrer(pose, vx, vy, w, dt):
    """Avance la pose (x, y, cap°) de dt secondes à vitesse constante dans le
    repère du robot. Intégration au cap moyen sur l'intervalle."""
    x, y, cap = pose
    milieu = math.radians(cap) + w * dt / 2
    c, s = math.cos(milieu), math.sin(milieu)
    return (x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt,
            float(normaliser_angle_deg(cap + math.degrees(w * dt))))


class EstimateurPose:
    """Pose du robot à tout instant.

    Entre deux images, on intègre la vitesse réellement appliquée aux roues
    (renvoyée par l'Arduino). Quand une pose caméra arrive, elle date de
    l'instant de la prise de vue, souvent 50 à 100 ms plus tôt : on compare
    à ce que l'estimation disait À CET INSTANT (historique), et on applique
    le même recalage (rotation + translation) à la pose actuelle. C'est la
    compensation du retard, en version simple, sans pondération : chaque pose
    caméra écrase l'estimation. Le filtre de Kalman (tapis/kalman.py, même
    interface) pondère la caméra et l'odométrie selon leur confiance ; c'est
    lui que scripts/piloter.py utilise par défaut (--estimateur simple pour
    revenir à celui-ci).
    """

    def __init__(self, duree_historique_s=2.0):
        self.verrou = threading.Lock()
        self.pose = None
        self.t = None
        self.historique = deque()          # (t, pose)
        self.duree = duree_historique_s
        self.t_derniere_mesure = None

    def initialiser(self, t, pose, R=None):
        with self.verrou:
            self.pose, self.t = tuple(pose), t
            self.historique.clear()
            self.historique.append((t, self.pose))
            self.t_derniere_mesure = t

    def predire(self, t, vx, vy, w):
        with self.verrou:
            if self.pose is None:
                return
            dt = max(0.0, t - self.t)
            self.pose = integrer(self.pose, vx, vy, w, dt)
            self.t = t
            self.historique.append((t, self.pose))
            while self.historique and self.historique[0][0] < t - self.duree:
                self.historique.popleft()

    def pose_a(self, t):
        """Pose estimée à l'instant t (interpolation dans l'historique)."""
        with self.verrou:
            return self._pose_a(t)

    def _pose_a(self, t):
        if not self.historique:
            return self.pose
        avant = None
        for ti, pi in self.historique:
            if ti >= t:
                if avant is None:
                    return pi
                t0, p0 = avant
                k = (t - t0) / max(ti - t0, 1e-9)
                return (p0[0] + k * (pi[0] - p0[0]), p0[1] + k * (pi[1] - p0[1]),
                        float(normaliser_angle_deg(p0[2] + k * ecart_angle_deg(pi[2], p0[2]))))
            avant = (ti, pi)
        return self.historique[-1][1]

    def corriger(self, t_image, mesure, R=None):
        """Recale l'estimation sur une pose caméra prise à t_image (R, la
        confiance dans la mesure, est ignorée : voir tapis/kalman.py)."""
        with self.verrou:
            if self.pose is None:
                return
            ref = self._pose_a(t_image)
            dcap = float(ecart_angle_deg(mesure[2], ref[2]))
            c, s = math.cos(math.radians(dcap)), math.sin(math.radians(dcap))

            def recaler(p):
                dx, dy = p[0] - ref[0], p[1] - ref[1]
                return (mesure[0] + c * dx - s * dy, mesure[1] + s * dx + c * dy,
                        float(normaliser_angle_deg(p[2] + dcap)))

            self.historique = deque((ti, recaler(pi) if ti >= t_image else pi)
                                    for ti, pi in self.historique)
            self.pose = recaler(self.pose)
            self.t_derniere_mesure = t_image

    def age_mesure(self, t):
        return None if self.t_derniere_mesure is None else t - self.t_derniere_mesure


class AllerAuPoint:
    """Régulateur pour une base holonome (mecanum) : le robot va droit vers
    la cible en translation, et tourne en même temps vers le cap demandé.

    - vitesse vers la cible = min(v_max, gain × distance, √(2 × a_max × distance)) :
      le dernier terme est le profil de freinage, pour s'arrêter pile sans
      dépasser ;
    - le robot suit la LIGNE DROITE entre son point de départ et la cible, dans
      n'importe quelle direction (en avant, en crabe, en diagonale) : il vise
      un point de la ligne situé `avance_mm` devant lui (« carotte »). Sans
      ça, le glissement des rouleaux, plus fort en crabe qu'en avant, fait
      dériver les trajets en diagonale (mesuré en simulation : jusqu'à 19 mm
      sur 1,7 m) ;
    - la consigne ne change pas plus vite que a_max (pas d'à-coups) ;
    - en roulant vite, il tourne moins vite : |v| × |w| ≤ a_rotation_max.
      Pour garder une vitesse fixe sur la table pendant qu'il tourne, le
      robot doit faire tourner sa vitesse dans SON repère, ce qui demande à
      l'Arduino une accélération |v| × |w| (600 mm/s × 1,5 rad/s = 900 mm/s²)
      en plus du freinage ; sa rampe plafonne à 500 mm/s², il ne freine plus
      à temps et dépasse la cible (simulation, 600 mm/s avec changement de
      cap : jusqu'à 140 mm, 15 % des cibles ; avec cette limite : 12 mm, et
      des trajets un peu plus courts). Il finit de tourner en ralentissant ;
    - freinage PRÉVU à a_freinage (300 mm/s²), alors que la consigne peut
      ralentir à a_max (400) : à 600 mm/s, la caméra révèle parfois en fin de
      trajet que le robot est 20 à 40 mm plus loin que ne le disent les
      roues (glissement qui change d'un trajet à l'autre). Prévu à 400, il ne
      pouvait plus s'arrêter à temps (essai réel du 01/12, 16h58 : 8 cibles
      sur 11 dépassées à 600 mm/s, jusqu'à 64 mm ; aucune à 375 mm/s). Banc,
      600 mm/s, glissement variable : 15 % des cibles dépassées (63 mm au
      plus) à 400, 2 % (5 mm) à 300, trajets 11 % plus longs ;
    - arrivé quand la distance < 10 mm et l'écart de cap < 2°.
    """

    def __init__(self, v_max=300.0, a_max=400.0, w_max=1.5, alpha_max=3.0,
                 gain=2.5, gain_cap=2.5, tol_mm=10.0, tol_deg=2.0, avance_mm=150.0,
                 a_rotation_max=250.0, w_min_en_roulant=0.2, a_freinage=300.0):
        self.v_max, self.a_max = v_max, a_max
        # Freinage prévu à a_freinage, plus doux que ce que la consigne permet
        # (a_max) : si la caméra révèle en fin de trajet que le robot est plus
        # loin que prévu, il reste de quoi freiner plus fort (voir plus haut).
        self.a_freinage = a_max if a_freinage is None else a_freinage
        self.w_max, self.alpha_max = w_max, alpha_max
        self.a_rotation_max, self.w_min_en_roulant = a_rotation_max, w_min_en_roulant
        self.gain, self.gain_cap = gain, gain_cap
        self.tol_mm, self.tol_deg = tol_mm, tol_deg
        self.avance_mm = avance_mm
        self.v_table = (0.0, 0.0)     # dernière consigne de translation (repère table)
        self.w = 0.0
        self.depart_ligne = None      # début de la ligne à suivre (fixé au premier appel)

    def reinitialiser(self):
        self.v_table, self.w = (0.0, 0.0), 0.0
        self.depart_ligne = None

    def _vise(self, pose, cible):
        """Point visé : sur la ligne départ -> cible, avance_mm devant la
        projection du robot (la cible elle-même quand elle est plus proche)."""
        if self.depart_ligne is None:
            self.depart_ligne = (pose[0], pose[1])
        x0, y0 = self.depart_ligne
        dx, dy = cible[0] - x0, cible[1] - y0
        L = math.hypot(dx, dy)
        if L < 1.0:
            return cible[0], cible[1]
        ux, uy = dx / L, dy / L
        le_long = (pose[0] - x0) * ux + (pose[1] - y0) * uy        # avancement sur la ligne
        s = min(L, max(0.0, le_long) + self.avance_mm)
        return x0 + s * ux, y0 + s * uy

    def consigne(self, pose, cible, dt):
        """pose (x, y, cap°), cible (x, y, cap° ou None) -> (vx, vy, w) dans le
        repère du robot, et arrivé (bool)."""
        ex, ey = cible[0] - pose[0], cible[1] - pose[1]
        d = math.hypot(ex, ey)
        ecap = 0.0 if cible[2] is None else float(ecart_angle_deg(cible[2], pose[2]))
        arrive = d < self.tol_mm and abs(ecap) < self.tol_deg

        if arrive:
            vx_t = vy_t = w = 0.0
        else:
            v = min(self.v_max, self.gain * d, math.sqrt(2 * self.a_freinage * max(d - self.tol_mm / 2, 0.0)))
            # Vitesse réglée sur la distance à la CIBLE, direction vers le point visé sur la ligne.
            ax, ay = self._vise(pose, cible)
            ax, ay = ax - pose[0], ay - pose[1]
            na = math.hypot(ax, ay)
            vx_t, vy_t = (v * ax / na, v * ay / na) if na > 1e-6 else (0.0, 0.0)
            e = math.radians(ecap)
            # Rotation plus lente quand le robot roule vite (voir plus haut).
            v_actuelle = math.hypot(*self.v_table)
            w_max = self.w_max
            if self.a_rotation_max and v_actuelle > 1.0:
                w_max = min(w_max, max(self.w_min_en_roulant, self.a_rotation_max / v_actuelle))
            w = math.copysign(min(w_max, self.gain_cap * abs(e),
                                  math.sqrt(2 * self.alpha_max * abs(e))), e)

        # Pas d'à-coups : la consigne change au plus de a_max × dt
        dvx, dvy = vx_t - self.v_table[0], vy_t - self.v_table[1]
        n = math.hypot(dvx, dvy)
        pas = self.a_max * dt
        if n > pas:
            dvx, dvy = dvx * pas / n, dvy * pas / n
        self.v_table = (self.v_table[0] + dvx, self.v_table[1] + dvy)
        dw = max(-self.alpha_max * dt, min(self.alpha_max * dt, w - self.w))
        self.w += dw

        cap = math.radians(pose[2])
        c, s = math.cos(cap), math.sin(cap)
        vx_r = c * self.v_table[0] + s * self.v_table[1]
        vy_r = -s * self.v_table[0] + c * self.v_table[1]
        return (vx_r, vy_r, self.w), arrive


def _ecart_cap(a, b):
    """a − b ramené dans [−180, 180[, comme jeu.planificateur.ecart_cap : un
    demi-tour exact se fait dans le sens que le planificateur a vérifié."""
    return (a - b + 180.0) % 360.0 - 180.0


def _deg(a):
    """Radians -> degrés, comme moteur.js (math.degrees diffère parfois du dernier chiffre)."""
    return a * 180 / math.pi


class SuiviChemin:
    """Régulateur qui suit un chemin entier (une liste de poses) SANS s'arrêter à
    chaque point, pour une base holonome. Même vocabulaire et mêmes limites que
    AllerAuPoint (a_max, a_freinage, w_max, alpha_max, a_rotation_max, gains).

    - Virages arrondis : avant chaque sommet, la consigne garde sa vitesse et
      prend la direction du tronçon suivant ; la rampe a_max fait l'arrondi.
      La vitesse au sommet est choisie pour que le robot ne s'écarte pas du
      sommet de plus de `ecarts[j]` mm (écart e, demi-angle de virage φ/2 :
      v = √(2 a e) / sin(φ/2)), et pour que l'arrondi tienne dans la moitié de
      chaque tronçon.
    - Profil de vitesse calculé à rebours depuis le but : freinage prévu à
      a_freinage, en comptant que le robot ne freine pas pendant un arrondi.
    - Rotation en roulant : sur un tronçon dont les deux bouts n'ont pas le
      même cap, le cap suit l'avancement ; la vitesse y est limitée pour
      respecter w_max et |v| × |w| ≤ a_rotation_max. Un tronçon de longueur
      nulle est une rotation sur place.
    - Rotations arrondies : à un sommet, le chemin fait changer la vitesse de
      rotation d'un coup, ce que le robot ne sait pas faire (alpha_max). Le
      cap visé est donc la moyenne du cap prévu sur ce que le robot parcourt
      en `lissage_s` secondes, moitié avant, moitié après (_cap_lisse) : il
      commence à tourner un peu avant le sommet et finit un peu après. Sans
      cela, son cap s'écartait du cap prévu de 17° (retard au début d'une
      rotation, dépassement à la fin) ; avec, de 5° au plus.
    - Écart en travers ramené à zéro par un retour proportionnel ; pas sur les
      `n_droit` premiers tronçons (recul tout droit après une pose : les
      pierres encore à bord glissent le long de celle qu'on vient de lâcher).
    - Arrêt au but : freinage constant puis vitesse proportionnelle à la
      distance (gain), sans à-coup entre les deux.
    """

    def __init__(self, v_max=600.0, a_max=400.0, a_freinage=300.0, w_max=1.5, alpha_max=3.0,
                 a_rotation_max=250.0, gain=2.5, gain_cap=2.5, avance_mm=150.0, ecart_mm=15.0,
                 ecart_fin_mm=10.0, anticipation_s=0.05, lissage_s=0.5):
        self.v_max, self.a_max, self.a_freinage = v_max, a_max, a_freinage
        self.w_max, self.alpha_max, self.a_rotation_max = w_max, alpha_max, a_rotation_max
        self.gain, self.gain_cap, self.avance_mm = gain, gain_cap, avance_mm
        self.ecart_mm, self.ecart_fin_mm, self.anticipation_s = ecart_mm, ecart_fin_mm, anticipation_s
        self.lissage_s = lissage_s
        self.v_table = (0.0, 0.0)     # dernière consigne de translation (repère table)
        self.w = 0.0
        self.troncons = []            # dict p, q, L, dth (rad), rot, ux, uy, vs, sh
        self.v_sommet = [0.0]         # vitesse permise à chaque sommet
        self.i = 0                    # tronçon en cours
        self.tol = (8.0, 2.0)
        self.virage = None            # arrondi en cours : dict T, reste, vc, d
        self.n_droit = 0
        self.plafond = None           # mm/s : vitesse maxi du moment (robot « à l'estime »), ou None

    def reinitialiser(self):
        self.v_table, self.w, self.virage = (0.0, 0.0), 0.0, None

    def vider(self):
        self.reinitialiser()
        self.troncons, self.v_sommet, self.i = [], [0.0], 0

    def suivre(self, chemin, tol=(8.0, 2.0), ecarts=None, n_droit=0):
        """Nouveau chemin (liste de (x, y, cap°)). Le robot garde son élan."""
        n = len(chemin) - 1
        S, vv = [], [0.0] * (n + 1)
        for i in range(n):
            p, q = chemin[i], chemin[i + 1]
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            dth = math.radians(_ecart_cap(q[2], p[2]))
            ad, rot = abs(dth), L < 1.0
            if rot:
                vs = 0.0
            elif ad > 1e-4:
                vs = min(self.v_max, self.w_max * L / ad, math.sqrt(self.a_rotation_max * L / ad))
            else:
                vs = self.v_max
            S.append({"p": p, "q": q, "L": L, "dth": dth, "rot": rot,
                      "ux": 0.0 if rot else (q[0] - p[0]) / L, "uy": 0.0 if rot else (q[1] - p[1]) / L,
                      "vs": vs, "sh": 0.0})
        for j in range(1, n):
            a, b = S[j - 1], S[j]
            if a["rot"] or b["rot"]:
                continue
            a["sh"] = math.sqrt(max(0.0, (1 - (a["ux"] * b["ux"] + a["uy"] * b["uy"])) / 2))   # sin(demi-angle du virage)
            vv[j] = min(a["vs"], b["vs"])
            if a["sh"] > 1e-3:
                e = ecarts[j] if ecarts is not None else (self.ecart_fin_mm if j == n - 1 else self.ecart_mm)
                vv[j] = min(vv[j], math.sqrt(2 * self.a_max * e) / a["sh"],
                            math.sqrt(self.a_max * min(a["L"], b["L"]) / (2 * a["sh"])))
        # Freinage : pendant qu'il arrondit un virage (v² sh / a mm après le sommet), le robot ne freine pas.
        f2 = 2 * self.a_freinage
        for j in range(n - 1, 0, -1):
            vv[j] = min(vv[j], math.sqrt((S[j]["L"] + vv[j + 1] ** 2 / f2) / (S[j - 1]["sh"] / self.a_max + 1 / f2)))
        self.troncons, self.v_sommet, self.i, self.tol, self.virage, self.n_droit = S, vv, 0, tol, None, n_droit

    # ----- géométrie du chemin
    def _avancement(self, p):
        s = self.troncons[self.i]
        if s["rot"]:
            return 0.0
        return max(0.0, min(s["L"], (p[0] - s["p"][0]) * s["ux"] + (p[1] - s["p"][1]) * s["uy"]))

    @staticmethod
    def _interpoler(p, q, k):
        return (p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1]), p[2] + k * _ecart_cap(q[2], p[2]))

    def pose_a(self, p, d, i_max=10 ** 9):
        """Pose du chemin à d mm devant le robot (au plus au début du tronçon
        i_max, ou à la fin), et sommets franchis d'ici là."""
        S, passes, i = self.troncons, [], self.i
        if not S:
            return p, passes
        x = self._avancement(p)
        while True:
            s = S[i]
            if not s["rot"] and x + d <= s["L"]:
                return self._interpoler(s["p"], s["q"], (x + d) / s["L"]), passes
            if i == len(S) - 1 or i + 1 >= i_max:
                return s["q"], passes
            if not s["rot"]:
                d -= s["L"] - x
            passes.append(s["q"])
            i += 1
            x = 0.0

    def borner(self, p, d, i_max=10 ** 9):
        """Coupe le chemin à d mm devant le robot (au plus au début du tronçon
        i_max) : le robot s'y arrêtera si on ne lui donne rien d'autre.
        Renvoie ce point et les sommets franchis d'ici là, comme pose_a."""
        S = self.troncons
        if not S:
            return p, []
        passes, i, x = [], self.i, self._avancement(p)
        while True:
            s = S[i]
            if not s["rot"] and x + d <= s["L"]:
                k = (x + d) / s["L"]
                fin = self._interpoler(s["p"], s["q"], k)
                dernier = dict(s, q=fin, L=s["L"] * k, dth=s["dth"] * k, sh=0.0)
                break
            if i == len(S) - 1 or i + 1 >= i_max:
                fin, dernier = s["q"], dict(s, sh=0.0)
                break
            if not s["rot"]:
                d -= s["L"] - x
            passes.append(s["q"])
            i += 1
            x = 0.0
        S = S[:i] + [dernier]
        n = len(S)
        vv = list(self.v_sommet[:n]) + [0.0]
        f2 = 2 * self.a_freinage
        for j in range(n - 1, 0, -1):
            vv[j] = min(vv[j], math.sqrt((S[j]["L"] + vv[j + 1] ** 2 / f2) / (S[j - 1]["sh"] / self.a_max + 1 / f2)))
        self.troncons, self.v_sommet = S, vv
        return fin, passes

    def _cap_lisse(self, i, x, h):
        """Cap de référence à x mm du début du tronçon i (peut déborder sur les
        suivants), et sa variation en rad/mm. Le cap est la moyenne du cap
        prévu de h mm avant à h mm après cet endroit du chemin. La moyenne ne
        traverse ni une rotation sur place, ni la fin du recul tout droit
        (n_droit) : au-delà, le cap compté est celui de la limite."""
        S, n = self.troncons, len(self.troncons)
        while i < n - 1 and not S[i]["rot"] and x > S[i]["L"] and not S[i + 1]["rot"]:
            x -= S[i]["L"]
            i += 1
        s = S[i]
        if s["rot"]:
            return s["p"][2], 0.0
        x = max(0.0, min(s["L"], x))
        cap = s["p"][2] + _deg(s["dth"]) * x / s["L"]
        if h < 1.0:
            return cap, (s["dth"] / s["L"] if 0.0 < x < s["L"] else 0.0)
        # phi : cap prévu à d mm d'ici moins le cap prévu ici (rad) ; A : son intégrale de −h à +h.
        A, bouts = 0.0, []
        for sens in (1, -1):
            phi, reste, k, pos = 0.0, h, i, x
            while True:
                t = S[k]
                l = min(reste, t["L"] - pos if sens > 0 else pos)
                if l > 0.0:
                    r = sens * t["dth"] / t["L"]
                    A += (phi + r * l / 2) * l
                    phi += r * l
                    reste -= l
                suivant = k + sens
                if (reste <= 1e-9 or suivant < 0 or suivant >= n or S[suivant]["rot"]
                        or (k < self.n_droit) != (suivant < self.n_droit)):
                    break
                k = suivant
                pos = 0.0 if sens > 0 else S[k]["L"]
            A += phi * reste
            bouts.append(phi)
        return cap + _deg(A / (2 * h)), (bouts[0] - bouts[1]) / (2 * h)

    @staticmethod
    def _reste_rotation(s, cap):
        """Rotation sur place : ce qui reste à tourner (degrés), dans le sens
        prévu par le chemin. Pour un demi-tour, le plus court depuis le cap
        mesuré peut être l'autre sens, que personne n'a vérifié."""
        e = _ecart_cap(s["q"][2], cap)
        if e * s["dth"] < 0 and abs(e) > 90.0:
            e += math.copysign(360.0, s["dth"])
        return e

    def _arret(self, d):
        """Vitesse à d mm du but pour s'y arrêter."""
        f, g = self.a_freinage, self.gain
        return g * d if d <= f / (g * g) else math.sqrt(2 * f * d - f * f / (g * g))

    def reste(self, pose):
        """Ce qui reste du chemin : la pose du robot puis les sommets à venir."""
        return [pose] + [s["q"] for s in self.troncons[self.i:]]

    # ----- consigne
    def consigne(self, p, dt):
        """pose (x, y, cap°) -> (vx, vy, w) dans le repère du robot, et arrivé (bool)."""
        S, n = self.troncons, len(self.troncons)
        if not n:
            return (0.0, 0.0, 0.0), True
        vx = vy = w = 0.0
        va = math.hypot(*self.v_table)
        while self.i < n - 1:                             # passer au tronçon suivant ?
            s, suiv = S[self.i], S[self.i + 1]
            if s["rot"]:
                if abs(_ecart_cap(s["q"][2], p[2])) < 3:
                    self.i += 1
                    continue
                break
            r = s["L"] - ((p[0] - s["p"][0]) * s["ux"] + (p[1] - s["p"][1]) * s["uy"])
            # Avant une rotation sur place : arrivé à 15 mm, ou bout de la ligne dépassé (la rotation ramène
            # le robot sur son point en tournant). Sans le second cas, un robot passé à plus de 15 mm à côté
            # du bout restait arrêté pour toujours : au-delà du bout la vitesse le long de la ligne est nulle,
            # et pendant un recul rien ne corrige l'écart en travers (vrai robot, 03/12 : recul en crabe de
            # 10 cm après le mur D2, 25 à 38 mm de dérive, robot immobile jusqu'à la fin du match).
            if suiv["rot"]:
                if math.hypot(s["q"][0] - p[0], s["q"][1] - p[1]) < 15 or r < 2.0:
                    self.i += 1
                    continue
                break
            vc = min(va, self.v_sommet[self.i + 1])
            if r > max(2.0, vc * vc * s["sh"] / self.a_max):
                break
            # Virage : la consigne garde sa vitesse et prend la nouvelle direction ; la rampe fait l'arrondi.
            T = 2 * vc * s["sh"] / self.a_max
            self.virage = {"T": T, "reste": T, "vc": vc, "d": vc * vc * s["sh"] / self.a_max} if T > dt else None
            self.i += 1
        s, dernier = S[self.i], self.i == n - 1
        d = math.hypot(s["q"][0] - p[0], s["q"][1] - p[1])
        arrive = dernier and d < self.tol[0] and abs(_ecart_cap(s["q"][2], p[2])) < self.tol[1]
        if arrive:
            pass
        elif s["rot"]:
            e = math.radians(self._reste_rotation(s, p[2]))
            v = min(self.v_max, self.gain * d)
            if d > 1e-6:
                vx, vy = v * (s["q"][0] - p[0]) / d, v * (s["q"][1] - p[1]) / d
            w = math.copysign(min(self.w_max, self.gain_cap * abs(e), math.sqrt(2 * self.alpha_max * abs(e))), e)
        else:
            x = (p[0] - s["p"][0]) * s["ux"] + (p[1] - s["p"][1]) * s["uy"]
            r = s["L"] - x
            lat = (p[1] - s["p"][1]) * s["ux"] - (p[0] - s["p"][0]) * s["uy"]
            vg = self.virage if self.virage and self.virage["reste"] > 0 else None
            if vg:
                vx, vy = vg["vc"] * s["ux"], vg["vc"] * s["uy"]
                vg["reste"] -= dt
            else:
                # Le long de la ligne : la plus grande vitesse qui permet de freiner pour le virage suivant ou pour le but.
                vs = self.v_sommet[self.i + 1]
                if dernier:
                    v = math.copysign(min(s["vs"], self._arret(abs(r))), r)
                else:
                    v = min(s["vs"], math.sqrt(vs * vs + 2 * self.a_freinage * max(r - vs * vs * s["sh"] / self.a_max, 0.0)))
                # En travers : retour sur la ligne.
                lim = max(0.5 * abs(v), 40.0)
                vl = 0.0 if self.i < self.n_droit else max(-lim, min(lim, -max(self.gain, va / self.avance_mm) * lat))
                vx, vy = v * s["ux"] - vl * s["uy"], v * s["uy"] + vl * s["ux"]
            # Cap prévu à cet endroit du chemin (un peu plus loin : la rotation met du temps à démarrer).
            # Pendant un arrondi, l'endroit avance régulièrement de d avant le sommet à d après.
            h = 0.5 * va * self.lissage_s
            if vg:
                sg = vg["d"] * (1 - 2 * max(0.0, vg["reste"]) / vg["T"]) + va * self.anticipation_s
                cap, taux = (self._cap_lisse(self.i - 1, S[self.i - 1]["L"] + sg, h) if sg < 0
                             else self._cap_lisse(self.i, sg, h))
            else:
                cap, taux = self._cap_lisse(self.i, max(0.0, min(s["L"], x)) + va * self.anticipation_s, h)
            e = math.radians(_ecart_cap(cap, p[2]))
            wm = self.w_max
            if va > 1.0:
                wm = min(wm, max(0.2, self.a_rotation_max / va))
            corr = math.copysign(min(self.gain_cap * abs(e), math.sqrt(2 * self.alpha_max * abs(e))), e)
            w = max(-wm, min(wm, va * taux + corr))
        if self.plafond is not None and math.hypot(vx, vy) > self.plafond:
            k = self.plafond / math.hypot(vx, vy)
            vx, vy = vx * k, vy * k
        dvx, dvy = vx - self.v_table[0], vy - self.v_table[1]
        m, pas = math.hypot(dvx, dvy), self.a_max * dt
        if m > pas:
            dvx, dvy = dvx * pas / m, dvy * pas / m
        self.v_table = (self.v_table[0] + dvx, self.v_table[1] + dvy)
        self.w += max(-self.alpha_max * dt, min(self.alpha_max * dt, w - self.w))
        if arrive:
            return (0.0, 0.0, 0.0), True
        cap = math.radians(p[2])
        c, si = math.cos(cap), math.sin(cap)
        return (c * self.v_table[0] + si * self.v_table[1], -si * self.v_table[0] + c * self.v_table[1], self.w), False

    def previsions(self, pose, commande, d):
        """Où sera le robot s'il freine maintenant : 3 poses, jusqu'à d mm plus
        loin sur son chemin (pour la garde anticollision)."""
        K = (0.34, 0.67, 1.0)
        vx, vy, w = commande
        if not self.troncons:
            H = max(0.25, math.hypot(vx, vy) / 800 + 0.15)
            return [integrer(pose, vx, vy, w, H * k) for k in K]
        s = self.troncons[self.i]
        if s["rot"]:
            e = self._reste_rotation(s, pose[2])
            a = math.degrees(abs(w) * 0.15 + w * w / 8) + 2
            return [(pose[0], pose[1], pose[2] + math.copysign(min(abs(e), a * k), e)) for k in K]
        vg = self.virage if self.virage and self.virage["reste"] > 0 else None
        if vg:                                            # en plein virage : la vitesse tourne peu à peu vers la nouvelle direction
            x, y = pose[0], pose[1]
            ux, uy = self.v_table
            ax, ay = (vg["vc"] * s["ux"] - ux) / vg["reste"], (vg["vc"] * s["uy"] - uy) / vg["reste"]
            out, l, t, h = [], 0.0, 0.0, 0.02
            while len(out) < 3 and t < 3:
                if t < vg["reste"]:
                    ux, uy = ux + ax * h, uy + ay * h
                x, y = x + ux * h, y + uy * h
                l += math.hypot(ux, uy) * h
                t += h
                if l >= d * K[len(out)] or math.hypot(ux, uy) < 1:
                    out.append((x, y, pose[2]))
            return out
        o, _ = self.pose_a(pose, 0.0)                     # le robot n'est pas pile sur son chemin : même écart plus loin
        out = []
        for k in K:
            q, _ = self.pose_a(pose, d * k)
            out.append((q[0] + pose[0] - o[0], q[1] + pose[1] - o[1], q[2] + _ecart_cap(pose[2], o[2])))
        return out


class ConduiteChemin:
    """Chemins numérotés suivis par SuiviChemin, pour la partie simulée
    (jeu/partie.py) : elle donne un chemin entier et demande où en est le
    robot. Commun au vrai robot (scripts/piloter.py) et au robot d'essai
    (jeu/partie.py, ConducteurSimule). La boucle de commande appelle
    `consigne` 50 fois par seconde ; la partie appelle le reste depuis un
    autre fil : tout passe par `verrou`."""

    def __init__(self, v_max=600.0, **reglages):
        # reglages : a_max, a_freinage... de SuiviChemin (scripts/piloter.py --accel, --freinage).
        self.suivi = SuiviChemin(v_max=v_max, **reglages)
        self.verrou = threading.RLock()
        self.numero = 0               # dernier chemin reçu
        self.numero_arrive = 0        # dernier chemin fini
        self.numero_annule = 0        # dernier chemin annulé
        self.fin = None               # dernière pose du chemin en cours (None : pas de chemin)
        self.debut = 0.0              # pas de mouvement avant cet instant (un geste est en cours)
        self.entier = None            # chemin entier, mis de côté par borner()
        self.vitesse_mm_s = 0.0       # vitesse du robot, tenue à jour par la boucle de commande

    def suivre(self, chemin, tol=(8.0, 2.0), debut=0.0, ecarts=None, n_droit=0):
        """Nouveau chemin (pas de mouvement avant l'instant `debut`). Le robot
        garde son élan. Renvoie le numéro du chemin."""
        chemin = [(float(q[0]), float(q[1]), float(q[2])) for q in chemin]
        with self.verrou:
            self.suivi.suivre(chemin, tol, ecarts, n_droit)
            self.fin, self.debut, self.entier = chemin[-1], debut, None
            self.numero += 1
            return self.numero

    def etat(self, numero):
        with self.verrou:
            if self.numero_annule >= numero:
                return "annule"
            return "arrive" if self.numero_arrive >= numero else "en_route"

    def annuler(self):
        """Plus de chemin : le robot freine (la boucle de commande n'envoie plus rien)."""
        with self.verrou:
            self.fin, self.entier, self.numero_annule = None, None, self.numero
            self.suivi.vider()

    def actif(self):
        return self.fin is not None

    def vitesse(self):
        return self.vitesse_mm_s

    def acceleration(self):
        return self.suivi.a_max

    def freinage(self):
        return self.suivi.a_freinage

    def segment(self):
        return self.suivi.i

    def troncon(self, i):
        with self.verrou:
            S = self.suivi.troncons
            return dict(S[i]) if 0 <= i < len(S) else None

    def reste(self, pose):
        """Ce qui reste du chemin : la pose du robot puis les sommets à venir."""
        with self.verrou:
            return self.suivi.reste(pose) if self.fin is not None else [pose]

    def devant(self, pose, d, i_max=10 ** 9):
        """Les poses du chemin d'ici au point situé d mm plus loin (sans
        dépasser le début du tronçon i_max)."""
        with self.verrou:
            q, passes = self.suivi.pose_a(pose, d, i_max)
            return [pose] + passes + [q]

    def borner(self, pose, d, i_max=10 ** 9):
        """Comme `devant`, et le robot ne dépassera pas ce point tant qu'un
        autre chemin ne lui est pas donné : la partie calcule la suite, ce
        qui peut prendre du temps sur le Pi. `retablir` annule la coupe."""
        with self.verrou:
            if self.fin is None:
                return [pose]
            if self.entier is None:
                self.entier = (self.suivi.troncons, self.suivi.v_sommet, self.fin)
            q, passes = self.suivi.borner(pose, d, i_max)
            self.fin = q
            return [pose] + passes + [q]

    def retablir(self):
        with self.verrou:
            if self.entier is not None and self.fin is not None:
                self.suivi.troncons, self.suivi.v_sommet, self.fin = self.entier
            self.entier = None

    def previsions(self, pose, commande, d):
        with self.verrou:
            return self.suivi.previsions(pose, commande, d)

    def freiner(self):
        """La garde a refusé la consigne : le régulateur repartira de zéro."""
        with self.verrou:
            self.suivi.reinitialiser()

    def consigne(self, pose, dt, t):
        """(commande, état) : état None (pas de chemin), « attente » (pas
        avant `debut`), « borne » (au bout d'un chemin coupé : il attend la
        suite), « arrive » ou « en_route ». Seul « en_route » fait rouler."""
        zero = (0.0, 0.0, 0.0)
        with self.verrou:
            if self.fin is None:
                return zero, None
            if t < self.debut:
                return zero, "attente"
            commande, arrive = self.suivi.consigne(pose, dt)
            if not arrive:
                return commande, "en_route"
            self.suivi.reinitialiser()
            if self.entier is not None:
                return zero, "borne"
            self.numero_arrive, self.fin = self.numero, None
            return zero, "arrive"


RAMPE_ANCIEN_PROGRAMME = 500.0  # ACCEL_MM_S2 des programmes Arduino d'avant le 08/12/2026 (qui ne l'annoncent pas)
MARGE_FREINAGE = 0.85           # freinage prévu : au plus 85 % de ce que la rampe de l'Arduino laisse faire


def acceleration_permise(reglages, facteur_distance=1.0, facteur_crabe=None):
    """(accélération réelle en mm/s² que la rampe de l'Arduino laisse faire dans
    la pire direction, avertissement ou None).

    L'Arduino amène le vecteur (vx, vy) qu'il applique vers celui qu'il reçoit
    à ACCEL_MM_S2 ; le Pi lui envoie vx / facteur_distance et vy / facteur_crabe,
    donc le robot accélère et freine en vrai à ACCEL × facteur_distance tout
    droit et ACCEL × facteur_crabe en crabe. Si le Pi demande plus, le robot
    traîne derrière la consigne et roule encore quand le Pi le croit arrivé
    (essai du 08/12/2026 à 15h46 : ancien programme à 500 mm/s², Pi réglé à
    800 / 600, jusqu'à 14 cm de trop à l'arrivée).
    reglages : ceux du message PRET (reglages_pret) ; {} = ancien programme,
    None = pas de message PRET."""
    fc = facteur_distance if facteur_crabe is None else facteur_crabe
    if reglages and reglages.get("accel"):
        rampe, avert = float(reglages["accel"]), None
    elif reglages is None:
        rampe = RAMPE_ANCIEN_PROGRAMME
        avert = ("pas de message PRET de l'Arduino : sa rampe est inconnue, supposée de "
                 f"{RAMPE_ANCIEN_PROGRAMME:.0f} mm/s² (ancien programme)")
    else:
        rampe = RAMPE_ANCIEN_PROGRAMME
        avert = (f"l'Arduino a un ANCIEN programme (rampe de {RAMPE_ANCIEN_PROGRAMME:.0f} mm/s²) : "
                 "téléverse arduino/base_pilotee/base_pilotee.ino depuis le PC (IDE Arduino)")
    return rampe * min(facteur_distance, fc), avert


def reglages_pret(ligne):
    """Réglages annoncés par l'Arduino dans son message de démarrage
    (« PRET base_pilotee accel=2000 vmax=1000 roue_pas_s=6500 ») : dict de
    floats ; {} pour un ancien programme, qui n'annonce rien."""
    reglages = {}
    for mot in ligne.split()[1:]:
        cle, egal, valeur = mot.partition("=")
        if egal:
            try:
                reglages[cle] = float(valeur)
            except ValueError:
                pass
    return reglages


class LiaisonArduino:
    """Liaison USB série avec arduino/base_pilotee/base_pilotee.ino.

    Si l'USB saute, le programme ne s'arrête pas (16/12/2026 : les ports USB
    du Pi ont coupé deux fois quand les pompes de la came tournaient, et
    piloter.py s'arrêtait sur « write failed: [Errno 5] Input/output error ») :
    les ordres sont ignorés pendant la coupure (la carte, qui redémarre, est
    à l'arrêt), le port est rouvert toutes les `rebrancher_s` secondes, et
    les ordres reprennent dès que la carte a redit PRET (au plus tard
    `attente_pret_s` après la reprise, pour un programme qui ne le dit pas).
    `ouvrir` : fonction qui ouvre le port (essais sans matériel)."""

    def __init__(self, port="/dev/ttyACM0", debit=115200, ouvrir=None, rebrancher_s=0.5, attente_pret_s=4.0):
        if ouvrir is None:
            import serial    # python3-serial (apt) ; importé ici pour que la simulation n'en ait pas besoin
            ouvrir = lambda: serial.Serial(port, debit, timeout=0.1)  # noqa: E731
        self.port, self._ouvrir = port, ouvrir
        self.rebrancher_s, self.attente_pret_s = rebrancher_s, attente_pret_s
        self.serie = ouvrir()
        self.verrou = threading.Lock()
        self.verrou_liaison = threading.Lock()
        self.vitesse = (0.0, 0.0, 0.0)
        self.t_vitesse = None
        self.messages = deque(maxlen=50)
        self.reglages = None           # annoncés dans le message PRET ; None : pas de PRET reçu
        self.pret = threading.Event()
        self.coupures = 0              # coupures de l'USB pendant ce lancement
        self.t_reprise = None          # instant (monotonic) où le port a été rouvert après la dernière coupure
        threading.Thread(target=self._lire, daemon=True).start()
        # L'ouverture du port redémarre l'Uno : on attend son message de démarrage.
        if not self.pret.wait(timeout=attente_pret_s):
            self.messages.append("pas de message PRET de l'Arduino (programme base_pilotee téléversé ?)")

    def _lire(self):
        while True:
            serie = self.serie
            if serie is None:          # coupure : _rebrancher rouvre le port
                time.sleep(0.05)
                continue
            try:
                ligne = serie.readline().decode(errors="ignore").strip()
            except Exception as e:      # câble débranché, USB coupé
                self._perdue(serie, e)
                continue
            if not ligne:
                continue
            if ligne.startswith("Q "):
                try:
                    _, vx, vy, w, _t = ligne.split()
                    with self.verrou:
                        self.vitesse = (float(vx), float(vy), float(w) / 1000.0)
                        self.t_vitesse = time.monotonic()
                except ValueError:
                    pass
            else:
                if ligne.startswith("PRET"):
                    self.reglages = reglages_pret(ligne)
                    self.pret.set()
                self.messages.append(ligne)

    def _perdue(self, serie, erreur):
        """L'USB a sauté : on lâche le port et on le rouvre à part."""
        with self.verrou_liaison:
            if self.serie is not serie:         # déjà vu par l'autre fil (lecture ou écriture)
                return
            self.serie = None
            self.coupures += 1
            self.pret.clear()
        with self.verrou:
            self.vitesse, self.t_vitesse = (0.0, 0.0, 0.0), None
        message = (f"liaison perdue ({erreur}) : je rouvre {self.port}. Coupure de l'USB du Pi ? "
                   "(dmesg : « over-current ») ")
        self.messages.append(message)
        print("Arduino :", message, flush=True)
        try:
            serie.close()
        except Exception:
            pass
        threading.Thread(target=self._rebrancher, daemon=True).start()

    def _rebrancher(self):
        while True:
            time.sleep(self.rebrancher_s)
            try:
                serie = self._ouvrir()
            except Exception:
                continue                        # la carte n'est pas encore revenue
            with self.verrou_liaison:
                self.t_reprise = time.monotonic()
                self.serie = serie
            message = f"liaison rétablie sur {self.port} (coupure n° {self.coupures})"
            self.messages.append(message)
            print("Arduino :", message, flush=True)
            return

    def _ecrire(self, octets):
        """Écrit un ordre ; False s'il n'est pas parti (coupure, ou carte qui redémarre)."""
        serie = self.serie
        if serie is None:
            return False
        if (self.t_reprise is not None and not self.pret.is_set()
                and time.monotonic() - self.t_reprise < self.attente_pret_s):
            return False                        # la carte redémarre : on attend son PRET
        try:
            serie.write(octets)
            return True
        except Exception as e:
            self._perdue(serie, e)
            return False

    def envoyer(self, vx, vy, w):
        return self._ecrire(f"V {int(round(vx))} {int(round(vy))} {int(round(w * 1000))}\n".encode())

    def arreter(self):
        return self._ecrire(b"S\n")

    def couper(self):
        return self._ecrire(b"O\n")

    def vitesse_reelle(self):
        with self.verrou:
            frais = self.t_vitesse is not None and time.monotonic() - self.t_vitesse < 0.2
            return self.vitesse if frais else (0.0, 0.0, 0.0)


class RobotSimule:
    """Robot simulé, pour essayer l'interface et le régulateur sans matériel.

    Se comporte comme l'Arduino (rampes, chien de garde de 200 ms) et renvoie
    la vitesse appliquée. Mais le VRAI déplacement glisse : les roues mecanum
    patinent, surtout en translation latérale. C'est ce qui rend la caméra
    indispensable, et c'est ce que la simulation vérifie.
    """

    def __init__(self, pose, accel=500.0, accel_w=4.0, glissement=(0.04, 0.10, 0.06), bruit=0.03, graine=1,
                 v_max=600.0):
        self.verrou = threading.Lock()
        self.pose_vraie = tuple(pose)
        self.cible = (0.0, 0.0, 0.0)
        self.vitesse = (0.0, 0.0, 0.0)
        self.accel, self.accel_w, self.v_max = accel, accel_w, v_max
        self.reglages = {"accel": accel, "vmax": v_max}     # comme le message PRET de l'Arduino
        self.glissement, self.bruit = glissement, bruit
        self.rng = random.Random(graine)
        self.t = time.monotonic()
        self.t_consigne = -1e9
        # Vraie pose et vitesse passées, pour simuler des caméras dont l'image
        # date d'un peu avant (retard de la caméra, scripts/piloter.py --sim-retard).
        self.historique = deque([(self.t, self.pose_vraie, self.vitesse)], maxlen=3000)

    def envoyer(self, vx, vy, w):
        n = math.hypot(vx, vy)
        k = self.v_max / n if n > self.v_max else 1.0      # plafond sur la norme, comme l'Arduino
        with self.verrou:
            self.cible = (vx * k, vy * k, w)
            self.t_consigne = self.t      # même horloge que avancer()

    def arreter(self):
        self.envoyer(0.0, 0.0, 0.0)

    def couper(self):
        with self.verrou:
            self.cible = self.vitesse = (0.0, 0.0, 0.0)

    def avancer(self, t, dt=None):
        """Avance jusqu'à l'instant t. `dt` : pas de temps exact, pour les
        simulations pas à pas (sinon t moins l'instant précédent)."""
        with self.verrou:
            dt = max(0.0, t - self.t) if dt is None else dt
            self.t = t
            cible = self.cible if t - self.t_consigne < 0.2 else (0.0, 0.0, 0.0)   # chien de garde

            def rampe(a, b, p):
                return min(b, a + p) if b > a else max(b, a - p)
            # Rampe sur le vecteur vitesse (comme l'Arduino) : la direction est gardée.
            dvx, dvy = cible[0] - self.vitesse[0], cible[1] - self.vitesse[1]
            n, pas = math.hypot(dvx, dvy), self.accel * dt
            if n > pas:
                dvx, dvy = dvx * pas / n, dvy * pas / n
            v = (self.vitesse[0] + dvx, self.vitesse[1] + dvy, rampe(self.vitesse[2], cible[2], self.accel_w * dt))
            self.vitesse = v
            g = self.glissement
            b = lambda: 1 + self.rng.gauss(0, self.bruit)
            self.pose_vraie = integrer(self.pose_vraie, v[0] * (1 - g[0]) * b(), v[1] * (1 - g[1]) * b(),
                                       v[2] * (1 - g[2]) * b(), dt)
            if dt > 0:
                self.historique.append((t, self.pose_vraie, v))

    def pose_vraie_a(self, t):
        """(vraie pose, vitesse) à l'instant t (passé), interpolée."""
        with self.verrou:
            h = self.historique
            if t >= h[-1][0]:
                return h[-1][1], h[-1][2]
            if t <= h[0][0]:
                return h[0][1], h[0][2]
            lo, hi = 0, len(h) - 1
            while hi - lo > 1:
                m = (lo + hi) // 2
                if h[m][0] <= t:
                    lo = m
                else:
                    hi = m
            (t0, p0, v0), (t1, p1, _) = h[lo], h[hi]
            k = (t - t0) / max(t1 - t0, 1e-9)
            return ((p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]),
                     float(normaliser_angle_deg(p0[2] + k * ecart_angle_deg(p1[2], p0[2])))), v0)

    def vitesse_reelle(self):
        with self.verrou:
            return self.vitesse
