"""
Pilotage de la base : estimation de la pose entre deux images, régulateur
« aller au point », liaison série avec l'Arduino, robot simulé.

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


class LiaisonArduino:
    """Liaison USB série avec arduino/base_pilotee/base_pilotee.ino."""

    def __init__(self, port="/dev/ttyACM0", debit=115200):
        import serial    # python3-serial (apt) ; importé ici pour que la simulation n'en ait pas besoin
        self.serie = serial.Serial(port, debit, timeout=0.1)
        self.verrou = threading.Lock()
        self.vitesse = (0.0, 0.0, 0.0)
        self.t_vitesse = None
        self.messages = deque(maxlen=50)
        self.pret = threading.Event()
        threading.Thread(target=self._lire, daemon=True).start()
        # L'ouverture du port redémarre l'Uno : on attend son message de démarrage.
        if not self.pret.wait(timeout=4.0):
            self.messages.append("pas de message PRET de l'Arduino (programme base_pilotee téléversé ?)")

    def _lire(self):
        while True:
            try:
                ligne = self.serie.readline().decode(errors="ignore").strip()
            except Exception as e:      # câble débranché
                self.messages.append(f"liaison perdue : {e}")
                return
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
                    self.pret.set()
                self.messages.append(ligne)

    def envoyer(self, vx, vy, w):
        self.serie.write(f"V {int(round(vx))} {int(round(vy))} {int(round(w * 1000))}\n".encode())

    def arreter(self):
        self.serie.write(b"S\n")

    def couper(self):
        self.serie.write(b"O\n")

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

    def avancer(self, t):
        with self.verrou:
            dt = max(0.0, t - self.t)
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
