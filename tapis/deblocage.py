"""Déblocage : le robot ne bouge plus alors que la consigne le fait rouler.

Essais du 16/12/2026 (came à ventouses sur le flanc gauche, scripts/piloter.py --ramassage) : le
robot restait coincé 20 à 40 s de suite, toujours dans les mouvements où DEUX roues seulement
tournent :
- crabe + rotation qui le fait pivoter autour de son avant : les deux roues arrière seules
  (12h11 à 12h16 : bloqué 83 à 92 % du temps passé dans ce mouvement, même à 80 mm/s par roue) ;
- diagonale avant droite / arrière gauche : avant gauche et arrière droite seules
  (10h51 à 11h05 : bloqué 70 % du temps).
Les deux autres roues, arrêtées, doivent alors glisser de côté sur leurs galets, et la roue arrière
droite touchait à peine le tapis : deux moteurs ne suffisaient plus. Les mouvements où les quatre
roues travaillent (avancer, crabe, tourner sur place) passaient, eux. Et tant que le robot ne
bougeait pas, la consigne du suivi de chemin ne changeait pas : il restait bloqué.

Ici : si, pendant FENETRE_S, les caméras voient le robot faire moins de PART_MIN de ce que la
consigne demande, le robot ne garde qu'UNE composante de la consigne (tourner sur place,
avancer ou reculer, crabe : les quatre roues travaillent), celle qui compte le plus, pendant
DUREE_S au plus ou jusqu'à ce qu'il ait bougé. Si ce déblocage n'a rien donné, le suivant essaie
une autre composante. Puis la consigne normale reprend : le suivi de chemin repart de la pose où
est le robot. Rien ne change tant que le robot suit sa consigne (en simulation, jamais).
"""
import math
import threading
from collections import deque

L_MM = 213.5          # demi-empattement + demi-voie de la base du 14/12 (arduino/base_pilotee/base_pilotee.ino)

FENETRE_S = 1.0       # durée sur laquelle on compare ce que la consigne demande à ce que voient les caméras
PART_MIN = 0.25       # bloqué : les caméras voient moins de 25 % du mouvement demandé
VITESSE_MIN = 60.0    # mm/s « de roue » (translation + L × rotation) : en dessous, rien n'est surveillé
DUREE_S = 1.5         # durée maximale d'un déblocage
BOUGE_MM = 30.0       # déblocage réussi : le robot a bougé de 30 mm...
BOUGE_DEG = 10.0      # ... ou tourné de 10°
V_MIN = 80.0          # mm/s : translation d'un déblocage, au moins
W_MIN = 0.4           # rad/s : rotation d'un déblocage, au moins
W_MAX = 1.0
PRES_DU_BUT_MM = 80.0  # pas de déblocage à moins de 80 mm du bout du chemin (ventouses contre la pile...)
LATENCE_S = 0.4       # une pose caméra arrive avec un peu de retard sur l'image
OUBLI_S = 4.0         # un déblocage raté il y a moins de 4 s : le suivant essaie une autre composante

NOMS = {"tourner": "je tourne sur place", "avancer": "j'avance ou je recule tout droit", "crabe": "je me déplace en crabe"}


def _ecart_deg(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


class Deblocage:
    """`mesure` (fil de localisation) reçoit les poses caméra acceptées ; `filtrer` (boucle de
    commande, 50 fois par seconde) reçoit la consigne du suivi de chemin et rend celle à envoyer."""

    def __init__(self, l_mm=L_MM, fenetre_s=FENETRE_S, part_min=PART_MIN, vitesse_min=VITESSE_MIN,
                 duree_s=DUREE_S, bouge_mm=BOUGE_MM, bouge_deg=BOUGE_DEG, v_min=V_MIN, w_min=W_MIN,
                 w_max=W_MAX, pres_du_but_mm=PRES_DU_BUT_MM):
        self.l_mm, self.fenetre_s, self.part_min, self.vitesse_min = l_mm, fenetre_s, part_min, vitesse_min
        self.duree_s, self.bouge_mm, self.bouge_deg = duree_s, bouge_mm, bouge_deg
        self.v_min, self.w_min, self.w_max, self.pres_du_but_mm = v_min, w_min, w_max, pres_du_but_mm
        self.verrou = threading.Lock()
        self.poses = deque()          # (t, x, y, cap°) des poses caméra acceptées
        self.consignes = deque()      # (t, vx, vy, w) envoyées hors déblocage
        self.actif = None             # déblocage en cours : dict mode, t0, jusqua, depart, signe
        self.dernier = None           # dernier déblocage fini : (mode, instant de fin, réussi)
        self.declenches = 0
        self.reussis = 0
        self.alterne = 1.0            # sens de rotation quand la consigne ne tourne pas

    # ----- entrées
    def mesure(self, t, pose):
        with self.verrou:
            self.poses.append((float(t), float(pose[0]), float(pose[1]), float(pose[2])))
            while self.poses and self.poses[0][0] < t - 3 * self.fenetre_s:
                self.poses.popleft()

    def reinitialiser(self):
        """Geste, arrivée, chemin annulé, pose qui a sauté (recalage) : on repart de zéro."""
        with self.verrou:
            self.poses.clear()
            self.consignes.clear()
            self.actif = None

    def mode(self):
        a = self.actif
        return a["mode"] if a else None

    def bilan(self):
        return {"declenches": self.declenches, "reussis": self.reussis}

    # ----- consigne
    def filtrer(self, t, commande, reste_mm=None):
        """commande (vx, vy, w) du suivi de chemin, repère du robot -> (commande à envoyer, note).
        note : phrase à afficher quand un déblocage commence, sinon None.
        reste_mm : longueur du chemin qu'il reste à faire (None : inconnue)."""
        with self.verrou:
            return self._filtrer(float(t), tuple(float(c) for c in commande), reste_mm)

    def _filtrer(self, t, commande, reste_mm):
        if self.actif is not None:
            a, p = self.actif, (self.poses[-1] if self.poses else None)
            reussi = False
            if p is not None and a["depart"] is not None and p[0] > a["depart"][0]:
                d = math.hypot(p[1] - a["depart"][1], p[2] - a["depart"][2])
                reussi = d >= self.bouge_mm or abs(_ecart_deg(p[3], a["depart"][3])) >= self.bouge_deg
            if not reussi and t < a["jusqua"]:
                return self._appliquer(a, commande), None
            self.dernier = (a["mode"], t, reussi)
            self.reussis += int(reussi)
            self.actif = None
            self.consignes.clear()        # la surveillance repart de maintenant
        self.consignes.append((t,) + commande)
        while self.consignes and self.consignes[0][0] < t - 3 * self.fenetre_s:
            self.consignes.popleft()
        if reste_mm is not None and reste_mm < self.pres_du_but_mm:
            return commande, None
        if not self._bloque(t):
            return commande, None
        mode = self._choisir(commande, t)
        vx, vy, w = commande
        if mode == "tourner" and abs(w) <= 0.02:
            self.alterne = -self.alterne
        self.actif = {"mode": mode, "t0": t, "jusqua": t + self.duree_s,
                      "depart": self.poses[-1] if self.poses else None,
                      "signe": {"tourner": math.copysign(1.0, w) if abs(w) > 0.02 else self.alterne,
                                "avancer": math.copysign(1.0, vx) if abs(vx) > 2.0 else 1.0,
                                "crabe": math.copysign(1.0, vy) if abs(vy) > 2.0 else 1.0}}
        self.declenches += 1
        note = (f"bloqué : la consigne ({vx:.0f}, {vy:.0f} mm/s, {w:+.2f} rad/s) ne fait plus bouger le robot ; "
                f"déblocage n° {self.declenches} : {NOMS[mode]}")
        return self._appliquer(self.actif, commande), note

    def _bloque(self, t):
        """Les caméras voient-elles le robot faire moins de part_min de ce que la consigne demande,
        sur la dernière fenêtre ?"""
        poses = [p for p in self.poses if p[0] >= t - self.fenetre_s - LATENCE_S]
        if len(poses) < 2 or not self.consignes:
            return False
        t1, t2 = poses[0][0], poses[-1][0]
        if t2 - t1 < 0.9 * self.fenetre_s or self.consignes[0][0] > t1:
            return False                  # pas assez de poses, ou consignes plus récentes que la fenêtre
        demande, C = 0.0, list(self.consignes)
        for k, (tc, vx, vy, w) in enumerate(C):
            fin = C[k + 1][0] if k + 1 < len(C) else t
            a, b = max(tc, t1), min(fin, t2)
            if b > a:
                demande += (math.hypot(vx, vy) + self.l_mm * abs(w)) * (b - a)
        if demande < self.vitesse_min * (t2 - t1):
            return False
        p, q = poses[0], poses[-1]
        vu = math.hypot(q[1] - p[1], q[2] - p[2]) + self.l_mm * math.radians(abs(_ecart_deg(q[3], p[3])))
        return vu < self.part_min * demande

    def _choisir(self, commande, t):
        """La composante de la consigne qui compte le plus ; si la même vient de rater, une autre."""
        vx, vy, w = commande
        parts = sorted((("tourner", self.l_mm * abs(w)), ("avancer", abs(vx)), ("crabe", abs(vy))),
                       key=lambda c: -c[1])
        utiles = [m for m, v in parts if v >= 0.3 * parts[0][1]]
        rate = self.dernier is not None and not self.dernier[2] and t - self.dernier[1] < OUBLI_S
        if not rate or self.dernier[0] not in utiles:
            return utiles[0]
        if len(utiles) > 1:
            return utiles[(utiles.index(self.dernier[0]) + 1) % len(utiles)]
        # Une seule composante, et elle vient de rater : tourner sur place (les galets changent
        # d'appui sans que le robot se déplace), ou, si c'était déjà ça, la composante suivante.
        return "tourner" if self.dernier[0] != "tourner" else parts[1][0]

    def _appliquer(self, a, commande):
        vx, vy, w = commande
        m, s = a["mode"], a["signe"][a["mode"]]
        if m == "tourner":
            s = math.copysign(1.0, w) if abs(w) > 0.02 else s
            return (0.0, 0.0, s * min(max(abs(w), self.w_min), self.w_max))
        if m == "avancer":
            s = math.copysign(1.0, vx) if abs(vx) > 2.0 else s
            return (s * max(abs(vx), self.v_min), 0.0, 0.0)
        s = math.copysign(1.0, vy) if abs(vy) > 2.0 else s
        return (0.0, s * max(abs(vy), self.v_min), 0.0)
