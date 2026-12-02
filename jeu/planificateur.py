"""
Chemins sans collision pour le robot, chargé ou non.

La base mecanum se déplace dans toutes les directions sans tourner : un
chemin est une suite de TRANSLATIONS (cap fixe) et de ROTATIONS SUR PLACE.
On ne mélange jamais les deux sur un même tronçon : ce qu'on vérifie est
exactement ce que le robot balaie (le régulateur AllerAuPoint ne fait pas
tourner le robot quand la cible a son cap actuel, et ne le déplace pas
quand la cible est sa position actuelle).

Méthode : A* (recherche du plus court chemin) dans l'espace (x, y, cap) :
- grille de 20 mm sur la table, caps tous les 7,5° (48 caps) ;
- pour chaque cap, la carte des positions libres du CENTRE du robot est
  calculée d'un coup : chaque obstacle (pierre, adversaire) grossi de la
  forme du robot à ce cap (somme de Minkowski de deux polygones convexes =
  enveloppe convexe des différences de leurs coins) est colorié dans une
  image (OpenCV). La hitbox du robot est l'union de son corps et des
  piles portées ;
- les cartes sont un peu pessimistes (marge + 0,75 case) : un chemin trouvé
  sur la grille est toujours sans collision ; les raccords exacts (départ,
  arrivée) sont vérifiés pierre par pierre ;
- avant de chercher, on regarde si l'arrivée est dans la même « pièce » que
  le départ (zones d'espace libre reliées entre elles, _zones) : sinon la
  réponse « aucun chemin » est immédiate. Sans ce test, un robot coincé
  faisait explorer toute la table pour rien (02/12/2026 : 12 s par essai) ;
- la recherche est guidée par la vraie distance à parcourir autour des
  obstacles (_distances), pas par la distance à vol d'oiseau ;
- ensuite le chemin est raccourci : on garde les seuls coins.
"""

import heapq
import math

import cv2
import numpy as np

from . import table2027 as T

BORD_CENTRE_MM = 150.0     # comme scripts/piloter.py (MARGE_BORD_MM) : pas de cible plus près du bord


def ecart_cap(a, b):
    """a - b ramené dans [-180, 180[."""
    return (a - b + 180.0) % 360.0 - 180.0


def interpoler(p0, p1, k):
    return (p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]), p0[2] + k * ecart_cap(p1[2], p0[2]))


class Chemin(list):
    """Liste de poses (x, y, cap) : chaque tronçon est une translation ou une rotation."""

    indice = 0          # quel but a été atteint (planifier avec plusieurs buts)

    def longueur(self):
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self, self[1:]))


class Planificateur:
    def __init__(self, monde, resolution=20.0, pas_cap_deg=7.5, poids_rotation=200.0, surcout=1.5):
        self.res = float(resolution)
        self.nk = int(round(360.0 / pas_cap_deg))
        self.pas = 360.0 / self.nk
        self.nx = int(T.TABLE_X / self.res) + 1
        self.ny = int(T.TABLE_Y / self.res) + 1
        self.poids_rot = poids_rotation       # mm de trajet équivalents à 1 rad de rotation
        self.surcout = surcout                # A* pondéré : un peu moins court, beaucoup plus rapide
        self._cache = {}
        self.monde = monde
        self._zones_de = []                   # (cartes libres, zones) des derniers calculs
        self.dernier_calcul = {}
        self._relire_monde()

    def _relire_monde(self):
        """Les pierres ou l'adversaire ont pu bouger depuis le dernier calcul."""
        self._obstacles_vus = {}
        self._parts_vues = self.monde.empreinte_robot()
        self._parts_tableau = np.array([(r.cx, r.cy, r.long / 2, r.larg / 2, math.radians(r.cap))
                                        for r in self._parts_vues])
        self._cle_lue = None

    def lire(self, monde, cle):
        """Prépare les vérifications rapides (poses_libres, troncon) pour ce
        monde. `cle` résume son état : le même monde dans le même état n'est
        pas relu."""
        if monde is self.monde and cle == self._cle_lue:
            return
        self.monde = monde
        self._relire_monde()
        self._cle_lue = cle

    def pose_libre(self, pose, marge, exclure=(), marge_adversaire=None):
        """Comme `libre`, en plus rapide (après `lire`)."""
        return self._poses_libres(np.array([pose], float), marge, exclure, marge_adversaire)

    def troncon(self, p0, p1, marge, exclure=(), marge_adversaire=None):
        """Comme `troncon_libre`, sans relire le monde (après `lire`)."""
        return self._troncon(p0, p1, marge, exclure, marge_adversaire)

    # --------------------------------------------------- vérification exacte
    def libre(self, pose, marge, exclure=(), marge_adversaire=None):
        return not self.monde.collisions(pose, marge, exclure, marge_adversaire)

    def troncon_libre(self, p0, p1, marge, exclure=(), marge_adversaire=None, tolerant=None):
        """_troncon, avec le monde tel qu'il est maintenant."""
        self._relire_monde()
        return self._troncon(p0, p1, marge, exclure, marge_adversaire, tolerant)

    def _troncon(self, p0, p1, marge, exclure=(), marge_adversaire=None, tolerant=None,
                 pas_mm=10.0, pas_deg=2.0):
        """Vrai si le robot peut aller de p0 à p1 (translation et rotation
        interpolées ensemble) sans rien toucher, avec cette marge.
        tolerant = (marge, marge_adversaire, distance_mm) : marges plus
        petites tant que le robot est à moins de distance_mm de p0 (il vient
        de poser une pile qu'il frôle encore, ou sa position a sauté)."""
        d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(1, int(math.ceil(d / pas_mm)), int(math.ceil(abs(ecart_cap(p1[2], p0[2])) / pas_deg)))
        k = np.arange(n + 1) / n
        poses = np.stack([p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]),
                          p0[2] + k * ecart_cap(p1[2], p0[2])], axis=1)
        if tolerant is None:
            return self._poses_libres(poses, marge, exclure, marge_adversaire)
        pres = k * d <= tolerant[2]
        return (self._poses_libres(poses[pres], tolerant[0], exclure, tolerant[1])
                and self._poses_libres(poses[~pres], marge, exclure, marge_adversaire))

    def _poses_libres(self, poses, marge, exclure, marge_adversaire):
        """Comme `libre` (Monde.collisions), mais pour toutes les poses d'un
        tronçon, toutes les parties du robot et tous les obstacles d'un seul
        coup (numpy) : beaucoup plus rapide."""
        if len(poses) == 0:
            return True
        cle = (marge, tuple(exclure), marge_adversaire)
        obs = self._obstacles_vus.get(cle)
        if obs is None:
            rects = [r.gonfle(marge) for r, _ in self.monde.obstacles(exclure)]
            if self.monde.adversaire is not None and marge_adversaire is not None:
                rects.append(self.monde.adversaire.gonfle(marge_adversaire))
            obs = np.array([(r.cx, r.cy, r.long / 2, r.larg / 2, math.cos(math.radians(r.cap)),
                             math.sin(math.radians(r.cap))) for r in rects]).reshape(-1, 6)
            self._obstacles_vus[cle] = obs
        parts = self._parts_tableau                        # (K, 5) : cx, cy, demi-long, demi-larg, cap (rad)
        th = np.radians(poses[:, 2])[:, None]              # (N, 1)
        c, s = np.cos(th), np.sin(th)
        x = poses[:, 0, None] + c * parts[:, 0] - s * parts[:, 1]      # (N, K) : centres des parties
        y = poses[:, 1, None] + s * parts[:, 0] + c * parts[:, 1]
        t = th + parts[:, 4]
        ct, st = np.cos(t), np.sin(t)
        la, lb = parts[:, 2], parts[:, 3]
        ex, ey = np.abs(ct) * la + np.abs(st) * lb, np.abs(st) * la + np.abs(ct) * lb
        if ((x - ex < -1e-6) | (x + ex > T.TABLE_X + 1e-6) | (y - ey < -1e-6) | (y + ey > T.TABLE_Y + 1e-6)).any():
            return False
        if len(obs) == 0:
            return True
        dx, dy = obs[:, 0] - x[..., None], obs[:, 1] - y[..., None]    # (N, K, M)
        oa, ob, co, so = obs[:, 2], obs[:, 3], obs[:, 4], obs[:, 5]
        ct, st, la, lb = ct[..., None], st[..., None], la[None, :, None], lb[None, :, None]
        cr, sr = np.abs(ct * co + st * so), np.abs(ct * so - st * co)  # angle entre les deux rectangles
        # Les ombres se recouvrent-elles sur les 4 axes ? (comme geometrie.chevauchent)
        touche = ((la + oa * cr + ob * sr - np.abs(dx * ct + dy * st) > 0.5)
                  & (lb + oa * sr + ob * cr - np.abs(dy * ct - dx * st) > 0.5)
                  & (oa + la * cr + lb * sr - np.abs(dx * co + dy * so) > 0.5)
                  & (ob + la * sr + lb * cr - np.abs(dy * co - dx * so) > 0.5))
        return not touche.any()

    # ------------------------------------------------------ cartes libres
    def _cartes(self, marge, exclure, marge_adversaire):
        parts = self.monde.empreinte_robot()
        cle_parts = tuple(p.cle() for p in parts)
        obstacles = [r for r, _ in self.monde.obstacles(exclure)]
        cle_fixe = ("fixe", cle_parts, tuple(sorted(r.cle() for r in obstacles)), marge)
        fixe = self._garder(cle_fixe, lambda: self._colorier(
            parts, [r.gonfle(marge + 0.75 * self.res) for r in obstacles], bords=True))
        adv = self.monde.adversaire
        if adv is None or marge_adversaire is None:
            return fixe
        cle_adv = ("adv", cle_parts, adv.cle(), marge_adversaire)
        libre_adv = self._garder(cle_adv, lambda: self._colorier(
            parts, [adv.gonfle(marge_adversaire + 0.75 * self.res)], bords=False))
        return self._garder(("tout", cle_fixe, cle_adv), lambda: fixe & libre_adv)

    def _garder(self, cle, calculer):
        """Les 6 dernières cartes de chaque sorte (deux marges, le monde réel
        et les mondes « et si je prenais cette pile ? »)."""
        liste = self._cache.setdefault(cle[0], [])
        for k, v in liste:
            if k == cle:
                return v
        v = calculer()
        liste.insert(0, (cle, v))
        del liste[6:]
        return v

    def _colorier(self, parts, obstacles, bords):
        """Tableau (caps, y, x) : vrai où le centre du robot est libre."""
        libre = np.ones((self.nk, self.ny, self.nx), bool)
        echelle = 16.0 / self.res                       # coordonnées en 1/16 de case (shift=4)
        xs = np.arange(self.nx) * self.res
        ys = np.arange(self.ny) * self.res
        coins_obs = [o.coins() for o in obstacles]
        for k in range(self.nk):
            cap = k * self.pas
            formes = [p.place((0.0, 0.0, cap)).coins() for p in parts]
            occ = np.zeros((self.ny, self.nx), np.uint8)
            for oc in coins_obs:
                for f in formes:
                    pts = (oc[:, None, :] - f[None, :, :]).reshape(-1, 2).astype(np.float32)
                    env = cv2.convexHull(pts).reshape(-1, 2)
                    cv2.fillConvexPoly(occ, np.round(env * echelle).astype(np.int32), 1, cv2.LINE_8, 4)
            ok = occ == 0
            if bords:
                tout = np.vstack(formes)
                fx0, fy0 = tout.min(axis=0)
                fx1, fy1 = tout.max(axis=0)
                cx = ((xs + fx0 >= 0) & (xs + fx1 <= T.TABLE_X)
                      & (xs >= BORD_CENTRE_MM) & (xs <= T.TABLE_X - BORD_CENTRE_MM))
                cy = ((ys + fy0 >= 0) & (ys + fy1 <= T.TABLE_Y)
                      & (ys >= BORD_CENTRE_MM) & (ys <= T.TABLE_Y - BORD_CENTRE_MM))
                ok &= cy[:, None] & cx[None, :]
            libre[k] = ok
        return libre

    # ---------------------------------------------------------------- A*
    def _etat(self, pose):
        j = int(round(pose[0] / self.res))
        i = int(round(pose[1] / self.res))
        k = int(round((pose[2] % 360.0) / self.pas)) % self.nk
        return j, i, k

    def _pose(self, j, i, k):
        return (j * self.res, i * self.res, k * self.pas)

    def planifier(self, depart, buts, marge=None, exclure=(), marge_adversaire=None, marge_depart=0.0,
                  distance_tolerante=60.0, max_noeuds=150000):
        """Chemin (liste de poses) de `depart` jusqu'à l'un des `buts` (une
        pose ou une liste de poses : le plus proche atteignable), ou None.
        L'indice du but atteint est dans chemin.indice.

        marge : écart gardé avec les pierres ; marge_adversaire : avec
        l'adversaire (None = l'ignorer) ; marge_depart : écart toléré sur les
        `distance_tolerante` premiers mm (le robot vient peut-être de poser une
        pile qu'il frôle encore, ou sa position caméra a sauté)."""
        self._relire_monde()
        m = self.monde.marges
        marge = m["planification"] if marge is None else marge
        info = self.dernier_calcul = {"noeuds": 0, "methode": None}
        if buts and not isinstance(buts[0], (tuple, list)):
            buts = [buts]
        depart = (float(depart[0]), float(depart[1]), float(depart[2]) % 360.0)
        buts = [(float(b[0]), float(b[1]), float(b[2]) % 360.0) for b in buts]
        adv_depart = None if marge_adversaire is None else min(marge_adversaire, m["arret_adversaire"])
        tolerant = (marge_depart, adv_depart, distance_tolerante)

        # 1. Directement : translation pure, ou rotation puis translation, ou l'inverse.
        meilleur = None
        for n, but in enumerate(buts):
            for chemin in self._directs(depart, but):
                cout = self._cout(chemin)
                if (meilleur is None or cout < meilleur[0]) and \
                        self._chaine_libre(chemin, marge, exclure, marge_adversaire, tolerant):
                    meilleur = (cout, n, chemin)
        if meilleur is not None:
            info["methode"] = "direct"
            c = Chemin(meilleur[2])
            c.indice = meilleur[1]
            return c

        # 2. A* sur la grille, vers tous les buts à la fois.
        libre = self._cartes(marge, exclure, marge_adversaire)
        plat = libre.ravel().tobytes()
        nx, ny, nk = self.nx, self.ny, self.nk

        def idx(j, i, k):
            return (k * ny + i) * nx + j

        jd, id_, kd = self._etat(depart)
        etats_buts = [self._etat(b) for b in buts]
        zones = self._zones(libre).ravel()
        # Zones (espaces libres reliés) touchées près du départ, et près des buts.
        zones_depart = {zones[idx(*e)] for e in self._voisinage(jd, id_, kd, 6)} - {0}
        if not zones_depart:
            info["methode"] = "départ bloqué"
            return None
        cases_but, but_libre = {}, False
        for n, but in enumerate(buts):
            for e in self._voisinage(*etats_buts[n]):
                s = idx(*e)
                if not plat[s] or s in cases_but:
                    continue
                but_libre = True
                if zones[s] in zones_depart and self._raccord(self._pose(*e), but, marge, exclure, marge_adversaire):
                    cases_but[s] = n
        if not cases_but:
            info["methode"] = "aucun chemin" if but_libre else "arrivée bloquée"
            return None
        zones_but = {zones[s] for s in cases_but}

        h_dist = self._distances(libre, cases_but)
        h_rot = [min(min(abs(k - kb), nk - abs(k - kb)) for _, _, kb in etats_buts)
                 * self.poids_rot * math.radians(self.pas) for k in range(nk)]
        # Les cases d'arrivée peuvent être à un cran (7,5°) du cap demandé.
        h_rot = [max(0.0, r - self.poids_rot * math.radians(self.pas)) for r in h_rot]

        def h(j, i, k):
            return h_dist[i * nx + j] + h_rot[k]

        tas, g, parent = [], {}, {}
        # Raccord du départ à la grille : d'abord tout près ; si le robot est
        # dans la zone que la grille (prudente) croit occupée, jusqu'à 120 mm,
        # avec les marges réduites sur tout le raccord (il s'éloigne de ce qu'il frôle).
        for rayon, tol in ((2, tolerant), (6, (tolerant[0], tolerant[1], 1e9))):
            for j, i, k in self._voisinage(jd, id_, kd, rayon):
                if zones[idx(j, i, k)] not in zones_but:
                    continue                     # case occupée, ou sans chemin vers un but
                p = self._pose(j, i, k)
                if self._raccord(depart, p, marge, exclure, marge_adversaire, tol):
                    s = idx(j, i, k)
                    c = math.hypot(p[0] - depart[0], p[1] - depart[1]) + self._cout_rot(depart[2], p[2])
                    if c < g.get(s, 1e18):
                        g[s], parent[s] = c, None
                        heapq.heappush(tas, (c + self.surcout * h(j, i, k), c, s))
            if tas:
                break
        if not tas:
            info["methode"] = "départ bloqué"
            return None
        res, rot = self.res, self.poids_rot * math.radians(self.pas)
        diag = res * math.sqrt(2)
        voisins = ((1, 0, res), (-1, 0, res), (0, 1, res), (0, -1, res),
                   (1, 1, diag), (1, -1, diag), (-1, 1, diag), (-1, -1, diag))
        ferme = set()
        trouve = None
        while tas:
            _, c, s = heapq.heappop(tas)
            if s in ferme:
                continue
            ferme.add(s)
            if s in cases_but:
                trouve = s
                break
            if len(ferme) > max_noeuds:
                break
            k, reste = divmod(s, nx * ny)
            i, j = divmod(reste, nx)
            for dj, di, cout in voisins:
                j2, i2 = j + dj, i + di
                if 0 <= j2 < nx and 0 <= i2 < ny:
                    s2 = s + di * nx + dj
                    if plat[s2] and (dj == 0 or di == 0 or (plat[s + dj] and plat[s + di * nx])):
                        c2 = c + cout
                        if c2 < g.get(s2, 1e18):
                            g[s2], parent[s2] = c2, s
                            heapq.heappush(tas, (c2 + self.surcout * h(j2, i2, k), c2, s2))
            for dk in (1, -1):
                k2 = (k + dk) % nk
                s2 = idx(j, i, k2)
                if plat[s2]:
                    c2 = c + rot
                    if c2 < g.get(s2, 1e18):
                        g[s2], parent[s2] = c2, s
                        heapq.heappush(tas, (c2 + self.surcout * h(j, i, k2), c2, s2))
        info["noeuds"] = len(ferme)
        if trouve is None:
            info["methode"] = "aucun chemin" if not tas else "recherche trop longue"
            return None
        etats = []
        s = trouve
        while s is not None:
            k, reste = divmod(s, nx * ny)
            i, j = divmod(reste, nx)
            etats.append((j, i, k))
            s = parent[s]
        etats.reverse()
        info["methode"] = "A*"
        n = cases_but[trouve]
        brut = [depart] + self._raccourcir(etats, libre) + [buts[n]]
        c = Chemin(self._lisser(brut, marge, exclure, marge_adversaire, tolerant))
        c.indice = n
        info["coins"] = (len(brut), len(c))
        return c

    def _lisser(self, chemin, marge, exclure, marge_adversaire, tolerant, budget_s=1.5):
        """Enlève l'escalier « petite rotation, petit pas, petite rotation… »
        de la grille : du point i, on saute au point j le plus loin possible
        par « rotation puis translation » ou « translation puis rotation »
        (vérifiés exactement). Le robot s'arrête à chaque coin : moins de
        coins, c'est un trajet plus rapide."""
        import time
        fin = time.perf_counter() + budget_s
        sortie, i, n = [chemin[0]], 0, len(chemin)
        while i < n - 1:
            suivant = i + 1
            for j in range(n - 1, i + 1, -1):
                if time.perf_counter() > fin:
                    break
                a, b = chemin[i], chemin[j]
                for milieu in ((a[0], a[1], b[2]), (b[0], b[1], a[2])):
                    morceau = [a, milieu, b]
                    tol = tolerant if i == 0 else None
                    if all(self._troncon(p, q, marge, exclure, marge_adversaire, tol if k == 0 or (k == 1 and tol and milieu[:2] == a[:2]) else None)
                           for k, (p, q) in enumerate(zip(morceau, morceau[1:]))):
                        sortie += [m for m in morceau[1:] if m != sortie[-1]]
                        suivant = j
                        break
                if suivant == j:
                    break
            if suivant == i + 1:
                sortie.append(chemin[i + 1])
            i = suivant
        # points inutiles : trois poses alignées au même cap, ou rotations nulles
        propre = [sortie[0]]
        for p in sortie[1:]:
            q = propre[-1]
            meme_place = abs(p[0] - q[0]) < 1e-6 and abs(p[1] - q[1]) < 1e-6
            if meme_place and abs(ecart_cap(p[2], q[2])) < 1e-6:
                continue
            if len(propre) >= 2:
                r = propre[-2]
                # deux rotations sur place dans le même sens : une seule
                if meme_place and abs(r[0] - q[0]) < 1e-6 and abs(r[1] - q[1]) < 1e-6                         and ecart_cap(q[2], r[2]) * ecart_cap(p[2], q[2]) > 0                         and abs(ecart_cap(q[2], r[2])) + abs(ecart_cap(p[2], q[2])) < 180:
                    propre[-1] = p
                    continue
                # deux translations alignées au même cap : une seule
                if (abs(ecart_cap(p[2], q[2])) < 1e-6 and abs(ecart_cap(q[2], r[2])) < 1e-6
                        and abs((q[0] - r[0]) * (p[1] - q[1]) - (q[1] - r[1]) * (p[0] - q[0])) < 1e-3
                        and (q[0] - r[0]) * (p[0] - q[0]) + (q[1] - r[1]) * (p[1] - q[1]) > 0):
                    propre[-1] = p
                    continue
            propre.append(p)
        return propre

    def _cout(self, chemin):
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) + self._cout_rot(a[2], b[2]) for a, b in zip(chemin, chemin[1:]))

    def _voisinage(self, j0, i0, k0, rayon=2):
        for dk in (0, -1, 1):
            for dj in range(-rayon, rayon + 1):
                for di in range(-rayon, rayon + 1):
                    j, i = j0 + dj, i0 + di
                    if 0 <= j < self.nx and 0 <= i < self.ny:
                        yield j, i, (k0 + dk) % self.nk

    def _chaine_libre(self, chemin, marge, exclure, marge_adversaire, tolerant):
        # Le 1er tronçon a droit aux marges réduites près du départ ; après une
        # rotation sur place au départ, le tronçon suivant aussi.
        debut_rotation = len(chemin) > 1 and chemin[1][:2] == chemin[0][:2]
        for n, (a, b) in enumerate(zip(chemin, chemin[1:])):
            tol = tolerant if n == 0 or (n == 1 and debut_rotation) else None
            if not self._troncon(a, b, marge, exclure, marge_adversaire, tol):
                return False
        return True

    def _zones(self, libre):
        """Numéro de zone de chaque case (0 = occupée). Deux cases libres ont
        le même numéro si, et seulement si, A* peut aller de l'une à l'autre :
        voisines au même cap, ou même endroit à un cap voisin."""
        for carte, zones in self._zones_de:
            if carte is libre:
                return zones
        etiquettes = np.zeros(libre.shape, np.int32)
        total = 0
        for k in range(self.nk):
            n, e = cv2.connectedComponents(libre[k].astype(np.uint8), connectivity=4)
            etiquettes[k] = np.where(e > 0, e + total, 0)
            total += n - 1
        pere = list(range(total + 1))

        def racine(x):
            while pere[x] != x:
                pere[x] = pere[pere[x]]
                x = pere[x]
            return x

        for k in range(self.nk):
            ici, suivant = etiquettes[k], etiquettes[(k + 1) % self.nk]
            communs = (ici > 0) & (suivant > 0)
            for x in np.unique(ici[communs].astype(np.int64) * (total + 1) + suivant[communs]):
                r1, r2 = racine(int(x) // (total + 1)), racine(int(x) % (total + 1))
                if r1 != r2:
                    pere[r2] = r1
        zones = np.array([racine(x) for x in range(total + 1)], np.int32)[etiquettes]
        self._zones_de = [(libre, zones)] + self._zones_de[:11]
        return zones

    def _distances(self, libre, cases_but):
        """Distance (mm) de chaque case (x, y) à l'arrivée la plus proche, en
        contournant ce qui est occupé à tous les caps : jamais plus longue que
        le vrai chemin, donc un bon guide pour A*."""
        nx, ny = self.nx, self.ny
        passage = libre.any(axis=0).ravel().tobytes()
        infini = 1e18
        dist = [infini] * (nx * ny)
        tas = []
        for s in cases_but:
            c = s % (nx * ny)
            if dist[c] > 0.0:
                dist[c] = 0.0
                tas.append((0.0, c))
        heapq.heapify(tas)
        diag = self.res * math.sqrt(2)
        voisins = [(dj, di, diag if dj and di else self.res)
                   for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]
        while tas:
            d, c = heapq.heappop(tas)
            if d > dist[c]:
                continue
            i, j = divmod(c, nx)
            for dj, di, cout in voisins:
                if 0 <= j + dj < nx and 0 <= i + di < ny:
                    c2 = c + di * nx + dj
                    if passage[c2] and d + cout < dist[c2]:
                        dist[c2] = d + cout
                        heapq.heappush(tas, (d + cout, c2))
        return dist

    def _cout_rot(self, a, b):
        return abs(math.radians(ecart_cap(b, a))) * self.poids_rot

    def _raccord(self, p0, p1, marge, exclure, marge_adversaire, tolerant=None):
        """Petit raccord entre une pose exacte et une case de la grille :
        rotation puis translation, chacune vérifiée exactement."""
        milieu = (p0[0], p0[1], p1[2])
        return (self._troncon(p0, milieu, marge, exclure, marge_adversaire, tolerant)
                and self._troncon(milieu, p1, marge, exclure, marge_adversaire, tolerant))

    def _directs(self, a, b):
        if abs(ecart_cap(b[2], a[2])) < 0.5:
            return [[a, (b[0], b[1], a[2])]]
        return [[a, (a[0], a[1], b[2]), b], [a, (b[0], b[1], a[2]), b]]

    def _raccourcir(self, etats, libre):
        """États de la grille -> poses aux seuls coins. Rotations sur place :
        on garde le début et la fin. Translations : on relie chaque coin au
        plus lointain état visible en ligne droite au même cap (vérifié sur la
        carte de ce cap)."""
        poses = []
        n = len(etats)
        a = 0
        while a < n:
            j, i, k = etats[a]
            b = a
            while b + 1 < n and etats[b + 1][:2] == (j, i):
                b += 1
            poses.append(self._pose(j, i, k))
            if b > a:                      # rotation sur place de a à b
                a = b
                continue
            meilleur = a
            for c in range(a + 1, n):
                if etats[c][2] != k:
                    break
                if self._ligne_libre(libre[k], etats[a], etats[c]):
                    meilleur = c
            a = meilleur if meilleur > a else a + 1
        sortie = []
        for p in poses:
            if not sortie or p != sortie[-1]:
                sortie.append(p)
        return sortie

    def _ligne_libre(self, carte, e0, e1):
        (j0, i0, _), (j1, i1, _) = e0, e1
        n = max(abs(j1 - j0), abs(i1 - i0)) * 2
        for t in range(n + 1):
            j = int(round(j0 + (j1 - j0) * t / max(n, 1)))
            i = int(round(i0 + (i1 - i0) * t / max(n, 1)))
            if not carte[i, j]:
                return False
        return True
