"""
Chemins sans collision pour le robot, chargé ou non.

La base mecanum se déplace dans toutes les directions sans tourner : le
chemin cherché est une suite de TRANSLATIONS (cap fixe) et de ROTATIONS SUR
PLACE. Ensuite (`fluide`), chaque rotation sur place est étalée, quand rien
ne gêne, sur les lignes droites voisines : le robot tourne en roulant, cap
proportionnel à l'avancement. Dans tous les cas, ce qu'on vérifie est
exactement ce que le robot balaie : chaque tronçon interpole la position et
le cap ensemble, et le pilote (tapis/pilotage.py, SuiviChemin) fait de même.
`virages` dit de combien le robot peut couper chaque coin sans rien toucher.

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
- ensuite le chemin est raccourci : on garde les seuls coins ;
- une recherche déjà faite n'est pas refaite (03/12/2026) : sa réponse est
  gardée, et rendue quand tout ce dont elle dépend est revenu au chiffre près
  (`planifier`). Le robot bloqué par un adversaire garé repose les mêmes
  questions à chaque décision : 3 recherches sur 4 étaient des répétitions.
"""

import heapq
import math

import cv2
import numpy as np

from . import table2027 as T

BORD_CENTRE_MM = 150.0     # comme scripts/piloter.py (MARGE_BORD_MM) : pas de cible plus près du bord
MARGE_ROTATION_MM = 15.0   # écart aux pierres pour tourner sur place au départ d'un chemin
ETALE_MM_PAR_RAD = 1440.0  # au-delà, étaler une rotation ne fait plus gagner de vitesse : 600² / 250


def ecart_cap(a, b):
    """a - b ramené dans [-180, 180[."""
    return (a - b + 180.0) % 360.0 - 180.0


def interpoler(p0, p1, k):
    return (p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]), p0[2] + k * ecart_cap(p1[2], p0[2]))


def _bord(tolerant):
    """De combien le robot peut dépasser de la table près du départ d'un chemin (mm)."""
    return tolerant[3] if len(tolerant) > 3 and tolerant[3] else 1e-6


def _rad(a):
    """Degrés -> radians, calculé comme dans moteur.js (mêmes coûts, mêmes cases)."""
    return a * math.pi / 180


def _q10(x):
    """Arrondi au 1/1024 de mm. Les coûts de la recherche de chemin sont des
    multiples de 1/1024 mm : leurs sommes sont exactes, quel que soit l’ordre
    des additions. Deux chemins de même longueur ont alors exactement le même
    coût, et le choix entre eux ne dépend plus du dernier chiffre d’un calcul
    (le simulateur, le PC et le Pi trouvent le même chemin)."""
    return math.floor(x * 1024.0 + 0.5) / 1024.0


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
        self._chemins = {}                    # recherches déjà faites (voir planifier)
        self.monde = monde
        self._zones_de = []                   # (cartes libres, zones) des derniers calculs
        self.dernier_calcul = {}
        self._relire_monde()

    def _relire_monde(self):
        """Les pierres ou l'adversaire ont pu bouger depuis le dernier calcul."""
        self._obstacles_vus = {}
        self._parts_vues = self.monde.empreinte_robot()
        self._parts_tableau = self.tableau_parts(self._parts_vues)
        self._rayon_robot = max(math.hypot(r.cx, r.cy) + r.rayon() for r in self._parts_vues)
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

    def advs(self):
        """L'adversaire : là où il est et, s'il roule, là où il sera dans 0,5 s."""
        m = self.monde
        if m.adversaire is None:
            return []
        prevu = getattr(m, "adversaire_prevu", None)
        return [m.adversaire] if prevu is None else [m.adversaire, prevu]

    def hors(self, pose):
        """De combien le robot, avec ce qu'il porte, dépasse de la table en
        cette pose (mm ; 0 : il est dedans). Après `lire`."""
        th = math.radians(pose[2])
        c, s = math.cos(th), math.sin(th)
        h = 0.0
        for cx, cy, la, lb, cap in self._parts_tableau:
            x, y = pose[0] + c * cx - s * cy, pose[1] + s * cx + c * cy
            ct, st = abs(math.cos(th + cap)), abs(math.sin(th + cap))
            ex, ey = ct * la + st * lb, st * la + ct * lb
            h = max(h, ex - x, x + ex - T.TABLE_X, ey - y, y + ey - T.TABLE_Y)
        return float(h)

    def bord_depart(self, pose):
        """Au départ d'un chemin, le robot peut dépasser de la table d'un rien :
        une pile qu'il porte longe le bord, ou sa position mesurée a bougé. Il
        a le droit de repartir, sans en sortir davantage (0,5 mm)."""
        h = self.hors(pose)
        return h + 0.5 if h > 1e-6 else 0.0

    def pose_libre(self, pose, marge, exclure=(), marge_adversaire=None):
        """Comme `libre`, en plus rapide (après `lire`)."""
        return self._poses_libres(np.array([pose], float), marge, exclure, marge_adversaire)

    def troncon(self, p0, p1, marge, exclure=(), marge_adversaire=None, tolerant=None):
        """Comme `troncon_libre`, sans relire le monde (après `lire`)."""
        return self._troncon(p0, p1, marge, exclure, marge_adversaire, tolerant)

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
        tolerant = (marge, marge_adversaire, distance_mm[, bord]) : marges plus
        petites tant que le robot est à moins de distance_mm de p0 (il vient
        de poser une pile qu'il frôle encore, ou sa position a sauté) ; bord :
        de combien il peut dépasser de la table sur cette distance (voir
        `bord_depart`)."""
        d, k, poses = self.echantillons(p0, p1, pas_mm, pas_deg)
        if tolerant is None:
            return self._poses_libres(poses, marge, exclure, marge_adversaire)
        bord = _bord(tolerant)
        if d < 1.0:
            # Au départ d'un chemin, le robot a le droit d'être plus près des pierres que la
            # marge. Mais s'il tourne sur place, ses coins balaient : 15 mm au moins.
            return self._poses_libres(poses, max(tolerant[0], min(marge, MARGE_ROTATION_MM)), exclure,
                                      tolerant[1], bord)
        pres = k * d <= tolerant[2]
        return (self._poses_libres(poses[pres], tolerant[0], exclure, tolerant[1], bord)
                and self._poses_libres(poses[~pres], marge, exclure, marge_adversaire))

    @staticmethod
    def echantillons(p0, p1, pas_mm=10.0, pas_deg=2.0):
        """Poses vérifiées le long d'un tronçon : (longueur, avancement de 0 à 1, poses)."""
        d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(1, int(math.ceil(d / pas_mm)), int(math.ceil(abs(ecart_cap(p1[2], p0[2])) / pas_deg)))
        k = np.arange(n + 1) / n
        return d, k, np.stack([p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]),
                               p0[2] + k * ecart_cap(p1[2], p0[2])], axis=1)

    @staticmethod
    def tableau_parts(parts):
        """Hitbox du robot (liste de Rect dans son repère) -> tableau pour les calculs."""
        return np.array([(r.cx, r.cy, r.long / 2, r.larg / 2, math.radians(r.cap)) for r in parts])

    @staticmethod
    def tableau_obstacles(rects):
        return np.array([(r.cx, r.cy, r.long / 2, r.larg / 2, math.cos(math.radians(r.cap)),
                          math.sin(math.radians(r.cap))) for r in rects]).reshape(-1, 6)

    @staticmethod
    def _places(poses, parts, bord=1e-6):
        """Les parties du robot (K) posées en chaque pose (N) : centres, axes,
        demi-côtés, et celles qui sortent de la table (de plus de `bord` mm)."""
        th = np.radians(poses[:, 2])[:, None]              # (N, 1)
        c, s = np.cos(th), np.sin(th)
        x = poses[:, 0, None] + c * parts[:, 0] - s * parts[:, 1]      # (N, K) : centres des parties
        y = poses[:, 1, None] + s * parts[:, 0] + c * parts[:, 1]
        t = th + parts[:, 4]
        ct, st = np.cos(t), np.sin(t)
        la, lb = parts[:, 2], parts[:, 3]
        ex, ey = np.abs(ct) * la + np.abs(st) * lb, np.abs(st) * la + np.abs(ct) * lb
        dehors = (x - ex < -bord) | (x + ex > T.TABLE_X + bord) | (y - ey < -bord) | (y + ey > T.TABLE_Y + bord)
        return x, y, ct, st, la, lb, dehors

    @staticmethod
    def _touche(x, y, ct, st, la, lb, obs):
        """(N, K, M) : la partie k du robot en pose n recouvre l'obstacle m de plus de 0,5 mm."""
        dx, dy = obs[:, 0] - x[..., None], obs[:, 1] - y[..., None]    # (N, K, M)
        oa, ob, co, so = obs[:, 2], obs[:, 3], obs[:, 4], obs[:, 5]
        ct, st, la, lb = ct[..., None], st[..., None], la[None, :, None], lb[None, :, None]
        cr, sr = np.abs(ct * co + st * so), np.abs(ct * so - st * co)  # angle entre les deux rectangles
        # Les ombres se recouvrent-elles sur les 4 axes ? (comme geometrie.chevauchent)
        return ((la + oa * cr + ob * sr - np.abs(dx * ct + dy * st) > 0.5)
                & (lb + oa * sr + ob * cr - np.abs(dy * ct - dx * st) > 0.5)
                & (oa + la * cr + lb * sr - np.abs(dx * co + dy * so) > 0.5)
                & (ob + la * sr + lb * cr - np.abs(dy * co - dx * so) > 0.5))

    def conflits(self, poses, parts, rects, marge):
        """Tableau (poses × rects) : vrai si le robot (parts : tableau_parts) en
        cette pose touche ce rectangle gonflé de `marge`. Même test que
        _poses_libres, mais obstacle par obstacle."""
        obs = self.tableau_obstacles([r.gonfle(marge) for r in rects])
        x, y, ct, st, la, lb, _ = self._places(np.asarray(poses, float).reshape(-1, 3), parts)
        return self._touche(x, y, ct, st, la, lb, obs).any(axis=1)

    def _obstacles(self, marge, exclure, marge_adversaire):
        """Tableau des obstacles gonflés de ces marges (gardé tant que le monde ne change pas)."""
        cle = (marge, tuple(exclure), marge_adversaire)
        obs = self._obstacles_vus.get(cle)
        if obs is None:
            rects = [r.gonfle(marge) for r, _ in self.monde.obstacles(exclure)]
            if marge_adversaire is not None:
                rects += [a.gonfle(marge_adversaire) for a in self.advs()]
            obs = self._obstacles_vus[cle] = self.tableau_obstacles(rects)
        return obs

    def _libres_chacune(self, poses, marge, exclure, marge_adversaire, paquet=1200, bord=1e-6):
        """Comme _poses_libres, mais la réponse pour chaque pose (tableau de
        booléens). Par paquets, en ne regardant que les obstacles assez proches
        du paquet pour pouvoir être touchés."""
        obs = self._obstacles(marge, exclure, marge_adversaire)
        portee = self._rayon_robot + np.hypot(obs[:, 2], obs[:, 3]) if len(obs) else None
        libres = np.empty(len(poses), bool)
        for i in range(0, len(poses), paquet):
            p = poses[i:i + paquet]
            x, y, ct, st, la, lb, dehors = self._places(p, self._parts_tableau, bord)
            gene = dehors.any(axis=1)
            if len(obs):
                pres = ((obs[:, 0] > p[:, 0].min() - portee) & (obs[:, 0] < p[:, 0].max() + portee)
                        & (obs[:, 1] > p[:, 1].min() - portee) & (obs[:, 1] < p[:, 1].max() + portee))
                if pres.any():
                    gene |= self._touche(x, y, ct, st, la, lb, obs[pres]).any(axis=(1, 2))
            libres[i:i + paquet] = ~gene
        return libres

    def _troncons(self, p0, p1, marge, exclure=(), marge_adversaire=None, tolerant=None, avec=None, un_sur=0):
        """Comme _troncon, pour plusieurs tronçons à la fois : p0 et p1 sont
        des listes de poses, la réponse un tableau de booléens. `avec` : les
        tronçons qui ont droit à `tolerant` (par défaut tous). `un_sur` : ne
        regarder qu'une pose sur `un_sur` de chaque tronçon (la 3e, puis de
        `un_sur` en `un_sur`) ; faux veut toujours dire « pris », mais vrai
        seulement « rien vu de pris »."""
        n_troncons = len(p0)
        if n_troncons == 0:
            return np.zeros(0, bool)
        a, b = np.asarray(p0, float).reshape(-1, 3), np.asarray(p1, float).reshape(-1, 3)
        d = np.array([math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(a, b)])
        ec = (b[:, 2] - a[:, 2] + 180.0) % 360.0 - 180.0                   # comme ecart_cap
        n = np.maximum(1, np.maximum(np.ceil(d / 10.0), np.ceil(np.abs(ec) / 2.0))).astype(np.int64)
        debuts = np.concatenate(([0], np.cumsum(n + 1)[:-1]))
        qui = np.repeat(np.arange(n_troncons), n + 1)
        rang = np.arange(len(qui)) - debuts[qui]
        k = rang / n[qui]
        poses = np.stack([a[qui, 0] + k * (b[:, 0] - a[:, 0])[qui], a[qui, 1] + k * (b[:, 1] - a[:, 1])[qui],
                          a[qui, 2] + k * ec[qui]], axis=1)
        if un_sur:
            garde = rang % un_sur == 2
            poses, qui, k = poses[garde], qui[garde], k[garde]
        if tolerant is None:
            libres = self._libres_chacune(poses, marge, exclure, marge_adversaire)
        else:
            droit = np.ones(n_troncons, bool) if avec is None else np.asarray(avec, bool)
            # Rotation sur place au départ d'un chemin : 15 mm au moins ; sinon marges réduites près du départ.
            tourne = (droit & (d < 1.0))[qui]
            pres = (droit & (d >= 1.0))[qui] & (k * d[qui] <= tolerant[2])
            libres = np.empty(len(poses), bool)
            bord = _bord(tolerant)
            for masque, mg, adv, b in ((tourne, max(tolerant[0], min(marge, MARGE_ROTATION_MM)), tolerant[1], bord),
                                       (pres, tolerant[0], tolerant[1], bord),
                                       (~tourne & ~pres, marge, marge_adversaire, 1e-6)):
                if masque.any():
                    libres[masque] = self._libres_chacune(poses[masque], mg, exclure, adv, bord=b)
        if un_sur:
            return np.bincount(qui[~libres], minlength=n_troncons) == 0
        return np.logical_and.reduceat(libres, debuts)

    def _raccords(self, p0, p1, marge, exclure, marge_adversaire, tolerant=None):
        """Comme _raccord, pour plusieurs raccords à la fois (rotation sur
        place en p0, puis translation jusqu'en p1)."""
        milieux = [(p[0], p[1], q[2]) for p, q in zip(p0, p1)]
        # Les mêmes rotations reviennent souvent (départ commun) : chacune n'est vérifiée qu'une fois.
        rangs, uniques = {}, []
        for p, m in zip(p0, milieux):
            if (p, m) not in rangs:
                rangs[(p, m)] = len(uniques)
                uniques.append((p, m))
        r = self._troncons([u[0] for u in uniques] + milieux, [u[1] for u in uniques] + list(p1),
                           marge, exclure, marge_adversaire, tolerant)
        nu = len(uniques)
        return [bool(r[rangs[(p, m)]] and r[nu + i]) for i, (p, m) in enumerate(zip(p0, milieux))]

    def _poses_libres(self, poses, marge, exclure, marge_adversaire, bord=1e-6):
        """Comme `libre` (Monde.collisions), mais pour toutes les poses d'un
        tronçon, toutes les parties du robot et tous les obstacles d'un seul
        coup (numpy) : beaucoup plus rapide."""
        if len(poses) == 0:
            return True
        obs = self._obstacles(marge, exclure, marge_adversaire)
        # (K, 5) : cx, cy, demi-long, demi-larg, cap (rad)
        x, y, ct, st, la, lb, dehors = self._places(poses, self._parts_tableau, bord)
        if dehors.any():
            return False
        if len(obs) == 0:
            return True
        return not self._touche(x, y, ct, st, la, lb, obs).any()

    # ------------------------------------------------------ cartes libres
    def _cartes(self, marge, exclure, marge_adversaire):
        parts = self.monde.empreinte_robot()
        cle_parts = tuple(p.cle() for p in parts)
        obstacles = [r for r, _ in self.monde.obstacles(exclure)]
        cle_fixe = ("fixe", cle_parts, tuple(sorted(r.cle() for r in obstacles)), marge)
        fixe = self._garder(cle_fixe, lambda: self._colorier(
            parts, [r.gonfle(marge + 0.75 * self.res) for r in obstacles], bords=True))
        advs = self.advs()
        if not advs or marge_adversaire is None:
            return fixe
        cle_adv = ("adv", cle_parts, tuple(a.cle() for a in advs), marge_adversaire)
        libre_adv = self._garder(cle_adv, lambda: self._colorier(
            parts, [a.gonfle(marge_adversaire + 0.75 * self.res) for a in advs], bords=False))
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
        """Tableau (caps, y, x) : vrai où le centre du robot est libre.
        Même calcul que moteur.js (colorier), pour que le robot et le
        simulateur en ligne voient les mêmes cases : pour chaque cap, chaque
        obstacle et chaque partie du robot, les 4 axes séparateurs donnent,
        sur chaque ligne de la grille, un intervalle de x occupé (élargi d'une
        demi-case). Un obstacle ne touche que les lignes à moins de R de lui
        (25 à 30 sur 101) : seules celles-là sont calculées, et les 48 caps le
        sont en un seul calcul (03/12/2026 : 2 à 3 fois plus vite, mêmes cartes
        à la case près)."""
        nk, ny, nx, res = self.nk, self.ny, self.nx, self.res
        contour = 0.5 * res
        libre = np.ones((nk, ny, nx), bool)
        xs, ys = np.arange(nx) * res, np.arange(ny) * res
        formes = [[p.place((0.0, 0.0, k * self.pas)) for p in parts] for k in range(nk)]
        if obstacles:
            ocx = np.array([o.cx for o in obstacles])
            ocy = np.array([o.cy for o in obstacles])
            oa = np.array([o.long / 2 for o in obstacles])
            ob = np.array([o.larg / 2 for o in obstacles])
            co = np.array([math.cos(_rad(o.cap)) for o in obstacles])
            so = np.array([math.sin(_rad(o.cap)) for o in obstacles])
            ro = np.hypot(oa, ob)

            def tableau(valeur):                                           # (caps, F, 1)
                return np.array([[valeur(f) for f in ligne] for ligne in formes])[:, :, None]

            fcx, fcy = tableau(lambda f: f.cx), tableau(lambda f: f.cy)
            la, lb = tableau(lambda f: f.long / 2), tableau(lambda f: f.larg / 2)
            cf, sf = tableau(lambda f: math.cos(_rad(f.cap))), tableau(lambda f: math.sin(_rad(f.cap)))
            cr, sr = np.abs(cf * co + sf * so), np.abs(cf * so - sf * co)  # (caps, F, O)
            x0, y0 = ocx - fcx, ocy - fcy
            R = np.hypot(la, lb) + ro + contour
            # Pour chaque trio (cap, partie du robot, obstacle) : les lignes de la grille qu'il peut toucher.
            l0 = np.maximum(0.0, np.ceil((y0 - R) / res)).astype(np.int64).ravel()
            l1 = np.minimum(ny - 1.0, np.floor((y0 + R) / res)).astype(np.int64).ravel()
            nb = np.maximum(0, l1 - l0 + 1)
            q = np.repeat(np.arange(nb.size), nb)                          # le trio de chaque (trio, ligne)
            li = np.arange(q.size) - (np.cumsum(nb) - nb)[q] + l0[q]       # sa ligne
            x0q = x0.ravel()[q]
            dy = ys[li] - y0.ravel()[q]
            xa, xb = np.full(q.size, -1e9), np.full(q.size, 1e9)
            un = np.ones_like(x0)
            for ax, ay, r0 in ((cf * un, sf * un, la + oa * cr + ob * sr), (-sf * un, cf * un, lb + oa * sr + ob * cr),
                               (co * un, so * un, oa + la * cr + lb * sr), (-so * un, co * un, ob + la * sr + lb * cr)):
                r, b = (r0 + contour).ravel()[q], dy * ay.ravel()[q]
                plat = (np.abs(ax) < 1e-9).ravel()[q]
                axe = np.where(np.abs(ax) < 1e-9, 1.0, ax).ravel()[q]
                u, w = (-r - b) / axe, (r - b) / axe
                xa = np.where(plat, xa, np.maximum(xa, np.minimum(u, w)))
                xb = np.where(plat, np.where(np.abs(b) > r, -1e9, xb), np.minimum(xb, np.maximum(u, w)))
            j0 = np.maximum(0.0, np.ceil((x0q + xa) / res))
            j1 = np.minimum(nx - 1.0, np.floor((x0q + xb) / res))
            ok = j0 <= j1
            par_cap = ny * (nx + 1)
            ii = (q[ok] // (x0.shape[1] * x0.shape[2])) * par_cap + li[ok] * (nx + 1)
            debut = np.bincount(ii + j0[ok].astype(np.int64), minlength=nk * par_cap)
            fin = np.bincount(ii + j1[ok].astype(np.int64) + 1, minlength=nk * par_cap)
            libre = np.cumsum((debut - fin).reshape(nk, ny, nx + 1), axis=2)[:, :, :nx] == 0
        if bords:
            for k in range(nk):
                tout = np.vstack([f.coins() for f in formes[k]])
                fx0, fy0 = tout.min(axis=0)
                fx1, fy1 = tout.max(axis=0)
                cx = ((xs + fx0 >= 0) & (xs + fx1 <= T.TABLE_X)
                      & (xs >= BORD_CENTRE_MM) & (xs <= T.TABLE_X - BORD_CENTRE_MM))
                cy = ((ys + fy0 >= 0) & (ys + fy1 <= T.TABLE_Y)
                      & (ys >= BORD_CENTRE_MM) & (ys <= T.TABLE_Y - BORD_CENTRE_MM))
                libre[k] &= cy[:, None] & cx[None, :]
        return libre

    # ---------------------------------------------------------------- A*
    def _etat(self, pose):
        j = int(round(pose[0] / self.res))
        i = int(round(pose[1] / self.res))
        k = int(round((pose[2] % 360.0) / self.pas)) % self.nk
        return j, i, k

    def _pose(self, j, i, k):
        return (j * self.res, i * self.res, k * self.pas)

    def planifier(self, depart, buts, marge=None, exclure=(), marge_adversaire=None, marge_depart=None,
                  distance_tolerante=60.0, max_noeuds=150000, fluide=False):
        """Chemin (liste de poses) de `depart` jusqu'à l'un des `buts` (une
        pose ou une liste de poses : le plus proche atteignable), ou None.
        L'indice du but atteint est dans chemin.indice.

        marge : écart gardé avec les pierres ; marge_adversaire : avec
        l'adversaire (None = l'ignorer). Au départ, le robot peut être plus
        près des pierres que la marge (il vient d'en poser une, ou sa position
        caméra a sauté) : sur les `distance_tolerante` premiers mm, il garde
        l'écart qu'il a déjà (20, 10, 5 ou 0 mm, ou marge_depart s'il est
        donné) : il peut longer une pierre, pas s'en approcher davantage.
        fluide : rotations étalées sur les lignes droites (voir `fluide`).

        La même recherche n'est faite qu'une fois : la réponse est gardée
        (`_chemins`), et rendue telle quelle quand tout ce dont elle dépend
        est revenu au chiffre près (pierres au sol, robot et ce qu'il porte,
        adversaire s'il compte, départ, buts, marges). Le robot qui attend
        devant un adversaire garé repose les mêmes questions à chaque
        décision (« si je pose là, pourrai-je ressortir ? ») : 3 recherches
        sur 4 étaient des répétitions (03/12/2026)."""
        self._relire_monde()
        marge = self.monde.marges["planification"] if marge is None else marge
        if buts and not isinstance(buts[0], (tuple, list)):
            buts = [buts]
        depart = (float(depart[0]), float(depart[1]), float(depart[2]) % 360.0)
        buts = [(float(b[0]), float(b[1]), float(b[2]) % 360.0) for b in buts]

        def exact(r):
            return (r.cx, r.cy, r.long, r.larg, r.cap)

        cle = (tuple(exact(r) for r in self._parts_vues),
               tuple(exact(r) for r, _ in self.monde.obstacles(exclure)),
               None if marge_adversaire is None else (tuple(exact(a) for a in self.advs()),
                                                      self.monde.marges["arret_adversaire"]),
               depart, tuple(buts), marge, marge_adversaire, marge_depart, distance_tolerante, max_noeuds, fluide)
        vu = self._chemins.get(cle)
        if vu is not None:
            poses, indice, info = vu
            self.dernier_calcul = dict(info)
            if poses is None:
                return None
            chemin = Chemin(poses)
            chemin.indice = indice
            return chemin
        chemin = self._chercher(depart, buts, marge, exclure, marge_adversaire, marge_depart,
                                distance_tolerante, max_noeuds, fluide)
        if len(self._chemins) >= 4000:
            self._chemins.clear()
        self._chemins[cle] = (None if chemin is None else tuple(chemin), getattr(chemin, "indice", 0),
                              dict(self.dernier_calcul))
        return chemin

    def _chercher(self, depart, buts, marge, exclure, marge_adversaire, marge_depart, distance_tolerante,
                  max_noeuds, fluide):
        """La recherche elle-même (voir planifier). `depart` et `buts` : des
        triplets de nombres, caps entre 0 et 360."""
        m = self.monde.marges
        info = self.dernier_calcul = {"noeuds": 0, "methode": None}
        adv_depart = None if marge_adversaire is None else min(marge_adversaire, m["arret_adversaire"])
        # De même s'il dépasse de la table d'un rien : sur cette distance, il n'en sort pas davantage.
        bord = self.bord_depart(depart)
        if marge_depart is None:
            marge_depart = 0.0
            for x in (marge, 20.0, 10.0, 5.0):
                if x <= marge and self._poses_libres(np.array([depart], float), x, exclure, None, bord or 1e-6):
                    marge_depart = x
                    break
        tolerant = (marge_depart, adv_depart, distance_tolerante, bord)

        # 1. Directement : translation pure, ou rotation puis translation, ou l'inverse. Le moins long qui
        # passe, et à longueur égale le premier dans l'ordre des buts : essayés du moins long au plus long,
        # le premier qui passe est le bon. S'il en reste beaucoup après 4 essais, ceux qui traversent une
        # pierre sont écartés d'un seul coup (_sans_espoir), les autres vérifiés en entier.
        directs = []
        for n, but in enumerate(buts):
            for chemin in self._directs(depart, but):
                directs.append((self._cout(chemin), len(directs), n, chemin))
        directs.sort(key=lambda e: e[:2])
        meilleur, perdus = None, ()
        for rang, (cout, _, n, chemin) in enumerate(directs):
            if rang == 4 and len(directs) >= 16:
                perdus = [False] * 4 + list(self._sans_espoir([d[3] for d in directs[4:]], marge, exclure,
                                                              marge_adversaire, tolerant))
            if perdus and perdus[rang]:
                continue
            if self._chaine_libre(chemin, marge, exclure, marge_adversaire, tolerant):
                meilleur = (cout, n, chemin)
                break
        def rendre(poses, n):
            c = Chemin(self.fluide(poses, marge, exclure, marge_adversaire, tolerant) if fluide else poses)
            c.indice = n
            return c

        if meilleur is not None:
            info["methode"] = "direct"
            return rendre(meilleur[2], meilleur[1])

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
            essais = []
            for e in self._voisinage(*etats_buts[n]):
                s = idx(*e)
                if not plat[s] or s in cases_but:
                    continue
                but_libre = True
                if zones[s] in zones_depart:
                    essais.append((s, self._pose(*e)))
            libres = self._raccords([p for _, p in essais], [but] * len(essais), marge, exclure, marge_adversaire)
            for (s, _), ok in zip(essais, libres):
                if ok:
                    cases_but[s] = n
        if not cases_but:
            info["methode"] = "aucun chemin" if but_libre else "arrivée bloquée"
            return None
        zones_but = {zones[s] for s in cases_but}

        h_dist = self._distances(libre, cases_but)
        rot = _q10(self.poids_rot * (self.pas * math.pi / 180.0))
        # Les cases d'arrivée peuvent être à un cran (7,5°) du cap demandé.
        h_rot = [max(0.0, min(min(abs(k - kb), nk - abs(k - kb)) for _, _, kb in etats_buts) * rot - rot)
                 for k in range(nk)]

        def h(j, i, k):
            return h_dist[i * nx + j] + h_rot[k]

        tas, g, parent = [], {}, {}
        # Raccord du départ à la grille : d'abord tout près ; si le robot est
        # dans la zone que la grille (prudente) croit occupée, jusqu'à 120 mm,
        # avec les marges réduites sur tout le raccord (il s'éloigne de ce qu'il frôle).
        for rayon, tol in ((2, tolerant), (6, (tolerant[0], tolerant[1], 1e9, tolerant[3]))):
            # cases libres d'où un chemin mène à un but
            essais = [(j, i, k) for j, i, k in self._voisinage(jd, id_, kd, rayon) if zones[idx(j, i, k)] in zones_but]
            libres = self._raccords([depart] * len(essais), [self._pose(*e) for e in essais],
                                    marge, exclure, marge_adversaire, tol)
            for (j, i, k), ok in zip(essais, libres):
                if ok:
                    p, s = self._pose(j, i, k), idx(j, i, k)
                    c = _q10(math.hypot(p[0] - depart[0], p[1] - depart[1]) + self._cout_rot(depart[2], p[2]))
                    if c < g.get(s, 1e18):
                        g[s], parent[s] = c, None
                        heapq.heappush(tas, (c + self.surcout * h(j, i, k), c, s))
            if tas:
                break
        if not tas:
            info["methode"] = "départ bloqué"
            return None
        res = self.res
        diag = _q10(res * math.sqrt(2))
        # Une case libre n'est jamais au bord de la grille (le centre du robot reste à 150 mm des bords) :
        # ses 8 voisines existent toujours. Pas en diagonale entre deux cases occupées.
        droits = ((1, res), (-1, res), (nx, res), (-nx, res))
        biais = ((nx + 1, 1, nx, diag), (1 - nx, 1, -nx, diag), (nx - 1, -1, nx, diag), (-nx - 1, -1, -nx, diag))
        nxy, n3, surcout = nx * ny, nx * ny * nk, self.surcout
        ferme = set()
        trouve = None
        pousser, tirer, vu = heapq.heappush, heapq.heappop, g.get
        while tas:
            _, c, s = tirer(tas)
            if s in ferme:
                continue
            ferme.add(s)
            if s in cases_but:
                trouve = s
                break
            if len(ferme) > max_noeuds:
                break
            k, case = divmod(s, nxy)
            hk = h_rot[k]
            for ds, co in droits:
                s2 = s + ds
                if plat[s2]:
                    c2 = c + co
                    if c2 < vu(s2, 1e18):
                        g[s2], parent[s2] = c2, s
                        pousser(tas, (c2 + surcout * (h_dist[case + ds] + hk), c2, s2))
            for ds, dj, di, co in biais:
                s2 = s + ds
                if plat[s2] and plat[s + dj] and plat[s + di]:
                    c2 = c + co
                    if c2 < vu(s2, 1e18):
                        g[s2], parent[s2] = c2, s
                        pousser(tas, (c2 + surcout * (h_dist[case + ds] + hk), c2, s2))
            for s2, k2 in ((s + nxy if k < nk - 1 else s + nxy - n3, k + 1 if k < nk - 1 else 0),
                           (s - nxy if k else s - nxy + n3, k - 1 if k else nk - 1)):
                if plat[s2]:
                    c2 = c + rot
                    if c2 < vu(s2, 1e18):
                        g[s2], parent[s2] = c2, s
                        pousser(tas, (c2 + surcout * (h_dist[case] + h_rot[k2]), c2, s2))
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
        lisse = self._lisser(brut, marge, exclure, marge_adversaire, tolerant)
        info["coins"] = (len(brut), len(lisse))
        return rendre(lisse, n)

    def fluide(self, ch, marge, exclure, marge_adversaire, tolerant):
        """Rend le chemin fluide : chaque rotation sur place est étalée, quand
        rien ne gêne, sur les lignes droites voisines (le robot tourne en
        roulant, cap proportionnel à l'avancement). Une ligne droite partagée
        par deux rotations est coupée en deux. Les 50 premiers et les 50
        derniers mm du chemin se font sans tourner : c'est là que le robot
        quitte ou rejoint une pile."""
        n, O = len(ch) - 1, 50.0
        if n < 2:
            return list(ch)
        L = [math.hypot(ch[i + 1][0] - ch[i][0], ch[i + 1][1] - ch[i][1]) for i in range(n)]
        R = [x < 1.0 for x in L]
        fen = [None] * n

        def sur(i, x, cap):
            return (ch[i][0] + (ch[i + 1][0] - ch[i][0]) * x / L[i], ch[i][1] + (ch[i + 1][1] - ch[i][1]) * x / L[i], cap)

        premier = R.index(False) if False in R else -1
        dernier = n - 1 - R[::-1].index(False) if False in R else -1

        def lo(i):          # partie de la ligne droite i où le robot a le droit de tourner : [lo, hi]
            return min(O, L[i]) if i == premier else 0.0

        def hi(i):
            return max(L[i] - O, lo(i)) if i == dernier else L[i]

        for k in range(n):
            if not R[k]:
                continue
            c0 = ch[k][2]
            de = ecart_cap(ch[k + 1][2], c0)
            d = abs(math.radians(de))
            if d < 1e-4:
                continue
            av, ap = k > 0 and not R[k - 1], k < n - 1 and not R[k + 1]
            Lb = (hi(k - 1) - lo(k - 1)) * (0.5 if k > 1 and R[k - 2] else 1.0) if av else 0.0
            La = (hi(k + 1) - lo(k + 1)) * (0.5 if k < n - 2 and R[k + 2] else 1.0) if ap else 0.0
            # Le bout de ligne entre la fenêtre et la rotation d'origine (0 ou 50 mm) se fait au nouveau cap, ou à l'ancien.
            gb = L[k - 1] - hi(k - 1) if av else 0.0
            ga = lo(k + 1) if ap else 0.0
            essais = []
            for f in (1.0, 0.5, 0.25):
                paires = ((0.0, La * f), (Lb * f, 0.0)) if gb > 0 or ga > 0 else ((Lb * f, La * f), (0.0, La * f), (Lb * f, 0.0))
                essais += [(b, a) for b, a in paires if a + b >= 100]
            essais.sort(key=lambda e: -(e[0] + e[1]))
            for b, a in essais:
                somme = a + b
                if somme > ETALE_MM_PAR_RAD * d:
                    b, a = b * ETALE_MM_PAR_RAD * d / somme, a * ETALE_MM_PAR_RAD * d / somme
                cm = c0 + de * b / (a + b)
                X = sur(k - 1, hi(k - 1) - b, c0) if b > 0 else None
                Xf = sur(k - 1, hi(k - 1), cm if a > 0 else c0 + de) if b > 0 else None
                Yd = sur(k + 1, lo(k + 1), cm if b > 0 else c0) if a > 0 else None
                Y = sur(k + 1, lo(k + 1) + a, c0 + de) if a > 0 else None
                # départ du chemin : tolérance du départ
                if b > 0 and not self._troncon(X, Xf, marge, exclure, marge_adversaire,
                                               tolerant if k - 1 == 0 and hi(k - 1) - b < 1e-6 else None):
                    continue
                if b > 0 and gb > 0 and not self._troncon(Xf, (ch[k][0], ch[k][1], Xf[2]), marge, exclure, marge_adversaire):
                    continue
                if a > 0 and ga > 0 and not self._troncon((ch[k][0], ch[k][1], Yd[2]), Yd, marge, exclure, marge_adversaire,
                                                          tolerant if k == 0 else None):
                    continue
                if a > 0 and not self._troncon(Yd, Y, marge, exclure, marge_adversaire,
                                               tolerant if k == 0 and ga == 0 else None):
                    continue
                fen[k] = {"b": b, "a": a, "X": X, "Xf": Xf, "Yd": Yd, "Y": Y}
                break
        out = [ch[0]]

        def pousser(p):
            q = out[-1]
            if math.hypot(p[0] - q[0], p[1] - q[1]) > 0.5 or abs(ecart_cap(p[2], q[2])) > 0.01:
                out.append(p)

        for i in range(n):
            if R[i]:
                if fen[i] is None:
                    pousser(ch[i + 1])
                continue
            fa = fen[i - 1] if i > 0 and R[i - 1] else None
            fb = fen[i + 1] if i < n - 1 and R[i + 1] else None
            if fa is not None and fa["a"] > 0:
                pousser(fa["Yd"])
                pousser(fa["Y"])
            if fb is not None and fb["b"] > 0:
                pousser(fb["X"])
                pousser(fb["Xf"])
                pousser((ch[i + 1][0], ch[i + 1][1], fb["Xf"][2]))
            else:
                pousser(ch[i + 1])
        return out

    def virages(self, ch, marge, marge_adversaire):
        """Écart permis à chaque sommet du chemin (mm) : le robot arrondit le
        virage et ne s'arrête pas. Large (60 ou 30 mm) si la corde du virage
        est libre avec la marge du chemin ; 15 ou 6 mm si elle l'est à 8 mm
        près ; sinon 2 mm (quasi-arrêt). Après `lire`."""
        n = len(ch) - 1
        e = [0.0] * (n + 1)
        for j in range(1, n):
            a, b, c = ch[j - 1], ch[j], ch[j + 1]
            La, Lb = math.hypot(b[0] - a[0], b[1] - a[1]), math.hypot(c[0] - b[0], c[1] - b[1])
            if La < 1 or Lb < 1:
                continue
            sh = math.sqrt(max(0.0, (1 - ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) / (La * Lb)) / 2))
            if sh < 1e-3:
                e[j] = 60.0
                continue
            e[j] = 2.0
            for x in (60.0, 30.0, 15.0, 6.0):
                d = 2 * x / sh
                if d > min(La, Lb) / 2:
                    continue
                if self._troncon(interpoler(a, b, 1 - d / La), interpoler(b, c, d / Lb), marge if x > 15 else 8.0, (),
                                 marge_adversaire):
                    e[j] = x
                    break
        return e

    def _lisser(self, chemin, marge, exclure, marge_adversaire, tolerant):
        """Enlève l'escalier « petite rotation, petit pas, petite rotation… »
        de la grille : du point i, on saute au point j le plus loin possible
        par « rotation puis translation » ou « translation puis rotation »
        (vérifiés exactement). Le robot s'arrête à chaque coin : moins de
        coins, c'est un trajet plus rapide."""
        sortie, i, n = [chemin[0]], 0, len(chemin)
        while i < n - 1:
            suivant, a = i + 1, chemin[i]
            tol = tolerant if i == 0 else None
            js = list(range(n - 1, i + 1, -1))
            for debut in range(0, len(js), 6):
                # Pour chaque point j (du plus loin au plus près) : « rotation puis translation », sinon l'inverse.
                essais = [(j, milieu) for j in js[debut:debut + 6]
                          for milieu in ((a[0], a[1], chemin[j][2]), (chemin[j][0], chemin[j][1], a[2]))]
                p0 = [a] * len(essais) + [m for _, m in essais]
                p1 = [m for _, m in essais] + [chemin[j] for j, _ in essais]
                # Près du départ du chemin, marges réduites : sur le 1er tronçon, et sur le 2e après une rotation sur place.
                avec = [True] * len(essais) + [m[:2] == a[:2] for _, m in essais]
                r = self._troncons(p0, p1, marge, exclure, marge_adversaire, tol, avec)
                bon = next((x for x in range(len(essais)) if r[x] and r[len(essais) + x]), None)
                if bon is not None:
                    j, milieu = essais[bon]
                    sortie += [m for m in (milieu, chemin[j]) if m != sortie[-1]]
                    suivant = j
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

    def _sans_espoir(self, chemins, marge, exclure, marge_adversaire, tolerant):
        """Pour chaque chemin (comme `_chaine_libre` les reçoit) : vrai si l'une
        des poses que `_chaine_libre` vérifierait, prises une sur cinq, est déjà
        prise. Ce chemin-là n'est pas libre : inutile de le vérifier en entier.
        Faux ne dit rien, il reste à vérifier. Toutes les poses de tous les
        chemins passent dans le même calcul."""
        p0, p1, avec, qui = [], [], [], []
        for i, ch in enumerate(chemins):
            debut_rotation = len(ch) > 1 and ch[1][:2] == ch[0][:2]
            for n, (a, b) in enumerate(zip(ch, ch[1:])):
                p0.append(a)
                p1.append(b)
                avec.append(n == 0 or (n == 1 and debut_rotation))
                qui.append(i)
        pris = ~self._troncons(p0, p1, marge, exclure, marge_adversaire, tolerant, avec, un_sur=5)
        return np.bincount(np.array(qui, np.int64)[pris], minlength=len(chemins)) > 0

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
        diag = _q10(self.res * math.sqrt(2))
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
        return abs(_rad(ecart_cap(b, a))) * self.poids_rot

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
