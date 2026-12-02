"""
Le monde de la partie simulée : 30 pierres virtuelles, notre robot (sa
« hitbox » et les emplacements où il tient des piles), le robot adverse
virtuel, et le score.

Règles de collision (demandées par Jean) :
- une pierre est un obstacle infranchissable pour le robot ;
- une pierre portée fait partie du robot : sa hitbox s'ajoute à celle du
  robot, et elle ne doit traverser aucune autre pierre ;
- le robot adverse est infranchissable lui aussi.

Notre robot (config/jeu.json, valeurs par défaut ci-dessous) : le robot v2
« en H » de contexte/docs/robot-v2-2027.md. Robot nu 340 x 230 mm (230 dans
le sens de la marche : plaque haute jusqu'à y = 110 mm devant, la pile de
la came de 130 à 240 mm). Vérifié dans Fusion (Plateforme/Robot V2 2027
Technique.f3d, boîtes englobantes des corps) : corps de x -170 à 170 et de
y -115 à 115 mm, piles comprises 560 x 660 mm. Piles tenues (320 x 110) :
  - avant (la came) : une pile couchée en travers, devant, de X = 130 à 240 ;
  - 4 piles de côté (« côtés murs »), le long du robot, tenues par leur bout
    intérieur : de X = ±10 à ±330, de Y = ±170 à ±280 (encombrement chargé
    660 x 560, 10 mm de jeu avec la pile de la came) ;
  - arrière (le linteau) : une seule pierre, en travers, derrière.
"""

import copy
import json
import math
import os

from . import table2027 as T
from .geometrie import Rect, chevauchent, composer, dans_rectangle_axes, vers_robot

CHEMIN_CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "jeu.json")

CONFIG_DEFAUT = {
    "robot": {"long_mm": 230.0, "larg_mm": 340.0},
    # Emplacements des piles, dans le repère du robot (X avant, Y gauche) :
    # centre de la pile, cap de son grand côté, nombre de pierres, et
    # direction (repère robot) dans laquelle le robot s'écarte de la pile
    # pour la lâcher ou avant de la prendre.
    "emplacements": {
        "avant": {"x": 185.0, "y": 0.0, "cap": 90.0, "pierres": 3, "degagement": [-1.0, 0.0],
                  "nom": "came (avant)"},
        "gauche_avant": {"x": 170.0, "y": 225.0, "cap": 0.0, "pierres": 3, "degagement": [0.0, -1.0],
                         "nom": "côté gauche, avant"},
        "gauche_arriere": {"x": -170.0, "y": 225.0, "cap": 0.0, "pierres": 3, "degagement": [0.0, -1.0],
                           "nom": "côté gauche, arrière"},
        "droite_avant": {"x": 170.0, "y": -225.0, "cap": 0.0, "pierres": 3, "degagement": [0.0, 1.0],
                         "nom": "côté droit, avant"},
        "droite_arriere": {"x": -170.0, "y": -225.0, "cap": 0.0, "pierres": 3, "degagement": [0.0, 1.0],
                           "nom": "côté droit, arrière"},
        "arriere": {"x": -185.0, "y": 0.0, "cap": 90.0, "pierres": 1, "degagement": [1.0, 0.0],
                    "nom": "linteau (arrière)"},
    },
    # Robot adverse virtuel : règlement, périmètre <= 1200 mm au départ.
    "adversaire": {"long_mm": 300.0, "larg_mm": 300.0},
    "marges_mm": {
        "planification": 30.0,        # écart gardé avec les pierres sur les chemins
        "adversaire": 40.0,           # 4 cm (Jean, 02/12/2026) : écart gardé avec l'adversaire sur les chemins
        "arret_adversaire": 30.0,     # 3 cm (Jean, 02/12/2026) : plus près que ça de l'adversaire : arrêt immédiat
        "approche": 100.0,            # dernier trajet droit avant de prendre ou poser une pile de côté
        "approche_face": 200.0,       # le même, pour la came et le linteau (la pile est devant ou derrière)
    },
}


def charger_config(chemin=CHEMIN_CONFIG):
    """config/jeu.json par-dessus les valeurs par défaut (clés absentes = défaut)."""
    cfg = copy.deepcopy(CONFIG_DEFAUT)
    if chemin and os.path.exists(chemin):
        with open(chemin, encoding="utf-8") as f:
            lu = json.load(f)
        for cle, val in lu.items():
            if isinstance(val, dict) and isinstance(cfg.get(cle), dict):
                if cle == "emplacements":
                    for nom, e in val.items():
                        cfg[cle].setdefault(nom, {}).update(e)
                else:
                    cfg[cle].update(val)
            elif not cle.startswith("_"):
                cfg[cle] = val
    return cfg


class Pierre:
    """Une pierre virtuelle. Couchée : 320 x 110 au sol ; debout : 110 x 110."""

    def __init__(self, ident, x, y, cap, niveau=0, carriere=None):
        self.id = ident
        self.x, self.y, self.cap = float(x), float(y), float(cap)
        self.niveau = niveau           # 0 = en bas de la pile
        self.debout = False
        self.etat = "carriere"         # carriere | portee | posee (| ailleurs : ignorée, dans un monde hypothétique)
        self.carriere = carriere
        self.emplacement = None        # quand elle est portée
        self.rel = None                # (dx, dy, dcap) dans le repère du robot, quand portée

    def rect(self):
        return Rect(self.x, self.y, T.PIERRE_LARG if self.debout else T.PIERRE_LONG, T.PIERRE_LARG, self.cap)

    def rect_robot(self):
        """Empreinte dans le repère du robot (pierre portée)."""
        dx, dy, dcap = self.rel
        return Rect(dx, dy, T.PIERRE_LARG if self.debout else T.PIERRE_LONG, T.PIERRE_LARG, dcap)


class Monde:
    def __init__(self, config=None, couleur="jaune"):
        self.config = config or charger_config()
        r = self.config["robot"]
        self.corps = Rect(0.0, 0.0, r["long_mm"], r["larg_mm"], 0.0)
        self.emplacements = self.config["emplacements"]
        self.marges = self.config["marges_mm"]
        self.couleur = couleur
        self.adversaire = None         # Rect sur la table, ou None (pas d'adversaire)
        self.adversaire_prevu = None   # où il sera dans 0,5 s s'il roule (Rect), ou None
        self.reinitialiser()

    # ------------------------------------------------------------ état
    def reinitialiser(self, couleur=None):
        """30 pierres dans leurs carrières, rien de porté."""
        if couleur:
            self.couleur = couleur
        self._sig = self._parts = None
        self.pierres = []
        for nom, (x, y, cap) in T.CARRIERES.items():
            for n in range(T.PIERRES_PAR_CARRIERE):
                self.pierres.append(Pierre(len(self.pierres), x, y, cap, niveau=n, carriere=nom))

    def signature(self):
        """Tout ce dont dépendent les poses possibles (pierres au sol, piles
        portées), sauf l'endroit où est le robot."""
        if self._sig is not None:
            return self._sig
        morceaux = [self.couleur]
        for p in self.pierres:
            if p.etat == "portee":
                morceaux.append(f"p{p.emplacement}{int(p.debout)}{round(p.rel[1])}")
            elif p.etat == "ailleurs":
                morceaux.append("a")
            else:
                morceaux.append(f"{p.etat[0]}{round(p.x)},{round(p.y)},{round(p.cap)},{int(p.debout)}")
        self._sig = ";".join(morceaux)
        return self._sig

    def change(self):
        """À appeler après avoir modifié une pierre à la main (la signature et la
        hitbox sont gardées en mémoire)."""
        self._sig = self._parts = None

    def copie(self):
        """Copie indépendante des pierres (pour calculer un chemin pendant que
        le robot roule)."""
        m = Monde.__new__(Monde)
        m.config, m.corps, m.emplacements, m.marges = self.config, self.corps, self.emplacements, self.marges
        m.couleur, m.adversaire = self.couleur, self.adversaire
        m.adversaire_prevu = self.adversaire_prevu
        m.pierres = [copy.copy(p) for p in self.pierres]
        m._sig, m._parts = self._sig, self._parts
        return m

    def placer_adversaire(self, x, y, cap=0.0, present=True):
        a = self.config["adversaire"]
        self.adversaire = Rect(x, y, a["long_mm"], a["larg_mm"], cap) if present else None

    def pierre(self, ident):
        return self.pierres[ident]

    def carriere(self, nom):
        """Pierres encore dans cette carrière, de bas en haut."""
        return sorted((p for p in self.pierres if p.carriere == nom and p.etat == "carriere"),
                      key=lambda p: p.niveau)

    def portees(self, emplacement=None):
        return [p for p in self.pierres if p.etat == "portee" and (emplacement is None or p.emplacement == emplacement)]

    def emplacement_vide(self, nom):
        return not self.portees(nom)

    # ------------------------------------------------------- empreintes
    def empreinte_robot(self):
        """Hitbox du robot dans SON repère : le corps + les pierres portées
        (une pile = un seul rectangle)."""
        if self._parts is None:
            parts, vues = [self.corps], set()
            for p in self.portees():
                r = p.rect_robot()
                if r.cle() not in vues:
                    vues.add(r.cle())
                    parts.append(r)
            self._parts = parts
        return self._parts

    def empreinte(self, pose):
        """Hitbox du robot posé en `pose` sur la table : liste de rectangles."""
        return [r.place(pose) for r in self.empreinte_robot()]

    def obstacles(self, exclure=()):
        """Pierres au sol (carrières et posées), une entrée par pile :
        liste de (Rect, [identifiants]). `exclure` : identifiants ignorés."""
        groupes = {}
        for p in self.pierres:
            if p.etat in ("portee", "ailleurs") or p.id in exclure:
                continue
            cle = (p.x, p.y, p.cap, p.debout)          # les pierres d'une pile ont exactement la même pose
            g = groupes.get(cle)
            if g is None:
                groupes[cle] = (p.rect(), [p.id])
            else:
                g[1].append(p.id)
        return list(groupes.values())

    def collisions(self, pose, marge=0.0, exclure=(), marge_adversaire=None, bords=True):
        """Ce que la hitbox du robot en `pose` touche : liste de listes
        d'identifiants de pierres, « adversaire », « bord ». Vide = libre."""
        parts = self.empreinte(pose)
        touches = []
        for obs, ids in self.obstacles(exclure):
            o = obs.gonfle(marge) if marge else obs
            if any(chevauchent(p, o) for p in parts):
                touches.append(ids)
        if self.adversaire is not None and marge_adversaire is not None:
            a = self.adversaire.gonfle(marge_adversaire)
            if any(chevauchent(p, a) for p in parts):
                touches.append("adversaire")
        if bords and not all(dans_rectangle_axes(p, 0.0, 0.0, T.TABLE_X, T.TABLE_Y) for p in parts):
            touches.append("bord")
        return touches

    def corps_libre(self, p0, p1, marge, exclure=()):
        """Le corps du robot (sans ce qu'il porte), tout le long de la ligne
        droite p0 -> p1 (même cap), reste-t-il à plus de `marge` des pierres de
        la table ?"""
        obs = [r.gonfle(marge) for r, _ in self.obstacles(exclure)]
        n = max(1, int(math.ceil(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / 10.0)))
        for i in range(n + 1):
            k = i / n
            c = self.corps.place((p0[0] + k * (p1[0] - p0[0]), p0[1] + k * (p1[1] - p0[1]), p0[2]))
            if any(chevauchent(c, o) for o in obs):
                return False
        return True

    # ---------------------------------------------------- manipulations
    def poses_portees(self, pose):
        """Met à jour la position sur la table des pierres portées."""
        for p in self.portees():
            p.x, p.y, p.cap = composer(pose, p.rel)

    def prendre(self, emplacement, ids, pose):
        """Les pierres `ids` (une pile) passent dans l'emplacement du robot."""
        e = self.emplacements[emplacement]
        self._sig = self._parts = None
        for ident in ids:
            p = self.pierres[ident]
            p.etat, p.emplacement, p.carriere = "portee", emplacement, None
            p.rel = (e["x"], e["y"], e["cap"])
            p.debout = False
        self.poses_portees(pose)

    def poser(self, emplacement, pose, ids=None):
        """Lâche les pierres `ids` (par défaut toutes celles de l'emplacement)
        là où elles sont, le robot étant en `pose`. Renvoie les identifiants."""
        self.poses_portees(pose)
        self._sig = self._parts = None
        lachees = [p for p in self.portees(emplacement) if ids is None or p.id in ids]
        for p in lachees:
            p.etat, p.emplacement, p.rel = "posee", None, None
        return [p.id for p in lachees]

    def basculer(self, emplacement="avant"):
        """Quart de tour de la came : la pile couchée en travers devient 3
        pierres debout côte à côte (pierre du bas à droite, du haut à gauche).
        Seulement quand les deux piles avant des côtés sont vides (sinon la
        pile qui bascule les taperait : robot-v2-2027.md)."""
        e = self.emplacements[emplacement]
        self._sig = self._parts = None
        pile = sorted(self.portees(emplacement), key=lambda p: p.niveau)
        for k, p in enumerate(pile):
            p.debout = True
            p.rel = (e["x"], e["y"] + (k - 1) * T.PIERRE_LARG, 0.0)
            p.niveau = 0
        return [p.id for p in pile]

    def peut_basculer(self):
        return self.emplacement_vide("gauche_avant") and self.emplacement_vide("droite_avant")

    # ------------------------------------------------------------ score
    def score(self, pose_robot=None):
        """Points du règlement 2027 pour les pierres posées dans les zones de
        construction de notre château, et le retour dans la salle du trône
        (si `pose_robot` est donnée). Une pierre portée ne compte pas."""
        murs, tours = T.murs(self.couleur), T.tours(self.couleur)
        posees = [p for p in self.pierres if p.etat == "posee"]
        # Chaque pierre compte une fois : pour la zone où se trouve son centre ;
        # à défaut, pour la zone la plus proche parmi celles qu'elle touche
        # (les zones de mur et de tour se touchent).
        zones = {}
        for p in posees:
            r = p.rect()
            touchees = [(0 if z.contient(r.cx, r.cy) else 1, math.hypot(z.cx - r.cx, z.cy - r.cy), n)
                        for n, z in murs.items() if chevauchent(r, z, tolerance=0.0)]
            for n, (cx, cy) in tours.items():
                d = math.hypot(cx - r.cx, cy - r.cy)
                if _distance_point_rect(cx, cy, r) < T.TOUR_DIAMETRE / 2:
                    touchees.append((0 if d <= T.TOUR_DIAMETRE / 2 else 1, d, n))
            if touchees:
                zones.setdefault(min(touchees)[2], []).append(p)
        detail, points, porte, zones_de = {}, 0, None, {}
        for nom, dedans in zones.items():
            for p in dedans:
                zones_de[p.id] = nom
            couchees = len([p for p in dedans if not p.debout])
            debout = len(dedans) - couchees
            if nom in murs:
                bonus = 5 if couchees >= 3 else 0
                construction = "mur" if bonus else None
                # Porte : 2 pierres debout et 1 couchée dessus, dans une zone
                # de mur (+20). Une seule par château.
                if porte is None and debout >= 2 and couchees >= 1:
                    bonus += 20
                    porte, construction = nom, "porte"
            else:
                bonus = 5 if debout else 0
                construction = "tour" if bonus else None
            detail[nom] = {"pierres": len(dedans), "points": len(dedans) + bonus, "construction": construction}
            points += len(dedans) + bonus
        retour = 0
        if pose_robot is not None:
            x0, y0, x1, y1 = T.salle_du_trone(self.couleur)
            corps = self.corps.place(pose_robot)
            if dans_rectangle_axes(corps, x0, y0, x1, y1):
                retour = 10
            elif chevauchent(corps, Rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0), tolerance=0.0):
                retour = 5
        return {"total": points + retour, "construction": points, "retour": retour, "zones": detail,
                "occupees": sorted(zones), "porte": porte, "zones_de": zones_de,
                "pierres_posees": len(posees), "pierres_portees": len(self.portees())}

    # ------------------------------------------------------ pour la page
    def instantane(self):
        code = {"carriere": 0, "portee": 1, "posee": 2}
        return {"couleur": self.couleur,
                "pierres": [[round(p.x, 1), round(p.y, 1), round(p.cap, 1), 1 if p.debout else 0, code[p.etat],
                             p.niveau] for p in self.pierres],
                "adversaire": None if self.adversaire is None else
                {"x": self.adversaire.cx, "y": self.adversaire.cy, "cap": self.adversaire.cap,
                 "long": self.adversaire.long, "larg": self.adversaire.larg}}


def _distance_point_rect(x, y, r):
    u, v = vers_robot((r.cx, r.cy, r.cap), x, y)
    du = max(0.0, abs(u) - r.long / 2)
    dv = max(0.0, abs(v) - r.larg / 2)
    return math.hypot(du, dv)


def plan_table():
    """Zones fixes de la table, pour la page (dessinées une fois)."""
    sortie = {}
    for c in T.COULEURS:
        sortie[c] = {"murs": {n: [r.cx, r.cy, r.long, r.larg, r.cap] for n, r in T.murs(c).items()},
                     "tours": {n: [x, y, T.TOUR_DIAMETRE / 2] for n, (x, y) in T.tours(c).items()},
                     "salle_du_trone": T.salle_du_trone(c), "depart": T.depart(c)}
    sortie["carrieres"] = {n: list(v) for n, v in T.CARRIERES.items()}
    sortie["pierre"] = [T.PIERRE_LONG, T.PIERRE_LARG]
    return sortie
