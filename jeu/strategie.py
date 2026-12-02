"""
Le match joué par la partie simulée : le « voyage 1 » de la vidéo
« Camelot, came et canon » (Sponsor/vidéo/Video_artefact_2_Camelot_came_et_canon.mp4),
écrit pour l'équipe JAUNE ; pour le bleu, tout est retourné par symétrie
(x -> 3000 - x, gauche <-> droite).

  1. la came prend une carrière du centre (3 pierres d'un coup) ;
  2. côté droit : 2 piles de mur, prises par leur bout dans les carrières du bord ;
  3. côté gauche : 2 piles de plus (15 pierres à bord) ;
  4. entrée dans le château, murs du fond B1 et B2 avec les piles avant des côtés ;
  5. quart de tour de la came (seulement quand les côtés avant sont vides) ;
  6. tours du fond T1 et T2 (une pierre debout chacune) ;
  7. murs en diagonale D1 et D2 avec les piles arrière ;
  8. tour T3 avec la dernière pierre de la came ;
  9. retour dans la salle du trône.
Score attendu : 50 points de construction + 10 de retour.

Pour chaque action, le programme calcule les poses possibles du robot (le
même geste peut souvent se faire tourné de 180°, ou, pour une tour, sous
plusieurs angles), garde celles où rien ne se touche, et choisit celle au
plus court chemin.
"""

import math
from dataclasses import dataclass

from . import table2027 as T
from .geometrie import vers_table

COTE_PIERRE_CAME = {"droite": -1, "centre": 0, "gauche": 1}     # pierre debout dans la came (repère robot)


@dataclass
class Action:
    type: str                      # prendre | poser | basculer | aller | retour
    emplacement: str = None
    cible: str = None              # carrière (prendre) ou zone (poser)
    pierre: str = None             # pierre debout de la came : gauche | centre | droite
    titre: str = ""
    pose: tuple = None             # pour « aller » : liste de poses possibles
    reports: int = 0               # nombre de fois où elle a été remise à plus tard


VOYAGE_1 = [
    Action("prendre", "avant", "centre_bas", titre="La came prend la carrière du centre"),
    Action("prendre", "droite_avant", "bord_bas_1250", titre="Côté droit : 1re pile de mur"),
    Action("prendre", "droite_arriere", "bord_bas_750", titre="Côté droit : 2e pile de mur"),
    Action("prendre", "gauche_avant", "bord_haut_1250", titre="Côté gauche : 3e pile de mur"),
    Action("prendre", "gauche_arriere", "bord_haut_750", titre="Côté gauche : 4e pile (15 pierres à bord)"),
    Action("poser", "gauche_avant", "B1", titre="Mur du fond B1"),
    Action("poser", "droite_avant", "B2", titre="Mur du fond B2"),
    Action("basculer", "avant", titre="Quart de tour de la came"),
    Action("poser", "avant", "T1", pierre="gauche", titre="Tour du fond T1"),
    Action("poser", "avant", "T2", pierre="droite", titre="Tour du fond T2"),
    Action("poser", "gauche_arriere", "D1", titre="Mur en diagonale D1"),
    Action("poser", "droite_arriere", "D2", titre="Mur en diagonale D2"),
    Action("poser", "avant", "T3", pierre="centre", titre="Tour T3 avec la dernière pierre de la came"),
    Action("retour", titre="Retour dans la salle du trône"),
]


def _echanger_cote(nom):
    if nom is None:
        return None
    if "gauche" in nom:
        return nom.replace("gauche", "droite")
    if "droite" in nom:
        return nom.replace("droite", "gauche")
    return nom


def strategie(couleur, actions=None):
    """Liste d'actions pour cette couleur (écrite pour le jaune)."""
    sortie = []
    for a in actions or VOYAGE_1:
        if couleur == "jaune":
            sortie.append(Action(**a.__dict__))
            continue
        b = Action(**a.__dict__)
        b.emplacement = _echanger_cote(a.emplacement)
        b.pierre = _echanger_cote(a.pierre)
        if a.type == "prendre":
            b.cible = T.nom_miroir(a.cible, couleur)
        sortie.append(b)
    return sortie


# ------------------------------------------------------------ poses
def poses_prendre(monde, emplacement, carriere):
    """Poses du robot pour prendre la carrière avec cet emplacement :
    (pose, identifiants des pierres prises)."""
    pierres = monde.carriere(carriere)
    e = monde.emplacements[emplacement]
    if not pierres:
        return []
    pierres = pierres[-e["pierres"]:]                     # le linteau ne prend que la pierre du haut
    cible = pierres[0]
    ids = [p.id for p in pierres]
    return [(_pose_pour(cible.x, cible.y, cible.cap - e["cap"] + demi_tour, e["x"], e["y"]), ids)
            for demi_tour in (0.0, 180.0)]


def poses_poser(monde, emplacement, zone, pierre=None, pas_tour_deg=45.0):
    """Poses du robot pour poser l'emplacement (ou une pierre debout de la
    came) sur la zone : (pose, identifiants posés)."""
    portees = monde.portees(emplacement)
    if not portees:
        return []
    murs, tours = T.murs(monde.couleur), T.tours(monde.couleur)
    if pierre is not None:
        p = _pierre_came(portees, pierre)
        if p is None:
            return []
        dx, dy, _ = p.rel
        ids = [p.id]
    else:
        e = monde.emplacements[emplacement]
        dx, dy = e["x"], e["y"]
        ids = [p.id for p in portees]
    if zone in murs:
        z = murs[zone]
        cap_pile = portees[0].rel[2]
        return [(_pose_pour(z.cx, z.cy, z.cap - cap_pile + demi_tour, dx, dy), ids) for demi_tour in (0.0, 180.0)]
    cx, cy = tours[zone]
    n = int(round(360.0 / pas_tour_deg))
    return [(_pose_pour(cx, cy, k * pas_tour_deg, dx, dy), ids) for k in range(n)]


def poses_retour(monde, pas_deg=45.0):
    """Robot au centre de la salle du trône, sous plusieurs caps."""
    x0, y0, x1, y1 = T.salle_du_trone(monde.couleur)
    return [(((x0 + x1) / 2, (y0 + y1) / 2, k * pas_deg), []) for k in range(int(round(360 / pas_deg)))]


COTES = ("gauche_avant", "droite_avant", "gauche_arriere", "droite_arriere")
NOM_EMPLACEMENT = {"avant": "came", "gauche_avant": "pile avant gauche", "droite_avant": "pile avant droite",
                   "gauche_arriere": "pile arrière gauche", "droite_arriere": "pile arrière droite"}


def lieux_bascule(couleur):
    """Endroits de la cour où tourner la came (une pile qui bascule ne doit
    pas sortir du château : robot-v2-2027.md)."""
    return [((x if couleur == "jaune" else T.TABLE_X - x), y, 180.0 if couleur == "jaune" else 0.0)
            for x, y in ((420.0, 1175.0), (420.0, 825.0), (420.0, 1000.0), (600.0, 1000.0))]


def dans_cour(monde, pose):
    """La pile de la came est-elle au-dessus de la cour du château ?"""
    e = monde.emplacements["avant"]
    x, y = vers_table(pose, e["x"], e["y"])
    u = x if monde.couleur == "jaune" else T.TABLE_X - x
    return u < 850.0 and 500.0 < y < 1500.0


def zones_libres(monde):
    """(zones de mur, zones de tour) où rien n'est encore posé."""
    occupees = set(monde.score(None)["occupees"])
    return ([z for z in T.murs(monde.couleur) if z not in occupees],
            [z for z in T.tours(monde.couleur) if z not in occupees])


def poses_action(monde, a):
    """Poses du robot pour faire cette action : liste de (pose, pierres concernées)."""
    if a.type == "prendre":
        return poses_prendre(monde, a.emplacement, a.cible)
    if a.type == "poser":
        return poses_poser(monde, a.emplacement, a.cible, a.pierre)
    if a.type == "basculer":
        return [(p, []) for p in lieux_bascule(monde.couleur)]
    if a.type == "aller":
        return [(tuple(p), []) for p in a.pose]
    return poses_retour(monde)


def couplage(lignes):
    """Plus grand nombre de choses qu'on peut placer, une seule par zone
    (lignes[i] = zones possibles pour la chose i)."""
    prises = {}

    def placer(i, vues):
        for z in lignes[i]:
            if z in vues:
                continue
            vues.add(z)
            if z not in prises or placer(prises[z], vues):
                prises[z] = i
                return True
        return False

    return sum(1 for i in range(len(lignes)) if placer(i, set()))


def _pierre_came(portees, cote):
    """Pierre debout de la came du côté demandé (repère robot : gauche = Y > 0)."""
    signe = COTE_PIERRE_CAME[cote]
    for p in portees:
        if p.debout and round(p.rel[1] / T.PIERRE_LARG) == signe:
            return p
    return None


def _pose_pour(cx, cy, cap, dx, dy):
    """Pose du robot (cap donné) pour que son point (dx, dy) soit en (cx, cy)."""
    cap = cap % 360.0
    x, y = vers_table((0.0, 0.0, cap), dx, dy)
    return (cx - x, cy - y, cap)


def pose_approche(monde, pose, emplacement, distance):
    """Pose d'où le robot arrive en ligne droite (et où il revient après) :
    décalée de `distance` dans la direction de dégagement de l'emplacement."""
    if emplacement is None:
        return pose
    ux, uy = monde.emplacements[emplacement]["degagement"]
    x, y = vers_table(pose, ux * distance, uy * distance)
    return (x, y, pose[2])


def distance_table(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])
