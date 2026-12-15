"""
Le match joué par la partie simulée : le château complet en deux voyages,
d'après la vidéo « Camelot, came et canon »
(Sponsor/vidéo/Video_artefact_2_Camelot_came_et_canon.mp4), écrit pour
l'équipe JAUNE ; pour le bleu, tout est retourné par symétrie
(x -> 3000 - x, gauche <-> droite).

Voyage 1 (15 pierres à bord) :
  1. côté droit : une pile de mur, prise par son bout dans une carrière du bord ;
  2. la came prend une carrière du centre (3 pierres d'un coup) ;
  3. côté droit : la 2e pile ; côté gauche : 2 piles de plus ;
  4. entrée dans le château, murs du fond B1 et B2 avec les piles avant des côtés ;
  5. quart de tour de la came (seulement quand les côtés avant sont vides),
     en roulant vers la tour T1 ;
  6. tour T1, mur en diagonale D1, tour T2, tour T3, mur en diagonale D2.
Voyage 2 (4 pierres) :
  7. la came prend la seconde carrière du centre, la face linteau prend la
     pierre du haut d'une carrière du bord ;
  8. quart de tour, tour T4 ;
  9. porte : les 2 pierres des bouts de la came posées debout dans la zone de
     la porte (les piliers), puis la pierre de la face linteau posée dessus ;
 10. retour dans la salle du trône.
Score attendu : 79 points de construction (19 pierres, 5 murs dont la porte,
4 tours, +20 pour la porte) + 10 de retour.

L'ordre a été choisi par simulation (plusieurs centaines d'ordres essayés,
château complet sans adversaire) : c'est celui qui pose la dernière pierre le
plus tôt (87,4 s au simulateur, le 02/12/2026).

Pour chaque action, le programme calcule les poses possibles du robot (le
même geste peut souvent se faire tourné de 180°, ou, pour une tour, sous
plusieurs angles), garde celles où rien ne se touche, et choisit celle au
plus court chemin.
"""

import math
from dataclasses import dataclass

from . import table2027 as T
from .geometrie import Rect, chevauchent, dans_rectangle_axes, vers_table

COTE_PIERRE_CAME = {"droite": -1, "centre": 0, "gauche": 1}     # pierre debout dans la came (repère robot)
SORTIE_LINTEAU_MM = 120.0      # la face linteau sort sa glissière de 12 cm pour poser la pierre sur les piliers


@dataclass
class Action:
    type: str                      # prendre | poser | basculer | aller | retour | attendre | degager | delester
    emplacement: str = None
    cible: str = None              # carrière (prendre) ou zone (poser)
    pierre: str = None             # pierre debout de la came : gauche | centre | droite ; ou piliers | linteau (porte)
    titre: str = ""
    pose: tuple = None             # pour « aller » : liste de poses possibles
    rapproche: bool = False        # « attendre » : le robot se place près d'une action que l'adversaire empêche

    def meme(self, autre):
        """La même action (au titre près)."""
        return (autre is not None and self.type == autre.type and self.emplacement == autre.emplacement
                and self.cible == autre.cible and self.pierre == autre.pierre)


VOYAGE = [
    Action("prendre", "droite_arriere", "bord_bas_750", titre="Côté droit : 1re pile de mur"),
    Action("prendre", "avant", "centre_bas", titre="La came prend la carrière du centre"),
    Action("prendre", "droite_avant", "bord_bas_1250", titre="Côté droit : 2e pile de mur"),
    Action("prendre", "gauche_avant", "bord_haut_1250", titre="Côté gauche : 3e pile de mur"),
    Action("prendre", "gauche_arriere", "bord_haut_750", titre="Côté gauche : 4e pile (15 pierres à bord)"),
    Action("poser", "gauche_avant", "B1", titre="Mur du fond B1"),
    Action("poser", "droite_avant", "B2", titre="Mur du fond B2"),
    Action("basculer", "avant", titre="Quart de tour de la came"),
    Action("poser", "avant", "T1", pierre="gauche", titre="Tour du fond T1"),
    Action("poser", "gauche_arriere", "D1", titre="Mur en diagonale D1"),
    Action("poser", "avant", "T2", pierre="droite", titre="Tour du fond T2"),
    Action("poser", "avant", "T3", pierre="centre", titre="Tour T3 avec la dernière pierre de la came"),
    Action("poser", "droite_arriere", "D2", titre="Mur en diagonale D2"),
    # Deuxième voyage : la porte (+20) et la quatrième tour.
    Action("prendre", "avant", "centre_haut", titre="La came prend la seconde carrière du centre"),
    Action("prendre", "arriere", "bord_haut_1750", titre="Face linteau : la pierre du haut de la carrière"),
    Action("basculer", "avant", titre="Quart de tour de la came"),
    Action("poser", "avant", "T4", pierre="centre", titre="Tour T4"),
    Action("poser", "avant", "P", pierre="piliers", titre="Piliers de la porte (les 2 pierres des bouts)"),
    Action("poser", "arriere", "P", pierre="linteau", titre="Linteau : la porte est finie"),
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


def strategie(couleur, actions=None, miroir_cotes=True):
    """Liste d'actions pour cette couleur (écrite pour le jaune).
    miroir_cotes : pour le bleu, les emplacements de gauche passent à droite
    (robot symétrique) ; False quand l'emplacement est un vrai mécanisme qui
    n'existe que d'un côté (la came du flanc gauche, jeu/ramassage.py)."""
    sortie = []
    for a in actions or VOYAGE:
        b = Action(**a.__dict__)
        if couleur != "jaune":
            if miroir_cotes:
                b.emplacement = _echanger_cote(a.emplacement)
            b.pierre = _echanger_cote(a.pierre)
            if a.type == "prendre":
                b.cible = T.nom_miroir(a.cible, couleur)
        sortie.append(b)
    return sortie


COTES = ("gauche_avant", "droite_avant", "gauche_arriere", "droite_arriere")
COTES_CAME = ("gauche", "centre", "droite")
NOM_EMPLACEMENT = {"arriere": "face linteau", "avant": "came", "gauche_avant": "pile avant gauche",
                   "droite_avant": "pile avant droite", "gauche_arriere": "pile arrière gauche",
                   "droite_arriere": "pile arrière droite"}


# ------------------------------------------------------------ quart de tour de la came
def lieux_bascule(couleur):
    """Endroits où tourner la came (une pile qui bascule ne doit pas sortir
    du château : robot-v2-2027.md). Le premier est devant la porte (voyage 2)."""
    return [((x if couleur == "jaune" else T.TABLE_X - x), y, 180.0 if couleur == "jaune" else 0.0)
            for x, y in ((1030.0, 1050.0), (420.0, 1175.0), (420.0, 825.0), (420.0, 1000.0), (600.0, 1000.0))]


def dans_cour(monde, pose):
    """La pile de la came est-elle au-dessus de la cour du château ?"""
    e = monde.emplacements["avant"]
    x, y = vers_table(pose, e["x"], e["y"])
    u = x if monde.couleur == "jaune" else T.TABLE_X - x
    return u < 850.0 and 500.0 < y < 1500.0


def balayage_libre(monde, pose):
    """Pendant le quart de tour, la pile balaie 233 mm de chaque côté : rien
    de posé ne doit s'y trouver."""
    r = Rect(monde.emplacements["avant"]["x"], 0.0, T.PIERRE_LARG, 466.0, 0.0).place(pose)
    return not any(chevauchent(r, o.gonfle(5.0)) for o, _ in monde.obstacles())


def bascule_possible(monde, pose):
    return dans_cour(monde, pose) and balayage_libre(monde, pose)


# ------------------------------------------------------------ zones
def zones_libres(monde):
    """(zones de mur, zones de tour) où rien n'est encore posé."""
    occupees = set(monde.score(None)["occupees"])
    return ([z for z in T.murs(monde.couleur) if z not in occupees],
            [z for z in T.tours(monde.couleur) if z not in occupees])


def piliers(monde, zone):
    """Pierres debout posées dans cette zone de mur (les piliers de la porte)."""
    de = monde.score(None)["zones_de"]
    return [p for p in monde.pierres if p.etat == "posee" and p.debout and de.get(p.id) == zone]


def porte_a_faire(monde, zone="P"):
    """La porte reste-t-elle à faire dans cette zone ? « piliers » (zone vide),
    « linteau » (2 piliers, rien dessus) ou None."""
    de = monde.score(None)["zones_de"]
    dedans = [p for p in monde.pierres if p.etat == "posee" and de.get(p.id) == zone]
    if not dedans:
        return "piliers"
    return "linteau" if len(dedans) == 2 and all(p.debout for p in dedans) else None


def centre_porte(monde, zone):
    """Centre de la porte : le milieu de sa zone, décalé (de 15 mm au plus, le
    long de la zone) vers le milieu exact du passage libre entre les pierres
    des tours T3 et T4 quand elles sont posées (une pierre posée en biais
    prend plus de place) : le robot passe entre les deux, 3 cm de chaque côté."""
    de = monde.score(None)["zones_de"]
    ux, uy = math.cos(math.radians(zone.cap)), math.sin(math.radians(zone.cap))
    bords = []
    for n in ("T3", "T4"):
        p = next((q for q in monde.pierres if q.etat == "posee" and de.get(q.id) == n), None)
        if p is None:
            return zone.cx, zone.cy
        c, s = abs(math.cos(math.radians(p.cap - zone.cap))), abs(math.sin(math.radians(p.cap - zone.cap)))
        x = (p.x - zone.cx) * ux + (p.y - zone.cy) * uy
        demi = T.PIERRE_LARG / 2 * (c + s) if p.debout else T.PIERRE_LONG / 2 * c + T.PIERRE_LARG / 2 * s
        bords.append(x - (demi if x > 0 else -demi if x < 0 else 0.0))      # le bord de cette pierre, du côté de la porte
    d = max(-15.0, min(15.0, (bords[0] + bords[1]) / 2))
    return zone.cx + d * ux, zone.cy + d * uy


# ------------------------------------------------------------ poses
def pierre_came(portees, cote):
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


def poses_prendre(monde, emplacement, carriere):
    """Poses du robot pour prendre la carrière avec cet emplacement :
    (pose, identifiants des pierres prises)."""
    pierres = monde.carriere(carriere)
    e = monde.emplacements[emplacement]
    if not pierres:
        return []
    pierres = pierres[-e["pierres"]:]                     # la face linteau ne prend que la pierre du haut
    cible = pierres[0]
    ids = [p.id for p in pierres]
    return [(_pose_pour(cible.x, cible.y, cible.cap - e["cap"] + demi_tour, e["x"], e["y"]), ids)
            for demi_tour in (0.0, 180.0)]


def poses_poser(monde, emplacement, zone, pierre=None, pas_tour_deg=45.0):
    """Poses du robot pour poser l'emplacement (ou une pierre debout de la
    came, ou les piliers, ou le linteau) sur la zone : (pose, identifiants posés)."""
    portees = monde.portees(emplacement)
    if not portees:
        return []
    murs = T.murs(monde.couleur)
    e = monde.emplacements[emplacement]
    if pierre == "piliers":                               # les 2 pierres des bouts, lâchées ensemble : 110 mm de vide entre elles
        g, d, z = pierre_came(portees, "gauche"), pierre_came(portees, "droite"), murs.get(zone)
        if g is None or d is None or z is None:
            return []
        px, py = centre_porte(monde, z)
        return [(_pose_pour(px, py, z.cap - 90.0 + k, e["x"], 0.0), [g.id, d.id]) for k in (0.0, 180.0)]
    if pierre == "linteau":                               # posé en travers des 2 piliers, là où ils sont vraiment
        pl = piliers(monde, zone)
        if len(pl) != 2 or portees[0].debout:
            return []
        cap = math.degrees(math.atan2(pl[1].y - pl[0].y, pl[1].x - pl[0].x))
        return [(_pose_pour((pl[0].x + pl[1].x) / 2, (pl[0].y + pl[1].y) / 2, cap - portees[0].rel[2] + k,
                            e["x"] - SORTIE_LINTEAU_MM, 0.0), [p.id for p in portees]) for k in (0.0, 180.0)]
    if pierre is not None:
        p = pierre_came(portees, pierre)
        if p is None:
            return []
        dx, dy, _ = p.rel
        ids = [p.id]
    else:
        dx, dy = e["x"], e["y"]
        ids = [p.id for p in portees]
    if zone in murs:
        z = murs[zone]
        cap_pile = portees[0].rel[2]
        return [(_pose_pour(z.cx, z.cy, z.cap - cap_pile + demi_tour, dx, dy), ids) for demi_tour in (0.0, 180.0)]
    cx, cy = T.poses_tours(monde.couleur)[zone]
    n = int(round(360.0 / pas_tour_deg))
    return [(_pose_pour(cx, cy, k * pas_tour_deg, dx, dy), ids) for k in range(n)]


PLACES_SALLE = (0.0, 50.0, -50.0, 105.0, -105.0)     # mm : écarts au centre de la salle du trône, le centre d'abord


def poses_retour(monde, pas_deg=45.0):
    """Robot dans la salle du trône, sous plusieurs caps : au centre d'abord,
    puis à des places décalées. Chargé, le robot ne tient pas toujours au
    centre (une pile dépasserait de la table, ou frôlerait l'adversaire garé
    devant la porte) ; ailleurs dans la salle, son corps reste à 30 mm au
    moins à l'intérieur et les 10 points sont les mêmes."""
    x0, y0, x1, y1 = T.salle_du_trone(monde.couleur)
    poses = []
    for dx in PLACES_SALLE:
        for dy in PLACES_SALLE:
            for k in range(int(round(360 / pas_deg))):
                q = ((x0 + x1) / 2 + dx, (y0 + y1) / 2 + dy, k * pas_deg)
                if (dx or dy) and not dans_rectangle_axes(monde.corps.place(q), x0 + 30.0, y0 + 30.0, x1 - 30.0, y1 - 30.0):
                    continue
                poses.append((q, []))
    return poses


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


def distance_table(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])
