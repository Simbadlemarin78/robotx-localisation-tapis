"""
Plan de la table Eurobot 2027 « Camelot » utile à la partie simulée.

Source : règlement Eurobot 2027 v1.0, annexe G.1 (plan de la table,
Contexte claude code/contexte/reglement/images/r2027_plan_table.png) et
résumé chiffré de CLAUDE.md §3. Repère table : origine en bas à gauche côté
JAUNE, x de 0 à 3000, y de 0 à 2000 (tapis/reperes.py).

- 30 pierres (320 x 110 x 110 mm) en 10 carrières de 3 pierres couchées
  empilées : 4 le long de chaque grand bord (y 0–110 et y 1890–2000, centrées
  en x = 750, 1250, 1750, 2250, couchées le long de x) et 2 au centre
  ((1500, 500) et (1500, 1500), couchées le long de y).
- Château jaune (côté x = 0) ; le château bleu est son symétrique (x -> 3000 - x).
  Zones de mur 200 x 400, zones de tour rondes Ø 200, salle du trône 500 x 500.
  Noms des zones repris de la vidéo « Camelot, came et canon » (plan du
  château vu depuis le centre de la table) : B1/B2 murs du fond, T1/T2 tours
  du fond, D1/D2 murs en diagonale, T3/T4 tours avant, P zone de la porte.
"""

from .geometrie import Rect

TABLE_X, TABLE_Y = 3000.0, 2000.0
PIERRE_LONG, PIERRE_LARG = 320.0, 110.0      # mm (hauteur 110 aussi)
PIERRES_PAR_CARRIERE = 3

# Carrières : nom -> (x, y, cap du grand côté)
CARRIERES = {
    "bord_bas_750": (750.0, 55.0, 0.0),
    "bord_bas_1250": (1250.0, 55.0, 0.0),
    "bord_bas_1750": (1750.0, 55.0, 0.0),
    "bord_bas_2250": (2250.0, 55.0, 0.0),
    "bord_haut_750": (750.0, 1945.0, 0.0),
    "bord_haut_1250": (1250.0, 1945.0, 0.0),
    "bord_haut_1750": (1750.0, 1945.0, 0.0),
    "bord_haut_2250": (2250.0, 1945.0, 0.0),
    "centre_bas": (1500.0, 500.0, 90.0),
    "centre_haut": (1500.0, 1500.0, 90.0),
}

# Château JAUNE (x = 0). Murs : (x, y, cap du grand côté de 400 mm).
MURS_JAUNE = {
    "B1": (250.0, 400.0, 0.0),
    "B2": (250.0, 1600.0, 0.0),
    "D1": (679.0, 571.0, 45.0),
    "D2": (679.0, 1429.0, 135.0),
    "P": (850.0, 1000.0, 90.0),
}
TOURS_JAUNE = {
    "T1": (500.0, 400.0),
    "T2": (500.0, 1600.0),
    "T3": (850.0, 750.0),
    "T4": (850.0, 1250.0),
}
TOUR_DIAMETRE = 200.0
# Où poser la pierre d'une tour : décalée de quelques cm du centre de la zone
# (Ø 200), pour laisser 2 cm entre la tour et le mur en diagonale voisin (au
# centre il n'en reste que 1). T4 se pose à 45° : son décalage ouvre aussi le
# passage de la porte (40 cm entre les pierres de T3 et T4, pour 34 de robot).
DECALAGE_TOURS_JAUNE = {
    "T1": (-15.0, -30.0),
    "T2": (-15.0, 0.0),
    "T3": (40.0, -10.0),
    "T4": (30.0, 30.0),
}
MUR_LONG, MUR_LARG = 400.0, 200.0
SALLE_DU_TRONE_JAUNE = (0.0, 750.0, 500.0, 1250.0)       # xmin, ymin, xmax, ymax
COULEURS = ("jaune", "bleu")


def miroir_x(x):
    return TABLE_X - x


def miroir_cap(cap):
    return (180.0 - cap) % 360.0


def murs(couleur):
    """Zones de mur du château de cette couleur : nom -> Rect (400 x 200)."""
    if couleur == "jaune":
        return {n: Rect(x, y, MUR_LONG, MUR_LARG, c) for n, (x, y, c) in MURS_JAUNE.items()}
    return {n: Rect(miroir_x(x), y, MUR_LONG, MUR_LARG, miroir_cap(c)) for n, (x, y, c) in MURS_JAUNE.items()}


def tours(couleur):
    """Zones de tour : nom -> (x, y) du centre (cercle Ø 200)."""
    if couleur == "jaune":
        return dict(TOURS_JAUNE)
    return {n: (miroir_x(x), y) for n, (x, y) in TOURS_JAUNE.items()}


def poses_tours(couleur):
    """Où poser la pierre de chaque tour : nom -> (x, y)."""
    sortie = {}
    for n, (x, y) in TOURS_JAUNE.items():
        dx, dy = DECALAGE_TOURS_JAUNE[n]
        sortie[n] = (x + dx, y + dy) if couleur == "jaune" else (miroir_x(x + dx), y + dy)
    return sortie


def salle_du_trone(couleur):
    """(xmin, ymin, xmax, ymax) de la salle du trône (aire de départ et d'arrivée)."""
    x0, y0, x1, y1 = SALLE_DU_TRONE_JAUNE
    if couleur == "jaune":
        return x0, y0, x1, y1
    return miroir_x(x1), y0, miroir_x(x0), y1


def depart(couleur):
    """Pose de départ : au centre de la salle du trône, face au centre de la table."""
    x0, y0, x1, y1 = salle_du_trone(couleur)
    return ((x0 + x1) / 2, (y0 + y1) / 2, 0.0 if couleur == "jaune" else 180.0)


def adverse(couleur):
    return "bleu" if couleur == "jaune" else "jaune"


def nom_miroir(nom, couleur):
    """Nom d'une carrière vue par l'équipe `couleur` : la stratégie est écrite
    pour le jaune ; pour le bleu, « bord_bas_750 » devient la carrière à
    x = 3000 - 750 = 2250 (« bord_bas_2250 »)."""
    if couleur == "jaune" or not nom.startswith("bord_"):
        return nom
    cote, x = nom.rsplit("_", 1)
    return f"{cote}_{int(TABLE_X - float(x))}"
