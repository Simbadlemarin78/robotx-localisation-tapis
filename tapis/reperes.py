"""
Conventions de repère. À LIRE AVANT DE TOUCHER AU CODE.

Ludovic a perdu du temps sur un biais de 41 mm et un décalage de cap de 90°
dus aux conventions. Ici, chaque convention est écrite une fois, et
tests/test_reperes.py la vérifie sur des poses connues.

1. Repère TABLE (celui du règlement, lu sur la grille officielle cachée
   dans table.svg, calque « grille ») :
   - origine au coin bas-gauche du tapis tel qu'il est dessiné dans le
     fichier officiel (côté jaune à gauche) ;
   - x vers la droite, de 0 à 3000 mm ; y vers le haut, de 0 à 2000 mm ;
   - cap θ : 0° vers +x, 90° vers +y, positif dans le sens trigonométrique
     (vu de dessus), ramené dans ]-180°, 180°].

2. Repère ROBOT (lié au robot, au niveau du sol) :
   - origine au centre du robot (centre de rotation de la base) ;
   - X vers l'avant du robot, Y vers la gauche, Z vers le haut ;
   - un point (X, Y) du robot est en table à
       x = x_robot + cos θ · X − sin θ · Y
       y = y_robot + sin θ · X + cos θ · Y

3. Images (carte ET image redressée), convention OpenCV :
   - colonne u vers la droite, ligne v vers le bas, coordonnées continues ;
   - le CENTRE d'un pixel est à coordonnée entière ; le pixel u couvre
     [u − 0,5 ; u + 0,5[.
   - Carte : le pixel (u, v) couvre en table
       x ∈ [u·s ; (u+1)·s[   et   y ∈ ]2000 − (v+1)·s ; 2000 − v·s]
     donc son centre est en x = (u + 0,5)·s, y = 2000 − (v + 0,5)·s.
     (La ligne 0 de l'image est le haut du tapis, y = 2000.)
   - Image redressée : même principe dans le repère robot, avec u qui suit
     +X et v qui suit −Y. Les deux images ont donc la même orientation
     (axe vertical inversé dans les deux) : passer de l'une à l'autre est
     une rotation + translation, sans symétrie.

   Conséquence pour le cap : une rotation de +θ en table apparaît comme une
   rotation de −θ dans les coordonnées image (v vers le bas). La matrice
   M (redressée -> carte) vaut [[cos θ, sin θ], [−sin θ, cos θ]] · échelle,
   d'où θ = atan2(−M[1,0], M[0,0]). Vérifié par le test.

   L'oubli du demi-pixel donne un biais de s/2 = 2 mm à 4 mm/px : les
   fonctions ci-dessous sont les seules à faire ces conversions.
"""

import math
import numpy as np

from . import parametres as P


def normaliser_angle_deg(a):
    """Ramène un angle en degrés dans ]-180, 180]."""
    r = 180.0 - (180.0 - np.asarray(a, dtype=float)) % 360.0
    return float(r) if np.ndim(r) == 0 else r


def ecart_angle_deg(a, b):
    """a − b ramené dans ]-180, 180]."""
    return normaliser_angle_deg(np.asarray(a, dtype=float) - np.asarray(b, dtype=float))


# ---------------------------------------------------------------- carte
def table_vers_pixel_carte(x, y, s, hauteur_mm=P.TABLE_Y_MM):
    """Point table (mm) -> coordonnées continues (u, v) dans une carte à s mm/px."""
    u = np.asarray(x, dtype=float) / s - 0.5
    v = (hauteur_mm - np.asarray(y, dtype=float)) / s - 0.5
    return u, v


def pixel_carte_vers_table(u, v, s, hauteur_mm=P.TABLE_Y_MM):
    """Coordonnées (u, v) dans une carte à s mm/px -> point table (mm)."""
    x = (np.asarray(u, dtype=float) + 0.5) * s
    y = hauteur_mm - (np.asarray(v, dtype=float) + 0.5) * s
    return x, y


# ------------------------------------------------------- image redressée
class GrilleRedressee:
    """Grille de l'image redressée, en repère robot.

    bord_x_mm : X du bord gauche de la colonne 0 ;
    bord_y_mm : Y du bord haut de la ligne 0 (la plus à gauche du robot) ;
    s : mm/px ; largeur, hauteur : taille en pixels.
    """

    def __init__(self, bord_x_mm, bord_y_mm, s, largeur, hauteur):
        self.bord_x_mm = float(bord_x_mm)
        self.bord_y_mm = float(bord_y_mm)
        self.s = float(s)
        self.largeur = int(largeur)
        self.hauteur = int(hauteur)

    def robot_vers_pixel(self, X, Y):
        u = (np.asarray(X, dtype=float) - self.bord_x_mm) / self.s - 0.5
        v = (self.bord_y_mm - np.asarray(Y, dtype=float)) / self.s - 0.5
        return u, v

    def pixel_vers_robot(self, u, v):
        X = self.bord_x_mm + (np.asarray(u, dtype=float) + 0.5) * self.s
        Y = self.bord_y_mm - (np.asarray(v, dtype=float) + 0.5) * self.s
        return X, Y

    def reduite(self, facteur):
        """Grille obtenue en réduisant l'image d'un facteur entier par
        moyenne de zone : les bords ne bougent pas, seule s change."""
        return GrilleRedressee(self.bord_x_mm, self.bord_y_mm, self.s * facteur,
                               self.largeur // facteur, self.hauteur // facteur)


# --------------------------------------------------------- robot <-> table
def robot_vers_table(X, Y, pose):
    """pose = (x_mm, y_mm, cap_deg). Point(s) du repère robot -> table."""
    x0, y0, t = pose
    c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
    X = np.asarray(X, dtype=float)
    Y = np.asarray(Y, dtype=float)
    return x0 + c * X - s * Y, y0 + s * X + c * Y


def table_vers_robot(x, y, pose):
    x0, y0, t = pose
    c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
    dx = np.asarray(x, dtype=float) - x0
    dy = np.asarray(y, dtype=float) - y0
    return c * dx + s * dy, -s * dx + c * dy


def pose_depuis_transformation(M, grille, s_carte):
    """Matrice 2x3 M (pixels redressés -> pixels carte) -> pose robot.

    Position : image par M du point redressé situé au centre du robot
    (X = Y = 0, qui peut tomber hors de l'image : ce n'est qu'une
    coordonnée). Cap : direction de +X après M, voir l'en-tête.
    """
    u0, v0 = grille.robot_vers_pixel(0.0, 0.0)
    um = M[0, 0] * u0 + M[0, 1] * v0 + M[0, 2]
    vm = M[1, 0] * u0 + M[1, 1] * v0 + M[1, 2]
    x, y = pixel_carte_vers_table(um, vm, s_carte)
    cap = math.degrees(math.atan2(-M[1, 0], M[0, 0]))
    return float(x), float(y), float(normaliser_angle_deg(cap))
