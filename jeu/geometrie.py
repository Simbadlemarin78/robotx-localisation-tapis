"""
Géométrie plane de la partie simulée : rectangles orientés (pierres, robot,
adversaire, zones) et test de chevauchement.

Le test de chevauchement de deux polygones convexes utilise le théorème des
axes séparateurs : deux polygones convexes ne se touchent pas si et
seulement s'il existe une direction (perpendiculaire à l'un de leurs côtés)
sur laquelle leurs ombres ne se recouvrent pas. Pour deux rectangles, il
suffit de regarder 4 directions.

Tout est en mm et degrés, dans le repère de la table (tapis/reperes.py) ;
une pose est (x, y, cap) avec le cap en degrés, 0 vers +x.
"""

import math

import numpy as np


def vers_table(pose, dx, dy):
    """Point (dx, dy) du repère du robot (X avant, Y gauche) -> repère table."""
    x, y, cap = pose
    c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
    return x + c * dx - s * dy, y + s * dx + c * dy


def vers_robot(pose, x, y):
    """Point (x, y) de la table -> repère du robot."""
    px, py, cap = pose
    c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
    dx, dy = x - px, y - py
    return c * dx + s * dy, -s * dx + c * dy


def composer(pose, rel):
    """Pose d'un objet posé à rel = (dx, dy, dcap) dans le repère du robot."""
    x, y = vers_table(pose, rel[0], rel[1])
    return x, y, pose[2] + rel[2]


def angle_0_360(a):
    return a % 360.0


class Rect:
    """Rectangle orienté : centre (cx, cy), côtés `long` (le long de son cap)
    et `larg`, cap en degrés."""

    __slots__ = ("cx", "cy", "long", "larg", "cap")

    def __init__(self, cx, cy, long, larg, cap=0.0):
        self.cx, self.cy = float(cx), float(cy)
        self.long, self.larg = float(long), float(larg)
        self.cap = float(cap)

    def __repr__(self):
        return f"Rect({self.cx:.0f}, {self.cy:.0f}, {self.long:.0f}x{self.larg:.0f}, {self.cap:.0f}°)"

    def coins(self):
        """4 coins (tableau 4 x 2), dans le sens trigonométrique."""
        c, s = math.cos(math.radians(self.cap)), math.sin(math.radians(self.cap))
        a, b = self.long / 2, self.larg / 2
        loc = ((a, b), (-a, b), (-a, -b), (a, -b))
        return np.array([(self.cx + c * u - s * v, self.cy + s * u + c * v) for u, v in loc])

    def rayon(self):
        """Demi-diagonale : le rectangle tient dans ce cercle autour du centre."""
        return math.hypot(self.long, self.larg) / 2

    def gonfle(self, marge):
        return Rect(self.cx, self.cy, self.long + 2 * marge, self.larg + 2 * marge, self.cap)

    def place(self, pose):
        """Ce rectangle, décrit dans le repère d'un robot, ramené sur la table."""
        x, y = vers_table(pose, self.cx, self.cy)
        return Rect(x, y, self.long, self.larg, pose[2] + self.cap)

    def contient(self, x, y, marge=0.0):
        u, v = vers_robot((self.cx, self.cy, self.cap), x, y)
        return abs(u) <= self.long / 2 + marge and abs(v) <= self.larg / 2 + marge

    def axes(self):
        c, s = math.cos(math.radians(self.cap)), math.sin(math.radians(self.cap))
        return ((c, s), (-s, c))

    def projection(self, ax, ay):
        """Intervalle couvert par le rectangle sur la direction unitaire (ax, ay)."""
        c, s = math.cos(math.radians(self.cap)), math.sin(math.radians(self.cap))
        centre = self.cx * ax + self.cy * ay
        demi = abs(c * ax + s * ay) * self.long / 2 + abs(-s * ax + c * ay) * self.larg / 2
        return centre - demi, centre + demi

    def cle(self):
        """Identifiant arrondi (pour fusionner les pierres d'une même pile)."""
        return (round(self.cx, 1), round(self.cy, 1), round(self.long), round(self.larg), round(self.cap % 180.0, 1))


def chevauchent(a, b, tolerance=0.5):
    """Vrai si les rectangles a et b se recouvrent de plus de `tolerance` mm
    (se toucher ou s'enfoncer de moins d'un demi-millimètre ne compte pas)."""
    d = math.hypot(a.cx - b.cx, a.cy - b.cy)
    if d >= a.rayon() + b.rayon() - tolerance:
        return False
    for ax, ay in a.axes() + b.axes():
        a0, a1 = a.projection(ax, ay)
        b0, b1 = b.projection(ax, ay)
        if min(a1, b1) - max(a0, b0) <= tolerance:
            return False
    return True


def distance_rects(a, b):
    """Distance approchée entre deux rectangles (0 s'ils se recouvrent) :
    le plus grand écart entre leurs ombres sur les 4 axes séparateurs (exact
    quand l'écart est le long d'un côté, un peu sous-estimé près d'un coin)."""
    ecart = 0.0
    for ax, ay in a.axes() + b.axes():
        a0, a1 = a.projection(ax, ay)
        b0, b1 = b.projection(ax, ay)
        ecart = max(ecart, max(a0, b0) - min(a1, b1))
    return max(0.0, ecart)


def distance_vraie(a, b):
    """Vraie distance entre deux rectangles (coin à côté compris ; 0 s'ils se recouvrent)."""
    if chevauchent(a, b, 0.0):
        return 0.0
    A, B = [tuple(c) for c in a.coins()], [tuple(c) for c in b.coins()]
    d = math.inf
    for P, Q in ((A, B), (B, A)):
        for x, y in P:
            for i in range(4):
                (x0, y0), (x1, y1) = Q[i], Q[(i + 1) % 4]
                dx, dy = x1 - x0, y1 - y0
                n = dx * dx + dy * dy
                k = 0.0 if n < 1e-9 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / n))
                d = min(d, math.hypot(x - (x0 + k * dx), y - (y0 + k * dy)))
    return d


def dans_rectangle_axes(r, xmin, ymin, xmax, ymax, marge=0.0):
    """Vrai si le rectangle r est entièrement dans la boîte [xmin, xmax] x [ymin, ymax]."""
    c = r.coins()
    return (c[:, 0].min() >= xmin + marge - 1e-6 and c[:, 0].max() <= xmax - marge + 1e-6
            and c[:, 1].min() >= ymin + marge - 1e-6 and c[:, 1].max() <= ymax - marge + 1e-6)
