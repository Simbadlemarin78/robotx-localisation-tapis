"""
Outils d'évaluation partagés par les scripts : nom de fichier <-> vraie
pose, estimation de départ bruitée reproductible, statistiques.

Nom d'une vue : 0042_x1234.5_y0678.9_t-045.00.png (pose vraie en mm et °).
L'estimation de départ est tirée avec une graine dérivée du nom : deux
essais sur la même image voient le même bruit, donc on peut comparer des
réglages image par image.
"""

import math
import re
import zlib

import numpy as np

from . import parametres as P
from .reperes import ecart_angle_deg, normaliser_angle_deg

MOTIF = re.compile(r"x(?P<x>-?\d+(?:\.\d+)?)_y(?P<y>-?\d+(?:\.\d+)?)_t(?P<t>[-+]?\d+(?:\.\d+)?)")


def nom_vue(i, pose):
    x, y, t = pose
    return f"{i:04d}_x{x:06.1f}_y{y:06.1f}_t{t:+07.2f}.png"


def pose_depuis_nom(nom):
    m = MOTIF.search(nom)
    if not m:
        raise ValueError(f"Pas de pose dans le nom {nom}")
    return float(m["x"]), float(m["y"]), float(m["t"])


def pose_depart_bruitee(nom, pose_vraie, bruit_mm=P.BRUIT_DEPART_MM, bruit_deg=P.BRUIT_DEPART_DEG):
    """Bruit uniforme ±bruit_mm sur x et y, ±bruit_deg sur le cap."""
    rng = np.random.default_rng(zlib.crc32(nom.encode()))
    dx, dy = rng.uniform(-bruit_mm, bruit_mm, 2)
    dt = rng.uniform(-bruit_deg, bruit_deg)
    x, y, t = pose_vraie
    return x + dx, y + dy, float(normaliser_angle_deg(t + dt))


def erreurs(pose, pose_vraie):
    e_pos = math.hypot(pose[0] - pose_vraie[0], pose[1] - pose_vraie[1])
    e_cap = abs(float(ecart_angle_deg(pose[2], pose_vraie[2])))
    return e_pos, e_cap


def stats(valeurs):
    v = np.asarray(valeurs, dtype=float)
    if len(v) == 0:
        return None
    return {"moyenne": float(v.mean()), "mediane": float(np.median(v)),
            "p95": float(np.percentile(v, 95)), "min": float(v.min()), "max": float(v.max()),
            "n": int(len(v))}
