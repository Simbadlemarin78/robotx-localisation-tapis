"""
Outils de calibration « en roulant » (scripts/enregistrer_calibration.py et
scripts/calibrer_en_roulant.py).

Le tapis sert de mire : chaque point reconnu par la localisation donne un
couple (pixel de la caméra, point de la table à z = 0). Avec une centaine de
couples, la position 3D complète de la caméra au-dessus de la table se
calcule pour chaque image (cv2.solvePnP), sans rien supposer du montage :
hauteur, inclinaison, roulis, et direction regardée sur la table.

Ce que le tapis seul ne dit pas, c'est OÙ la caméra est sur le robot. Pour
ça, on fait rouler le robot :
  - en ligne droite : la caméra se déplace dans la direction de l'avant du
    robot ; l'angle entre cette direction et la direction regardée par la
    caméra est le lacet de la caméra sur le robot ;
  - en tournant sur place : la caméra décrit un cercle autour du centre de
    rotation du robot ; le centre du cercle est le centre du robot, et la
    position de la caméra par rapport à ce centre donne x_mm et y_mm.

Angles de la caméra (mêmes formules que scripts/mesurer_tags.py) :
  inclinaison = angle de l'axe optique sous l'horizontale ;
  roulis = rotation autour de l'axe optique ;
  direction = cap (sur la table) de l'axe optique projeté au sol.
"""

import math

import cv2
import numpy as np

from .camera import sol_vers_pixel


def correspondances(camera, montage, resultat):
    """Résultat de localisation réussi -> (points table N×3 à z = 0, pixels
    caméra N×2). Le pixel caméra d'un point reconnu dans l'image redressée
    s'obtient en refaisant le chemin du redressement à l'envers ; il ne
    dépend presque pas des erreurs du montage supposé."""
    X, Y = resultat.points_robot[:, 0], resultat.points_robot[:, 1]
    u, v, devant = sol_vers_pixel(camera, montage, X, Y)
    obj = np.column_stack([resultat.points_table, np.zeros(len(X))]).astype(np.float64)
    img = np.column_stack([u, v]).astype(np.float64)
    return obj[devant], img[devant]


def pose_camera(obj, img, K, D):
    """Position de la caméra au-dessus de la table d'après les couples
    (point table, pixel). Renvoie un dict : x, y, hauteur (mm), direction,
    inclinaison, roulis (°), residu_px ; None si le calcul échoue."""
    if len(obj) < 12:
        return None
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rvec, tvec)
    R, _ = cv2.Rodrigues(rvec)
    C = -R.T @ tvec.ravel()                       # centre optique, repère table
    axe = R.T @ np.array([0.0, 0.0, 1.0])          # axe optique, repère table
    x_cam = R.T @ np.array([1.0, 0.0, 0.0])
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    residu = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    return {"x": float(C[0]), "y": float(C[1]), "hauteur": float(C[2]),
            "direction": math.degrees(math.atan2(axe[1], axe[0])),
            "inclinaison": math.degrees(math.asin(-axe[2])),
            # Le roulis tourne autour de l'axe optique, qui est incliné : l'axe x
            # de la caméra ne descend que de sin(roulis)·cos(inclinaison).
            "roulis": math.degrees(math.asin(-x_cam[2] / math.sqrt(1.0 - axe[2] ** 2))),
            "residu_px": residu}


def cercle(points):
    """Cercle passant au mieux par des points (N×2), méthode algébrique de
    Kåsa : (centre_x, centre_y, rayon)."""
    x, y = points[:, 0], points[:, 1]
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x ** 2 + y ** 2
    (a, c, d), *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = a / 2, c / 2
    return float(cx), float(cy), float(math.sqrt(d + cx ** 2 + cy ** 2))


def moyenne_angles_deg(angles):
    a = np.radians(np.asarray(angles, dtype=float))
    return float(math.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean())))


def deroule_deg(angles):
    """Angles successifs sans sauts de 360° (rotation sur place)."""
    return np.degrees(np.unwrap(np.radians(np.asarray(angles, dtype=float))))
