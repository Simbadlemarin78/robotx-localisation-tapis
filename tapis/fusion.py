"""
Fusion de plusieurs caméras en une seule pose du robot.

Chaque caméra donne, pour ses inliers, des couples (point au sol dans le
repère du robot, même point sur la table). Une seule transformation rigide
(rotation + translation) envoie tous ces points d'un repère à l'autre : c'est
la pose du robot. On l'ajuste sur les points de TOUTES les caméras à la fois
(méthode de Kabsch, comme pour une caméra). Avec une caméra devant et une
derrière, les points sont répartis sur ~3 m au lieu de ~1 m : le cap est
mieux tenu.

Deux précautions :
1. Les caméras ne prennent pas leurs images au même instant (jusqu'à une
   période d'image d'écart, 33 ms à 30 i/s, soit 10 mm à 300 mm/s). On
   ramène les points de chaque caméra à l'instant de la plus récente image,
   avec le déplacement estimé entre les deux instants (pose_a du filtre de
   Kalman, tapis/kalman.py). Ce déplacement, sur 33 ms, est connu à mieux
   que 1 mm près. Les instants sont ceux de la prise de vue (tapis/flux.py).
2. Une caméra peut se tromper (fausse pose, symétrie du tapis). Si les poses
   des caméras, ramenées au même instant, diffèrent de plus de
   DESACCORD_MM ou DESACCORD_DEG, on ne mélange pas : on garde la caméra la
   plus proche de la pose prédite (ou celle qui a le plus d'inliers si le
   robot n'a pas encore de pose).

Conventions : poses (x mm, y mm, cap °) dans le repère table ; points du
robot (X vers l'avant, Y vers la gauche) en mm.
"""

import math

import numpy as np

from .localisation import ajustement_rigide
from .reperes import ecart_angle_deg, normaliser_angle_deg, robot_vers_table

# Désaccord toléré entre deux caméras. Une erreur de montage de 1° en
# inclinaison décale de ~20 mm un point vu à 50 cm (calcul, doc localisation) ;
# en simulation les deux caméras s'accordent à moins de 1 mm. Une fausse pose
# est en général à plus de 100 mm. À remesurer sur le vrai robot.
DESACCORD_MM = 50.0
DESACCORD_DEG = 3.0


def composer(a, b):
    """Pose b exprimée dans le repère de la pose a -> la même pose dans le repère de la table."""
    x, y = robot_vers_table(b[0], b[1], a)
    return float(x), float(y), float(normaliser_angle_deg(a[2] + b[2]))


def inverser(p):
    t = math.radians(p[2])
    c, s = math.cos(t), math.sin(t)
    return (-c * p[0] - s * p[1], s * p[0] - c * p[1], float(normaliser_angle_deg(-p[2])))


def appliquer(p, pts):
    """Points (N×2) du repère de la pose p -> repère parent."""
    x, y = robot_vers_table(pts[:, 0], pts[:, 1], p)
    return np.stack([x, y], axis=1)


def ecart_poses(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(float(ecart_angle_deg(a[2], b[2])))


def fusionner(mesures, pose_estimee_a=None):
    """mesures : liste de (nom_camera, t_image, Resultat réussi).
    pose_estimee_a : fonction t -> pose estimée du robot (None si le robot
    n'a pas encore de pose : on suppose alors qu'il n'a pas bougé entre les
    images, ce qui est vrai au démarrage).

    Renvoie (t_ref, pose à t_ref, info) avec info = {"cameras": noms utilisés,
    "ecart": plus grand écart entre caméras (mm, °) ou None, "desaccord":
    None ou cet écart s'il dépasse les seuils, "inliers": total}."""
    t_ref = max(t for _, t, _ in mesures)
    deplacements, poses_ref = [], []
    for nom, t, r in mesures:
        if pose_estimee_a is None or t == t_ref:
            d = (0.0, 0.0, 0.0)
        else:
            # Déplacement du robot entre t et t_ref, vu depuis sa position à t_ref.
            d = composer(inverser(pose_estimee_a(t_ref)), pose_estimee_a(t))
        deplacements.append(d)
        poses_ref.append(composer(r.pose, inverser(d)))     # pose de cette caméra ramenée à t_ref

    info = {"cameras": [m[0] for m in mesures], "ecart": None, "desaccord": None,
            "inliers": int(sum(m[2].n_inliers for m in mesures))}
    if len(mesures) == 1:
        return t_ref, poses_ref[0], info

    pire = max((ecart_poses(a, b) for i, a in enumerate(poses_ref) for b in poses_ref[i + 1:]),
               key=lambda e: e[0] / DESACCORD_MM + e[1] / DESACCORD_DEG)
    # Écart entre caméras : diagnostic du montage. Mesuré en simulation : 0,3 mm
    # si le montage est parfait, ~40 mm si une caméra est inclinée de 1° de
    # plus que ce que dit config/cameras.json.
    info["ecart"] = pire
    if pire[0] > DESACCORD_MM or pire[1] > DESACCORD_DEG:
        info["desaccord"] = pire
        if pose_estimee_a is not None:
            prevue = pose_estimee_a(t_ref)
            k = min(range(len(mesures)), key=lambda i: ecart_poses(poses_ref[i], prevue)[0])
        else:
            k = max(range(len(mesures)), key=lambda i: mesures[i][2].n_inliers)
        info["cameras"] = [mesures[k][0]]
        info["inliers"] = mesures[k][2].n_inliers
        return t_ref, poses_ref[k], info

    src = np.concatenate([appliquer(d, r.points_robot) for d, (_, _, r) in zip(deplacements, mesures)])
    dst = np.concatenate([r.points_table for _, _, r in mesures])
    M = ajustement_rigide(src, dst)
    pose = (float(M[0, 2]), float(M[1, 2]), float(normaliser_angle_deg(math.degrees(math.atan2(M[1, 0], M[0, 0])))))
    return t_ref, pose, info
