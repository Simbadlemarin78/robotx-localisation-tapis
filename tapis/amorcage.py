"""
Amorçage de la calibration en roulant : un premier montage de chaque caméra,
trouvé avec les tags ArUco du tapis, sans rien supposer du robot.

La calibration en roulant (scripts/calibrer_en_roulant.py) a besoin que la
localisation reconnaisse le tapis dans les images. Pour ça, il lui faut un
montage déjà approximativement juste. Avant, il venait de
config/cameras.json : si la caméra était montée à 15 cm au lieu de 35, ou à
l'envers, ou branchée sur l'autre connecteur, rien n'était reconnu.

Ici, ce montage approximatif est mesuré directement :
  1. dans chaque image où un tag est vu, solvePnP donne la pose 3D de la
     caméra au-dessus de la table (tapis/tags.py) ;
  2. hauteur, inclinaison, roulis : médianes sur toutes ces images ;
     image à l'envers : vote à la majorité ;
  3. direction regardée et position sur le robot (lacet, x, y) : on compare
     la pose de la caméra à celle du robot au même instant. Celle du robot
     est connue au départ (pose de départ) puis prolongée avec les vitesses
     appliquées par l'Arduino ; on préfère les images du début de la
     séquence, où ce prolongement n'a pas encore dérivé.
Une erreur de placement du robot au départ (quelques cm, quelques degrés)
se retrouve dans ce montage, mais elle s'annule pour la localisation : la
caméra est vue exactement là où les tags la placent. La calibration en
roulant corrige ensuite tout avec le mouvement réel.
"""

import math
import os
from dataclasses import dataclass, field

import cv2
import numpy as np

from .calibration import moyenne_angles_deg
from .camera import Montage
from .reperes import ecart_angle_deg, normaliser_angle_deg
from .tags import detecteur, pose_par_tags

# Phases dans l'ordre de préférence pour le lacet et la position sur le robot :
# le prolongement de la pose du robot dérive avec le glissement des roues.
PHASES_PREFEREES = (("arret0", "avance", "arret1"), ("rotation",), ("arret2", "recul", "arret3"))
IMAGES_MIN = 3


@dataclass
class Amorce:
    montage: Montage
    renversee: bool                 # images de l'essai à l'envers : à tourner de 180° avant la localisation
    n_images: int                   # images avec un tag exploitable, du même sens que la majorité
    n_renversees: int               # images vues à l'envers, sur n_total
    n_total: int
    phases_position: tuple          # phases utilisées pour lacet, x, y
    dispersion: dict = field(default_factory=dict)   # p5–p95 des mesures


def poses_robot_estimees(depart, phases, vitesses):
    """Pose du robot à chaque ligne de vitesses.csv (t, vx, vy, w en repère
    robot), en partant de la pose de départ au début de la séquence :
    tableau N×4 (t, x, y, cap en degrés)."""
    x, y, cap = float(depart[0]), float(depart[1]), math.radians(float(depart[2]))
    t_prec = float(phases[0]["debut"]) if phases else float(vitesses[0, 0])
    sortie = []
    for t, vx, vy, w in vitesses[:, :4]:
        dt = max(0.0, float(t) - t_prec)
        t_prec = float(t)
        c_mi = cap + 0.5 * w * dt                     # cap au milieu du pas
        x += (vx * math.cos(c_mi) - vy * math.sin(c_mi)) * dt
        y += (vx * math.sin(c_mi) + vy * math.cos(c_mi)) * dt
        cap += w * dt
        sortie.append((float(t), x, y, math.degrees(cap)))
    return np.array(sortie)


def pose_robot_a(poses_robot, t):
    k = int(np.clip(np.searchsorted(poses_robot[:, 0], t), 0, len(poses_robot) - 1))
    return poses_robot[k, 1], poses_robot[k, 2], poses_robot[k, 3]


def mesurer_tags_essai(dossier, images, K, D):
    """(t, phase, pose caméra) pour chaque image de l'essai où un tag est vu."""
    det = detecteur()
    mesures = []
    for l in images:
        im = cv2.imread(os.path.join(dossier, l["fichier"]), cv2.IMREAD_GRAYSCALE)
        if im is None:
            continue
        p = pose_par_tags(im, K, D, det)
        if p is not None:
            mesures.append((float(l["t"]), l["phase"], p))
    return mesures


def amorcer(dossier, images, modele, depart, phases, vitesses):
    """Montage approximatif d'une caméra d'après les tags vus pendant
    l'essai. None si la caméra n'a pas vu assez de tags."""
    mesures = mesurer_tags_essai(dossier, images, modele.K, modele.distorsion)
    if len(mesures) < IMAGES_MIN:
        return None
    n_total = len(mesures)
    n_renv = sum(p["renversee"] for _, _, p in mesures)
    renversee = n_renv > len(mesures) / 2
    mesures = [m for m in mesures if m[2]["renversee"] == renversee]

    def med(cle):
        v = np.array([p[cle] for _, _, p in mesures])
        return float(np.median(v)), [round(float(a), 1) for a in np.percentile(v, [5, 95])]

    hauteur, d_h = med("hauteur")
    inclinaison, d_i = med("inclinaison")
    roulis, d_r = med("roulis")

    robot = poses_robot_estimees(depart, phases, vitesses)
    for groupe in PHASES_PREFEREES:
        choix = [m for m in mesures if m[1] in groupe]
        if choix:
            break
    lacets, xs, ys = [], [], []
    for t, _, p in choix:
        xr, yr, cr = pose_robot_a(robot, t)
        lacets.append(float(ecart_angle_deg(p["direction"], cr)))
        c, s = math.cos(math.radians(cr)), math.sin(math.radians(cr))
        dx, dy = p["x"] - xr, p["y"] - yr
        xs.append(c * dx + s * dy)
        ys.append(-s * dx + c * dy)
    lacet = float(normaliser_angle_deg(moyenne_angles_deg(lacets)))
    montage = Montage(hauteur_mm=hauteur, inclinaison_deg=inclinaison, roulis_deg=roulis, lacet_deg=lacet,
                      x_mm=float(np.median(xs)), y_mm=float(np.median(ys)))
    return Amorce(montage=montage, renversee=renversee, n_images=len(mesures), n_renversees=n_renv, n_total=n_total,
                  phases_position=tuple(sorted({m[1] for m in choix})),
                  dispersion={"hauteur": d_h, "inclinaison": d_i, "roulis": d_r})
