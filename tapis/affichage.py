"""
Dessin de la carte et des bandeaux de texte, partagé par le suivi vidéo et
la localisation en direct.
"""

import math
import os
import subprocess
import tempfile

import cv2
import numpy as np

from . import parametres as P
from .camera import sol_vers_pixel
from .reperes import robot_vers_table

LARGEUR_VUE, HAUTEUR_VUE = 960, 540            # image caméra réduite (suivi vidéo)
ECHELLE_CARTE = 540 / P.TABLE_Y_MM             # px par mm sur la vue carte


def carte_couleur(chemin_pdf, largeur=None):
    """Carte en couleur (rendu du PDF officiel), à la taille d'affichage par défaut."""
    if largeur is None:
        w, h = int(round(P.TABLE_X_MM * ECHELLE_CARTE)), int(round(P.TABLE_Y_MM * ECHELLE_CARTE))
    else:
        w, h = int(largeur), int(round(largeur * P.TABLE_Y_MM / P.TABLE_X_MM))
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(["pdftoppm", "-png", "-singlefile", "-scale-to-x", str(w),
                        "-scale-to-y", str(h), chemin_pdf, os.path.join(tmp, "c")], check=True)
        return cv2.imread(os.path.join(tmp, "c.png"))


def vers_vue(x, y):
    """Point table (mm) -> pixel de la vue carte (y vers le haut sur la table)."""
    return (int(round(x * ECHELLE_CARTE)), int(round((P.TABLE_Y_MM - y) * ECHELLE_CARTE)))


def dessiner_carte(fond, trajet, pose, empreinte, etat):
    vue = fond.copy()
    if pose is not None:
        x, y = robot_vers_table(empreinte[:, 0], empreinte[:, 1], pose)
        poly = np.array([vers_vue(a, b) for a, b in zip(x, y)], np.int32)
        calque = vue.copy()
        cv2.fillPoly(calque, [poly], (255, 255, 255))
        vue = cv2.addWeighted(calque, 0.25, vue, 0.75, 0)
        cv2.polylines(vue, [poly], True, (255, 255, 255), 1, cv2.LINE_AA)
    for i in range(1, len(trajet)):
        if trajet[i - 1] is not None and trajet[i] is not None:
            cv2.line(vue, vers_vue(*trajet[i - 1][:2]), vers_vue(*trajet[i][:2]),
                     (0, 0, 0), 4, cv2.LINE_AA)
            cv2.line(vue, vers_vue(*trajet[i - 1][:2]), vers_vue(*trajet[i][:2]),
                     (0, 230, 255), 2, cv2.LINE_AA)
    if pose is not None:
        c = vers_vue(pose[0], pose[1])
        t = math.radians(pose[2])
        bout = vers_vue(pose[0] + 180 * math.cos(t), pose[1] + 180 * math.sin(t))
        couleur = (40, 40, 230) if etat != "prolongée" else (0, 160, 255)
        cv2.circle(vue, c, 9, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(vue, c, 7, couleur, -1, cv2.LINE_AA)
        cv2.arrowedLine(vue, c, bout, (0, 0, 0), 5, cv2.LINE_AA, tipLength=0.3)
        cv2.arrowedLine(vue, c, bout, couleur, 3, cv2.LINE_AA, tipLength=0.3)
    return vue


def bandeau(img, lignes):
    for k, (texte, couleur) in enumerate(lignes):
        org = (12, 28 + 26 * k)
        cv2.putText(img, texte, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, texte, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, couleur, 2, cv2.LINE_AA)




COULEUR_ETAT = {"mesurée": (90, 255, 90), "prolongée": (0, 190, 255), "perdue": (80, 80, 255)}


def points_inliers_camera(loc, r):
    """Pixels de l'image caméra d'origine où sont les inliers d'un résultat
    (localisation lancée avec garder_debug=True)."""
    d = r.debug
    if not d or d.get("inliers") is None:
        return []
    pr = d["points_image"].pts[d["app_image"]][d["inliers"]]
    X, Y = loc.redresseur.grille.pixel_vers_robot(pr[:, 0], pr[:, 1])
    u, v, devant = sol_vers_pixel(loc.redresseur.camera, loc.redresseur.montage, X, Y)
    return list(zip(u[devant], v[devant]))
