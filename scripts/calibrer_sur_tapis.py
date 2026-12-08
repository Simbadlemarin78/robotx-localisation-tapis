"""
Calibration d'une caméra en se servant du tapis comme mire plane.

Pas besoin de damier : le tapis est un plan dont on connaît chaque point.
  1. avec un modèle approché (champ, hauteur, inclinaison), localisation
     globale sur des images de la vidéo -> correspondances inliers
     (pixel caméra <-> point de la table, z = 0) ;
  2. cv2.calibrateCamera sur ces correspondances -> focale, distorsion et
     pose 6D de la caméra pour chaque image ;
  3. hauteur, inclinaison et roulis = médiane sur les images.
On relance avec le modèle obtenu jusqu'à ce que les valeurs ne bougent plus
(2 à 3 tours). Point principal fixé au centre, pixels carrés.

Usage :
  python -m scripts.calibrer_sur_tapis --video sim.mkv --champ-vertical 48.8 \
      --hauteur 350 --inclinaison 35 --tours 3
"""

import argparse
import math

import cv2
import numpy as np

from tapis.camera import ModeleCamera, Montage, sol_vers_pixel
from tapis.carte import charger_carte_grille
from tapis.localisation import Localisateur
from tapis.reperes import pixel_carte_vers_table

import os
DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def lire_images(video, pas):
    lecteur, images, i = cv2.VideoCapture(video), [], 0
    while True:
        ok, f = lecteur.read()
        if not ok:
            break
        if i % pas == pas // 2:
            images.append(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
        i += 1
    return images


def un_tour(images, carte, champ, hauteur, inclinaison):
    h_img, w_img = images[0].shape
    cam = ModeleCamera.depuis_champ("video", w_img, h_img, champ)
    m = Montage(hauteur_mm=hauteur, inclinaison_deg=inclinaison, x_mm=0.0, y_mm=0.0)
    loc = Localisateur(carte, cam, m, dossier_cache=DONNEES, stabilisation=False)   # mesure le montage
    obj, img = [], []
    for g in images:
        r = loc.localiser(g, None, garder_debug=True)
        if not r.succes or r.n_inliers < 20:      # recherche globale : on ne garde que le sûr
            continue
        d = r.debug
        pr = d["points_image"].pts[d["app_image"]][d["inliers"]]
        pc = loc.points_carte.pts[d["app_carte"]][d["inliers"]]
        X, Y = loc.redresseur.grille.pixel_vers_robot(pr[:, 0], pr[:, 1])
        u, v, ok = sol_vers_pixel(cam, m, X, Y)       # pixel caméra d'origine du point
        x, y = pixel_carte_vers_table(pc[:, 0], pc[:, 1], loc.s)
        obj.append(np.stack([x, y, np.zeros_like(x)], 1).astype(np.float32)[ok])
        img.append(np.stack([u, v], 1).astype(np.float32)[ok])
    if len(obj) < 3:
        raise RuntimeError("Trop peu d'images localisées : revoir le modèle de départ.")
    drapeaux = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT |
                cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3)
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj, img, (w_img, h_img), cam.K.copy(),
                                                  np.zeros(5), flags=drapeaux)
    hauteurs, inclinaisons, roulis = [], [], []
    for rv, tv in zip(rvecs, tvecs):
        R, _ = cv2.Rodrigues(rv)
        C = -R.T @ tv.ravel()                          # centre optique en repère table
        axe = R.T @ np.array([0.0, 0.0, 1.0])          # axe optique en repère table
        x_cam = R.T @ np.array([1.0, 0.0, 0.0])
        hauteurs.append(C[2])
        inclinaisons.append(math.degrees(math.asin(-axe[2])))
        roulis.append(math.degrees(math.asin(-x_cam[2] / math.sqrt(1.0 - axe[2] ** 2))))
    res = {"images": len(obj), "correspondances": int(sum(len(o) for o in obj)), "rms_px": rms,
           "champ_vertical": math.degrees(2 * math.atan(h_img / 2 / K[1, 1])),
           "k1": float(D.ravel()[0]), "k2": float(D.ravel()[1]),
           "hauteur": float(np.median(hauteurs)), "hauteur_p5_p95": np.percentile(hauteurs, [5, 95]),
           "inclinaison": float(np.median(inclinaisons)),
           "inclinaison_p5_p95": np.percentile(inclinaisons, [5, 95]),
           "roulis": float(np.median(roulis))}
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--champ-vertical", type=float, required=True)
    ap.add_argument("--hauteur", type=float, required=True)
    ap.add_argument("--inclinaison", type=float, required=True)
    ap.add_argument("--pas", type=int, default=12, help="une image sur N")
    ap.add_argument("--tours", type=int, default=3)
    args = ap.parse_args()
    cv2.setNumThreads(2)
    images = lire_images(args.video, args.pas)
    carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    champ, hauteur, inclinaison = args.champ_vertical, args.hauteur, args.inclinaison
    for k in range(args.tours):
        r = un_tour(images, carte, champ, hauteur, inclinaison)
        print(f"tour {k + 1} : {r['images']} images, {r['correspondances']} points, "
              f"RMS {r['rms_px']:.2f} px | champ vertical {r['champ_vertical']:.2f}° | "
              f"hauteur {r['hauteur']:.1f} mm (p5-p95 {r['hauteur_p5_p95'].round(1)}) | "
              f"inclinaison {r['inclinaison']:.2f}° (p5-p95 {r['inclinaison_p5_p95'].round(2)}) | "
              f"roulis {r['roulis']:.2f}° | k1 {r['k1']:.3f} k2 {r['k2']:.3f}")
        champ, hauteur, inclinaison = r["champ_vertical"], r["hauteur"], r["inclinaison"]


if __name__ == "__main__":
    main()
