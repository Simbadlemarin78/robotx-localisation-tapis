"""
Pose de la caméra mesurée avec les 4 tags ArUco imprimés sur le tapis :
une vérité indépendante de la localisation par points AKAZE.

Les tags (dictionnaire DICT_4X4_50, 100 mm de côté) sont aux positions de
la carte officielle (lues sur table_FINALE_1.0.pdf) :
  20 : (600, 1400)   21 : (2400, 1400)   22 : (600, 600)   23 : (2400, 600)
Pour chaque image où un tag est vu, solvePnP donne la pose 6D de la caméra :
position (x, y), hauteur, cap, inclinaison, roulis. Sert à :
  - mesurer le montage réel de la caméra (hauteur, inclinaison, roulis),
    sans rien connaître au départ ;
  - comparer les poses de la localisation à une référence.
Précision : un tag vu de loin ou en rasant donne une pose à quelques cm
près ; on ne garde par défaut que les tags de plus de 60 px de côté.

Usage :
  python -m scripts.mesurer_tags --video tapis1.mp4 --retourner --sortie donnees/tags.json
"""

import argparse
import json
import math

import cv2
import numpy as np

from tapis.camera import charger_camera
from tapis.tags import CENTRES, COTE_MM, coins_table  # noqa: F401  (positions et taille des tags)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--camera", default="pi_camera_3", help="nom ou calibration .json")
    ap.add_argument("--retourner", action="store_true", help="caméra montée à l'envers")
    ap.add_argument("--cote-min-px", type=float, default=60.0)
    ap.add_argument("--sortie", default="tags.json")
    args = ap.parse_args()

    aruco = cv2.aruco
    detecteur = aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_4X4_50),
                                    aruco.DetectorParameters())
    lecteur = cv2.VideoCapture(args.video)
    W = int(lecteur.get(cv2.CAP_PROP_FRAME_WIDTH))
    H = int(lecteur.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cam = charger_camera(args.camera)
    if (cam.largeur, cam.hauteur) != (W, H):
        cam = cam.redimensionnee(W, H)
    K, D = cam.K.astype(float), np.ravel(cam.distorsion).astype(float)

    poses, i = [], 0
    while True:
        ok, image = lecteur.read()
        if not ok:
            break
        if args.retourner:
            image = cv2.rotate(image, cv2.ROTATE_180)
        coins, ids, _ = detecteur.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            vus = [k for k, t in enumerate(ids.ravel()) if int(t) in CENTRES]
            cotes = [cv2.arcLength(coins[k].reshape(4, 2).astype(np.float32), True) / 4 for k in vus]
            vus = [k for k, c in zip(vus, cotes) if c >= args.cote_min_px]
            if vus:
                obj = np.vstack([coins_table(int(ids.ravel()[k])) for k in vus])
                img = np.vstack([coins[k].reshape(4, 2) for k in vus]).astype(np.float64)
                methode = cv2.SOLVEPNP_IPPE if len(vus) == 1 else cv2.SOLVEPNP_SQPNP
                ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=methode)
                if ok:
                    R, _ = cv2.Rodrigues(rvec)
                    C = (-R.T @ tvec).ravel()                    # centre optique, repère table
                    axe = R.T @ np.array([0.0, 0.0, 1.0])
                    x_cam = R.T @ np.array([1.0, 0.0, 0.0])
                    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
                    poses.append({
                        "image": i, "tags": [int(ids.ravel()[k]) for k in vus],
                        "x_mm": float(C[0]), "y_mm": float(C[1]), "hauteur_mm": float(C[2]),
                        "cap_deg": math.degrees(math.atan2(axe[1], axe[0])),
                        "inclinaison_deg": math.degrees(math.asin(-axe[2])),
                        "roulis_deg": math.degrees(math.asin(-x_cam[2] / math.sqrt(1.0 - axe[2] ** 2))),
                        "reprojection_px": float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, 1)))),
                        "cote_px": float(np.mean([c for c in cotes if c >= args.cote_min_px]))})
        i += 1

    with open(args.sortie, "w") as f:
        json.dump(poses, f, indent=1)
    print(f"{len(poses)} images sur {i} avec un tag exploitable -> {args.sortie}")
    if poses:
        for k, nom in (("hauteur_mm", "hauteur (mm)"), ("inclinaison_deg", "inclinaison (°)"),
                       ("roulis_deg", "roulis (°)")):
            v = np.array([p[k] for p in poses])
            print(f"{nom:16s} médiane {np.median(v):7.1f}   p5 {np.percentile(v, 5):7.1f}   p95 {np.percentile(v, 95):7.1f}")


if __name__ == "__main__":
    main()
