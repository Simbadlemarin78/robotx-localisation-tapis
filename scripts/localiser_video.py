"""
Suivi d'une vidéo caméra : pose du robot image par image, dessinée sur la carte.

Sortie (dossier --sortie) :
  suivi.mp4        à gauche l'image caméra (points appariés en vert),
                   à droite la carte avec le robot, son cap, ce que voit la
                   caméra et la trajectoire ;
  poses.csv        image, temps, x, y, cap, inliers, état ;
  trajectoire.png  trajectoire complète sur la carte ;
  resume.json      chiffres du suivi.

Logique de suivi (sans odométrie, on n'a que la vidéo) : voir tapis/suivi.py.

La position donnée est celle du centre du robot si --camera-x/--camera-y
décrivent où est la caméra par rapport à lui ; à 0, c'est le point du sol
à l'aplomb de la caméra.

Usage :
  python -m scripts.localiser_video --video sim.mkv --champ-vertical 40.3 \
      --hauteur 350 --inclinaison 30 --sortie donnees/suivi_video
"""

import argparse
import csv
import json
import math
import os
import subprocess
import tempfile
import time

import cv2
import numpy as np

from tapis.affichage import (COULEUR_ETAT, ECHELLE_CARTE, HAUTEUR_VUE, LARGEUR_VUE, bandeau,
                             carte_couleur, dessiner_carte, points_inliers_camera)
from tapis.camera import ModeleCamera, Montage, charger_camera
from tapis.carte import charger_carte_grille
from tapis.localisation import Localisateur
from tapis.suivi import Suiveur

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--champ-vertical", type=float, help="degrés (caméra sténopé sans distorsion)")
    ap.add_argument("--camera", help="à la place du champ : nom (pi_camera_3) ou fichier de calibration .json")
    ap.add_argument("--hauteur", type=float, required=True, help="mm")
    ap.add_argument("--inclinaison", type=float, required=True, help="degrés sous l'horizontale")
    ap.add_argument("--roulis", type=float, default=0.0)
    ap.add_argument("--retourner", action="store_true", help="caméra montée à l'envers : image tournée de 180°")
    ap.add_argument("--camera-x", type=float, default=0.0, help="mm, devant le centre du robot")
    ap.add_argument("--camera-y", type=float, default=0.0, help="mm, à gauche du centre du robot")
    ap.add_argument("--grille", type=float, default=None,
                    help="mm/px de la grille de travail (défaut : parametres.py ; 2 = plus précis, ~5x plus lent)")
    ap.add_argument("--pdf", default=None, help="PDF du tapis pour la vue couleur")
    ap.add_argument("--sortie", default=os.path.join(DONNEES, "suivi_video"))
    args = ap.parse_args()
    os.makedirs(args.sortie, exist_ok=True)

    lecteur = cv2.VideoCapture(args.video)
    fps = lecteur.get(cv2.CAP_PROP_FPS) or 30.0
    W = int(lecteur.get(cv2.CAP_PROP_FRAME_WIDTH))
    H = int(lecteur.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if args.camera:
        cam = charger_camera(args.camera)
        if (cam.largeur, cam.hauteur) != (W, H):
            cam = cam.redimensionnee(W, H)          # même champ, autre résolution
    elif args.champ_vertical:
        cam = ModeleCamera.depuis_champ("video", W, H, args.champ_vertical)
    else:
        raise SystemExit("Donner --camera ou --champ-vertical.")
    montage = Montage(hauteur_mm=args.hauteur, inclinaison_deg=args.inclinaison,
                      roulis_deg=args.roulis, x_mm=args.camera_x, y_mm=args.camera_y)
    loc = Localisateur(charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"), args.grille),
                       cam, montage, mm_par_px=args.grille, dossier_cache=DONNEES)
    fond = (carte_couleur(args.pdf) if args.pdf else
            cv2.cvtColor(cv2.resize(loc.carte, (int(round(3000 * ECHELLE_CARTE)), 540)), cv2.COLOR_GRAY2BGR))

    dossier_images = tempfile.mkdtemp()
    suiveur = Suiveur(loc, garder_debug=True)
    trajet, lignes_csv, temps = [], [], []
    i = 0
    while True:
        ok, image = lecteur.read()
        if not ok:
            break
        if args.retourner:
            image = cv2.rotate(image, cv2.ROTATE_180)
        gris = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        t0 = time.perf_counter()
        e = suiveur.traiter(gris, i / fps)
        temps.append((time.perf_counter() - t0) * 1000)
        r = e.resultat
        trajet.append(e.pose if e.accepte else None)
        lignes_csv.append([i, round(i / fps, 3)] +
                          ([round(v, 1) for v in e.pose[:2]] + [round(e.pose[2], 2)] if e.accepte
                           else ["", "", ""]) + [r.n_inliers if e.accepte else 0, e.etat, e.mode,
                                                 "" if e.accepte else r.raison])

        # --- Image de sortie
        vue_cam = cv2.resize(image, (LARGEUR_VUE, HAUTEUR_VUE), interpolation=cv2.INTER_AREA)
        if e.accepte:
            for a, b in points_inliers_camera(loc, r):
                cv2.circle(vue_cam, (int(a * LARGEUR_VUE / W), int(b * HAUTEUR_VUE / H)), 4,
                           (60, 220, 60), -1, cv2.LINE_AA)
        couleur = COULEUR_ETAT[e.etat]
        bandeau(vue_cam, [(f"image {i}  t = {i / fps:5.2f} s", (255, 255, 255)),
                          (f"pose {e.etat} ({e.mode})", couleur),
                          (f"{r.n_inliers if e.accepte else 0} inliers, {temps[-1]:.0f} ms", (255, 255, 255))])
        vue_carte = dessiner_carte(fond, trajet, e.pose, loc.redresseur.empreinte_robot, e.etat)
        if e.pose is not None:
            bandeau(vue_carte, [(f"x {e.pose[0]:6.0f} mm  y {e.pose[1]:6.0f} mm  "
                                 f"cap {e.pose[2]:+6.1f} deg", couleur)])
        cv2.imwrite(os.path.join(dossier_images, f"{i:05d}.png"), np.hstack([vue_cam, vue_carte]))
        i += 1

    # --- Fichiers de sortie
    with open(os.path.join(args.sortie, "poses.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["image", "t_s", "x_mm", "y_mm", "cap_deg", "inliers", "etat", "recherche", "raison_rejet"])
        w.writerows(lignes_csv)
    cv2.imwrite(os.path.join(args.sortie, "trajectoire.png"),
                dessiner_carte(fond, trajet, suiveur.derniere[1] if suiveur.derniere else None,
                               loc.redresseur.empreinte_robot, "mesurée"))
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-framerate", str(fps), "-i",
                    os.path.join(dossier_images, "%05d.png"), "-c:v", "libx264", "-preset", "veryfast",
                    "-crf", "23", "-pix_fmt", "yuv420p", os.path.join(args.sortie, "suivi.mp4")], check=True)

    mesurees = [p for p in trajet if p is not None]
    # Gigue : écart entre chaque pose et la moyenne de ses voisines (±2 images),
    # sur les passages mesurés sans trou. Donne un ordre de grandeur de la
    # précision image à image sans vérité terrain.
    gigue = []
    for k in range(2, len(trajet) - 2):
        voisins = trajet[k - 2:k + 3]
        if all(p is not None for p in voisins):
            mx = np.mean([p[0] for p in voisins]); my = np.mean([p[1] for p in voisins])
            gigue.append(math.hypot(trajet[k][0] - mx, trajet[k][1] - my))
    resume = {
        "images": i, "poses_mesurees": len(mesurees), "taux": len(mesurees) / max(1, i),
        "recherches_globales_reussies": suiveur.n_globales,
        "inliers_median": float(np.median([l[5] for l in lignes_csv if l[6] == "mesurée"] or [0])),
        "gigue_mm": {"mediane": float(np.median(gigue)) if gigue else None,
                     "p95": float(np.percentile(gigue, 95)) if gigue else None},
        "temps_ms": {"moyenne": float(np.mean(temps)), "p95": float(np.percentile(temps, 95))},
        "camera": {"champ_vertical_deg": args.champ_vertical, "hauteur_mm": args.hauteur,
                   "inclinaison_deg": args.inclinaison, "roulis_deg": args.roulis},
    }
    with open(os.path.join(args.sortie, "resume.json"), "w") as f:
        json.dump(resume, f, indent=1)
    print(json.dumps(resume, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
