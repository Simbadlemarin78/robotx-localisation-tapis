"""
Mesure le retard de chaque caméra sur un essai enregistré (aucun mouvement du
robot : calcul hors ligne). Voir tapis/retard.py pour la méthode.

  python -m scripts.mesurer_retard --essai donnees/calibration/essai3 --cameras config/cameras.json

Sortie : retard par caméra et par segment (avance, rotation, recul), résidu
avec et sans ce retard, et retard_cameras.json dans le dossier de l'essai.
"""

import argparse
import json
import os

import cv2

from scripts.calibrer_en_roulant import lire_essai
from tapis.carte import charger_carte_grille
from tapis.config_cameras import charger_cameras
from tapis.localisation import Localisateur
from tapis.retard import retard_camera
from tapis.suivi import Suiveur

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def poses_robot(essai, images, cam, modele, depart, carte, tourner):
    """(t, phase, pose du robot) pour chaque image localisée de cette caméra."""
    loc = Localisateur(carte, modele, cam.montage, dossier_cache=DONNEES)
    suiveur = Suiveur(loc, pose_initiale=tuple(depart))
    sortie = []
    for l in images:
        im = cv2.imread(os.path.join(essai, l["fichier"]), cv2.IMREAD_GRAYSCALE)
        if tourner:
            im = cv2.rotate(im, cv2.ROTATE_180)
        e = suiveur.traiter(im, float(l["t"]))
        if e.accepte:
            sortie.append((float(l["t"]), l["phase"], e.pose))
    return sortie


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--essai", required=True)
    ap.add_argument("--cameras", required=True, help="caméras calibrées (config/cameras.json après calibrer_robot)")
    args = ap.parse_args()
    meta, images, vitesses = lire_essai(args.essai)
    largeur, hauteur = (int(v) for v in meta.get("taille", "1152x648").split("x"))
    carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    resultat = {}
    for cam in charger_cameras(args.cameras):
        imgs = [l for l in images if l["camera"] == cam.nom]
        modele = cam.modele_camera(largeur, hauteur)
        tourner = bool(meta.get("images_brutes")) and cam.retourner
        mesures = poses_robot(args.essai, imgs, cam, modele, meta["depart"], carte, tourner)
        retard, segments = retard_camera(mesures, vitesses, meta["phases"])
        print(f"\n{cam.nom} : {len(mesures)}/{len(imgs)} images localisées ; retard retenu : "
              + ("indéterminé" if retard is None else f"{retard * 1000:.0f} ms"))
        for s in segments:
            unite = "mm" if s.type == "translation" else "°"
            print(f"   {s.nom:9s} {s.n_images:3d} images : retard {s.retard_s * 1000:6.0f} ms, résidu "
                  f"{s.residu:.2f} {unite} (sans retard : {s.residu_sans_retard:.2f}), échelle {s.echelle:.4f}"
                  + ("" if s.fiable else "  (pas fiable)"))
        resultat[cam.nom] = {"retard_s": retard, "segments": [
            {k: v for k, v in s.__dict__.items() if k != "courbe"} for s in segments],
            "courbes": {s.nom: s.courbe for s in segments}}
    with open(os.path.join(args.essai, "retard_cameras.json"), "w", encoding="utf-8") as f:
        json.dump(resultat, f, indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
