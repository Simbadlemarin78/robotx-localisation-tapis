"""
Étape 1b : génère des vues caméra simulées « propres » (sans bruit,
ombres ni éléments de jeu : c'est l'étape 2) à des poses tirées au hasard.

La vraie pose est écrite dans le nom de chaque image. La caméra et le
montage utilisés sont enregistrés dans config.json, relu par l'évaluation.

Usage :
  python -m scripts.etape1_generer_vues --n 300 --sortie donnees/vues_etape1
"""

import argparse
import dataclasses
import json
import os
import time

import cv2
import numpy as np

from tapis.camera import CAMERAS, Montage
from tapis.carte import charger_gris
from tapis.evaluation import nom_vue
from tapis.simulation import SimulateurVue

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--sortie", default=os.path.join(DONNEES, "vues_etape1"))
    ap.add_argument("--camera", default="ludovic_ov9281", choices=sorted(CAMERAS))
    ap.add_argument("--graine", type=int, default=2027)
    ap.add_argument("--marge", type=float, default=250.0,
                    help="distance mini du centre du robot au bord (mm)")
    args = ap.parse_args()

    cam = CAMERAS[args.camera]()
    montage = Montage()
    os.makedirs(args.sortie, exist_ok=True)
    sim = SimulateurVue(charger_gris(os.path.join(DONNEES, "carte_0.5mm.png")), 0.5, cam, montage)

    rng = np.random.default_rng(args.graine)
    t0 = time.perf_counter()
    fractions = {}
    for i in range(args.n):
        pose = (round(float(rng.uniform(args.marge, 3000 - args.marge)), 1),
                round(float(rng.uniform(args.marge, 2000 - args.marge)), 1),
                round(float(rng.uniform(-180, 180)), 2))
        nom = nom_vue(i, pose)
        cv2.imwrite(os.path.join(args.sortie, nom), sim.rendre(pose))
        fractions[nom] = sim.fraction_sur_tapis(pose)
    with open(os.path.join(args.sortie, "config.json"), "w") as f:
        json.dump({"camera": args.camera, "montage": dataclasses.asdict(montage),
                   "graine": args.graine, "fraction_sur_tapis": fractions}, f, indent=1)
    print(f"{args.n} vues écrites dans {args.sortie} en {time.perf_counter() - t0:.0f} s")


if __name__ == "__main__":
    main()
