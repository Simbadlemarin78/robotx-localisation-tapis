"""
Étape 1a : prépare la carte de référence depuis le PDF officiel du tapis.

Produit dans donnees/ :
  carte_1mm.png       carte de référence, niveaux de gris, 1 mm/px (3000 x 2000)
  carte_0.5mm.png     rendu plus fin, pour le simulateur seulement
  features_carte_*.npz  points caractéristiques de la carte (cache)
  densite_features.png  où sont les points sur la table (pour juger les zones utiles)

Usage :
  python -m scripts.etape1_preparer_carte --pdf chemin/vers/table_FINALE_1.0.pdf
"""

import argparse
import json
import os
import time

import cv2
import numpy as np

from tapis import parametres as P
from tapis.carte import features_carte, rasteriser_pdf, reduire

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pdf", required=True, help="table_FINALE_1.0.pdf (playmat.zip officiel)")
    args = ap.parse_args()
    os.makedirs(DONNEES, exist_ok=True)

    t0 = time.perf_counter()
    hd = rasteriser_pdf(args.pdf, os.path.join(DONNEES, "carte_0.5mm.png"), P.CARTE_SIMU_MM_PAR_PX)
    carte_1mm = reduire(hd, P.CARTE_SIMU_MM_PAR_PX, P.CARTE_MM_PAR_PX)
    cv2.imwrite(os.path.join(DONNEES, "carte_1mm.png"), carte_1mm)
    print(f"Cartes écrites en {time.perf_counter() - t0:.1f} s : "
          f"1 mm/px {carte_1mm.shape[1]}x{carte_1mm.shape[0]}, "
          f"0,5 mm/px {hd.shape[1]}x{hd.shape[0]}")

    s = P.GRILLE_MM_PAR_PX
    grille = reduire(carte_1mm, P.CARTE_MM_PAR_PX, s)
    t0 = time.perf_counter()
    pts = features_carte(grille, s, DONNEES)
    print(f"Carte à {s:g} mm/px : {grille.shape[1]}x{grille.shape[0]} px, "
          f"{len(pts)} points AKAZE ({(time.perf_counter() - t0) * 1000:.0f} ms, "
          f"calcul fait une seule fois au démarrage)")

    # Densité de points par carré de 100 mm : montre les zones exploitables.
    cote = 100.0
    nx, ny = int(P.TABLE_X_MM / cote), int(P.TABLE_Y_MM / cote)
    x = (pts.pts[:, 0] + 0.5) * s
    y = P.TABLE_Y_MM - (pts.pts[:, 1] + 0.5) * s
    hist, _, _ = np.histogram2d(y, x, bins=[ny, nx], range=[[0, P.TABLE_Y_MM], [0, P.TABLE_X_MM]])
    hist = hist[::-1]                                  # ligne 0 = haut de la table
    vides = float((hist < 3).mean())
    print(f"Carrés de 10 cm avec moins de 3 points : {vides:.0%} de la table")

    fond = cv2.cvtColor(grille, cv2.COLOR_GRAY2BGR)
    chaleur = cv2.resize(np.clip(hist / np.percentile(hist, 95) * 255, 0, 255).astype(np.uint8),
                         (grille.shape[1], grille.shape[0]), interpolation=cv2.INTER_NEAREST)
    chaleur = cv2.applyColorMap(chaleur, cv2.COLORMAP_VIRIDIS)
    vue = cv2.addWeighted(fond, 0.45, chaleur, 0.55, 0)
    for (u, v) in pts.pts:
        cv2.circle(vue, (int(round(u)), int(round(v))), 1, (255, 255, 255), -1)
    cv2.imwrite(os.path.join(DONNEES, "densite_features.png"), vue)

    with open(os.path.join(DONNEES, "carte_resume.json"), "w") as f:
        json.dump({"mm_par_px_grille": s, "n_points_carte": len(pts),
                   "part_carres_10cm_quasi_vides": vides,
                   "points_par_carre_10cm": {"mediane": float(np.median(hist)),
                                             "p90": float(np.percentile(hist, 90))}}, f, indent=2)


if __name__ == "__main__":
    main()
