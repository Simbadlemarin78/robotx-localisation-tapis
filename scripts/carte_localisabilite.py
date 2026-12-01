"""
Où, et dans quelle direction, les caméras du robot arrivent-elles à se localiser ?

Pour une grille de positions sur la table et 8 caps (tous les 45°), on rend
l'image que verrait chaque caméra (simulateur), on lance la localisation avec
un départ décalé de (+30 mm, −30 mm, +3°), et on note si elle réussit.

  python -m scripts.carte_localisabilite                                  # caméras de config/cameras.json
  python -m scripts.carte_localisabilite --cameras config/camera_avant_seule.json --sortie donnees/localisabilite_avant

Sorties dans donnees/localisabilite/ :
  localisabilite.csv  x, y, cap, puis pour chaque caméra : part de tapis vue,
                      succès, inliers, erreur (mm) ; et « succes » = au moins
                      une caméra réussit
  localisabilite.png  la carte avec, en chaque point, 8 flèches vertes (au moins
                      une caméra se localise dans cette direction) ou rouges
  cameras.json        copie de la configuration utilisée
Le pilotage (scripts/piloter.py) relit le CSV pour choisir le cap d'arrivée.

Limite : simulateur idéal (tapis plat, net, sans éléments de jeu ni bordures
texturées). Le vrai robot fera moins bien ; c'est une borne haute.
"""

import argparse
import csv
import json
import math
import os
import time

import cv2
import numpy as np

from tapis import parametres as P
from tapis.affichage import carte_couleur
from tapis.config_cameras import charger_cameras
from tapis.carte import charger_carte_grille, charger_gris
from tapis.localisation import Localisateur
from tapis.simulation import SimulateurVue

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
DECALAGE_DEPART = (30.0, -30.0, 3.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", default=os.path.join(os.path.dirname(__file__), "..", "config", "cameras.json"))
    ap.add_argument("--taille", default="640x360")
    ap.add_argument("--pas", type=float, default=150.0, help="pas de la grille (mm)")
    ap.add_argument("--caps", type=int, default=8)
    ap.add_argument("--pdf")
    ap.add_argument("--sortie", default=os.path.join(DONNEES, "localisabilite"))
    args = ap.parse_args()
    os.makedirs(args.sortie, exist_ok=True)

    largeur, hauteur = (int(v) for v in args.taille.lower().split("x"))
    cameras = charger_cameras(args.cameras)
    gris = charger_gris(os.path.join(DONNEES, "carte_0.5mm.png"))
    carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    outils = []
    for c in cameras:
        cam = c.modele_camera(largeur, hauteur)
        outils.append((SimulateurVue(gris, 0.5, cam, c.montage, surechantillonnage=1),
                       Localisateur(carte, cam, c.montage, dossier_cache=DONNEES)))

    xs = np.arange(args.pas, P.TABLE_X_MM - args.pas / 2, args.pas)
    ys = np.arange(args.pas, P.TABLE_Y_MM - args.pas / 2, args.pas)
    caps = [-180 + 360 * k / args.caps for k in range(args.caps)]
    lignes, t0 = [], time.perf_counter()
    for y in ys:
        for x in xs:
            for c in caps:
                pose = (float(x), float(y), float(c))
                depart = tuple(p + d for p, d in zip(pose, DECALAGE_DEPART))
                ligne = [x, y, c]
                for sim, loc in outils:
                    r = loc.localiser(sim.rendre(pose), depart)
                    err = math.hypot(r.pose[0] - x, r.pose[1] - y) if r.succes else float("nan")
                    ligne += [round(sim.fraction_sur_tapis(pose), 3), int(r.succes), r.n_inliers, round(err, 2)]
                ligne.append(int(any(ligne[4 + 4 * k] for k in range(len(outils)))))
                lignes.append(ligne)
        print(f"y = {y:.0f} mm fait ({time.perf_counter() - t0:.0f} s)", flush=True)

    with open(os.path.join(args.sortie, "cameras.json"), "w", encoding="utf-8") as f:
        json.dump({"cameras": [c.en_dict() for c in cameras], "taille": args.taille}, f, indent=2,
                  ensure_ascii=False)
    entete = ["x", "y", "cap"]
    for c in cameras:
        entete += [f"part_tapis_{c.nom}", f"succes_{c.nom}", f"inliers_{c.nom}", f"erreur_mm_{c.nom}"]
    with open(os.path.join(args.sortie, "localisabilite.csv"), "w", newline="") as f:
        csv.writer(f).writerows([entete + ["succes"]] + lignes)

    a = np.array(lignes, dtype=float)
    ok = a[:, -1] == 1
    vers_centre = np.degrees(np.arctan2(P.TABLE_Y_MM / 2 - a[:, 1], P.TABLE_X_MM / 2 - a[:, 0]))
    ecart = np.abs((a[:, 2] - vers_centre + 180) % 360 - 180)    # avant du robot / direction du centre
    print(f"\n{len(a)} poses")
    for k, c in enumerate(cameras):
        okc = a[:, 4 + 4 * k] == 1
        errc = a[okc, 6 + 4 * k]
        print(f"  caméra {c.nom} seule : réussite {okc.mean():.0%}, erreur médiane {np.median(errc):.2f} mm, "
              f"max {errc.max():.1f} mm")
    print(f"  au moins une caméra : réussite {ok.mean():.0%}")
    for lo, hi in ((0, 45), (45, 90), (90, 135), (135, 181)):
        m = (ecart >= lo) & (ecart < hi)
        print(f"    avant du robot à {lo}–{min(hi, 180)}° du centre de la table : {ok[m].mean():.0%}")
    pts = {}
    for l in lignes:
        pts.setdefault((l[0], l[1]), []).append(l[-1])
    print(f"  positions où aucun cap ne marche : {sum(1 for v in pts.values() if not any(v))} / {len(pts)}")

    # Image : carte + 8 flèches par point.
    L = 1500
    k = L / P.TABLE_X_MM
    chemin_couleur = os.path.join(DONNEES, "carte_couleur_1500.png")
    if args.pdf:
        img = carte_couleur(args.pdf, L)
    elif os.path.exists(chemin_couleur):
        img = cv2.resize(cv2.imread(chemin_couleur), (L, int(L * P.TABLE_Y_MM / P.TABLE_X_MM)))
    else:
        img = cv2.cvtColor(cv2.resize(carte, (L, int(L * P.TABLE_Y_MM / P.TABLE_X_MM))), cv2.COLOR_GRAY2BGR)
    img = cv2.addWeighted(img, 0.55, np.full_like(img, 255), 0.45, 0)
    longueur = 0.42 * args.pas
    for l in lignes:
        x, y, c, s = l[0], l[1], l[2], l[-1]
        u, v = x * k, (P.TABLE_Y_MM - y) * k
        t = math.radians(c)
        fin = (int(u + longueur * k * math.cos(t)), int(v - longueur * k * math.sin(t)))
        cv2.arrowedLine(img, (int(u), int(v)), fin, (40, 160, 40) if s else (40, 40, 220), 2, cv2.LINE_AA,
                        tipLength=0.35)
    noms = " + ".join(c.nom for c in cameras)
    cv2.putText(img, f"fleche = direction de l'avant du robot ; vert : au moins une camera se localise ({noms}), "
                     "rouge : aucune", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.imwrite(os.path.join(args.sortie, "localisabilite.png"), img)
    print("Écrit :", os.path.join(args.sortie, "localisabilite.png"))


if __name__ == "__main__":
    main()
