"""
Compare les poses trouvées (poses.csv de localiser_video) à la vérité
exportée par le simulateur Blender de l'équipe.

Format Blender attendu (lignes « # » ignorées) :
  frame,x,y,z,rot_x,rot_y,rot_z
  x, y, z en mètres, origine au CENTRE de la table, axes alignés sur ceux
  du règlement ; rot_* : angles d'Euler XYZ de la caméra en degrés
  (caméra Blender : elle regarde vers −Z local).
  Vérifié sur l'export du 23/11 : (−1,38 ; 0) <-> (120 ; 1000) mm en table,
  rot = (60, 0, −90) <-> plongée 30°, cap 0°.
Correspondance des images : frame Blender 1 = image 0 de la vidéo.

La pose comparée est le point du sol à l'aplomb de la caméra (suivi lancé
avec --camera-x 0 --camera-y 0).

Sorties : resume.json (erreurs, biais), erreurs.png (erreur en fonction du
temps), comparaison.png (trajectoires vraie et mesurée sur la carte).

Usage :
  python -m scripts.comparer_verite --poses donnees/suivi_video/poses.csv \
      --verite camera_blender.csv --sortie donnees/suivi_video
"""

import argparse
import csv
import json
import math
import os

import numpy as np

from tapis.reperes import ecart_angle_deg


def lire_blender(chemin, origine_x, origine_y):
    """frame -> (x_mm, y_mm, cap_deg, hauteur_mm, plongee_deg) en repère table."""
    verite = {}
    with open(chemin) as f:
        lignes = [l for l in f if l.strip() and not l.lstrip().startswith("#")]
    for ligne in csv.DictReader(lignes):
        rx, ry, rz = (math.radians(float(ligne[k])) for k in ("rot_x", "rot_y", "rot_z"))
        Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
        Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
        Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
        visee = Rz @ Ry @ Rx @ np.array([0.0, 0.0, -1.0])
        verite[int(ligne["frame"])] = (
            origine_x + 1000.0 * float(ligne["x"]),
            origine_y + 1000.0 * float(ligne["y"]),
            math.degrees(math.atan2(visee[1], visee[0])),
            1000.0 * float(ligne["z"]),
            math.degrees(math.asin(-visee[2])))
    return verite


def lire_poses(chemin):
    poses = {}
    with open(chemin) as f:
        for l in csv.DictReader(f):
            poses[int(l["image"])] = l
    return poses


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poses", required=True)
    ap.add_argument("--verite", required=True)
    ap.add_argument("--origine-x", type=float, default=1500.0, help="x table (mm) de l'origine Blender")
    ap.add_argument("--origine-y", type=float, default=1000.0, help="y table (mm) de l'origine Blender")
    ap.add_argument("--premiere-frame", type=int, default=1, help="frame Blender de l'image 0")
    ap.add_argument("--carte", default=None, help="image couleur de la carte (trajectoire.png) pour le dessin")
    ap.add_argument("--sortie", default=".")
    args = ap.parse_args()
    os.makedirs(args.sortie, exist_ok=True)

    verite = lire_blender(args.verite, args.origine_x, args.origine_y)
    poses = lire_poses(args.poses)
    lignes = []
    for i, p in sorted(poses.items()):
        v = verite.get(i + args.premiere_frame)
        if v is None or p["etat"] != "mesurée":
            continue
        x, y, cap = float(p["x_mm"]), float(p["y_mm"]), float(p["cap_deg"])
        lignes.append({"image": i, "t": float(p["t_s"]), "dx": x - v[0], "dy": y - v[1],
                       "dcap": float(ecart_angle_deg(cap, v[2])), "inliers": int(p["inliers"]),
                       "vraie": v[:3], "mesuree": (x, y, cap)})
    if not lignes:
        raise SystemExit("Aucune image commune entre les poses mesurées et la vérité.")

    dx = np.array([l["dx"] for l in lignes]); dy = np.array([l["dy"] for l in lignes])
    dc = np.array([l["dcap"] for l in lignes]); e = np.hypot(dx, dy)
    # Biais = partie constante de l'erreur (calibration, placement du tapis) ;
    # le reste est l'erreur aléatoire image par image.
    bx, by, bc = float(dx.mean()), float(dy.mean()), float(dc.mean())
    e_sans_biais = np.hypot(dx - bx, dy - by)

    def st(v):
        return {"moyenne": float(np.mean(v)), "mediane": float(np.median(v)),
                "p95": float(np.percentile(v, 95)), "max": float(np.max(v))}

    hauteurs = [v[3] for v in verite.values()]; plongees = [v[4] for v in verite.values()]
    resume = {
        "images_comparees": len(lignes), "images_verite": len(verite),
        "images_suivies": len(poses),
        "erreur_position_mm": st(e), "erreur_cap_deg": st(np.abs(dc)),
        "biais": {"dx_mm": bx, "dy_mm": by, "dcap_deg": bc},
        "erreur_position_sans_biais_mm": st(e_sans_biais),
        "camera_verite": {"hauteur_mm": [min(hauteurs), max(hauteurs)],
                          "plongee_deg": [min(plongees), max(plongees)]},
        "pires_images": sorted(({"image": l["image"], "erreur_mm": round(float(math.hypot(l["dx"], l["dy"])), 1),
                                 "erreur_deg": round(abs(l["dcap"]), 2), "inliers": l["inliers"]}
                                for l in lignes), key=lambda d: -d["erreur_mm"])[:10],
    }
    with open(os.path.join(args.sortie, "comparaison_verite.json"), "w") as f:
        json.dump(resume, f, indent=1, ensure_ascii=False)
    print(json.dumps({k: resume[k] for k in ("images_comparees", "erreur_position_mm", "erreur_cap_deg",
                                              "biais", "erreur_position_sans_biais_mm")},
                     indent=1, ensure_ascii=False))

    if len(lignes) >= 5:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = [l["t"] for l in lignes]
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        ax[0].plot(t, dx, ".", ms=3, label="erreur x")
        ax[0].plot(t, dy, ".", ms=3, label="erreur y")
        ax[0].set_ylabel("mm"); ax[0].legend(); ax[0].grid(alpha=0.3)
        ax[1].plot(t, dc, ".", ms=3, color="tab:red")
        ax[1].set_ylabel("erreur de cap (°)"); ax[1].set_xlabel("temps (s)"); ax[1].grid(alpha=0.3)
        fig.suptitle("Pose mesurée − vérité Blender (images avec pose mesurée)")
        fig.tight_layout(); fig.savefig(os.path.join(args.sortie, "erreurs.png"), dpi=110)

        if args.carte:
            import cv2
            fond = cv2.imread(args.carte)
            k = fond.shape[0] / 2000.0
            vers = lambda x, y: (int(round(x * k)), int(round((2000.0 - y) * k)))
            tv = [verite[f] for f in sorted(verite)]
            for a, b in zip(tv[:-1], tv[1:]):
                cv2.line(fond, vers(a[0], a[1]), vers(b[0], b[1]), (255, 255, 255), 5, cv2.LINE_AA)
            for l in lignes:
                cv2.circle(fond, vers(*l["mesuree"][:2]), 2, (0, 0, 230), -1, cv2.LINE_AA)
            cv2.imwrite(os.path.join(args.sortie, "comparaison.png"), fond)


if __name__ == "__main__":
    main()
