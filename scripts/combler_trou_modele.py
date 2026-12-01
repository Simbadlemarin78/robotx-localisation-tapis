"""
Comble un trou du suivi (caméra masquée) avec un modèle de mouvement ajusté
sur les poses MESURÉES autour du trou. Outil hors ligne pour la vidéo du
simulateur ; sur le robot, c'est l'odométrie (OTOS) qui comblera les trous.

Cas traité : le robot avance en ligne droite depuis un arrêt, freine,
s'arrête (le trou tombe à la fin du segment), puis commence à tourner sur
place. Modèle :
  - translation : profil en S (accélération puis freinage, « smoothstep »
    3u² − 2u³, profil par défaut des animations Blender), de la position
    d'arrêt de départ à la position d'arrêt après le trou ; on ajuste
    l'image de départ et l'image d'arrivée sur les poses mesurées ;
  - cap : constant avant la rotation, puis démarrage à accélération
    constante (cap = c0 − k·(i − i_debut)²), ajusté sur les poses mesurées
    juste après le trou.
Le script affiche les résidus : si le modèle ne colle pas aux mesures
(> 2 mm ou > 0,5°), il refuse de combler.

Usage :
  python -m scripts.combler_trou_modele --poses donnees/suivi_video/poses.csv \
      --debut-segment 0 --trou 82 108 --sortie donnees/suivi_video/poses_comblees.csv
"""

import argparse
import csv

import numpy as np
from scipy.optimize import least_squares

RESIDU_MAX_MM = 2.0
RESIDU_MAX_DEG = 0.5


def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return 3 * u**2 - 2 * u**3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poses", required=True)
    ap.add_argument("--debut-segment", type=int, required=True, help="image où le robot repart de l'arrêt")
    ap.add_argument("--trou", type=int, nargs=2, required=True, help="première et dernière image sans pose")
    ap.add_argument("--n-apres", type=int, default=10, help="poses mesurées après le trou utilisées")
    ap.add_argument("--sortie", required=True)
    args = ap.parse_args()
    t0_trou, t1_trou = args.trou

    with open(args.poses) as f:
        lignes = list(csv.DictReader(f))
    mes = {int(l["image"]): (float(l["x_mm"]), float(l["y_mm"]), float(l["cap_deg"]))
           for l in lignes if l["etat"] == "mesurée"}

    avant = [i for i in sorted(mes) if args.debut_segment <= i < t0_trou]
    apres = [i for i in sorted(mes) if i > t1_trou][:args.n_apres]
    P = lambda ids: np.array([mes[i][:2] for i in ids])
    depart = np.median(P(avant[:3]), axis=0)          # robot à l'arrêt au début du segment
    arret = np.median(P(apres), axis=0)               # robot à l'arrêt après le trou
    # Arrêt vérifié de façon robuste : la première pose après un trou est
    # souvent la plus faible (peu d'inliers), on tolère une valeur isolée.
    ecarts = np.linalg.norm(P(apres) - arret, axis=1)
    if np.mean(ecarts < 3.0) < 0.8:
        raise SystemExit(f"Le robot n'est pas arrêté après le trou (écarts {np.round(ecarts, 1)} mm).")
    S = float(np.linalg.norm(arret - depart))
    u = (arret - depart) / S

    # 1) Translation en S.
    f = np.array(avant, float)
    s = (P(avant) - depart) @ u
    lateral = (P(avant) - depart) @ np.array([-u[1], u[0]])
    r = least_squares(lambda p: S * smoothstep((f - p[0]) / (p[1] - p[0])) - s,
                      [f[0], t1_trou + 1.0])
    i0, i1 = r.x
    rms_s = float(np.sqrt(np.mean(r.fun ** 2)))
    print(f"translation : {S:.1f} mm de l'image {i0:.1f} à l'image {i1:.1f}, "
          f"résidu {rms_s:.2f} mm le long, écart latéral RMS {np.sqrt(np.mean(lateral**2)):.2f} mm")

    # 2) Cap : constant, puis démarrage de rotation.
    c0 = float(np.median([mes[i][2] for i in avant[-10:]]))
    fa = np.array(apres, float)
    ca = np.array([mes[i][2] for i in apres])
    r2 = least_squares(lambda p: c0 + p[0] * (fa - p[1]) ** 2 - ca, [-0.05, t1_trou - 5.0])
    k, i_rot = r2.x
    rms_c = float(np.sqrt(np.mean(r2.fun ** 2)))
    print(f"cap : {c0:+.2f}° puis rotation à partir de l'image {i_rot:.1f}, résidu {rms_c:.2f}°")

    if rms_s > RESIDU_MAX_MM or rms_c > RESIDU_MAX_DEG:
        raise SystemExit("Le modèle ne colle pas aux mesures : on ne comble pas.")

    for l in lignes:
        i = int(l["image"])
        if t0_trou <= i <= t1_trou and l["etat"] != "mesurée":
            p = depart + S * smoothstep((i - i0) / (i1 - i0)) * u
            cap = c0 + (k * (i - i_rot) ** 2 if i > i_rot else 0.0)
            l.update(x_mm=f"{p[0]:.1f}", y_mm=f"{p[1]:.1f}", cap_deg=f"{cap:.2f}", etat="modèle",
                     raison_rejet="caméra masquée ; modèle de mouvement")
    with open(args.sortie, "w", newline="") as f_out:
        w = csv.DictWriter(f_out, fieldnames=list(lignes[0].keys()))
        w.writeheader()
        w.writerows(lignes)
    print(f"Images {t0_trou}-{t1_trou} comblées -> {args.sortie}")


if __name__ == "__main__":
    main()
