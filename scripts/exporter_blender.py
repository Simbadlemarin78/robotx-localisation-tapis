"""
Exporte les poses trouvées (poses.csv de localiser_video) au format de
l'export caméra Blender de l'équipe :

  # Camera FOV: 66x41 degrees
  frame,x,y,z,rot_x,rot_y,rot_z

- x, y en mètres, origine au centre de la table (x_blender = (x_table − 1500) / 1000) ;
- z, rot_x, rot_y : montage de la caméra (fixe sur le robot, pas mesuré
  image par image) ; rot_x = 90° − inclinaison ;
- rot_z = cap − 90° (caméra Blender orientée par rot_z ; cap 0° <-> rot_z = −90°),
  déroulé (pas de saut de 360°) pour rester comparable à une animation ;
- frame Blender = image + 1.

Images sans pose mesurée : interpolation d'Hermite cubique entre les poses
mesurées qui encadrent le trou, avec la vitesse estimée de chaque côté
(droite des moindres carrés sur les 5 dernières poses mesurées), limitée
pour que la courbe reste monotone (pas de faux rebond). Position et vitesse
sont donc continues, comme pour un vrai robot. Ces frames sont
listées dans l'en-tête (lignes « # », ignorées par les lecteurs du format).
Un trou en début ou en fin de vidéo n'est pas extrapolé : frame omise.

Usage :
  python -m scripts.exporter_blender --poses donnees/suivi_video/poses.csv \
      --hauteur 350 --inclinaison 30 --derniere-frame 98 --sortie solution.csv
"""

import argparse
import csv

import numpy as np

from tapis.reperes import ecart_angle_deg


def lire(chemin):
    t, mesures = {}, {}
    with open(chemin) as f:
        for l in csv.DictReader(f):
            i = int(l["image"])
            t[i] = float(l["t_s"])
            if l["etat"] in ("mesurée", "modèle"):
                mesures[i] = (float(l["x_mm"]), float(l["y_mm"]), float(l["cap_deg"]))
                if l["etat"] == "modèle":
                    MODELE.append(i)
    return t, mesures


MODELE = []   # images comblées par scripts/combler_trou_modele.py


def derouler(caps):
    """Caps successifs sans saut de ±360°."""
    out = [caps[0]]
    for c in caps[1:]:
        out.append(out[-1] + float(ecart_angle_deg(c, out[-1])))
    return out


def vitesse(images, valeurs):
    """Pente (par image) de la droite des moindres carrés."""
    if len(images) < 2:
        return 0.0
    return float(np.polyfit(np.asarray(images, float), np.asarray(valeurs, float), 1)[0])


def monotone(v, corde):
    """Limite de Fritsch-Carlson : la cubique reste entre ses deux bornes
    (pas de faux rebond). Pente de signe opposé à la corde -> 0 ; sinon
    au plus 3 fois la corde."""
    if corde == 0 or v * corde <= 0:
        return 0.0
    return float(np.sign(corde) * min(abs(v), 3 * abs(corde)))


def hermite(t, t0, t1, p0, p1, v0, v1):
    """Cubique d'Hermite : position p et vitesse v imposées aux deux bords."""
    h = t1 - t0
    u = (t - t0) / h
    h00, h10 = 2 * u**3 - 3 * u**2 + 1, u**3 - 2 * u**2 + u
    h01, h11 = -2 * u**3 + 3 * u**2, u**3 - u**2
    return h00 * p0 + h10 * h * v0 + h01 * p1 + h11 * h * v1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--poses", required=True)
    ap.add_argument("--hauteur", type=float, required=True, help="mm")
    ap.add_argument("--inclinaison", type=float, required=True, help="degrés sous l'horizontale")
    ap.add_argument("--roulis", type=float, default=0.0)
    ap.add_argument("--champ", default="66x41", help="texte de l'en-tête FOV")
    ap.add_argument("--premiere-frame", type=int, default=1)
    ap.add_argument("--derniere-frame", type=int, default=None)
    ap.add_argument("--n-vitesse", type=int, default=5)
    ap.add_argument("--sortie", required=True)
    args = ap.parse_args()

    t, mesures = lire(args.poses)
    images = sorted(t)
    if args.derniere_frame is not None:
        images = [i for i in images if i + 1 <= args.derniere_frame]
    connues = sorted(mesures)
    caps = dict(zip(connues, derouler([mesures[i][2] for i in connues])))

    poses, interpolees = {}, []
    for i in images:
        if i in mesures:
            poses[i] = (mesures[i][0], mesures[i][1], caps[i])
            continue
        avant = [k for k in connues if k < i][-args.n_vitesse:]
        apres = [k for k in connues if k > i][:args.n_vitesse]
        if not avant or not apres:
            continue                                   # pas d'extrapolation
        a, b = avant[-1], apres[0]
        pose = []
        for j, serie in enumerate((lambda k: mesures[k][0], lambda k: mesures[k][1], lambda k: caps[k])):
            v0 = vitesse(avant, [serie(k) for k in avant])
            v1 = vitesse(apres, [serie(k) for k in apres])
            corde = (serie(b) - serie(a)) / (b - a)
            v0, v1 = monotone(v0, corde), monotone(v1, corde)
            pose.append(hermite(i, a, b, serie(a), serie(b), v0, v1))
        poses[i] = tuple(pose)
        interpolees.append(i + args.premiere_frame)

    z = args.hauteur / 1000.0
    rot_x = 90.0 - args.inclinaison
    with open(args.sortie, "w", newline="") as f:
        f.write(f"# Camera FOV: {args.champ} degrees\n")
        f.write("# Poses mesurées par localisation sur le tapis (Robot'X, scripts/localiser_video.py)\n")
        f.write(f"# z, rot_x, rot_y : montage fixe de la caméra ({args.hauteur:g} mm, {args.inclinaison:g}° "
                f"sous l'horizontale), pas mesurés image par image\n")
        if MODELE:
            f.write(f"# Frames sans pose mesurée (caméra masquée), complétées par un modèle de mouvement "
                    f"ajusté sur les mesures : {plages([i + args.premiere_frame for i in MODELE if i in poses])}\n")
        if interpolees:
            f.write(f"# Frames interpolées (pas de pose mesurée) : {plages(interpolees)}\n")
        w = csv.writer(f)
        w.writerow(["frame", "x", "y", "z", "rot_x", "rot_y", "rot_z"])
        for i in sorted(poses):
            x, y, cap = poses[i]
            w.writerow([i + args.premiere_frame, f"{(x - 1500.0) / 1000.0:.6f}",
                        f"{(y - 1000.0) / 1000.0:.6f}", f"{z:.6f}", f"{rot_x:.6f}",
                        f"{-args.roulis:.6f}", f"{cap - 90.0:.6f}"])
    n_modele = len([i for i in MODELE if i in poses])
    print(f"{len(poses)} frames écrites dans {args.sortie} ; "
          f"{len(poses) - len(interpolees) - n_modele} mesurées, {n_modele} par modèle de mouvement, "
          f"{len(interpolees)} interpolées ({plages(interpolees) or 'aucune'})")


def plages(frames):
    if not frames:
        return ""
    out, debut, prec = [], frames[0], frames[0]
    for f in frames[1:] + [None]:
        if f is not None and f == prec + 1:
            prec = f
            continue
        out.append(f"{debut}-{prec}" if prec != debut else f"{debut}")
        if f is not None:
            debut = prec = f
    return ", ".join(out)


if __name__ == "__main__":
    main()
