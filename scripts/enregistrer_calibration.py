"""
Enregistrer une séquence de calibration : le robot roule tout seul sur le
tapis pendant ~40 s et on garde les images de chaque caméra et les vitesses
appliquées par l'Arduino. Le calcul se fait ensuite avec
scripts/calibrer_en_roulant.py (sur le Pi ou sur l'ordinateur).

Séquence (lente, pour des images nettes) :
  arrêt 1,5 s ; avance 500 mm ; arrêt ; tour complet sur place vers la
  gauche ; arrêt ; recul 500 mm ; arrêt ; crabe de 400 mm vers la gauche
  (le robot glisse sur le côté sans tourner) ; arrêt ; crabe de 400 mm vers
  la droite ; arrêt.
L'aller-retour en crabe sert à mesurer combien le robot glisse sur le côté
(facteur_crabe de config/roues.json) : sur le vrai robot, il ne fait
qu'environ 80 % du crabe que l'Arduino croit faire.
Place le robot au centre de la table, avant tourné vers le côté bleu
(pose 1500, 1000, 0), à 10 cm et 10° près. Il lui faut 60 cm libres devant
et 50 cm libres sur sa gauche.

Les caméras enregistrées sont celles de config/cameras.json (connecteurs 0
et 1). Leur montage n'a pas besoin d'être juste : les images sont gardées
brutes, telles que le capteur les donne, et scripts/calibrer_en_roulant.py
mesure tout (hauteur, inclinaison, image à l'envers, direction regardée...)
avec les tags ArUco du tapis.

Sur le Pi (Arduino base_pilotee) :
  python3 -m scripts.enregistrer_calibration --port /dev/ttyACM0 --sortie donnees/calibration/essai1
En simulation, avec des caméras « vraies » montées autrement que ce que dit
config/cameras.json (pour vérifier que la calibration les retrouve) :
  python -m scripts.enregistrer_calibration --simulation --cameras-vraies config/simulation_cameras_vraies.json

Sorties dans le dossier --sortie : une image PNG par caméra environ 6 fois
par seconde (<camera>/NNNN.png), images.csv (instant, phase, caméra,
fichier), vitesses.csv (vitesse appliquée, 50 fois/s), sequence.json.
"""

import argparse
import csv
import json
import math
import os
import shutil
import time

import cv2

from tapis.config_cameras import charger_cameras

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
CONFIG_CAMERAS = os.path.join(os.path.dirname(__file__), "..", "config", "cameras.json")
PERIODE = 0.02                  # consignes 50 fois/s (chien de garde de l'Arduino : 200 ms)
IMAGES_PAR_S = 6.0
V = 100.0                       # mm/s : 0,4 mm de flou de bougé avec 4 ms de temps de pose
W = 0.4                         # rad/s
DISTANCE = 500.0                # mm
ARRET = 1.5                     # s
# Crabe : plus vite que la ligne droite. Seuls les arrêts avant et après
# servent à la mesure (pas les images en mouvement), et sur les matchs du
# 03/12/2026 le glissement est à peu près le même de 75 à 600 mm/s (0,78 à 0,83).
V_CRABE = 150.0                 # mm/s
DISTANCE_CRABE = 400.0          # mm
# Rampes des consignes, faites ici : celles de l'Arduino jusqu'au 08/12/2026.
# Depuis, l'Arduino accélère à 2 000 mm/s² (c'est piloter qui règle
# l'accélération des matchs) ; la calibration garde ses démarrages doux, sans
# glissement ni décrochage, pour que ses mesures restent comparables.
RAMPE_MM_S2 = 500.0
RAMPE_RAD_S2 = 4.0


def sequence():
    """(nom, vx, vy, w, durée). Les rampes (RAMPE_MM_S2, RAMPE_RAD_S2),
    symétriques, gardent la distance et l'angle : vitesse × durée."""
    return [("arret0", 0, 0, 0, ARRET),
            ("avance", V, 0, 0, DISTANCE / V), ("arret1", 0, 0, 0, ARRET),
            ("rotation", 0, 0, W, 2 * math.pi / W), ("arret2", 0, 0, 0, ARRET),
            ("recul", -V, 0, 0, DISTANCE / V), ("arret3", 0, 0, 0, ARRET),
            ("crabe_gauche", 0, V_CRABE, 0, DISTANCE_CRABE / V_CRABE), ("arret4", 0, 0, 0, ARRET),
            ("crabe_droite", 0, -V_CRABE, 0, DISTANCE_CRABE / V_CRABE), ("arret5", 0, 0, 0, ARRET)]


def rampe(actuelle, cible, dt):
    """Consigne qui va de `actuelle` vers `cible` à RAMPE_MM_S2 (sur le vecteur
    vitesse, comme l'Arduino : la direction est gardée) et RAMPE_RAD_S2."""
    dvx, dvy = cible[0] - actuelle[0], cible[1] - actuelle[1]
    n, pas = math.hypot(dvx, dvy), RAMPE_MM_S2 * dt
    vx, vy = (cible[0], cible[1]) if n <= pas else (actuelle[0] + dvx * pas / n, actuelle[1] + dvy * pas / n)
    dw = max(-RAMPE_RAD_S2 * dt, min(RAMPE_RAD_S2 * dt, cible[2] - actuelle[2]))
    return vx, vy, actuelle[2] + dw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", default=CONFIG_CAMERAS)
    ap.add_argument("--simulation", action="store_true")
    ap.add_argument("--cameras-vraies", help="simulation : caméras réellement montées (sinon --cameras)")
    ap.add_argument("--sim-glissement", type=float, nargs=3, metavar=("AVANT", "CRABE", "ROTATION"),
                    help="simulation : part du déplacement perdue par les roues (défaut 0.04 0.10 0.06 ; "
                         "le vrai robot du 03/12/2026 : 0 0.21 0)")
    ap.add_argument("--depart", type=float, nargs=3, default=(1500.0, 1000.0, 0.0), metavar=("X", "Y", "CAP"))
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--taille", default="1152x648")
    ap.add_argument("--mise-au-point", type=float, default=1.4)
    ap.add_argument("--exposition-us", type=int, default=4000)
    ap.add_argument("--sortie", default=os.path.join(DONNEES, "calibration", "essai"))
    args = ap.parse_args()

    largeur, hauteur = (int(v) for v in args.taille.lower().split("x"))
    cameras = charger_cameras(args.cameras)
    if os.path.exists(args.sortie):
        shutil.rmtree(args.sortie)
    for c in cameras:
        os.makedirs(os.path.join(args.sortie, c.nom))

    if args.simulation:
        from tapis.carte import charger_gris
        from tapis.pilotage import RobotSimule
        from tapis.simulation import SimulateurVue
        vraies = charger_cameras(args.cameras_vraies or args.cameras)
        gris = charger_gris(os.path.join(DONNEES, "carte_0.5mm.png"))
        sims = [SimulateurVue(gris, 0.5, v.modele_camera(largeur, hauteur), v.montage, surechantillonnage=2)
                for v in vraies]
        robot = RobotSimule(tuple(args.depart),
                            **({"glissement": tuple(args.sim_glissement)} if args.sim_glissement else {}))
        horloge = [0.0]                          # temps simulé : pas besoin d'attendre

        def maintenant():
            return horloge[0]

        def attendre(dt):
            horloge[0] += dt
            robot.avancer(horloge[0])

        def images():
            # Caméra « vraie » montée à l'envers : le capteur donne l'image tournée de 180°.
            return [(c, cv2.rotate(im, cv2.ROTATE_180) if v.retourner else im, horloge[0])
                    for c, v, im in ((c, v, sim.rendre(robot.pose_vraie)) for c, v, sim in zip(cameras, vraies, sims))]
    else:
        from tapis.flux import Flux, commande_rpicam
        from tapis.pilotage import LiaisonArduino
        robot = LiaisonArduino(args.port)
        if not robot.pret.is_set():
            print("Pas de réponse de l'Arduino (port ? base_pilotee.ino ? moniteur série fermé ?)")
            return
        flux = []
        for c in cameras:
            f = Flux(commande_rpicam(largeur, hauteur, 30, args.mise_au_point, args.exposition_us, camera=c.index),
                     largeur, hauteur)
            f.start()
            flux.append(f)
        vus = [0] * len(cameras)
        for k, f in enumerate(flux):                # première image de chaque caméra
            r = f.suivante(0, delai=5.0)
            if r is None:
                print(f"La caméra {cameras[k].nom} (connecteur {cameras[k].index}) ne donne pas d'image.")
                return
        maintenant = time.monotonic

        def attendre(dt):
            time.sleep(dt)

        def images():
            sortie = []
            for k, (c, f) in enumerate(zip(cameras, flux)):
                r = f.suivante(vus[k], delai=0.1)
                if r is None:
                    continue
                im, t, vus[k] = r
                sortie.append((c, im, t))       # image brute : la calibration détecte si elle est à l'envers
            return sortie

    phases, lignes_images, lignes_vitesses = [], [], []
    numero = {c.nom: 0 for c in cameras}
    print("Le robot va rouler seul pendant ~40 s : en avant, un tour sur place, en arrière, puis 40 cm sur sa "
          "gauche et retour. Main près de l'arrêt d'urgence. Ctrl+C arrête tout.")
    if not args.simulation:
        input("Entrée pour démarrer...")
    t_image = -1.0
    consigne = (0.0, 0.0, 0.0)
    try:
        for nom, vx, vy, w, duree in sequence():
            t0 = maintenant()
            phases.append({"nom": nom, "debut": t0, "vx": vx, "vy": vy, "w": w})
            print(f"  {nom}", flush=True)
            while maintenant() - t0 < duree:
                consigne = rampe(consigne, (vx, vy, w), PERIODE)
                if any(consigne):
                    robot.envoyer(*consigne)
                else:
                    robot.arreter()
                attendre(PERIODE)
                t = maintenant()
                lignes_vitesses.append([round(t, 4)] + [round(v, 4) for v in robot.vitesse_reelle()])
                if t - t_image >= 1.0 / IMAGES_PAR_S:
                    t_image = t
                    for c, im, t_im in images():
                        fichier = f"{c.nom}/{numero[c.nom]:04d}.png"
                        cv2.imwrite(os.path.join(args.sortie, fichier), im)
                        numero[c.nom] += 1
                        lignes_images.append([round(t_im, 4), nom, c.nom, fichier])
            phases[-1]["fin"] = maintenant()
    except KeyboardInterrupt:
        print("Interrompu : séquence incomplète.")
    finally:
        robot.arreter()
        if not args.simulation:
            time.sleep(0.2)
            for f in flux:
                f.arreter()

    with open(os.path.join(args.sortie, "images.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["t", "phase", "camera", "fichier"]] + lignes_images)
    with open(os.path.join(args.sortie, "vitesses.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["t", "vx", "vy", "w"]] + lignes_vitesses)
    # phases_prevues : ce que la séquence devait faire, pour que le calcul sache
    # si l'aller-retour en crabe était prévu (il ne l'était pas avant le 03/12/2026).
    meta = {"depart": list(args.depart), "taille": args.taille, "simulation": args.simulation, "images_brutes": True,
            "cameras": [c.en_dict() for c in cameras], "phases_prevues": [p[0] for p in sequence()],
            "phases": phases}
    if args.simulation:
        meta["cameras_vraies"] = [v.en_dict() for v in vraies]
        meta["glissement_simule"] = list(robot.glissement)
    with open(os.path.join(args.sortie, "sequence.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=1, ensure_ascii=False)
    print(f"{len(lignes_images)} images enregistrées dans {args.sortie}")


if __name__ == "__main__":
    main()
