"""
Tester la base roulante seule (Arduino + base_pilotee.ino), sans caméra.

Branche l'Arduino en USB (sur ton ordinateur ou sur le Pi), alimente les
moteurs, et ferme le moniteur série de l'IDE Arduino (il bloque le port).

  python -m scripts.tester_base --lister                  # quels ports série ?
  python -m scripts.tester_base --port /dev/ttyACM0       # les 8 mouvements, ROUES EN L'AIR
  python -m scripts.tester_base --port /dev/ttyACM0 --mesure-avance 1000   # au sol : 1 m tout droit
  python -m scripts.tester_base --port /dev/ttyACM0 --mesure-tour          # au sol : 1 tour sur place
  python -m scripts.tester_base --simulation              # sans matériel, pour voir le déroulé

Ports : Windows « COM3 », « COM4 »... ; sur le Pi « /dev/ttyACM0 » (ou
/dev/ttyUSB0 avec un clone CH340), avec python3 au lieu de python.
Ctrl+C arrête tout de suite (la liaison envoie « S », et le chien de garde de
l'Arduino freine de toute façon au bout de 200 ms).
"""

import argparse
import math
import time

from tapis.pilotage import LiaisonArduino, RobotSimule

R2 = math.sqrt(0.5)    # composante à 45° : vx = vy = v / √2 pour une vitesse v
PERIODE = 0.02          # consigne renvoyée 50 fois/s, comme piloter.py (chien de garde : 200 ms)

# Ce que chaque roue doit faire. « avant » = la roue tourne comme pour faire
# avancer le robot. Roues : AVG avant gauche, AVD avant droite, ARG arrière
# gauche, ARD arrière droite (prises du CNC Shield : voir base_pilotee.ino).
MOUVEMENTS = [
    ("avancer", (1, 0, 0), "AVG avant, AVD avant, ARG avant, ARD avant"),
    ("reculer", (-1, 0, 0), "AVG arrière, AVD arrière, ARG arrière, ARD arrière"),
    ("glisser à gauche", (0, 1, 0), "AVG arrière, AVD avant, ARG avant, ARD arrière"),
    ("glisser à droite", (0, -1, 0), "AVG avant, AVD arrière, ARG arrière, ARD avant"),
    # Diagonales : seules deux roues tournent (√2 fois plus vite que le robot),
    # les deux autres restent immobiles. Au sol, le robot doit partir à 45°
    # sans tourner : bon test du montage des roues et des tables de l'Arduino.
    ("diagonale avant-gauche", (R2, R2, 0), "AVG immobile, AVD avant, ARG avant, ARD immobile"),
    ("diagonale avant-droite", (R2, -R2, 0), "AVG avant, AVD immobile, ARG immobile, ARD avant"),
    ("pivoter à gauche (vu de dessus : sens inverse des aiguilles d'une montre)", (0, 0, 1),
     "AVG arrière, AVD avant, ARG arrière, ARD avant"),
    ("pivoter à droite", (0, 0, -1), "AVG avant, AVD arrière, ARG avant, ARD arrière"),
]


def tenir(robot, vx, vy, w, duree, simulation):
    """Envoie la même consigne pendant `duree` secondes ; renvoie le chemin
    réellement commandé par l'Arduino (après ses rampes) : mm et degrés."""
    distance = angle = 0.0
    t0 = t_prec = time.monotonic()
    while time.monotonic() - t0 < duree:
        robot.envoyer(vx, vy, w)
        time.sleep(PERIODE)
        t = time.monotonic()
        if simulation:
            robot.avancer(t)
        v = robot.vitesse_reelle()
        distance += math.hypot(v[0], v[1]) * (t - t_prec)
        angle += math.degrees(v[2]) * (t - t_prec)
        t_prec = t
    return distance, angle


def freiner(robot, simulation):
    """Envoie « S » jusqu'à l'arrêt complet ; renvoie le chemin parcouru pendant le freinage."""
    distance = angle = 0.0
    t_prec = time.monotonic()
    for _ in range(int(3.0 / PERIODE)):
        robot.arreter()
        time.sleep(PERIODE)
        t = time.monotonic()
        if simulation:
            robot.avancer(t)
        v = robot.vitesse_reelle()
        distance += math.hypot(v[0], v[1]) * (t - t_prec)
        angle += math.degrees(v[2]) * (t - t_prec)
        t_prec = t
        if v == (0.0, 0.0, 0.0) or v == (0, 0, 0):
            break
    return distance, angle


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--lister", action="store_true", help="affiche les ports série et s'arrête")
    ap.add_argument("--simulation", action="store_true", help="robot simulé (aucun matériel)")
    ap.add_argument("--vitesse", type=float, default=100.0, help="mm/s pour les translations")
    ap.add_argument("--rotation", type=float, default=0.5, help="rad/s pour les pivots")
    ap.add_argument("--duree", type=float, default=2.0, help="secondes par mouvement")
    ap.add_argument("--mesure-avance", type=float, metavar="MM", help="au sol : avance de MM puis s'arrête")
    ap.add_argument("--mesure-tour", action="store_true", help="au sol : un tour complet sur place")
    args = ap.parse_args()

    if args.lister:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f"{p.device:20s} {p.description}")
        return

    if args.simulation:
        robot = RobotSimule((1500.0, 1000.0, 0.0))
        robot.avancer(time.monotonic())
    else:
        robot = LiaisonArduino(args.port)
        for m in robot.messages:
            print("Arduino :", m)
        if not robot.pret.is_set():
            print("Pas de réponse de l'Arduino : vérifie le port, le téléversement de base_pilotee.ino, "
                  "et que le moniteur série de l'IDE est fermé.")
            return

    sim = args.simulation
    try:
        if args.mesure_avance:
            d_voulue = args.mesure_avance
            print(f"Avance de {d_voulue:.0f} mm à {args.vitesse:.0f} mm/s. Marque la position de départ au sol.")
            input("Entrée pour démarrer...")
            # Avec des rampes symétriques, le chemin = vitesse × durée de la consigne.
            d1, _ = tenir(robot, args.vitesse, 0, 0, d_voulue / args.vitesse, sim)
            d2, _ = freiner(robot, sim)
            print(f"Chemin commandé d'après l'Arduino : {d1 + d2:.0f} mm.")
            print("Mesure au mètre la distance réellement parcourue (M mm). Si M est différent :")
            print(f"  nouveau DIAMETRE_MM = DIAMETRE_MM actuel × M / {d1 + d2:.0f}   (puis re-téléverser)")
            return
        if args.mesure_tour:
            print(f"Un tour sur place vers la gauche à {args.rotation:.2f} rad/s. Marque le cap de départ "
                  "(un trait au sol dans l'axe du robot).")
            input("Entrée pour démarrer...")
            _, a1 = tenir(robot, 0, 0, args.rotation, 2 * math.pi / args.rotation, sim)
            _, a2 = freiner(robot, sim)
            print(f"Rotation commandée d'après l'Arduino : {a1 + a2:.0f}°.")
            print("Regarde de combien de degrés le robot a vraiment tourné (A°, par exemple 350 s'il manque "
                  "10°, 370 s'il dépasse). Si A est différent :")
            print(f"  nouveau L_MM = L_MM actuel × {a1 + a2:.0f} / A   (puis re-téléverser)")
            return

        print("ROUES EN L'AIR. Pour chaque mouvement, regarde le sens de chaque roue.")
        for nom, (sx, sy, sw), attendu in MOUVEMENTS:
            input(f"\nEntrée → {nom} pendant {args.duree:.0f} s")
            print(f"  attendu : {attendu}")
            tenir(robot, sx * args.vitesse, sy * args.vitesse, sw * args.rotation, args.duree, sim)
            freiner(robot, sim)
            if sim:
                print(f"  (simulation) pose : {tuple(round(v, 1) for v in robot.pose_vraie)}")
        print("\nSi une roue tourne à l'envers dans TOUS les mouvements : inverse sa case dans INVERSE[].")
        print("Au sol, en diagonale, le robot doit partir à 45° sans tourner. Sinon : montage des roues ou tables "
              "GAUCHE / PIVOT_G de l'Arduino à revoir (filme-le).")
        print("Si les mouvements sont mélangés (glisse au lieu de pivoter...) : vérifie quel moteur est branché "
              "sur X, Y, Z, A.")
    except KeyboardInterrupt:
        print("\nInterrompu.")
    finally:
        robot.arreter()
        time.sleep(0.1)


if __name__ == "__main__":
    main()
