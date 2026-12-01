"""
Localisation EN DIRECT sur le Raspberry Pi : la caméra filme le tapis, la
pose est calculée en continu et affichée sur une page web.

Ce que fait le script :
  1. lance rpicam-vid (mise au point et temps de pose fixes) qui envoie les
     images brutes (YUV420) dans un tuyau ; un fil d'exécution les lit sans
     arrêt et ne garde que la plus récente (pas de retard qui s'accumule) ;
  2. la boucle principale localise la plus récente (tapis/suivi.py :
     recherche globale au départ, puis fenêtre autour de la dernière pose) ;
  3. une page web (http://<adresse-du-pi>:8000) montre l'image caméra avec
     les points reconnus et la carte avec le robot, rafraîchie ~5 fois/s ;
     http://<adresse-du-pi>:8000/pose.json donne la dernière pose ;
  4. le terminal affiche la pose, la fréquence et le temps de calcul ;
  5. à l'arrêt (Ctrl+C) : journal poses_direct.csv et resume_direct.json.

Pas encore d'odométrie : l'estimation de départ est la dernière pose
prolongée à vitesse constante. L'OTOS et le filtre de Kalman viendront à
l'étape 6.

Usage sur le Pi (depuis le dossier localisation_tapis) :
  python3 -m scripts.localiser_direct --hauteur 350 --inclinaison 30
  python3 -m scripts.localiser_direct --camera donnees/camera_calibree.json --hauteur 352 --inclinaison 29.4
Test sans caméra (une vidéo jouée en temps réel à la place de rpicam-vid) :
  python3 -m scripts.localiser_direct --hauteur 350 --inclinaison 30 --taille 1920x1080 \
      --commande "ffmpeg -v error -re -i sim.mkv -f rawvideo -pix_fmt yuv420p -"
"""

import argparse
import csv
import json
import os
import shlex
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from tapis.affichage import COULEUR_ETAT, bandeau, carte_couleur, dessiner_carte, points_inliers_camera
from tapis.camera import Montage, charger_camera
from tapis.carte import charger_carte_grille
from tapis.flux import Flux, commande_rpicam
from tapis.localisation import Localisateur
from tapis.suivi import Suiveur

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
VUE_CAM = (640, 360)          # taille de l'image caméra sur la page web
RAFRAICHISSEMENT_WEB_S = 0.2  # 5 images/s sur la page : assez pour suivre, peu coûteux


# --------------------------------------------------------------- page web
class Diffusion:
    """Dernière image JPEG et dernière pose, partagées avec le serveur web."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg, self.numero, self.pose = None, 0, {}

    def publier(self, jpeg, pose):
        with self.cond:
            self.jpeg, self.pose = jpeg, pose
            self.numero += 1
            self.cond.notify_all()

    def attendre(self, numero_vu):
        with self.cond:
            self.cond.wait_for(lambda: self.numero > numero_vu, timeout=5)
            return self.jpeg, self.numero


PAGE = """<!doctype html><html lang="fr"><head><meta charset="utf-8">
<title>Localisation tapis - direct</title>
<style>body{font-family:sans-serif;margin:0;background:#111;color:#ddd}
img{width:100%;display:block}p{margin:6px 10px;font-size:14px}</style></head>
<body><img src="/flux.mjpg" alt="Image caméra et carte"><p>Pose brute : <a href="/pose.json" style="color:#8cf">/pose.json</a></p></body></html>"""


def serveur_web(diffusion, port):
    class Gestionnaire(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/":
                corps = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(corps)))
                self.end_headers()
                self.wfile.write(corps)
            elif self.path == "/pose.json":
                corps = json.dumps(diffusion.pose, ensure_ascii=False).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(corps)))
                self.end_headers()
                self.wfile.write(corps)
            elif self.path == "/flux.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=image")
                self.end_headers()
                vu = 0
                try:
                    while True:
                        jpeg, vu = diffusion.attendre(vu)
                        if jpeg is None:
                            continue
                        self.wfile.write(b"--image\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

    srv = ThreadingHTTPServer(("0.0.0.0", port), Gestionnaire)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def composer(fond, image, etape, loc, trajet, hz, ms):
    """Image de la page : caméra (points reconnus en vert) + carte."""
    h, w = image.shape
    cam = cv2.cvtColor(cv2.resize(image, VUE_CAM, interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
    if etape.accepte:
        for a, b in points_inliers_camera(loc, etape.resultat):
            cv2.circle(cam, (int(a * VUE_CAM[0] / w), int(b * VUE_CAM[1] / h)), 3, (60, 220, 60), -1)
    gauche = np.zeros((fond.shape[0], VUE_CAM[0], 3), np.uint8)
    gauche[:VUE_CAM[1]] = cam
    couleur = COULEUR_ETAT[etape.etat]
    lignes = [(f"pose {etape.etat} ({etape.mode})", couleur),
              (f"{etape.resultat.n_inliers if etape.accepte else 0} inliers", (255, 255, 255)),
              (f"{hz:4.1f} poses/s, calcul {ms:4.0f} ms", (255, 255, 255))]
    if etape.pose is not None:
        x, y, c = etape.pose
        lignes.insert(0, (f"x {x:6.0f}  y {y:6.0f} mm  cap {c:+6.1f} deg", couleur))
    zone = gauche[VUE_CAM[1]:]
    bandeau(zone, lignes)
    carte = dessiner_carte(fond, trajet, etape.pose, loc.redresseur.empreinte_robot, etape.etat)
    return np.hstack([gauche, carte])


# --------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hauteur", type=float, required=True, help="hauteur de l'objectif au-dessus du tapis (mm)")
    ap.add_argument("--inclinaison", type=float, required=True, help="degrés sous l'horizontale")
    ap.add_argument("--roulis", type=float, default=0.0)
    ap.add_argument("--retourner", action="store_true", help="caméra montée à l'envers : image tournée de 180°")
    ap.add_argument("--camera-x", type=float, default=0.0, help="mm, devant le centre du robot")
    ap.add_argument("--camera-y", type=float, default=0.0, help="mm, à gauche du centre du robot")
    ap.add_argument("--connecteur", type=int, default=0, help="connecteur caméra du Pi 5 : 0 ou 1")
    ap.add_argument("--camera", default="pi_camera_3", help="nom (pi_camera_3, pi_camera_3_wide) ou calibration .json")
    ap.add_argument("--taille", default="1152x648", help="taille des images traitées (largeur multiple de 64)")
    ap.add_argument("--images-par-seconde", type=int, default=30)
    ap.add_argument("--mise-au-point", type=float, default=1.4, help="dioptries (1/distance en m)")
    ap.add_argument("--exposition-us", type=int, default=4000, help="temps de pose (µs)")
    ap.add_argument("--depart", type=float, nargs=3, metavar=("X", "Y", "CAP"),
                    help="pose de départ connue (sinon recherche dans toute la carte)")
    ap.add_argument("--commande", help="commande qui remplace rpicam-vid (tests sans caméra)")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--pdf", help="PDF du tapis pour une carte en couleur sur la page web")
    ap.add_argument("--duree", type=float, help="s'arrêter après N secondes")
    ap.add_argument("--sortie", default=os.path.join(DONNEES, "direct"))
    args = ap.parse_args()
    os.makedirs(args.sortie, exist_ok=True)
    cv2.setNumThreads(2)        # 2 cœurs pour la localisation, 2 pour le reste du robot

    largeur, hauteur = (int(v) for v in args.taille.lower().split("x"))
    cam = charger_camera(args.camera)
    if (cam.largeur, cam.hauteur) != (largeur, hauteur):
        cam = cam.redimensionnee(largeur, hauteur)
    montage = Montage(hauteur_mm=args.hauteur, inclinaison_deg=args.inclinaison, roulis_deg=args.roulis,
                      x_mm=args.camera_x, y_mm=args.camera_y)
    print("Préparation (carte, points, table de redressement)...", flush=True)
    loc = Localisateur(charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png")), cam, montage,
                       dossier_cache=DONNEES)
    suiveur = Suiveur(loc, pose_initiale=tuple(args.depart) if args.depart else None, garder_debug=True)
    fond = (carte_couleur(args.pdf) if args.pdf else
            cv2.cvtColor(cv2.resize(loc.carte, (810, 540)), cv2.COLOR_GRAY2BGR))

    diffusion = Diffusion()
    serveur_web(diffusion, args.port)
    commande = shlex.split(args.commande) if args.commande else commande_rpicam(largeur, hauteur, args.images_par_seconde, args.mise_au_point, args.exposition_us, camera=args.connecteur)
    flux = Flux(commande, largeur, hauteur)
    flux.start()
    print(f"Page web : http://<adresse-du-pi>:{args.port}   (Ctrl+C pour arrêter)", flush=True)

    journal, trajet, temps_calcul, instants = [], [], [], []
    vu, t_debut, t_affichage, t_terminal = 0, time.monotonic(), 0.0, 0.0
    try:
        while args.duree is None or time.monotonic() - t_debut < args.duree:
            arrivee = flux.suivante(vu)
            if arrivee is None:
                if flux.fini:
                    print("Le flux caméra s'est arrêté.")
                    break
                continue
            image, t_image, numero = arrivee
            if args.retourner:
                image = cv2.rotate(image, cv2.ROTATE_180)
            images_sautees = numero - vu - 1
            vu = numero
            t0 = time.perf_counter()
            e = suiveur.traiter(image, t_image)
            ms = (time.perf_counter() - t0) * 1000
            temps_calcul.append(ms)
            instants.append(time.monotonic())
            trajet.append(e.pose if e.accepte else None)
            trajet = trajet[-600:]
            hz = (len(instants[-20:]) - 1) / max(instants[-1] - instants[-20:][0], 1e-6) if len(instants) > 1 else 0.0
            xyc = [f"{e.pose[0]:.1f}", f"{e.pose[1]:.1f}", f"{e.pose[2]:.2f}"] if e.pose else ["", "", ""]
            journal.append([round(t_image - t_debut, 3), numero, images_sautees, *xyc,
                            e.resultat.n_inliers if e.accepte else 0, e.etat, e.mode, f"{ms:.1f}"])

            maintenant = time.monotonic()
            if maintenant - t_affichage >= RAFRAICHISSEMENT_WEB_S:
                t_affichage = maintenant
                vue = composer(fond, image, e, loc, trajet, hz, ms)
                ok, jpeg = cv2.imencode(".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 75])
                pose = {"t": round(t_image - t_debut, 3), "etat": e.etat, "mode": e.mode,
                        "inliers": e.resultat.n_inliers if e.accepte else 0,
                        "poses_par_seconde": round(hz, 1), "calcul_ms": round(ms, 1)}
                if e.pose:
                    pose.update(x_mm=round(e.pose[0], 1), y_mm=round(e.pose[1], 1), cap_deg=round(e.pose[2], 2))
                diffusion.publier(jpeg.tobytes() if ok else None, pose)
            if maintenant - t_terminal >= 0.5:
                t_terminal = maintenant
                p = (f"x {e.pose[0]:7.1f}  y {e.pose[1]:7.1f}  cap {e.pose[2]:+7.2f}°"
                     if e.pose else "pose inconnue" + " " * 26)
                print(f"t {t_image - t_debut:6.1f} s | {p} | {e.etat:9s} {e.mode:8s} | "
                      f"{e.resultat.n_inliers if e.accepte else 0:4d} inliers | {ms:5.1f} ms | {hz:4.1f} poses/s",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        flux.arreter()

    with open(os.path.join(args.sortie, "poses_direct.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "image", "images_sautees", "x_mm", "y_mm", "cap_deg", "inliers", "etat", "recherche", "calcul_ms"])
        w.writerows(journal)
    duree = (instants[-1] - instants[0]) if len(instants) > 1 else 0.0
    resume = {
        "duree_s": round(duree, 1),
        "images_recues": flux.numero,
        "images_traitees": len(journal),
        "images_camera_par_s": round(flux.numero / max(time.monotonic() - t_debut, 1e-6), 1),
        "poses_par_s": round((len(journal) - 1) / duree, 1) if duree else None,
        "part_mesuree": round(sum(l[7] == "mesurée" for l in journal) / max(1, len(journal)), 3),
        "calcul_ms": {"moyenne": round(float(np.mean(temps_calcul)), 1) if temps_calcul else None,
                      "p95": round(float(np.percentile(temps_calcul, 95)), 1) if temps_calcul else None},
        "recherches_globales_reussies": suiveur.n_globales,
        "taille": [largeur, hauteur], "camera": args.camera,
        "montage": {"hauteur_mm": args.hauteur, "inclinaison_deg": args.inclinaison, "roulis_deg": args.roulis},
    }
    with open(os.path.join(args.sortie, "resume_direct.json"), "w") as f:
        json.dump(resume, f, indent=1, ensure_ascii=False)
    print(json.dumps(resume, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
