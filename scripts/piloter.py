"""
Pilotage du robot depuis une page web : clic sur la carte -> le robot y va.

Sur le Raspberry Pi du robot (caméras décrites dans config/cameras.json) :
  python3 -m scripts.piloter --depart 1500 1000 0
puis ouvrir http://<adresse-du-pi>:8000 sur l'ordinateur (même Wi-Fi).

Sans matériel, sur l'ordinateur (robot simulé, caméras simulées, vraie
localisation dans la boucle) :
  python -m scripts.piloter --simulation --depart 300 1000 0
puis ouvrir http://localhost:8000. Une seule caméra :
  python -m scripts.piloter --simulation --depart 300 1000 0 --cameras config/camera_avant_seule.json

Ce qui tourne en parallèle :
  - localisation : à chaque tour, la dernière image de chaque caméra est
    localisée (les caméras en parallèle, une par cœur du processeur), puis
    les caméras qui ont réussi sont fusionnées en une seule pose
    (tapis/fusion.py), datée de l'instant de la PRISE DE VUE (heure du
    capteur, tapis/flux.py). Le filtre de Kalman (tapis/kalman.py) revient à
    cet instant, y pondère la pose caméra avec l'odométrie selon la
    confiance de chacune, puis rejoue les vitesses reçues depuis ;
  - commande (50 fois/s) : l'estimation avance avec la vitesse réellement
    appliquée par l'Arduino ; si une cible est donnée, le régulateur calcule
    la vitesse à envoyer (en ligne droite, dans n'importe quelle direction :
    la base mecanum se déplace aussi en crabe et en diagonale, en tournant
    en même temps si le cap d'arrivée est différent). Si aucune caméra ne
    donne de pose, le robot continue « à l'estime » (avec les seuls pas
    moteurs), lentement, sur au plus 400 mm et 90° ; au-delà il se considère
    perdu, tourne sur place pour que la caméra avant regarde le centre de la
    table (là, la localisation réussit à 100 % en simulation), puis reprend
    sa route ;
  - cap d'arrivée : un simple clic choisit le cap le plus proche du cap
    actuel pour lequel au moins une caméra se localise à l'arrivée (carte de
    localisabilité, scripts/carte_localisabilite.py) ;
  - page web : carte, robot, cible, images des caméras, bouton STOP ;
  - partie simulée (--jeu jaune|bleu, dossier jeu/) : pierres et robot
    adverse virtuels sur la carte, le robot construit tout le château (19
    pierres, 89 points avec le retour) sans jamais traverser une pierre ni
    l'adversaire (que l'on déplace à la souris sur la page). La partie
    donne des chemins entiers, que le robot suit sans s'arrêter aux points
    de passage (tapis/pilotage.py, ConduiteChemin) ; une garde vérifie
    chaque consigne avant de l'envoyer à l'Arduino. Le château complet en
    moins de 100 s demande la vitesse max à 600 mm/s (--vmax 600, ou le
    curseur de la page).
Vitesse et accélération (08/12/2026) : --vmax jusqu'à 1 000 mm/s, mais
aucune roue ne dépasse --roue-max (700 mm/s par défaut : au-delà les moteurs
décrochent) ; le robot ralentit alors en gardant sa direction, donc tout droit
il va à ~690 mm/s, en crabe ~490, en diagonale ~410. Accélération --accel
(800 mm/s² par défaut, 400 avant le 08/12) et freinage prévu --freinage (les
trois quarts de --accel par défaut), réglables aussi en direct sur la page.
Jamais plus que ce que la rampe de l'Arduino laisse faire : il l'annonce au
démarrage (« PRET base_pilotee accel=2000 ... ») ; un ancien programme, qui
n'annonce rien, est supposé à 500 mm/s², et un avertissement s'affiche (dans
le terminal et en rouge sur la page) tant qu'il n'est pas retéléversé.
Caméras stabilisées par logiciel (tapis/stabilisation.py) : inclinaison et
roulis mesurés à chaque image, notés dans journal_cameras.csv.
Sans consigne (pas de cible, STOP, programme arrêté), l'Arduino freine seul
au bout de 200 ms et coupe les moteurs au bout de 2 s.

Journaux : chaque lancement écrit dans un dossier neuf, jamais écrasé
(tapis/essais.py), par exemple donnees/pilotage/2026-12-07_09h12m05_bleu/ :
infos.json dès le départ (options, version du code, calibration), puis
journal_pilotage.csv, journal_cameras.csv, arrivees.json et partie.json
complétés toutes les SAUVEGARDE_S secondes (depuis le 08/12/2026 : un match
a été perdu, Pi éteint avant Ctrl+C), et à l'arrêt resume.json en dernier.
Une coupure ne perd plus que les dernières secondes. Avec --jeu, chaque
nouveau match (« Démarrer » sur la page) ouvre un nouveau dossier : le match
d'avant y est terminé (resume.json) comme par un Ctrl+C.
--nom ajoute un mot au nom du dossier ; --sortie choisit le dossier (s'il
contient déjà un essai, un dossier daté à côté).
Sur le PC, scripts/rapatrier_pi.py les copie dans CodePi/retours_pi/ et
scripts/tableau_essais.py en fait un tableau, une ligne par essai.

Simulation réaliste (valeurs par défaut) : chaque image montre le robot tel
qu'il était --sim-retard secondes plus tôt, les deux caméras ne prennent pas
leurs images au même instant, un tour de localisation dure au moins
--sim-periode (comme sur le Pi), et les poses caméra tremblent en roulant
(--sim-bruit, vibrations). --sim-horodatage reception reproduit l'ancien
défaut (image datée à sa réception), --estimateur simple l'ancien estimateur.
Le PC, qui dessine aussi les images, localise moins souvent que le Pi (3 fois
par seconde contre 15) : en simulation, le robot ne se croit « à l'estime »
(150 mm/s au plus) que si les poses manquent depuis aussi longtemps que sur le
Pi (POSE_ATTENDUE_PI_S, 09/12/2026). Une seule simulation à la fois : une
seconde sur le même --port-web est refusée.
"""

import argparse
import copy
import csv
import datetime
import json
import math
import os
import random
import shlex
import signal
import sys
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from jeu.table2027 import CARRIERES
from tapis import parametres as P
from tapis.affichage import carte_couleur, points_inliers_camera
from tapis.carte import charger_carte_grille, charger_gris
from tapis.config_cameras import charger_cameras
from tapis.deblocage import Deblocage
from tapis.essais import calibration_utilisee, choisir_dossier, ecrire_json, infos_essai, mode_essai
from tapis.fusion import composer, ecart_poses, fusionner, inverser
from tapis.kalman import FiltreKalman, bruit_mesure
from tapis.localisabilite import CarteLocalisabilite
from tapis.localisation import Localisateur
from tapis.pilotage import (MARGE_FREINAGE, AllerAuPoint, ConduiteChemin, EstimateurPose, LiaisonArduino, RobotSimule,
                             acceleration_permise)
from tapis.reperes import ecart_angle_deg
from tapis.roues import CHEMIN_ROUES, RouesCorrigees, charger_roues, constante_ino
from tapis.suivi import INLIERS_MIN_RECHERCHE_GLOBALE, SAUT_MAX_DEG, SAUT_MAX_MM

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
PAGE = os.path.join(os.path.dirname(__file__), "..", "tapis", "interface_pilotage.html")
FREQUENCE_COMMANDE = 50.0
SAUVEGARDE_S = 5.0                # journaux complétés sur la carte SD toutes les 5 s
VMAX_PAGE = 1000.0                # mm/s : plus haut que --roue-max ne sert qu'en ligne droite
ACCEL_PAGE = 2000.0               # mm/s² : la rampe de l'Arduino (ACCEL_MM_S2) ; limitée encore par
                                  # ce que l'Arduino annonce (Pilote.accel_limite)
# Âge de la dernière pose caméra, compté depuis la PRISE DE VUE (avant le
# 01/12/2026 : depuis la réception, d'où 0,4 au lieu de 0,3). Sur le Pi, une
# pose a ~0,1–0,2 s quand la suivante arrive. Plus vieille : on roule à l'estime.
MESURE_FRAICHE_S = 0.4
# À l'estime, la pose n'est tenue que par les pas moteurs ; les roues mecanum
# glissent de quelques % (simulation : 4 % en avant, 10 % en crabe, 6 % en
# rotation). Mesuré en simulation : 37 et 39 mm d'erreur au moment où le
# robot atteint ces limites, rattrapés dès que la caméra revoit le tapis.
ESTIME_DISTANCE_MAX_MM = 400.0
ESTIME_ROTATION_MAX_DEG = 90.0
ESTIME_VITESSE_MAX = 150.0        # mm/s
RELOCALISATION_W = 0.6            # rad/s, rotation sur place quand le robot est perdu
# Robot perdu : son estimation s'est éloignée de plus de SAUT_MAX_MM (150 mm) ou
# SAUT_MAX_DEG (20°) de la vérité (caméras aveugles 2,4 s à 500 mm/s en tournant,
# robot poussé), et toutes les poses caméra sont refusées. Essai réel du
# 01/12/2026, 16h41 : poses refusées pendant 15 s alors que les deux caméras
# s'accordaient à 33 mm. Deux remèdes :
#   - sans pose acceptée depuis RECHERCHE_GLOBALE_APRES_S, chaque caméra cherche
#     dans toute la carte (au moins 20 inliers exigés, comme au démarrage) ;
#   - deux poses refusées de suite qui s'accordent entre elles (le déplacement
#     mesuré par l'odométrie entre les deux pris en compte), alors qu'aucune
#     pose n'est acceptée depuis RECALAGE_APRES_S : l'estimation repart de là.
RECHERCHE_GLOBALE_APRES_S = 1.0
RECALAGE_APRES_S = 0.5
# Simulation sur un PC plus lent que le Pi (09/12/2026). Les seuils d'âge de la dernière pose
# (MESURE_FRAICHE_S, RECHERCHE_GLOBALE_APRES_S, RECALAGE_APRES_S) sont réglés pour le Pi : aux
# matchs du 08/12, il localisait 15 fois par seconde, une pose avait 0,11 s à sa réception et la
# suivante arrivait 0,07 s plus tard, donc 0,18 s au plus en temps normal (POSE_ATTENDUE_PI_S). En
# simulation, le PC dessine en plus les images des caméras : 2,5 à 3 tours par seconde seulement,
# des poses de 0,35 à 0,45 s à leur réception, donc de plus de 0,4 s presque tout le temps. Le robot
# simulé se croyait alors « à l'estime » et ne dépassait pas ESTIME_VITESSE_MAX (150 mm/s), quelles
# que soient la vitesse et l'accélération réglées. En simulation, les seuils sont donc décalés de ce
# que le PC met de plus que le Pi (Pilote.decalage_sim, mesuré en continu) : le robot ralentit quand
# les poses manquent depuis aussi longtemps que sur le Pi, pas parce que le PC calcule lentement.
POSE_ATTENDUE_PI_S = 0.18
DECALAGE_SIM_MAX_S = 1.0          # au-delà, le PC est trop lent pour que la simulation dise grand-chose
RECALAGE_ACCORD_MM = 40.0
RECALAGE_ACCORD_DEG = 5.0
# Perdu près d'un bord ou d'un coin (essai réel du 01/12, 17h33 : arrivé à
# 160 mm du bord bas, les deux caméras voyaient trop peu de tapis) : après
# s'être tourné vers le centre, le robot y avance lentement, à l'estime, sur
# RECENTRAGE_MAX_MM au plus, jusqu'à retrouver une pose ; puis il attend.
# Tant qu'il est perdu, un tour sur deux cherche autour de l'estimation
# (6 inliers suffisent) et l'autre dans toute la carte (20 exigés) : à
# 17h33, la caméra arrière trouvait 10 à 13 points, refusés par la seule
# recherche globale.
RECENTRAGE_VITESSE = 100.0        # mm/s
RECENTRAGE_MAX_MM = 300.0
MARGE_BORD_MM = 150.0             # pas de cible plus près du bord de la table
CARTE_LOCALISABILITE = os.path.join(DONNEES, "localisabilite", "localisabilite.csv")
CONFIG_CAMERAS = os.path.join(os.path.dirname(__file__), "..", "config", "cameras.json")


class Voie:
    """Une caméra et tout ce qui la concerne : localisateur, source d'images
    (flux rpicam-vid ou simulateur), dernier résultat, image pour la page."""

    def __init__(self, camera_robot, localisateur):
        self.cam = camera_robot
        self.nom = camera_robot.nom
        self.loc = localisateur
        self.flux = None
        self.simulateur = None
        self.vu = 0                    # numéro de la dernière image traitée
        self.inliers = 0
        self.ok = False
        self.jpeg, self.numero_jpeg = None, 0


class Pilote:
    def __init__(self, args):
        self.args = args
        self.verrou = threading.Lock()
        self.en_marche = True
        self.cible = None              # (x, y, cap ou None)
        self.partie = None             # partie simulée (jeu/partie.py), avec --jeu
        self.cible_info = {}           # cap choisi automatiquement ? caméra aveugle à l'arrivée ?
        self.estime = [0.0, 0.0]       # mm et degrés parcourus depuis la dernière pose caméra
        self.statut = "en attente d'une première pose"
        self.trajet = []
        self.instants_mesure = []
        self.cond_jpeg = threading.Condition()
        self.journal, self.arrivees, self.journal_cameras = [], [], []
        self.journaux = None           # Journaux du dossier en cours (main)
        self.match_dans_dossier = False  # un match a déjà commencé dans ce dossier
        self.derniere_fusion = {}
        self.calculs_ms = []
        # Simulation : âge de la pose juste avant la suivante (intervalle entre deux tours + âge à la
        # réception), sur les derniers tours, et décalage des seuils d'âge qui s'en déduit (seuil()).
        self.attente_poses = deque(maxlen=40)
        self.fin_tour = None
        self.decalage_sim = 0.0
        self.decalage_annonce = None

        largeur, hauteur = (int(v) for v in args.taille.lower().split("x"))
        self.cameras = charger_cameras(args.cameras)
        print("Préparation de la localisation ("
              + ", ".join(f"{c.nom} : connecteur {c.index}" for c in self.cameras) + ")...", flush=True)
        carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
        self.voies = []
        for c in self.cameras:
            modele = c.modele_camera(largeur, hauteur)
            v = Voie(c, Localisateur(carte, modele, c.montage, dossier_cache=DONNEES))
            v.modele = modele
            self.voies.append(v)
        self.pool = ThreadPoolExecutor(max_workers=len(self.voies))
        self.estimateur = FiltreKalman() if args.estimateur == "kalman" else EstimateurPose()
        self.t_tour = 0.0
        self.alea = random.Random(2)
        self.horodatage_sim = "capteur" if args.sim_horodatage == "capteur" else "réception"
        self.candidat = None           # dernière pose caméra refusée : (instant, pose)
        self.recalages = 0
        self.tours_perdu = 0
        self.recentrage = None         # pose (estimée) où le robot a commencé à se recentrer
        freinage = args.freinage if args.freinage else 0.75 * args.accel
        self.rapport_freinage = freinage / args.accel
        self.accel_limite = math.inf   # mm/s², fixée plus bas d'après la rampe annoncée par l'Arduino
        self.avertissement = None
        self.controleur = AllerAuPoint(v_max=args.vmax, tol_mm=args.tolerance, a_max=args.accel, a_freinage=freinage)
        # Avec la partie simulée : elle donne des chemins entiers à self.conduite, que la boucle de
        # commande suit (sans partie : une cible à la fois, en ligne droite, avec self.controleur).
        self.conduite = ConduiteChemin(v_max=args.vmax, a_max=args.accel, a_freinage=freinage)
        self.perdu = False             # le robot ne sait plus où il est : il se recentre
        # Robot qui ne bouge plus alors que la consigne le fait rouler (16/12/2026 : coincé dans les
        # mouvements à deux roues) : il essaie une seule composante de la consigne (tapis/deblocage.py).
        self.deblocage = Deblocage() if getattr(args, "deblocage", False) else None
        self.recalages_vus = 0
        self.depart = tuple(args.depart) if args.depart else None
        self.localisabilite, self.png_localisabilite = None, None
        if args.localisabilite and os.path.exists(args.localisabilite):
            self.localisabilite = CarteLocalisabilite(args.localisabilite)
            if self.localisabilite.memes_cameras(self.cameras) is False:
                print("ATTENTION : la carte de localisabilité a été calculée pour d'autres caméras que "
                      f"{args.cameras}. Relance scripts/carte_localisabilite.py.", flush=True)
            png = os.path.join(os.path.dirname(args.localisabilite), "localisabilite.png")
            if os.path.exists(png):
                self.png_localisabilite = open(png, "rb").read()
        else:
            print("Pas de carte de localisabilité : le cap d'arrivée ne sera pas choisi automatiquement.",
                  flush=True)

        if args.simulation:
            from tapis.simulation import SimulateurVue
            pose0 = self.depart or (300.0, 1000.0, 0.0)
            glisse = getattr(args, "sim_glissement", None)
            # Rampe et plafond du robot simulé : ceux du programme Arduino (base_pilotee.ino).
            arduino = {k: v for k, v in (("accel", constante_ino("ACCEL_MM_S2")), ("v_max", constante_ino("V_MAX_MM_S")))
                       if v is not None}
            self.robot = RobotSimule(pose0, **arduino, **({"glissement": tuple(glisse)} if glisse else {}))
            gris = charger_gris(os.path.join(DONNEES, "carte_0.5mm.png"))
            # Caméras simulées : montées comme le dit --cameras, ou autrement
            # (--cameras-vraies) pour voir l'effet d'un montage mal mesuré.
            vraies = charger_cameras(args.cameras_vraies) if args.cameras_vraies else self.cameras
            for v, c in zip(self.voies, vraies):
                v.simulateur = SimulateurVue(gris, 0.5, c.modele_camera(largeur, hauteur), c.montage,
                                             surechantillonnage=1)
        else:
            from tapis.flux import Flux, commande_rpicam
            self.robot = LiaisonArduino(args.port)
            for m in list(self.robot.messages):
                print("Arduino :", m)
            if any(m.startswith("PRET came") for m in self.robot.messages):
                # Deux cartes Arduino branchées : après un redémarrage du Pi, leurs ports peuvent s'échanger.
                raise SystemExit(f"{args.port} est la carte de la CAME, pas celle de la base. Relance avec le port "
                                 "de la base (python3 -m scripts.tester_came --lister montre qui est où), "
                                 "par exemple --port /dev/ttyACM1.")
            for v in self.voies:
                commande = (shlex.split(args.commande) if args.commande else
                            commande_rpicam(largeur, hauteur, 30, args.mise_au_point, args.exposition_us,
                                            camera=v.cam.index))
                v.flux = Flux(commande, largeur, hauteur)
                v.flux.start()
        self.simulation = args.simulation
        # Came à ventouses (--came) : carte à part (arduino/came/came.ino), ou simulée avec --simulation.
        # emplacement_came : l'emplacement de la partie qui est la vraie came (« avant » ; le flanc gauche
        # en vraie partie de ramassage, --ramassage).
        self.came, self.gestes, self.emplacement_came = None, [], "avant"
        if getattr(args, "came", None):
            from tapis.came import Came, charger_reglages, ouvrir
            reglages_came = charger_reglages()
            liaison = ouvrir(args.came, simulation=args.simulation, exclure=(args.port,),
                             course_deg=reglages_came["course_servo_deg"])
            for m in list(liaison.messages):
                print("Came :", m, flush=True)
            self.came = Came(liaison, reglages_came)
            a = self.came.reglages["angles_deg"]
            print(f"Came : {liaison.nom}{'' if args.simulation else ' sur ' + str(liaison.port)} ; angles "
                  f"transport {a['transport']}°, prise {a['prise']}°, bascule {a['bascule']}° (config/came.json)",
                  flush=True)
        # Corrections des roues mesurées par scripts/calibrer_robot.py (tapis/roues.py).
        fd, fr, fc, message = charger_roues(None if args.roues == "aucun" else args.roues)
        print(message if args.roues != "aucun" else "Roues : aucune correction (--roues aucun).", flush=True)
        if (fd, fr) != (1.0, 1.0) or fc is not None or args.roue_max:
            self.robot = RouesCorrigees(self.robot, fd, fr, fc, roue_max_mm_s=args.roue_max or None)
        # Gardé dans resume.json : pour relire un journal, il faut savoir quelles corrections roulaient.
        self.corrections_roues = {"facteur_distance": fd, "facteur_rotation": fr, "facteur_crabe": fc}
        # Jamais plus d'accélération ni de freinage que la rampe de l'Arduino n'en laisse faire : sinon le
        # robot traîne derrière la consigne et roule encore quand le Pi le croit arrivé (08/12/2026 15h46).
        self.reglages_arduino = getattr(self.robot, "reglages", None)
        self.accel_limite, avert = acceleration_permise(self.reglages_arduino, fd, fc)
        demande = (self.controleur.a_max, self.controleur.a_freinage)
        self.regler(accel=args.accel)
        if (self.controleur.a_max, self.controleur.a_freinage) != demande:
            limite = (f"accélération limitée à {self.controleur.a_max:.0f} mm/s² et freinage à "
                      f"{self.controleur.a_freinage:.0f} mm/s² (au lieu de {demande[0]:.0f} et {demande[1]:.0f})")
            avert = f"{avert} ; {limite}" if avert else limite
        if avert:
            self.avertissement = avert[0].upper() + avert[1:] + "."
            barre = "!" * 72
            print(f"\n{barre}\nATTENTION : {self.avertissement}\n{barre}\n", flush=True)

        # Carte affichée : PDF si donné, sinon la carte en couleur fournie dans donnees/, sinon la carte grise.
        chemin_couleur = os.path.join(DONNEES, "carte_couleur_1500.png")
        if args.pdf:
            fond = carte_couleur(args.pdf, 1500)
        elif os.path.exists(chemin_couleur):
            fond = cv2.imread(chemin_couleur)
        else:
            fond = cv2.cvtColor(cv2.resize(carte, (1500, 1000)), cv2.COLOR_GRAY2BGR)
        self.png_carte = cv2.imencode(".png", fond)[1].tobytes()

    # ------------------------------------------------------- images
    def images_suivantes(self):
        """Liste de (voie, image, instant de prise de vue) : une image récente
        par caméra (les caméras qui n'ont rien de neuf sont sautées)."""
        if self.simulation:
            return self.images_simulees()
        sortie = []
        for k, v in enumerate(self.voies):
            # La première caméra cadence la boucle ; les autres livrent leur
            # image la plus récente (au plus une période d'image plus tard).
            r = v.flux.suivante(v.vu, delai=2.0 if k == 0 else 0.05)
            if r is None:
                continue
            image, t, v.vu = r
            if v.cam.retourner:
                image = cv2.rotate(image, cv2.ROTATE_180)
            sortie.append((v, image, t))
        return sortie

    def images_simulees(self):
        """Les caméras simulées voient la VRAIE pose du robot simulé, telle
        qu'elle était à l'instant de leur prise de vue : --sim-retard avant
        maintenant, plus un décalage aléatoire propre à chaque caméra (elles
        ne sont pas synchronisées, une image toutes les 33 ms). La pose vue
        tremble en roulant (vibrations, --sim-bruit). Datée de la prise de vue
        (heure du capteur) ou, avec --sim-horodatage reception, de maintenant."""
        a = self.args
        time.sleep(max(0.01, a.sim_periode - (time.monotonic() - self.t_tour)))
        t = time.monotonic()
        self.t_tour = t
        self.robot.avancer(t)
        prises = []
        for v in self.voies:
            t_c = t - a.sim_retard - self.alea.uniform(0.0, 1.0 / 30)
            (x, y, cap), vit = self.robot.pose_vraie_a(t_c)
            k = math.hypot(vit[0], vit[1]) / 100.0 + abs(vit[2]) / 0.4
            s_mm = a.sim_bruit_arret + a.sim_bruit * k
            s_deg = 0.25 * k * a.sim_bruit / 4.0
            pose = (x + self.alea.gauss(0, s_mm), y + self.alea.gauss(0, s_mm), cap + self.alea.gauss(0, s_deg))
            prises.append((v, pose, t_c if a.sim_horodatage == "capteur" else t))
        images = list(self.pool.map(lambda p: p[0].simulateur.rendre(p[1]), prises))
        if a.sim_aveugle and a.sim_aveugle[0] <= t - self.t_debut < a.sim_aveugle[1]:
            images = [np.full_like(im, 176) for im in images]          # caméras aveugles (essai du robot perdu)
        return [(v, im, t_im) for (v, _, t_im), im in zip(prises, images)]

    # ------------------------------------------------- localisation
    def boucle_localisation(self):
        t_vue = 0.0
        while self.en_marche:
            images = self.images_suivantes()
            if not images:
                if not self.simulation and all(v.flux.fini for v in self.voies):
                    self.statut = "caméras arrêtées"
                    return
                continue
            initialise = self.estimateur.pose is not None
            age = self.estimateur.age_mesure(time.monotonic()) if initialise else None
            perdu = age is not None and age > self.seuil(RECHERCHE_GLOBALE_APRES_S)
            self.tours_perdu = self.tours_perdu + 1 if perdu else 0
            globale = perdu and self.tours_perdu % 2 == 0          # un tour sur deux : toute la carte
            t0 = time.perf_counter()

            def localiser(item):
                v, image, t = item
                depart = None if globale else (self.estimateur.pose_a(t) if initialise else self.depart)
                r = v.loc.localiser(image, depart, garder_debug=True)
                ok = r.succes and not (depart is None and r.n_inliers < INLIERS_MIN_RECHERCHE_GLOBALE)
                return r, ok

            resultats = list(self.pool.map(localiser, images))
            mesures = []
            for (v, _, t), (r, ok) in zip(images, resultats):
                v.ok, v.inliers = ok, (r.n_inliers if ok else 0)
                if ok:
                    mesures.append((v.nom, t, r))

            accepte, pose, info = False, None, {}
            if mesures:
                t_ref, pose, info = fusionner(mesures, self.estimateur.pose_a if initialise else None)
                prevue = self.estimateur.pose_a(t_ref) if initialise else self.depart
                accepte = True
                if prevue is not None:
                    saut = math.hypot(pose[0] - prevue[0], pose[1] - prevue[1])
                    accepte = saut <= SAUT_MAX_MM and abs(ecart_angle_deg(pose[2], prevue[2])) <= SAUT_MAX_DEG
                recale = initialise and not accepte and self.recaler(t_ref, pose)
                if recale:
                    initialise = False          # l'estimation repart de cette pose
                    info["recalage"] = True
                    accepte = True
                    if self.deblocage is not None:
                        self.deblocage.reinitialiser()      # la pose a sauté : on ne compare plus rien
                if accepte:
                    # Confiance dans cette pose : moins en roulant (vibrations),
                    # moins avec une seule caméra ou deux caméras en désaccord.
                    R = bruit_mesure(self.robot.vitesse_reelle(), len(info["cameras"]), info.get("ecart"))
                    if initialise:
                        info["kalman"] = self.estimateur.corriger(t_ref, pose, R)
                    else:
                        self.estimateur.initialiser(t_ref, pose, R)
                    if self.deblocage is not None:
                        self.deblocage.mesure(t_ref, pose)
                    with self.verrou:
                        self.estime = [0.0, 0.0]
                        self.instants_mesure = (self.instants_mesure + [t_ref])[-30:]
                        self.trajet = (self.trajet + [pose[:2]])[-400:]
                        self.derniere_fusion = info
            calcul = (time.perf_counter() - t0) * 1000
            with self.verrou:
                self.calculs_ms = (self.calculs_ms + [calcul])[-200:]
            if self.simulation:
                self.mesurer_decalage(images)
            self.journaliser_cameras(images[0][2], images, resultats, accepte, pose, info, calcul)

            if time.monotonic() - t_vue > 0.2:          # images caméra pour la page, 5 fois/s
                t_vue = time.monotonic()
                for (v, image, _), (r, ok) in zip(images, resultats):
                    self.publier_camera(v, image, r if ok else None)

    def seuil(self, s):
        """Seuil d'âge de la dernière pose (MESURE_FRAICHE_S, RECHERCHE_GLOBALE_APRES_S,
        RECALAGE_APRES_S) : tel quel sur le vrai robot ; en simulation, décalé de ce que ce PC met de
        plus que le Pi à livrer ses poses (decalage_sim)."""
        return s + self.decalage_sim

    def mesurer_decalage(self, images):
        """Simulation, à la fin de chaque tour de localisation : âge qu'aura la pose de ce tour quand
        la suivante arrivera (âge de l'image la plus récente maintenant + durée du dernier tour), et
        médiane des derniers tours moins le même âge sur le Pi (POSE_ATTENDUE_PI_S) : decalage_sim."""
        fin = time.monotonic()
        if self.fin_tour is not None:
            self.attente_poses.append(fin - self.fin_tour + fin - max(t for _, _, t in images))
        self.fin_tour = fin
        if len(self.attente_poses) < 5:
            return
        attente = float(np.median(self.attente_poses))
        self.decalage_sim = min(max(0.0, attente - POSE_ATTENDUE_PI_S), DECALAGE_SIM_MAX_S)
        a = self.decalage_annonce
        if a is None or abs(self.decalage_sim - a) > 0.1:
            self.decalage_annonce = self.decalage_sim
            message = (f"Simulation : ce PC livre une pose toutes les {attente:.2f} s environ (âge compris ; "
                       f"le Pi : {POSE_ATTENDUE_PI_S:.2f} s). Le robot simulé ne se croit à l'estime qu'au-delà "
                       f"de {self.seuil(MESURE_FRAICHE_S):.2f} s sans pose ({MESURE_FRAICHE_S:.2f} s sur le Pi).")
            if attente - POSE_ATTENDUE_PI_S > DECALAGE_SIM_MAX_S:
                message += (" ATTENTION : PC trop lent (autres programmes ? sur batterie ?), "
                            "le robot simulé roulera souvent à l'estime, donc lentement.")
            print(message, flush=True)

    def recaler(self, t_ref, pose):
        """Pose refusée (trop loin de l'estimation). Vrai s'il faut repartir
        d'elle : la précédente pose refusée, avancée du déplacement mesuré par
        l'odométrie depuis, tombe au même endroit, et aucune pose n'a été
        acceptée depuis RECALAGE_APRES_S."""
        c, self.candidat = self.candidat, (t_ref, pose)
        age = self.estimateur.age_mesure(t_ref)
        if c is None or age is None or age < self.seuil(RECALAGE_APRES_S) or not (0 < t_ref - c[0] < 1.0):
            return False
        deplacement = composer(inverser(self.estimateur.pose_a(c[0])), self.estimateur.pose_a(t_ref))
        attendue = composer(c[1], deplacement)
        d_mm, d_deg = ecart_poses(attendue, pose)
        if d_mm > RECALAGE_ACCORD_MM or d_deg > RECALAGE_ACCORD_DEG:
            return False
        estimee = self.estimateur.pose_a(t_ref)
        self.candidat = None
        self.recalages += 1
        print(f"Recalé sur les caméras : l'estimation était à "
              f"{math.hypot(pose[0] - estimee[0], pose[1] - estimee[1]):.0f} mm et "
              f"{abs(float(ecart_angle_deg(pose[2], estimee[2]))):.0f}° de leur pose.", flush=True)
        return True

    def publier_camera(self, voie, image, r):
        vue = cv2.cvtColor(cv2.resize(image, (480, int(480 * image.shape[0] / image.shape[1]))), cv2.COLOR_GRAY2BGR)
        if r is not None:
            k = 480 / image.shape[1]
            for a, b in points_inliers_camera(voie.loc, r):
                cv2.circle(vue, (int(a * k), int(b * k)), 3, (60, 220, 60), -1)
        cv2.putText(vue, voie.nom, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        jpeg = cv2.imencode(".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
        with self.cond_jpeg:
            voie.jpeg, voie.numero_jpeg = jpeg, voie.numero_jpeg + 1
            self.cond_jpeg.notify_all()

    def journaliser_cameras(self, t, images, resultats, accepte, pose, info, calcul_ms):
        ligne = [round(t, 3)]
        par_nom = {v.nom: (r, ok) for (v, _, _), (r, ok) in zip(images, resultats)}
        for v in self.voies:
            r, ok = par_nom.get(v.nom, (None, False))
            ligne += [int(ok), r.n_inliers if r is not None else ""]
        ligne += [int(accepte)] + ([round(c, 1) for c in pose] if pose else ["", "", ""])
        e = info.get("ecart")
        ligne += [round(e[0], 1) if e else "", round(e[1], 2) if e else "", "+".join(info.get("cameras", [])) + (" (recalage)" if info.get("recalage") else ""),
                  round(calcul_ms, 1)]
        if self.simulation:
            ligne += [round(c, 1) for c in self.robot.pose_vraie]
        k = info.get("kalman") or {}
        ages = [round(time.monotonic() - t_im, 3) for (_, _, t_im) in images]
        ligne += [round(k["innovation_mm"], 1) if "innovation_mm" in k else "",
                  round(k["d2"], 1) if "d2" in k else "", max(ages) if ages else "",
                  "+".join(v.flux.horodatage if v.flux else self.horodatage_sim for (v, _, _) in images)]
        inc = self.estimateur.incertitude() if hasattr(self.estimateur, "incertitude") else None
        fg = self.estimateur.facteurs_glissement() if hasattr(self.estimateur, "facteurs_glissement") else None
        ligne += [round(max(inc[0], inc[1]), 2) if inc else ""] + ([round(f, 4) for f in fg] if fg else ["", "", ""])
        # Stabilisation (en dernier : resumer() et d'autres lisent les premières colonnes par position).
        for v in self.voies:
            r, ok = par_nom.get(v.nom, (None, False))
            st = getattr(r, "stabilisation", None) if ok else None
            ligne += ([round(st.inclinaison_deg, 2), round(st.roulis_deg, 2)] if st is not None and st.mesuree
                      else ["", ""])
        self.journal_cameras.append(ligne)

    # ------------------------------------------------------ commande
    def boucle_commande(self, scenario=None):
        periode = 1.0 / FREQUENCE_COMMANDE
        t_prec = time.monotonic()
        while self.en_marche:
            t = time.monotonic()
            dt, t_prec = t - t_prec, t
            if self.simulation:
                self.robot.avancer(t)
            vx, vy, w = self.robot.vitesse_reelle()
            self.estimateur.predire(t, vx, vy, w)
            pose = self.estimateur.pose
            age = self.estimateur.age_mesure(t)
            self.conduite.vitesse_mm_s = math.hypot(vx, vy)

            with self.verrou:
                cible = self.cible
                self.estime[0] += math.hypot(vx, vy) * dt
                self.estime[1] += abs(math.degrees(w)) * dt
                estime = list(self.estime)
            partie = self.partie
            en_partie = partie is not None and partie.etat == "en_cours"
            if scenario and cible is None and not en_partie and pose is not None:
                self.definir_cible(*scenario.pop(0))
                cible = self.cible
                en_partie = partie is not None and partie.etat == "en_cours"
            if partie is not None and self.recalages != self.recalages_vus:
                self.recalages_vus = self.recalages
                partie.chemin_a_revoir()             # la position a sauté : le chemin ne part plus d'ici
            # Avec la partie simulée, le robot suit le chemin entier qu'elle lui a donné.
            chemin = partie is not None and (self.conduite.actif() or (self.perdu and en_partie))
            commande = (0.0, 0.0, 0.0)
            if (cible is not None or chemin) and pose is not None:
                fraiche = age is not None and age < self.seuil(MESURE_FRAICHE_S)
                if not fraiche and (estime[0] > ESTIME_DISTANCE_MAX_MM or estime[1] > ESTIME_ROTATION_MAX_DEG):
                    # Perdu : tourner sur place vers le centre de la table, puis attendre une pose.
                    if not self.perdu:
                        self.perdu = True
                        self.conduite.freiner()
                        if partie is not None:
                            partie.signaler_perdu(True)      # elle laisse son chemin et attend
                    self.controleur.reinitialiser()
                    # Cap du robot pour lequel une caméra regarde le centre : on prend la
                    # caméra qui demande de tourner le moins.
                    vers_centre = math.degrees(math.atan2(P.TABLE_Y_MM / 2 - pose[1], P.TABLE_X_MM / 2 - pose[0]))
                    e = min((float(ecart_angle_deg(vers_centre - c.montage.lacet_deg, pose[2])) for c in self.cameras),
                            key=abs)
                    if self.recentrage is None:
                        self.recentrage = pose
                    parcouru = math.hypot(pose[0] - self.recentrage[0], pose[1] - self.recentrage[1])
                    d_centre = math.hypot(P.TABLE_X_MM / 2 - pose[0], P.TABLE_Y_MM / 2 - pose[1])
                    if abs(e) > 5:
                        commande = (0.0, 0.0, math.copysign(RELOCALISATION_W, e))
                        commande = self.envoyer_garde(pose, commande, hors_chemin=True)
                        self.statut = "perdu : je tourne vers le centre de la table pour retrouver le tapis"
                    elif parcouru < RECENTRAGE_MAX_MM and d_centre > 300.0:
                        # Avancer lentement vers le centre (base holonome : dans n'importe quelle direction).
                        a = math.radians(vers_centre - pose[2])
                        commande = (RECENTRAGE_VITESSE * math.cos(a), RECENTRAGE_VITESSE * math.sin(a), 0.0)
                        commande = self.envoyer_garde(pose, commande, hors_chemin=True)
                        self.statut = f"perdu : je me rapproche du centre de la table ({parcouru:.0f} mm)"
                    else:
                        self.robot.arreter()
                        self.statut = "perdu : j'attends une pose caméra (STOP pour annuler)"
                else:
                    if fraiche:
                        self.recentrage = None
                    if self.perdu:
                        self.perdu = False
                        self.robot.arreter()
                        if partie is not None:
                            partie.signaler_perdu(False)     # elle repart de là où le robot s'est retrouvé
                    if chemin:
                        commande = self.suivre_chemin(pose, dt, t, fraiche, estime)
                    else:
                        v_max = self.controleur.v_max
                        if not fraiche:
                            self.controleur.v_max = min(v_max, ESTIME_VITESSE_MAX)
                        commande, arrive = self.controleur.consigne(pose, cible, dt)
                        self.controleur.v_max = v_max
                        if arrive:
                            self.robot.arreter()
                            self.controleur.reinitialiser()
                            with self.verrou:
                                self.cible = None
                            self.statut = "arrivé" + ("" if fraiche else " (position tenue à l'estime)")
                            self.noter_arrivee(cible, pose, fraiche)
                        else:
                            self.statut = "en route" if fraiche else f"en route à l'estime ({estime[0]:.0f} mm)"
                            commande = self.envoyer_garde(pose, commande)
            elif pose is not None and self.statut.startswith("en attente"):
                self.statut = "prêt : clique sur la carte"
            self.journaliser(t, pose, cible or self.conduite.fin, commande)
            if scenario is not None and not scenario and self.cible is None and not en_partie and pose is not None:
                return
            if self.partie is not None and self.args.demarrer_partie:
                if self.partie.etat == "pret" and pose is not None and self.partie.t0 is None:
                    self.avant_match()
                    if self.partie.demarrer(duree_match=self.args.duree_match):
                        self.match_dans_dossier = True
                elif self.partie.etat == "finie":
                    print(f"Partie finie : {self.partie.statut}", flush=True)
                    return
            if self.args.duree_max and time.monotonic() - self.t_debut > self.args.duree_max:
                print("Durée maximale atteinte.", flush=True)
                return
            time.sleep(max(0.0, periode - (time.monotonic() - t)))

    def suivre_chemin(self, pose, dt, t, fraiche, estime):
        """Partie simulée : la consigne qui fait suivre au robot le chemin
        entier donné par jeu/partie.py, passée par la garde. Jamais plus vite
        que le curseur de la page, et lentement tant que la position n'est
        tenue que par les pas moteurs (caméras aveugles)."""
        v_max = self.controleur.v_max
        self.conduite.suivi.plafond = v_max if fraiche else min(v_max, ESTIME_VITESSE_MAX)
        commande, etat = self.conduite.consigne(pose, dt, t)
        if etat == "en_route":
            self.statut = "en route" if fraiche else f"en route à l'estime ({estime[0]:.0f} mm)"
            if self.deblocage is not None:
                commande = self.debloquer(pose, t, commande)
            return self.envoyer_garde(pose, commande)
        if self.deblocage is not None:
            self.deblocage.reinitialiser()
        if etat is not None:
            # Un geste est en cours, le robot attend la suite de son chemin, ou il est arrivé : à l'arrêt.
            self.robot.arreter()
            if etat == "arrive":
                self.statut = "arrivé" + ("" if fraiche else " (position tenue à l'estime)")
        return (0.0, 0.0, 0.0)

    def debloquer(self, pose, t, commande):
        """--deblocage : la consigne à envoyer, une seule de ses composantes si le robot est bloqué
        (tapis/deblocage.py). Le statut le dit (« en route (déblocage : ...) ») et la partie le note."""
        pts = self.conduite.reste(pose)
        reste = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        commande, note = self.deblocage.filtrer(t, commande, reste)
        if note:
            # Note de la partie (affichée et gardée dans partie.json) ; sans verrou : la partie peut le
            # tenir longtemps pendant un calcul de chemin, la boucle de commande ne doit pas attendre.
            if self.partie is not None and hasattr(self.partie, "note"):
                self.partie.note(note)
            else:
                print(note, flush=True)
        mode = self.deblocage.mode()
        if mode:
            self.statut += f" (déblocage : {mode})"
        return commande

    def envoyer_garde(self, pose, commande, hors_chemin=False):
        """Envoie la consigne à l'Arduino, sauf si la partie simulée la refuse
        (le robot toucherait une pierre virtuelle ou l'adversaire, ou le match
        est fini) : alors freinage, et le régulateur repartira de zéro.
        hors_chemin : la consigne ne suit pas le chemin de la partie (robot
        perdu qui se recentre)."""
        if self.partie is not None:
            ok, raison = self.partie.mouvement_autorise(pose, commande, hors_chemin=hors_chemin)
            if not ok:
                self.robot.arreter()
                self.controleur.reinitialiser()
                self.conduite.freiner()
                self.statut = f"évitement : {raison}"
                return (0.0, 0.0, 0.0)
        self.robot.envoyer(*commande)
        return commande

    # ------------------------------------- interface pour jeu/partie.py
    # La partie donne ses chemins à self.conduite et y lit où en est le robot.
    def pose_actuelle(self):
        return self.estimateur.pose

    def vitesse_max(self):
        return self.controleur.v_max

    def regler(self, vmax=None, accel=None):
        """Curseurs de la page : vitesse max et accélération (le freinage prévu suit l'accélération,
        dans le rapport donné au lancement). Ni l'une ni l'autre ne dépasse ce que la rampe de
        l'Arduino laisse faire (accel_limite ; freinage : MARGE_FREINAGE de cette limite)."""
        if vmax is not None:
            self.controleur.v_max = float(min(max(vmax, 50.0), VMAX_PAGE))
            self.conduite.suivi.v_max = self.controleur.v_max
        if accel is not None:
            a = float(min(max(accel, 200.0), ACCEL_PAGE, self.accel_limite))
            frein = min(a * self.rapport_freinage, MARGE_FREINAGE * self.accel_limite)
            for r in (self.controleur, self.conduite.suivi):
                r.a_max, r.a_freinage = a, frein

    def arreter_match(self):
        self._arreter("partie : arrêt")

    def actionner(self, geste, emplacement):
        """La partie demande un geste (jeu/partie.py) : seule la came existe en vrai (face avant, ou le
        flanc de --ramassage) ; les autres emplacements (côtés, linteau) restent virtuels."""
        if self.came is None or emplacement not in (self.emplacement_came, None):
            return
        self.came.geste(geste)
        t = time.monotonic() - getattr(self, "t_debut", time.monotonic())
        self.gestes.append([round(t, 2), geste])
        print(f"Came : {geste}", flush=True)

    def duree_geste(self, type_action, emplacement):
        if self.came is None or emplacement != self.emplacement_came:
            return None
        return self.came.duree(type_action)

    def avant_match(self):
        """Juste avant de démarrer un match : si un match a déjà commencé dans ce dossier, celui-ci
        est terminé (resume.json, comme par un Ctrl+C) et la suite va dans un dossier neuf, pour
        qu'un essai = un match (le 08/12 à 14h26, trois matchs dans un seul dossier)."""
        ancien = self.journaux
        if ancien is None or not self.match_dans_dossier or self.pose_actuelle() is None:
            return                                # (pas localisé : le match ne démarrera pas)
        maintenant = datetime.datetime.now()
        dossier, _ = choisir_dossier(None, mode_essai(self.args.jeu, self.args.simulation), self.args.nom,
                                     maintenant, parent=os.path.dirname(ancien.dossier))
        # Listes neuves d'abord : les fils de commande et de localisation écrivent aussitôt dans le
        # nouveau dossier ; l'ancien garde ses listes, qu'il finit d'écrire.
        self.journal, self.arrivees, self.journal_cameras = [], [], []
        infos = {k: v for k, v in copy.deepcopy(ancien.infos).items()
                 if k not in ("fin", "duree_s", "statut_partie")}
        infos.update(dossier=os.path.basename(dossier), debut=maintenant.isoformat(timespec="seconds"),
                     match_numero=ancien.infos.get("match_numero", 1) + 1,
                     match_precedent=os.path.basename(ancien.dossier))
        self.journaux = Journaux(self, dossier, infos, maintenant)
        self.match_dans_dossier = False
        ancien.finir()
        print(f"Nouveau match : journaux dans {dossier} (match d'avant fini dans {ancien.dossier})", flush=True)

    def noter_arrivee(self, cible, pose, fraiche):
        a = {"cible": cible, "pose_estimee": pose, "camera_a_jour": fraiche, "info": dict(self.cible_info)}
        if self.simulation:
            v = self.robot.pose_vraie
            a.update(pose_vraie=v, erreur_vraie_mm=math.hypot(v[0] - cible[0], v[1] - cible[1]),
                     erreur_cap_vraie_deg=None if cible[2] is None else abs(float(ecart_angle_deg(v[2], cible[2]))))
        self.arrivees.append(a)
        print("Arrivé :", json.dumps(a, ensure_ascii=False, default=lambda o: round(o, 1)), flush=True)

    def journaliser(self, t, pose, cible, commande):
        ligne = [round(t, 3)] + ([round(v, 1) for v in pose] if pose else ["", "", ""])
        ligne += [round(v, 1) for v in cible[:2]] if cible else ["", ""]
        ligne += [round(commande[0]), round(commande[1]), round(commande[2], 3)]
        if self.simulation:
            ligne += [round(v, 1) for v in self.robot.pose_vraie]
        self.journal.append(ligne + [self.statut])

    # ---------------------------------------------- ordres de la page
    def definir_cible(self, x, y, cap=None):
        """Cap None (simple clic) : cap le plus proche du cap actuel pour
        lequel la caméra se localise à l'arrivée. Avec la partie simulée, un
        clic de la page passe par elle (chemin qui évite les pierres)."""
        if self.partie is not None:
            self.partie.aller_vers(x, y, cap)
            return
        m = MARGE_BORD_MM
        x = min(max(float(x), m), P.TABLE_X_MM - m)
        y = min(max(float(y), m), P.TABLE_Y_MM - m)
        info = {"cap_auto": cap is None, "aveugle": False}
        pose = self.estimateur.pose
        if cap is None and pose is not None:
            cap = pose[2]
            if self.localisabilite is not None:
                cap = self.localisabilite.meilleur_cap(x, y, cap)
                if cap is None:
                    cap = pose[2]
        if cap is not None and self.localisabilite is not None:
            info["aveugle"] = not self.localisabilite.ok(x, y, cap)
        with self.verrou:
            self.cible = (x, y, None if cap is None else float(cap))
            self.cible_info = info
        self.controleur.reinitialiser()

    def stop(self):
        """Bouton STOP de la page (met aussi la partie en pause)."""
        if self.partie is not None:
            self.partie.arret_demande()
        self._arreter("STOP")

    def _arreter(self, statut):
        with self.verrou:
            self.cible = None
        self.conduite.annuler()
        self.robot.arreter()
        self.controleur.reinitialiser()
        self.statut = statut

    def etat(self):
        t = time.monotonic()
        pose = self.estimateur.pose
        age = self.estimateur.age_mesure(t)
        with self.verrou:
            im = self.instants_mesure
            hz = (len(im) - 1) / (im[-1] - im[0]) if len(im) > 1 and im[-1] > im[0] else 0.0
            f = self.derniere_fusion
            calcul = sorted(self.calculs_ms)[len(self.calculs_ms) // 2] if self.calculs_ms else None
            e = {"statut": self.statut, "poses_par_s": hz, "calcul_ms": calcul,
                 "cameras": [{"nom": v.nom, "ok": v.ok, "inliers": v.inliers} for v in self.voies],
                 "fusion": {"cameras": f.get("cameras", []),
                            "ecart_mm": f["ecart"][0] if f.get("ecart") else None,
                            "ecart_deg": f["ecart"][1] if f.get("ecart") else None,
                            "desaccord": f.get("desaccord") is not None},
                 "age_mesure_s": age, "mesure_fraiche": age is not None and age < self.seuil(MESURE_FRAICHE_S),
                 "estimateur": self.args.estimateur,
                 "incertitude": (self.estimateur.incertitude() if hasattr(self.estimateur, "incertitude")
                                 else None),
                 "horodatage": [(v.flux.horodatage if v.flux else self.horodatage_sim) for v in self.voies],
                 "retard_ms": [(None if v.flux is None or v.flux.retard_median_s() is None
                                else v.flux.retard_median_s() * 1000) for v in self.voies],
                 "vmax": self.controleur.v_max,
                 "accel": self.controleur.a_max,
                 "vmax_page": VMAX_PAGE, "accel_page": min(ACCEL_PAGE, self.accel_limite),
                 "avertissement": self.avertissement,
                 "trajet": [[round(p[0]), round(p[1])] for p in self.trajet[::3]],
                 "pose": None if pose is None else {"x": pose[0], "y": pose[1], "cap": pose[2]},
                 "estime_mm": self.estime[0],
                 "fond_localisabilite": self.png_localisabilite is not None,
                 "cible": None if self.cible is None else {"x": self.cible[0], "y": self.cible[1], "cap": self.cible[2],
                                                           **self.cible_info}}
        if self.simulation:
            v = self.robot.pose_vraie
            e["vraie"] = {"x": v[0], "y": v[1], "cap": v[2]}
            e["ecart_vraie_mm"] = None if pose is None else math.hypot(v[0] - pose[0], v[1] - pose[1])
        if self.partie is not None:
            e["jeu"] = self.partie.instantane(t)
        if self.came is not None:
            e["came"] = self.came.etat()
        return e


def entetes(pilote):
    """En-têtes de journal_pilotage.csv et journal_cameras.csv."""
    simulation = pilote.args.simulation
    pilotage = ["t", "x_est", "y_est", "cap_est", "x_cible", "y_cible", "vx", "vy", "w"]
    if simulation:
        pilotage += ["x_vrai", "y_vrai", "cap_vrai"]
    pilotage += ["statut"]
    cameras = ["t_image"]
    for v in pilote.voies:
        cameras += [f"ok_{v.nom}", f"inliers_{v.nom}"]
    cameras += ["accepte", "x", "y", "cap", "ecart_cameras_mm", "ecart_cameras_deg", "cameras_utilisees",
                "calcul_ms"]
    if simulation:
        cameras += ["x_vrai", "y_vrai", "cap_vrai"]
    cameras += ["innovation_mm", "mahalanobis2", "age_images_s", "horodatage", "incertitude_mm",
                "glissement_avance", "glissement_crabe", "glissement_rotation"]
    for v in pilote.voies:
        cameras += [f"stab_inclinaison_{v.nom}", f"stab_roulis_{v.nom}"]
    return pilotage, cameras


class Journaux:
    """Les journaux d'UN dossier d'essai, écrits au fil de l'essai (08/12/2026 : un match perdu, Pi
    éteint avant Ctrl+C). Les CSV sont complétés (seulement les lignes nouvelles, puis fsync : sur
    la carte SD) ; les JSON réécrits par un fichier temporaire renommé. Une coupure peut au pire
    couper la dernière ligne d'un CSV, que les lecteurs ignorent (tableau_essais.lire_csv).
    Garde ses propres listes : quand un nouveau match ouvre un autre dossier, le pilote écrit dans
    des listes neuves et celui-ci finit d'écrire les siennes."""

    def __init__(self, pilote, dossier, infos, debut):
        self.pilote, self.dossier, self.infos, self.debut = pilote, dossier, infos, debut
        self.journal, self.journal_cameras, self.arrivees = pilote.journal, pilote.journal_cameras, pilote.arrivees
        self.verrou = threading.Lock()
        self.ecrites = {"journal_pilotage.csv": 0, "journal_cameras.csv": 0}
        self.fini = False
        os.makedirs(dossier, exist_ok=True)
        try:
            ecrire_json(os.path.join(dossier, "infos.json"), infos)
        except Exception as e:                   # le robot doit pouvoir rouler même sans ces informations
            print(f"ATTENTION : infos.json non écrit ({e!r})", flush=True)
        for nom, entete in zip(("journal_pilotage.csv", "journal_cameras.csv"), entetes(pilote)):
            with open(os.path.join(dossier, nom), "w", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(entete)

    def sauver(self):
        """Complète les journaux sur le disque ; sans effet une fois le dossier fini."""
        with self.verrou:
            if self.fini:
                return
            self._ecrire()

    def _ecrire(self):
        for nom, lignes in (("journal_pilotage.csv", self.journal), ("journal_cameras.csv", self.journal_cameras)):
            n0 = self.ecrites[nom]
            nouvelles = lignes[n0:]
            if nouvelles:
                with open(os.path.join(self.dossier, nom), "a", newline="", encoding="utf-8") as f:
                    csv.writer(f).writerows(nouvelles)
                    f.flush()
                    os.fsync(f.fileno())
                self.ecrites[nom] = n0 + len(nouvelles)
        ecrire_json(os.path.join(self.dossier, "arrivees.json"), list(self.arrivees))
        if self.pilote.partie is not None:
            ecrire_json(os.path.join(self.dossier, "partie.json"), self.pilote.partie.bilan())

    def finir(self):
        """Dernière écriture, infos.json complété, puis resume.json EN DERNIER : sa présence dit que
        l'essai est complet (scripts/rapatrier_pi.py). Renvoie le résumé."""
        with self.verrou:
            if self.fini:
                return None
            self._ecrire()
            fin = datetime.datetime.now()
            self.infos.update(fin=fin.isoformat(timespec="seconds"),
                              duree_s=round((fin - self.debut).total_seconds(), 1))
            if self.pilote.partie is not None:
                self.infos["statut_partie"] = self.pilote.partie.statut
            try:
                ecrire_json(os.path.join(self.dossier, "infos.json"), self.infos)
            except Exception as e:
                print(f"ATTENTION : infos.json non complété ({e!r})", flush=True)
            resume = resumer(self.pilote, self.journal_cameras)
            ecrire_json(os.path.join(self.dossier, "resume.json"), resume)
            self.fini = True
            return resume


def sauvegarder_en_continu(pilote, arret):
    """Fil : complète les journaux du dossier en cours toutes les SAUVEGARDE_S secondes."""
    signale = False
    while not arret.wait(SAUVEGARDE_S):
        try:
            if pilote.journaux is not None:
                pilote.journaux.sauver()
        except Exception as e:                   # carte pleine... : on le dit une fois, le robot continue
            if not signale:
                print(f"ATTENTION : journaux non sauvegardés ({e!r})", flush=True)
                signale = True


def resumer(pilote, journal_cameras=None):
    """Chiffres à relever après un essai (aussi écrits dans resume.json)."""
    j = pilote.journal_cameras if journal_cameras is None else journal_cameras
    if not j:
        return {}
    n = len(pilote.voies)
    ok = np.array([[l[1 + 2 * k] for k in range(n)] for l in j], dtype=float)
    acc = np.array([l[1 + 2 * n] for l in j], dtype=float)
    calc = np.array([l[2 * n + 8] for l in j], dtype=float)
    ecarts = [l[2 * n + 5] for l in j if l[2 * n + 5] != ""]
    duree = j[-1][0] - j[0][0]
    r = {"tours_de_localisation": len(j), "tours_par_s": round(len(j) / duree, 1) if duree > 0 else None,
         "calcul_ms_median": round(float(np.median(calc)), 1),
         "calcul_ms_p90": round(float(np.percentile(calc, 90)), 1),
         "part_tours_avec_pose": round(float(acc.mean()), 3), "recalages": pilote.recalages}
    for k, v in enumerate(pilote.voies):
        r[f"part_reussite_{v.nom}"] = round(float(ok[:, k].mean()), 3)
    if n > 1:
        r["part_toutes_cameras"] = round(float((ok.sum(1) == n).mean()), 3)
        if ecarts:
            r["ecart_cameras_mm_median"] = round(float(np.median(ecarts)), 1)
    r["corrections_roues"] = getattr(pilote, "corrections_roues", None)
    if getattr(pilote, "came", None) is not None:
        r["gestes_came"] = pilote.gestes          # [instant depuis le lancement (s), geste]
    # Coupures de l'USB pendant l'essai (le programme rouvre la liaison, voir LiaisonArduino) :
    # 16/12/2026, les pompes de la came faisaient sauter les ports USB du Pi.
    robot = getattr(pilote, "robot", None)
    base = getattr(robot, "robot", robot)                         # sous RouesCorrigees
    liaison_came = getattr(getattr(pilote, "came", None), "liaison", None)
    coupures = {"base": getattr(base, "coupures", None), "came": getattr(liaison_came, "coupures", None)}
    if any(coupures.values()):
        r["coupures_usb"] = coupures
    if getattr(pilote, "deblocage", None) is not None:
        r["deblocages"] = pilote.deblocage.bilan()             # --deblocage : déclenchés, réussis
    if pilote.args.simulation:
        r["decalage_sim_s"] = round(getattr(pilote, "decalage_sim", 0.0), 2)   # voir POSE_ATTENDUE_PI_S
    return r


class ServeurPage(ThreadingHTTPServer):
    """Serveur de la page. Un seul programme par port : sous Windows, SO_REUSEADDR (que Python met par
    défaut) laisse un second programme lancé sur le même port le PRENDRE sans rien dire, et le premier
    continue à calculer en cachette (09/12/2026 : trois simulations à la fois sur le PC de Jean, chacune
    plus lente). Sous Linux, SO_REUSEADDR sert seulement à relancer tout de suite après un arrêt, et un
    second programme est refusé quand même."""
    allow_reuse_address = os.name != "nt"
    daemon_threads = True


def verifier_port_libre(port):
    """Arrête le programme tout de suite (avant de charger quoi que ce soit) si un autre programme
    sert déjà une page sur ce port."""
    try:
        ServeurPage(("0.0.0.0", port), BaseHTTPRequestHandler).server_close()
    except OSError:
        print(f"\nLe port {port} est déjà pris : un autre piloter (ou une simulation) tourne déjà sur ce PC.\n"
              f"Ferme-le (Ctrl+C dans sa fenêtre), ou choisis une autre page avec --port-web {port + 1}.",
              flush=True)
        sys.exit(1)


def serveur(pilote, port):
    page = open(PAGE, encoding="utf-8").read().encode()

    class Gestionnaire(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def repondre(self, corps, type_contenu, code=200):
            self.send_response(code)
            self.send_header("Content-Type", type_contenu)
            self.send_header("Content-Length", str(len(corps)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(corps)

        def do_GET(self):
            if self.path == "/":
                self.repondre(page, "text/html; charset=utf-8")
            elif self.path == "/carte.png":
                self.repondre(pilote.png_carte, "image/png")
            elif self.path == "/localisabilite.png" and pilote.png_localisabilite:
                self.repondre(pilote.png_localisabilite, "image/png")
            elif self.path == "/etat.json":
                self.repondre(json.dumps(pilote.etat()).encode(), "application/json")
            elif self.path == "/jeu/plan.json":
                from jeu.monde import plan_table
                self.repondre(json.dumps(plan_table()).encode(), "application/json")
            elif self.path.startswith("/camera/") and self.path.endswith(".mjpg"):
                try:
                    voie = pilote.voies[int(self.path[len("/camera/"):-len(".mjpg")])]
                except (ValueError, IndexError):
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=image")
                self.end_headers()
                vu = 0
                try:
                    while pilote.en_marche:
                        with pilote.cond_jpeg:
                            pilote.cond_jpeg.wait_for(lambda: voie.numero_jpeg > vu, timeout=5)
                            jpeg, vu = voie.jpeg, voie.numero_jpeg
                        if jpeg:
                            self.wfile.write(b"--image\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            try:
                d = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                d = {}
            if self.path == "/cible" and "x" in d and "y" in d:
                pilote.definir_cible(d["x"], d["y"], d.get("cap"))
            elif self.path == "/stop":
                pilote.stop()
            elif self.path == "/couper":
                pilote.stop()
                pilote.robot.couper()
                pilote.statut = "moteurs coupés"
            elif self.path == "/vitesse" and ("vmax" in d or "accel" in d):
                pilote.regler(d.get("vmax"), d.get("accel"))
            elif self.path == "/jeu" and pilote.partie is not None and "action" in d:
                p = pilote.partie
                if d["action"] == "demarrer":
                    pilote.avant_match()
                    if p.demarrer(d.get("couleur"), d.get("duree_match")):
                        pilote.match_dans_dossier = True
                elif d["action"] == "pause":
                    p.pause()                      # d'abord la partie : elle note où en était le robot
                    pilote._arreter("partie en pause")
                elif d["action"] == "reprendre":
                    p.reprendre()
                elif d["action"] == "reinitialiser":
                    p.reinitialiser(d.get("couleur"))
                    pilote._arreter("partie réinitialisée")
            elif self.path == "/adversaire" and pilote.partie is not None:
                if d.get("present", True) and "x" in d and "y" in d:
                    pilote.partie.placer_adversaire(d["x"], d["y"], d.get("cap", 0.0), True)
                elif not d.get("present", True):
                    pilote.partie.placer_adversaire(0, 0, 0, present=False)
            else:
                self.send_error(400)
                return
            self.repondre(b"{}", "application/json")

    srv = ServeurPage(("0.0.0.0", port), Gestionnaire)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--simulation", action="store_true", help="robot et caméra simulés (aucun matériel)")
    ap.add_argument("--port", default="/dev/ttyACM0", help="port série de l'Arduino")
    ap.add_argument("--cameras-vraies", help="simulation : caméras réellement montées, si différentes de --cameras")
    ap.add_argument("--cameras", default=CONFIG_CAMERAS,
                    help="fichier JSON des caméras (position, inclinaison, connecteur), voir tapis/config_cameras.py")
    ap.add_argument("--taille", default=None, help="images traitées (défaut 1152x648, 640x360 en simulation)")
    ap.add_argument("--mise-au-point", type=float, default=1.4)
    ap.add_argument("--exposition-us", type=int, default=4000)
    ap.add_argument("--commande", help="remplace rpicam-vid pour toutes les caméras (tests)")
    ap.add_argument("--depart", type=float, nargs=3, metavar=("X", "Y", "CAP"),
                    help="pose de départ connue (sinon recherche dans toute la carte)")
    ap.add_argument("--vmax", type=float, default=200.0, help="vitesse max de départ (mm/s, 1 000 au plus)")
    ap.add_argument("--roue-max", type=float, default=700.0,
                    help="vitesse max d'une roue (mm/s ; au-delà les moteurs décrochent ; 0 = pas de plafond)")
    ap.add_argument("--accel", type=float, default=800.0, help="accélération max (mm/s², réglable sur la page)")
    ap.add_argument("--freinage", type=float, default=None,
                    help="freinage prévu à l'approche (mm/s² ; défaut : les trois quarts de --accel)")
    ap.add_argument("--tolerance", type=float, default=5.0, help="arrivé quand la distance à la cible est sous (mm)")
    ap.add_argument("--port-web", type=int, default=8000)
    ap.add_argument("--pdf", help="PDF du tapis pour une carte en couleur")
    ap.add_argument("--localisabilite", default=CARTE_LOCALISABILITE,
                    help="CSV de scripts/carte_localisabilite.py, calculé pour ce montage")
    ap.add_argument("--roues", default=CHEMIN_ROUES,
                    help="corrections des roues (scripts/calibrer_robot.py) ; « aucun » pour ne rien corriger")
    ap.add_argument("--scenario", help="cibles enchaînées sans la page, ex. \"800,1200;1500,700,90\" (tests)")
    ap.add_argument("--duree-max", type=float, help="arrêt automatique au bout de ce temps (s, tests)")
    ap.add_argument("--sortie", default=None,
                    help="dossier des journaux (défaut : donnees/pilotage/<date_heure>_<bleu|jaune|cibles>, neuf à "
                         "chaque lancement ; un dossier qui contient déjà un essai n'est jamais écrasé)")
    ap.add_argument("--nom", default=None, help="mot ajouté au nom du dossier des journaux (ex. essai3)")
    ap.add_argument("--estimateur", choices=("kalman", "simple"), default="kalman",
                    help="kalman : filtre qui pondère odométrie et caméras (défaut) ; simple : ancien recalage complet")
    ap.add_argument("--sim-retard", type=float, default=0.05,
                    help="simulation : âge d'une image à sa réception (s)")
    ap.add_argument("--sim-horodatage", choices=("capteur", "reception"), default="capteur",
                    help="simulation : image datée de sa prise de vue (capteur) ou de sa réception (ancien défaut)")
    ap.add_argument("--sim-periode", type=float, default=0.06,
                    help="simulation : durée minimale d'un tour de localisation (s ; ~0,06 sur le Pi 5)")
    ap.add_argument("--sim-bruit", type=float, default=4.0,
                    help="simulation : tremblement des poses caméra à 100 mm/s (mm, écart-type)")
    ap.add_argument("--sim-aveugle", type=float, nargs=2, metavar=("DEBUT", "FIN"),
                    help="simulation : caméras aveugles entre ces deux instants (s depuis le lancement)")
    ap.add_argument("--sim-bruit-arret", type=float, default=0.5,
                    help="simulation : tremblement des poses caméra à l'arrêt (mm)")
    ap.add_argument("--sim-glissement", type=float, nargs=3, metavar=("AVANT", "CRABE", "ROTATION"),
                    help="simulation : part du déplacement perdue par les roues (défaut 0.04 0.10 0.06 ; "
                         "le vrai robot du 03/12/2026 : 0 0.21 0)")
    ap.add_argument("--jeu", choices=("jaune", "bleu"),
                    help="partie simulée : pierres et robot adverse virtuels (dossier jeu/), notre couleur")
    ap.add_argument("--duree-match", type=float, default=100.0,
                    help="partie simulée : durée du match en s (100 = règlement ; 0 = sans limite, essais)")
    ap.add_argument("--config-jeu", default=None, help="partie simulée : fichier de config (défaut config/jeu.json)")
    ap.add_argument("--demarrer-partie", action="store_true",
                    help="partie simulée : démarrer dès que le robot est localisé, quitter à la fin (essais)")
    ap.add_argument("--came", nargs="?", const="auto", default=None,
                    help="came à ventouses : carte arduino/came/came.ino, port trouvé tout seul (--came) ou donné "
                         "(--came /dev/ttyUSB0) ; simulée avec --simulation")
    ap.add_argument("--essai-prise", choices=sorted(CARRIERES), default=None,
                    help="essai : le robot va prendre cette carrière avec la came, revient à son point de "
                         "départ, et s'arrête (bouton « Démarrer » de la page). Couleur : --jeu (jaune par défaut)")
    ap.add_argument("--ramassage", nargs="*", metavar="CARRIERE_ZONE", default=None,
                    help="au lieu d'un match : la came prend de VRAIES pierres et les pose dans nos murs "
                         "(jeu/ramassage.py), puis le robot rentre. Par paires carrière zone, dans l'ordre, ex. "
                         "« --ramassage bord_bas_750 B1 centre_bas D1 » ; sans paire, le plan de "
                         "config/ramassage.json. Avec --came. Couleur : --jeu (jaune par défaut)")
    ap.add_argument("--config-ramassage", default="config/ramassage.json",
                    help="--ramassage : fichier des réglages (came, encombrement du robot, plan par défaut)")
    ap.add_argument("--face-ventouses", type=float, default=None, metavar="MM",
                    help="--ramassage : distance du centre du robot au bout des ventouses (came en prise), à la "
                         "place de celle de config/ramassage.json")
    ap.add_argument("--decalage-came", type=float, default=None, metavar="MM",
                    help="--ramassage : milieu des ventouses devant (+) ou derrière (-) le centre du robot, à la "
                         "place de celui de config/ramassage.json")
    ap.add_argument("--deblocage", dest="deblocage", action="store_true", default=None,
                    help="robot qui ne bouge plus alors que la consigne le fait rouler (mouvements à deux roues, "
                         "16/12/2026) : il essaie une seule composante de la consigne, tourner, avancer ou crabe "
                         "(tapis/deblocage.py). Toujours avec --ramassage, sauf --sans-deblocage")
    ap.add_argument("--sans-deblocage", dest="deblocage", action="store_false",
                    help="pas de déblocage, même avec --ramassage")
    args = ap.parse_args()
    if args.deblocage is None:
        args.deblocage = args.ramassage is not None
    if (args.essai_prise or args.ramassage is not None) and not args.jeu:
        args.jeu = "jaune"
    if args.ramassage is not None and args.essai_prise:
        ap.error("--ramassage et --essai-prise ne vont pas ensemble")
    reglages_ramassage = None
    if args.ramassage is not None:
        from jeu import ramassage
        chemin = args.config_ramassage
        if not os.path.isabs(chemin) and not os.path.exists(chemin):
            chemin = os.path.join(os.path.dirname(__file__), "..", chemin)
        try:
            reglages_ramassage = ramassage.charger(chemin, plan=ramassage.lire_paires(args.ramassage),
                                                   face_mm=args.face_ventouses, decalage_mm=args.decalage_came)
        except (ValueError, OSError) as e:
            raise SystemExit(f"Ramassage impossible : {e}")
        args.nom = args.nom or "ramassage"
    if args.taille is None:
        args.taille = "640x360" if args.simulation else "1152x648"
    verifier_port_libre(args.port_web)
    args.ligne_de_commande = " ".join(sys.argv)
    debut = datetime.datetime.now()
    args.sortie, message = choisir_dossier(args.sortie, mode_essai(args.jeu, args.simulation), args.nom, debut)
    if message:
        print(message, flush=True)
    cv2.setNumThreads(2)

    def sur_sigterm(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, sur_sigterm)
    # Terminal fermé ou connexion SSH coupée : on s'arrête aussi proprement (robot arrêté, journaux écrits).
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, sur_sigterm)
    pilote = Pilote(args)
    pilote.t_debut = time.monotonic()
    os.makedirs(args.sortie, exist_ok=True)
    try:
        infos = infos_essai(args.sortie, args, debut,
                            calibration=calibration_utilisee(args.cameras, None if args.roues == "aucun" else args.roues))
        infos["corrections_roues_appliquees"] = pilote.corrections_roues
        infos["vitesse_acceleration"] = {"vmax": args.vmax, "roue_max_mm_s": args.roue_max, "accel": args.accel,
                                         "accel_appliquee": pilote.controleur.a_max,
                                         "freinage": pilote.controleur.a_freinage,
                                         "accel_limite_arduino": round(pilote.accel_limite, 1)}
        infos["arduino"] = {"reglages": pilote.reglages_arduino, "avertissement": pilote.avertissement}
        infos["stabilisation_cameras"] = bool(P.STABILISATION)
        if reglages_ramassage is not None:
            infos["ramassage"] = reglages_ramassage
    except Exception as e:                       # le robot doit pouvoir rouler même sans ces informations
        print(f"ATTENTION : infos.json incomplet ({e!r})", flush=True)
        infos = {"dossier": os.path.basename(args.sortie), "debut": debut.isoformat(timespec="seconds"),
                 "erreur_infos": repr(e)}
    pilote.journaux = Journaux(pilote, args.sortie, infos, debut)
    arret_sauvegarde = threading.Event()
    fil_sauvegarde = threading.Thread(target=sauvegarder_en_continu, args=(pilote, arret_sauvegarde), daemon=True)
    fil_sauvegarde.start()
    print(f"Journaux de cet essai : {args.sortie} (complétés toutes les {SAUVEGARDE_S:.0f} s)", flush=True)
    if args.jeu:
        from jeu.monde import CHEMIN_CONFIG, charger_config
        from jeu.partie import Partie
        cfg = charger_config(args.config_jeu or CHEMIN_CONFIG)
        if args.essai_prise:
            from jeu.strategie import Action
            titre = f"Essai : la came prend la carrière {args.essai_prise}"
            pilote.partie = Partie(pilote, args.jeu, cfg, duree_match=0, plan_seul=True,
                                   actions=[Action("prendre", "avant", args.essai_prise, titre=titre)])
        elif reglages_ramassage is not None:
            # Vraie partie : seulement les actions du plan (la vraie came), puis retour dans la salle du trône.
            cfg = ramassage.config_jeu(reglages_ramassage, args.config_jeu)
            pilote.emplacement_came = ramassage.emplacement(reglages_ramassage)
            pilote.partie = Partie(pilote, args.jeu, cfg, duree_match=args.duree_match,
                                   actions=ramassage.actions(reglages_ramassage), plan_seul=True,
                                   fin_plan="retour", miroir_cotes=False)
            for ligne in ramassage.resume(reglages_ramassage, cfg):
                print(ligne, flush=True)
        else:
            pilote.partie = Partie(pilote, args.jeu, cfg, duree_match=args.duree_match)
        # La partie calcule ses chemins en Python pendant que la boucle de commande tourne. Python passe
        # la main d'un fil à l'autre toutes les 5 ms ; 1 ms ici, pour que les consignes partent à l'heure.
        sys.setswitchinterval(0.001)
        threading.Thread(target=pilote.partie.boucle, daemon=True).start()
        r = cfg["robot"]
        print(f"Partie simulée ({args.jeu}) : robot {r['long_mm']:.0f} x {r['larg_mm']:.0f} mm, "
              f"30 pierres virtuelles ; bouton « Démarrer » sur la page.", flush=True)
        if args.essai_prise:
            print(f"ESSAI DE PRISE : « Démarrer » -> le robot va prendre la carrière {args.essai_prise} avec la "
                  f"came{'' if pilote.came else ' (pas de came branchée : --came)'}, revient à son point de "
                  f"départ et s'arrête.", flush=True)
        if reglages_ramassage is not None:
            print(f"VRAIE PARTIE DE RAMASSAGE ({args.jeu}, {args.duree_match:.0f} s) : « Démarrer » -> le robot "
                  f"prend les vraies pierres du plan et les pose dans nos murs, puis rentre dans la salle du "
                  f"trône." + ("" if pilote.came else " ATTENTION : pas de came (--came) : les gestes ne sont "
                               "que dans le journal."), flush=True)
    serveur(pilote, args.port_web)
    fil_localisation = threading.Thread(target=pilote.boucle_localisation, daemon=True)
    fil_localisation.start()
    print(f"Page de pilotage : http://<adresse>:{args.port_web}   (Ctrl+C pour arrêter)", flush=True)
    scenario = None
    if args.scenario:
        scenario = [tuple(float(v) for v in c.split(",")) + ((None,) if c.count(",") == 1 else ())
                    for c in args.scenario.split(";")]
    try:
        pilote.boucle_commande(scenario)
    except KeyboardInterrupt:
        pass
    finally:
        pilote.en_marche = False
        pilote.robot.arreter()
        if pilote.came is not None:
            pilote.came.fermer()                 # pompes éteintes, servo relâché
        for v in pilote.voies:
            if v.flux is not None:
                v.flux.arreter()
        # La boucle de localisation finit son tour avant la fin du programme : sinon Python pouvait
        # s'arrêter au milieu d'un calcul et afficher « Exception in thread » (sans conséquence).
        fil_localisation.join(timeout=2.0)
        arret_sauvegarde.set()
        fil_sauvegarde.join(timeout=5.0)
        if pilote.partie is not None:
            pilote.partie.en_marche = False
        journaux = pilote.journaux
        resume = journaux.finir()                # journaux complétés, infos.json, resume.json en dernier
        try:
            print("Résumé :", json.dumps(resume, ensure_ascii=False), flush=True)
            print(f"Journaux de cet essai : {journaux.dossier}", flush=True)
        except OSError:
            pass                                 # terminal déjà fermé (SIGHUP) : les fichiers sont écrits


if __name__ == "__main__":
    main()
