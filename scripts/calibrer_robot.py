"""
Calibrer un robot sur le tapis en UNE commande : caméras et roues, rien à
mesurer à la main, rien à recopier.

  1. le robot roule seul ~40 s en filmant (scripts/enregistrer_calibration.py) :
     en avant, un tour sur place, en arrière, puis 40 cm en crabe vers sa
     gauche et retour ;
  2. calcul du montage de chaque caméra, amorcé par les tags ArUco du tapis,
     et des corrections des roues, crabe compris (scripts/calibrer_en_roulant.py) ;
  3. contrôles automatiques : séquence complète, assez d'images reconnues,
     mesures stables, montage plausible, les caméras d'accord sur la position
     du robot, roues plausibles. Le contrôle du crabe ne bloque rien : si sa
     mesure n'est pas sûre, le reste est installé quand même et le facteur de
     crabe d'avant est gardé (voir crabe_a_installer) ;
  4. si tout est bon : carte de localisabilité recalculée pour ce montage, puis
     installation : config/cameras.json, config/camera_<nom>_calibree.json,
     config/roues.json (corrections des roues appliquées par le Pi, sans
     toucher à base_pilotee.ino) et donnees/localisabilite/. Les anciens
     fichiers sont gardés dans config/historique/<date>/ ;
     sinon : rien n'est remplacé, et le rapport dit quoi faire.

[Pi] Robot posé au centre de la table (1500, 1000), avant vers le côté bleu,
à 10 cm et 10° près, 60 cm libres devant et 50 cm libres sur sa gauche ; main
sur l'interrupteur des moteurs :
  python3 -m scripts.calibrer_robot --port /dev/ttyACM0
Ailleurs : --depart X Y CAP (x compté depuis le bord jaune, cap 0 = avant vers
le côté bleu), par exemple à 1 m du bord jaune pour que le tour sur place se
fasse au centre :
  python3 -m scripts.calibrer_robot --depart 1000 1000 0
Si le robot n'est pas posé à --depart, le calcul part de la position vue par
les caméras et le rapport le dit.
Refaire le calcul d'un essai déjà enregistré (le robot ne bouge pas) :
  python3 -m scripts.calibrer_robot --essai donnees/calibration/2026-12-01_14h05
Revenir à la configuration d'avant une installation :
  python3 -m scripts.calibrer_robot --restaurer config/historique/2026-12-01_14h07
[PC] Essai complet sans matériel (le robot et les caméras sont simulés ; la
configuration réelle n'est pas touchée : l'installation se fait dans le bac à
sable donnees/bac_a_sable/) :
  python -m scripts.calibrer_robot --simulation --cameras-vraies config/simulation_cameras_vraies.json

Rapport : donnees/calibration/<essai>/rapport_calibration.txt (et .json).
"""

import argparse
import csv
import glob
import json
import math
import os
import shutil
import subprocess
import sys
from datetime import datetime

import cv2
import numpy as np

from scripts.calibrer_en_roulant import (CONVERGENCE, PASSES_MAX, calibrer, lignes_cameras, lignes_roues,
                                         phases_manquantes, phases_prevues)
from tapis.calibration import moyenne_angles_deg
from tapis.config_cameras import charger_cameras, sauver_cameras
from tapis.reperes import ecart_angle_deg
from tapis.roues import (CHEMIN_INO, PLAGE_CRABE, PLAGE_DISTANCE, PLAGE_ROTATION, charger_roues,
                         constantes_arduino, equivalent_arduino, sauver_roues)

RACINE = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
CONFIG_CAMERAS = os.path.join(RACINE, "config", "cameras.json")

# Contrôles. Simulation (27/11 et 01/12) : dispersions sous 1 mm et 0,1°,
# caméras d'accord à 0,4 mm. Essai réel du 01/12 : 49 et 52 images sur 89,
# centres de rotation vus par les deux caméras à 1,7 mm l'un de l'autre.
IMAGES_MIN = 25
PART_IMAGES_MIN = 0.25
DISPERSION_MAX = {"hauteur": 12.0, "inclinaison": 1.5, "roulis": 1.5, "lacet": 3.0, "x": 20.0, "y": 20.0}
# Ces limites en mm ont été réglées avec les caméras à ~16 cm du tapis. Plus
# haut, une caméra regarde plus loin et chaque image place la caméra un peu
# moins précisément, en proportion : le 07/12/2026, caméras à 33 cm, hauteur à
# ±13-15 mm d'une image à l'autre sur les DEUX caméras, alors qu'elles étaient
# d'accord à 0,4 mm sur le centre de rotation. Les limites en mm suivent donc
# la hauteur au-delà de 16 cm ; celles en degrés ne changent pas.
HAUTEUR_REFERENCE_MM = 160.0
DISPERSION_EN_MM = ("hauteur", "x", "y")
RESIDU_MAX_PX = 2.5
HAUTEUR_PLAUSIBLE = (40.0, 450.0)
INCLINAISON_PLAUSIBLE = (5.0, 85.0)
ECART_CENTRES_MAX_MM = 10.0
ECART_ARRET_MAX_MM = 15.0
ECART_ARRET_MAX_DEG = 1.5
DISPERSION_ROUES_MAX = 0.05
# Crabe : mesures par caméra et par sens. Sur les matchs du 03/12/2026 le
# robot glisse autant vers la gauche que vers la droite (0,78 et 0,78).
DISPERSION_CRABE_MAX = 0.10
LOCALISABILITE_MIN = 0.5           # en dessous : avertissement (pas un échec)
ROULAGES_GARDES = 3                # roulages gardés dans donnees/calibration/ (les plus vieux sont effacés)


class Journal:
    """Affiche et garde chaque ligne, pour le rapport."""

    def __init__(self):
        self.lignes = []

    def __call__(self, texte=""):
        for l in str(texte).split("\n"):
            print(l, flush=True)
            self.lignes.append(l)


def horodatage():
    return datetime.now().strftime("%Y-%m-%d_%Hh%M")


def dossier_neuf(parent, nom):
    chemin, k = os.path.join(parent, nom), 2
    while os.path.exists(chemin):
        chemin, k = os.path.join(parent, f"{nom}_{k}"), k + 1
    return chemin


def rel(chemin):
    """Chemin vu depuis le dossier du code (d'où toutes les commandes se lancent)."""
    try:
        return os.path.relpath(chemin, RACINE).replace("\\", "/")
    except ValueError:                       # Windows : autre lecteur
        return os.path.abspath(chemin)


# ------------------------------------------------------------------ contrôles
def pose_robot(p, montage):
    """Pose du robot (x, y, cap) déduite de la pose d'une caméra et de son montage."""
    cap = p["direction"] - montage.lacet_deg
    c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
    return (p["x"] - (c * montage.x_mm - s * montage.y_mm), p["y"] - (s * montage.x_mm + c * montage.y_mm), cap)


def poses_aux_arrets(poses, montage):
    """{phase d'arrêt: (x, y, cap) médians du robot} vus par une caméra.
    Sans les arrêts de l'aller-retour en crabe (arret4, arret5) : ce contrôle
    bloque l'installation, et le crabe ne doit rien bloquer."""
    sortie = {}
    for phase in ("arret0", "arret1", "arret2", "arret3"):
        r = [pose_robot(p, montage) for _, ph, p in poses if ph == phase]
        if len(r) >= 2:
            a = np.array(r)
            sortie[phase] = (float(np.median(a[:, 0])), float(np.median(a[:, 1])), moyenne_angles_deg(a[:, 2]))
    return sortie


def controle(titre, ok, detail, conseil="", bloquant=True):
    """bloquant False : un échec est signalé mais n'empêche pas l'installation."""
    return {"titre": titre, "ok": bool(ok), "detail": detail, "conseil": "" if ok else conseil,
            "bloquant": bool(bloquant)}


def crabe_mesure(r):
    """Le facteur de crabe d'une calibration est-il assez sûr pour être
    installé ? (facteur ou None, détail, conseil). Conseil vide : rien à
    reprocher (facteur sûr, ou essai enregistré sans aller-retour en crabe)."""
    if not r or not r.get("crabe_prevu"):
        return None, "pas mesuré : essai enregistré avec l'ancienne séquence, sans aller-retour en crabe", ""
    kc, mesures = r.get("facteur_crabe"), r.get("mesures_crabe") or []
    if kc is None:
        return None, "pas de mesure du crabe", ("Les caméras n'ont pas vu le robot aux arrêts de l'aller-retour en "
                                                "crabe (robot sorti du tapis, caméra masquée ?).")
    detail = f"crabe × {kc:.4f} (mesures {', '.join(f'{v:.3f}' for v in mesures)})"
    if min(mesures) < 0:
        return None, detail, ("Le robot est parti vers la DROITE quand l'Arduino lui demandait d'aller vers la gauche : "
                              "vérifie le sens des roues avec scripts.tester_base (roues en l'air).")
    if kc < 0.3:
        return None, detail, ("Le robot n'a presque pas bougé sur le côté alors que l'Arduino croyait rouler : robot "
                              "gêné par un obstacle, rouleaux bloqués ou roues qui patinent sur place.")
    if not PLAGE_CRABE[0] <= kc <= PLAGE_CRABE[1]:
        return None, detail, (f"Le robot fait {kc:.2f} fois le crabe demandé : c'est hors de ce qu'on attend d'un robot "
                              f"mecanum ({PLAGE_CRABE[0]} à {PLAGE_CRABE[1]}). Robot gêné, ou rouleaux en mauvais état.")
    if len(mesures) > 1 and np.ptp(mesures) > DISPERSION_CRABE_MAX:
        return None, detail, ("Les mesures du crabe ne sont pas cohérentes entre l'aller et le retour, ou entre les "
                              "caméras : le robot a été gêné d'un côté, ou une roue patine.")
    return float(kc), detail, ""


def dispersion_max(hauteur_mm):
    """(limites de dispersion pour une caméra à cette hauteur, facteur appliqué aux limites en mm)."""
    k = max(1.0, float(hauteur_mm) / HAUTEUR_REFERENCE_MM)
    return {c: v * k if c in DISPERSION_EN_MM else v for c, v in DISPERSION_MAX.items()}, k


def phrase_depart(depart):
    """Où poser le robot, en mots, d'après --depart (x compté depuis le bord
    jaune de la table, cap 0 = avant vers le côté bleu). Avant le 07/12/2026,
    le programme disait toujours « au centre de la table », même avec un autre
    --depart : Jean a posé le robot au centre au lieu de 1 m du bord jaune."""
    x, y, cap = (float(v) for v in depart)
    if abs(x - 1500) < 1 and abs(y - 1000) < 1:
        ou = "Robot au centre de la table (1500, 1000)"
    else:
        bord = f"{x / 10:.0f} cm du bord de la table côté jaune" if x <= 1500 else \
            f"{(3000 - x) / 10:.0f} cm du bord de la table côté bleu"
        ou = (f"Robot posé en ({x:.0f}, {y:.0f}) : son centre à {bord}, "
              + ("au milieu dans la largeur" if abs(y - 1000) < 1 else f"et à {y / 10:.0f} cm du bord y = 0"))
    c = float(ecart_angle_deg(cap, 0.0))
    if abs(c) < 1:
        sens = "avant vers le côté bleu"
    elif abs(abs(c) - 180) < 1:
        sens = "avant vers le côté jaune"
    else:
        sens = f"cap {cap:.0f}° (0 = avant vers le côté bleu)"
    return f"{ou}, {sens}"


def crabe_a_installer(r, chemin_roues, chemin_ino=CHEMIN_INO):
    """Facteur de crabe à écrire dans config/roues.json : (facteur ou None,
    d'où il vient, phrase pour le journal).

    Celui de cette calibration s'il est sûr. Sinon celui du fichier déjà en
    place, s'il est encore valable (mêmes DIAMETRE_MM et L_MM, valeur
    plausible) : un facteur mesuré il y a quelques jours sur le même robot vaut
    bien mieux que pas de correction du tout (le robot ne ferait que 80 % du
    crabe demandé). Sinon None : le crabe prend le facteur de la ligne droite."""
    kc, _, _ = crabe_mesure(r)
    if kc is not None:
        return kc, "mesuré par cet essai", f"Crabe : le Pi corrigera le crabe avec le facteur mesuré, {kc:.4f}."
    ancien = charger_roues(chemin_roues, chemin_ino)[2]         # None si pas de fichier, ou plus valable
    if ancien is not None:
        d = json.load(open(chemin_roues, encoding="utf-8"))
        origine = d.get("origine_crabe") or ""
        if not origine.startswith("gardé"):
            origine = f"gardé de l'essai {d.get('essai')} ({d.get('date')})"
        return ancien, origine, (f"Crabe : pas de mesure sûre dans cet essai ; le facteur de crabe déjà en place "
                                 f"est gardé ({ancien:.4f}, {origine}).")
    return None, None, ("Crabe : pas de mesure sûre dans cet essai et pas de facteur déjà en place : le crabe n'est "
                        "PAS corrigé (le robot fera environ 80 % du crabe demandé, comme avant). Refais la "
                        "calibration pour le mesurer.")


def controler(c):
    """Liste des contrôles d'une calibration (résultat de calibrer())."""
    sortie = []
    manque = phases_manquantes(c["meta"])
    sortie.append(controle(
        "séquence complète", not manque,
        f"les {len(phases_prevues(c['meta']))} phases ont été enregistrées" if not manque
        else f"phases manquantes : {', '.join(manque)}",
        "L'enregistrement s'est arrêté avant la fin (Ctrl+C, Arduino débranché, plus de batterie ?). Refais-le."))

    for nom, message in c["erreurs"].items():
        sortie.append(controle(
            f"{nom} : calibration", False, message,
            "Vérifie que cette caméra voit le tapis (image nette, rien devant l'objectif, câble marqué CAMERA), "
            f"que le robot était bien posé là où le disait --depart ({phrase_depart(c['meta'].get('depart', (1500, 1000, 0)))}), et "
            "qu'au moins un tag ArUco (les 4 carrés noir et blanc du tapis) passe devant la caméra pendant le tour "
            "sur place."))

    for cam in c["cameras"]:
        g, m, nom = c["resultats"][cam.nom], cam.montage, cam.nom
        part = g["images"] / max(1, g["images_total"])
        sortie.append(controle(
            f"{nom} : assez d'images reconnues", g["images"] >= IMAGES_MIN and part >= PART_IMAGES_MIN,
            f"{g['images']} images sur {g['images_total']} ({part:.0%} ; il en faut au moins {IMAGES_MIN} "
            f"et {PART_IMAGES_MIN:.0%})",
            "La caméra reconnaît trop peu d'images : flou (caméra qui bouge, mise au point), objectif sale, "
            "reflets, ou caméra qui regarde trop loin (pas assez inclinée vers le sol)."))

        larg = {"hauteur": np.ptp(g["hauteur_p5_p95"]), "inclinaison": np.ptp(g["inclinaison_p5_p95"]),
                "roulis": np.ptp(g["roulis_p5_p95"]), "lacet": np.ptp(g["lacet_p5_p95"]),
                "x": np.ptp(g["x_p5_p95"]), "y": np.ptp(g["y_p5_p95"])}
        limites, k_hauteur = dispersion_max(m.hauteur_mm)
        trop = [k for k in limites if larg[k] > limites[k]]
        e = g.get("ecart_dernieres_passes")
        converge = e is not None and all(e[k] <= CONVERGENCE[k] for k in CONVERGENCE)
        detail = (f"dispersion (p5–p95) : hauteur {larg['hauteur']:.1f} mm, inclinaison {larg['inclinaison']:.2f}°, "
                  f"roulis {larg['roulis']:.2f}°, lacet {larg['lacet']:.2f}°, x {larg['x']:.1f} mm, "
                  f"y {larg['y']:.1f} mm ; résidu {g['residu_px_median']:.2f} px ; "
                  f"{len(g['passes'])} passes, " + ("montage stable" if converge else "montage encore en mouvement"))
        if k_hauteur > 1.0:
            detail += (f" ; caméra à {m.hauteur_mm:.0f} mm : limites en mm × {k_hauteur:.2f} (hauteur "
                       f"{limites['hauteur']:.0f} mm, x et y {limites['x']:.0f} mm)")
        if trop:
            detail += " ; trop dispersé : " + ", ".join(trop)
        sortie.append(controle(
            f"{nom} : mesures stables", not trop and g["residu_px_median"] <= RESIDU_MAX_PX and converge, detail,
            "Les mesures changent trop d'une image à l'autre : caméra mal fixée (elle bouge quand le robot roule), "
            "objectif qui bouge, ou reflets sur le tapis. Fixe la caméra rigidement et recommence."))

        plausible = (HAUTEUR_PLAUSIBLE[0] <= m.hauteur_mm <= HAUTEUR_PLAUSIBLE[1]
                     and INCLINAISON_PLAUSIBLE[0] <= m.inclinaison_deg <= INCLINAISON_PLAUSIBLE[1])
        sortie.append(controle(
            f"{nom} : montage plausible", plausible,
            f"hauteur {m.hauteur_mm:.0f} mm, inclinaison {m.inclinaison_deg:.1f}°, à {math.hypot(m.x_mm, m.y_mm):.0f} mm "
            "du centre du robot",
            "Ce montage est physiquement impossible pour ce robot : la reconnaissance du tapis s'est trompée. "
            "Recommence en vérifiant la pose de départ."))

    if len(c["cameras"]) >= 2:
        a, b = c["cameras"][:2]
        ra, rb = c["resultats"][a.nom], c["resultats"][b.nom]
        d_centre = math.dist(ra["centre_rotation"], rb["centre_rotation"])
        pa, pb = poses_aux_arrets(c["poses"][a.nom], a.montage), poses_aux_arrets(c["poses"][b.nom], b.montage)
        communes = sorted(set(pa) & set(pb))
        d_mm = max((math.dist(pa[k][:2], pb[k][:2]) for k in communes), default=None)
        d_deg = max((abs(float(ecart_angle_deg(pa[k][2], pb[k][2]))) for k in communes), default=None)
        ok = d_centre <= ECART_CENTRES_MAX_MM and (d_mm is None or (d_mm <= ECART_ARRET_MAX_MM
                                                                     and d_deg <= ECART_ARRET_MAX_DEG))
        detail = f"centre de rotation vu par {a.nom} et {b.nom} : {d_centre:.1f} mm d'écart"
        detail += (f" ; position du robot à l'arrêt ({len(communes)} arrêts vus par les deux) : jusqu'à "
                   f"{d_mm:.1f} mm et {d_deg:.2f}° d'écart" if communes else
                   " ; aucun arrêt vu par les deux caméras")
        sortie.append(controle(
            "les caméras sont d'accord sur la position du robot", ok, detail,
            "Les deux caméras ne placent pas le robot au même endroit : une caméra a probablement bougé pendant "
            "la séquence, ou elle est mal reconnue (regarde laquelle a les mesures les plus dispersées). "
            "Resserre les fixations et recommence."))
    elif c["cameras"] and not c["erreurs"]:
        sortie.append(controle("les caméras sont d'accord sur la position du robot", True,
                               "une seule caméra sur ce robot : contrôle sauté"))

    r = c["roues"]
    if r is None or r["facteur_distance"] is None or r["facteur_rotation"] is None:
        sortie.append(controle("roues plausibles", False, "pas de mesure des roues",
                               "Les caméras n'ont pas vu le robot aux arrêts : refais la séquence."))
    else:
        kd, kr = r["facteur_distance"], r["facteur_rotation"]
        disp_d = np.ptp(r["mesures_distance"]) if len(r["mesures_distance"]) > 1 else 0.0
        disp_r = np.ptp(r["mesures_rotation"]) if len(r["mesures_rotation"]) > 1 else 0.0
        detail = (f"distance × {kd:.4f} (mesures {', '.join(f'{v:.3f}' for v in r['mesures_distance'])}), "
                  f"rotation × {kr:.4f} (mesures {', '.join(f'{v:.3f}' for v in r['mesures_rotation'])})")
        if kd < 0.3:
            conseil = ("Le robot n'a presque pas bougé alors que l'Arduino croyait rouler : moteurs pas alimentés "
                       "(interrupteur, alimentation 24 V, masse du bornier bleu) ou roues en l'air.")
        elif kr < 0:
            conseil = ("Le robot a tourné vers la DROITE alors que l'Arduino lui demandait de tourner vers la gauche. "
                       "Dans base_pilotee.ino, change le signe des 4 valeurs de PIVOT_G, téléverse, vérifie le sens "
                       "avec scripts.tester_base (roues en l'air), puis recommence.")
        elif not PLAGE_DISTANCE[0] <= kd <= PLAGE_DISTANCE[1]:
            conseil = (f"Le robot parcourt {kd:.2f} fois la distance demandée : MICROPAS ou DIAMETRE_MM de "
                       "base_pilotee.ino est faux (cavaliers de micro-pas ?).")
        elif not PLAGE_ROTATION[0] <= kr <= PLAGE_ROTATION[1]:
            conseil = (f"Le robot tourne {kr:.2f} fois l'angle demandé : L_MM de base_pilotee.ino est très loin de "
                       "la réalité ((empattement + voie) / 2), ou une roue patine beaucoup.")
        elif disp_d > DISPERSION_ROUES_MAX or disp_r > DISPERSION_ROUES_MAX:
            conseil = ("Les mesures des roues ne sont pas cohérentes entre l'aller et le retour, ou entre les "
                       "caméras : une roue patine (tapis sale, rouleau bloqué) ou le robot a été gêné. Recommence.")
        else:
            conseil = ""
        sortie.append(controle("roues plausibles", not conseil, detail, conseil))
        # Le crabe ne bloque pas l'installation : les caméras et la ligne droite
        # sont indispensables pour rouler, le crabe fait seulement gagner du temps.
        _, detail, conseil = crabe_mesure(r)
        sortie.append(controle(
            "crabe mesuré", not conseil, detail,
            conseil + " Ce contrôle n'empêche pas d'installer le reste ; pour mesurer le crabe, refais la "
            "calibration avec 50 cm libres à gauche du robot.", bloquant=False))
    return sortie


# ---------------------------------------------------------------- installation
def fichiers_config(base):
    """Fichiers de configuration remplacés par une installation (ceux qui existent)."""
    config = os.path.join(base, "config")
    return [f for f in [os.path.join(config, "cameras.json"), os.path.join(config, "roues.json")]
            + sorted(glob.glob(os.path.join(config, "camera_*_calibree.json"))) if os.path.exists(f)]


def sauvegarder(base, raison):
    """Copie la configuration actuelle dans config/historique/<date>/ ; renvoie ce dossier."""
    hist = dossier_neuf(os.path.join(base, "config", "historique"), horodatage())
    os.makedirs(os.path.join(hist, "config"))
    for f in fichiers_config(base):
        shutil.copy2(f, os.path.join(hist, "config"))
    loc = os.path.join(base, "donnees", "localisabilite")
    if os.path.isdir(loc):
        shutil.copytree(loc, os.path.join(hist, "donnees", "localisabilite"))
    with open(os.path.join(hist, "LISEZ-MOI.txt"), "w", encoding="utf-8") as f:
        f.write(f"Configuration sauvegardée le {datetime.now():%d/%m/%Y à %H:%M} {raison}.\n\n"
                "Pour y revenir (depuis le dossier localisation_tapis) :\n"
                f"  python3 -m scripts.calibrer_robot --restaurer {rel(hist)}\n")
    return hist


def installer(c, proposition, base, essai, journal):
    """Sauvegarde puis remplace caméras, optique, roues et localisabilité dans base."""
    hist = sauvegarder(base, f"avant d'installer la calibration de l'essai {rel(essai)}")
    config = os.path.join(base, "config")
    os.makedirs(config, exist_ok=True)
    cameras, installes = [], []
    for cam in c["cameras"]:
        optique = os.path.join(proposition, f"camera_{cam.nom}_calibree.json")
        if os.path.exists(optique):
            shutil.copy2(optique, config)
            cam.modele = rel(os.path.join(config, os.path.basename(optique)))
            installes.append(cam.modele)
        cameras.append(cam)
    chemin_cameras = os.path.join(config, "cameras.json")
    installes = [rel(chemin_cameras)] + installes + [rel(os.path.join(config, "roues.json"))]
    sauver_cameras(cameras, chemin_cameras,
                   calibration={"essai": rel(essai), "date": datetime.now().strftime("%d/%m/%Y %H:%M"),
                                "rapport": rel(os.path.join(essai, "rapport_calibration.txt"))})
    r = c["roues"]
    chemin_roues = os.path.join(config, "roues.json")
    # À lire AVANT d'écrire le nouveau fichier : le facteur de crabe déjà en place peut être gardé.
    crabe, origine_crabe, phrase_crabe = crabe_a_installer(r, chemin_roues)
    roues = sauver_roues(chemin_roues, r["facteur_distance"], abs(r["facteur_rotation"]),
                         essai=rel(essai), date=datetime.now().strftime("%d/%m/%Y %H:%M"),
                         facteur_crabe=crabe, origine_crabe=origine_crabe)
    loc_prop = os.path.join(proposition, "localisabilite")
    if os.path.isdir(loc_prop):
        loc = os.path.join(base, "donnees", "localisabilite")
        os.makedirs(loc, exist_ok=True)
        for f in ("localisabilite.csv", "localisabilite.png"):
            shutil.copy2(os.path.join(loc_prop, f), loc)
        taille = json.load(open(os.path.join(loc_prop, "cameras.json"), encoding="utf-8")).get("taille")
        with open(os.path.join(loc, "cameras.json"), "w", encoding="utf-8") as f:
            json.dump({"cameras": [cam.en_dict() for cam in cameras], "taille": taille}, f, indent=2,
                      ensure_ascii=False)
        installes.append(rel(loc) + "/")
    journal("Installé : " + ", ".join(installes))
    journal(f"Ancienne configuration gardée dans {rel(hist)}/ ; pour y revenir :")
    journal(f"  python3 -m scripts.calibrer_robot --restaurer {rel(hist)}")
    journal("  (la sauvegarde revient toujours là d'où elle vient)")
    if roues.get("equivalent_base_pilotee"):
        e = roues["equivalent_base_pilotee"]
        journal(f"Roues : le Pi corrige lui-même ; ne touche pas à base_pilotee.ino (équivalent, pour info : "
                f"DIAMETRE_MM = {e['DIAMETRE_MM']}, L_MM = {e['L_MM']}).")
    journal(phrase_crabe)
    return hist


def restaurer(dossier, base, journal):
    """Remet une sauvegarde de <base>/config/historique/. Sans base, la
    sauvegarde revient là d'où elle vient (jamais d'un bac à sable vers la
    vraie configuration)."""
    dossier = os.path.normpath(os.path.join(RACINE, dossier) if not os.path.isabs(dossier) else dossier)
    if not os.path.isdir(os.path.join(dossier, "config")):
        journal(f"{dossier} n'est pas une sauvegarde de calibrer_robot (pas de sous-dossier config).")
        return 1
    parent = os.path.dirname(dossier)
    if base is None:
        if os.path.basename(parent) != "historique" or os.path.basename(os.path.dirname(parent)) != "config":
            journal(f"{rel(dossier)} n'est pas dans un dossier config/historique/ : dis où restaurer avec "
                    "--installer-dans.")
            return 1
        base = os.path.dirname(os.path.dirname(parent))
    hist = sauvegarder(base, f"avant de restaurer {rel(dossier)}")
    config = os.path.join(base, "config")
    gardes = {os.path.basename(f) for f in glob.glob(os.path.join(dossier, "config", "*.json"))}
    if "roues.json" not in gardes and os.path.exists(os.path.join(config, "roues.json")):
        os.remove(os.path.join(config, "roues.json"))      # pas de correction des roues à l'époque
    for f in glob.glob(os.path.join(dossier, "config", "*.json")):
        shutil.copy2(f, config)
    loc = os.path.join(dossier, "donnees", "localisabilite")
    if os.path.isdir(loc):
        cible = os.path.join(base, "donnees", "localisabilite")
        os.makedirs(cible, exist_ok=True)
        for f in os.listdir(loc):
            shutil.copy2(os.path.join(loc, f), cible)
    journal(f"Restauré : {', '.join(sorted(gardes))} et la carte de localisabilité de {rel(dossier)}.")
    journal(f"La configuration remplacée est gardée dans {rel(hist)}/.")
    return 0


def ranger_roulages(essai_courant, journal, garder=ROULAGES_GARDES, dossier=None):
    """Efface les plus vieux roulages de donnees/calibration/ (~100 Mo
    chacun, à cause des images). Garde les `garder` plus récents, l'essai en
    cours et celui de la configuration installée. Ne touche qu'aux dossiers
    écrits par enregistrer_calibration (ceux qui ont un sequence.json)."""
    dossier = dossier or os.path.join(RACINE, "donnees", "calibration")
    essais = [d for d in glob.glob(os.path.join(dossier, "*"))
              if os.path.isfile(os.path.join(d, "sequence.json"))]
    essais.sort(key=lambda d: os.path.getmtime(os.path.join(d, "sequence.json")), reverse=True)
    proteges = {os.path.normcase(os.path.normpath(essai_courant))}
    try:
        installe = json.load(open(CONFIG_CAMERAS, encoding="utf-8"))["calibration"]["essai"]
        proteges.add(os.path.normcase(os.path.normpath(os.path.join(RACINE, installe))))
    except (OSError, ValueError, KeyError, TypeError):
        pass
    for d in essais[max(0, garder):]:
        if os.path.normcase(os.path.normpath(d)) not in proteges:
            shutil.rmtree(d)
            journal(f"Rangement : ancien roulage {rel(d)} effacé (on garde les {garder} plus récents).")


# ------------------------------------------------------------------- étapes
def lancer(module, arguments, journal, garder_tout=False):
    """python -m <module> <arguments> depuis le dossier du code ; affiche sa
    sortie au fur et à mesure. Renvoie (code de retour, lignes)."""
    p = subprocess.Popen([sys.executable, "-u", "-m", module] + arguments, cwd=RACINE, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, env={**os.environ, "PYTHONIOENCODING": "utf-8"})
    # Sortie recopiée telle qu'elle arrive, sans attendre la fin de ligne : une
    # question comme « Entrée pour démarrer... » doit s'afficher tout de suite.
    texte = b""
    try:
        while True:
            morceau = os.read(p.stdout.fileno(), 4096)
            if not morceau:
                break
            texte += morceau
            sys.stdout.buffer.write(morceau)
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass                      # le programme lancé reçoit aussi Ctrl+C : il arrête le robot et écrit ses fichiers
    code = p.wait()
    lignes = texte.decode("utf-8", errors="replace").splitlines()
    if garder_tout:
        journal.lignes += ["   " + l for l in lignes]
    else:
        journal.lignes += ["   " + l for l in lignes[-15:]]
    return code, lignes


def localisabilite(chemin_cameras, sortie, journal):
    """Carte de localisabilité du nouveau montage, dans sortie. Renvoie la part
    des poses où au moins une caméra se localise (None si échec)."""
    code, _ = lancer("scripts.carte_localisabilite", ["--cameras", chemin_cameras, "--sortie", sortie], journal)
    chemin = os.path.join(sortie, "localisabilite.csv")
    if code != 0 or not os.path.exists(chemin):
        return None
    succes = [l["succes"] == "1" for l in csv.DictReader(open(chemin))]
    return sum(succes) / max(1, len(succes))


def bac_a_sable():
    """Simulation : installation dans une copie de config/ et de la
    localisabilité (donnees/bac_a_sable/, commun à toutes les simulations ;
    chemin court : Windows refuse les chemins de plus de 260 caractères).
    La vraie configuration du robot n'est jamais touchée par une simulation."""
    base = os.path.join(RACINE, "donnees", "bac_a_sable")
    if os.path.isdir(base):
        return base                          # on garde le bac à sable et son historique
    os.makedirs(os.path.join(base, "config"))
    for f in fichiers_config(RACINE):
        shutil.copy2(f, os.path.join(base, "config"))
    loc = os.path.join(RACINE, "donnees", "localisabilite")
    if os.path.isdir(loc):
        shutil.copytree(loc, os.path.join(base, "donnees", "localisabilite"))
    return base


def main():
    ap = argparse.ArgumentParser(description="Calibre caméras et roues en une commande, contrôle, installe.")
    ap.add_argument("--port", default="/dev/ttyACM0", help="port série de l'Arduino (robot réel)")
    ap.add_argument("--simulation", action="store_true", help="robot et caméras simulés (aucun matériel)")
    ap.add_argument("--cameras-vraies", help="simulation : caméras réellement montées (sinon --cameras)")
    ap.add_argument("--sim-glissement", type=float, nargs=3, metavar=("AVANT", "CRABE", "ROTATION"),
                    help="simulation : part du déplacement perdue par les roues (défaut 0.04 0.10 0.06 ; "
                         "le vrai robot du 03/12/2026 : 0 0.21 0)")
    ap.add_argument("--cameras", default=CONFIG_CAMERAS,
                    help="caméras à enregistrer (seuls les connecteurs comptent, le montage est mesuré)")
    ap.add_argument("--depart", type=float, nargs=3, default=(1500.0, 1000.0, 0.0), metavar=("X", "Y", "CAP"))
    ap.add_argument("--essai", help="essai déjà enregistré : refaire le calcul sans faire rouler le robot")
    ap.add_argument("--focale", choices=("fiche", "libre"), default="libre")
    ap.add_argument("--sans-localisabilite", action="store_true",
                    help="ne pas recalculer la carte de localisabilité (~2 min sur PC, plus sur le Pi)")
    ap.add_argument("--forcer", action="store_true",
                    help="installer même si un contrôle échoue (déconseillé ; l'ancienne configuration est gardée)")
    ap.add_argument("--installer-dans", help="dossier où installer (défaut : ce dossier ; en simulation : le bac à "
                                             "sable donnees/bac_a_sable)")
    ap.add_argument("--restaurer", metavar="SAUVEGARDE", help="revenir à une configuration de config/historique/")
    ap.add_argument("--garder-roulages", type=int, default=ROULAGES_GARDES,
                    help="après un nouveau roulage, garder ce nombre de roulages dans donnees/calibration/ et effacer "
                         "les plus vieux (0 : ne rien effacer)")
    args = ap.parse_args()
    cv2.setNumThreads(2)
    journal = Journal()

    if args.restaurer:
        sys.exit(restaurer(args.restaurer, args.installer_dans, journal))

    # 1. Enregistrement
    if args.essai:
        essai = os.path.normpath(os.path.join(RACINE, args.essai) if not os.path.isabs(args.essai) else args.essai)
        journal(f"Essai déjà enregistré : {rel(essai)} (le robot ne bouge pas).")
    else:
        essai = dossier_neuf(os.path.join(RACINE, "donnees", "calibration"), horodatage())
        arguments = ["--cameras", args.cameras, "--depart"] + [str(v) for v in args.depart] + ["--sortie", essai]
        if args.simulation:
            arguments += ["--simulation"] + (["--cameras-vraies", args.cameras_vraies] if args.cameras_vraies else [])
            if args.sim_glissement:
                arguments += ["--sim-glissement"] + [str(v) for v in args.sim_glissement]
            journal("=== 1/4 Enregistrement simulé de la séquence ===")
        else:
            arguments += ["--port", args.port]
            journal("=== 1/4 Enregistrement : le robot va rouler seul ~40 s ===")
            journal(f"{phrase_depart(args.depart)}, à 10 cm et 10° près, 60 cm libres devant et 50 cm libres sur "
                    "sa gauche, main sur l'interrupteur des moteurs.")
            journal("Il avance, fait un tour sur place, recule, puis glisse de 40 cm sur sa gauche et revient.")
            journal("Les caméras et l'Arduino démarrent (quelques secondes), puis le programme attend que tu "
                    "appuies sur Entrée pour faire partir le robot.")
        code, _ = lancer("scripts.enregistrer_calibration", arguments, journal)
        if code != 0 or not os.path.exists(os.path.join(essai, "sequence.json")):
            journal("\nL'enregistrement n'a pas abouti (message juste au-dessus). Rien n'a été modifié.")
            sys.exit(1)
    simulation = args.simulation or json.load(open(os.path.join(essai, "sequence.json"), encoding="utf-8")).get(
        "simulation", False)
    base = os.path.normpath(args.installer_dans) if args.installer_dans else (
        bac_a_sable() if simulation else RACINE)

    # 2. Calcul
    journal("\n=== 2/4 Calcul du montage des caméras et des roues ===")
    proposition = os.path.join(essai, "proposition")
    if os.path.isdir(proposition):
        shutil.rmtree(proposition)
    c = calibrer(essai, focale=args.focale, dossier_optique=proposition, journal=journal)
    if c["cameras"]:
        journal("\n" + "\n".join(lignes_cameras(c)))
    journal("\n" + "\n".join(lignes_roues(c, suggestions=False)))

    # 3. Contrôles
    journal("\n=== 3/4 Contrôles ===")
    controles = controler(c)
    for k in controles:
        marque = "OK" if k["ok"] else ("ÉCHEC" if k["bloquant"] else "À REVOIR")
        journal(f"[{marque}] {k['titre']} : {k['detail']}")
    echecs = [k for k in controles if not k["ok"] and k["bloquant"]]
    a_revoir = [k for k in controles if not k["ok"] and not k["bloquant"]]
    rapport = {"essai": rel(essai), "date": datetime.now().isoformat(timespec="seconds"), "controles": controles,
               "cameras": [cam.en_dict() for cam in c["cameras"]], "roues": c["roues"],
               "constantes_arduino": constantes_arduino(), "installe": False}

    # 4. Installation
    journal("\n=== 4/4 Installation ===")
    installe = False
    if echecs and not args.forcer:
        journal("Rien n'a été remplacé : la configuration actuelle reste en place.\nCe qu'il faut faire :")
        for k in echecs + a_revoir:
            journal(f"  - {k['titre']} : {k['conseil']}")
    else:
        if echecs:
            journal("--forcer : installation malgré les échecs ci-dessus.")
        if not c["cameras"] or not c["roues"] or c["roues"]["facteur_distance"] is None \
                or c["roues"]["facteur_rotation"] is None:
            journal("Impossible d'installer : il manque les caméras ou les roues. Rien n'a été remplacé.")
        else:
            os.makedirs(proposition, exist_ok=True)
            chemin_calcul = os.path.join(proposition, "cameras.json")
            sauver_cameras(c["cameras"], chemin_calcul)
            part = None
            if args.sans_localisabilite:
                journal("Carte de localisabilité non recalculée (--sans-localisabilite) : l'ancienne reste, "
                        "le pilotage préviendra qu'elle ne correspond pas aux caméras.")
            else:
                journal("Carte de localisabilité pour ce montage (~2 min sur PC, ~5 min sur le Pi)...")
                part = localisabilite(rel(chemin_calcul), os.path.join(proposition, "localisabilite"), journal)
            if not args.sans_localisabilite and part is None:
                journal("Le calcul de la carte de localisabilité a échoué (message au-dessus). Rien n'a été remplacé.")
            else:
                if part is not None:
                    journal(f"Localisabilité : au moins une caméra se localise dans {part:.0%} des poses testées.")
                    if part < LOCALISABILITE_MIN:
                        journal("  ATTENTION : c'est peu. Les caméras voient mal le tapis avec ce montage "
                                "(trop basses, trop peu inclinées, ou masquées). Le pilotage marchera mal loin "
                                "du centre ; regarde donnees/localisabilite/localisabilite.png.")
                    rapport["localisabilite"] = part
                if simulation and not args.installer_dans:
                    journal(f"Simulation : installation dans le bac à sable {rel(base)}/ "
                            "(la vraie configuration n'est pas touchée).")
                try:
                    hist = installer(c, proposition, base, essai, journal)
                    rapport.update(installe=True, installe_dans=rel(base), sauvegarde=rel(hist))
                    installe = True
                    for k in a_revoir:
                        journal(f"À REVOIR, {k['titre']} : {k['conseil']}")
                except OSError as e:
                    journal(f"ERREUR pendant l'installation : {e}")
                    journal("La configuration d'avant est dans le dossier le plus récent de config/historique/ "
                            "(s'il a été créé) : remets-la avec --restaurer.")
                if simulation and not args.installer_dans:
                    vraies = []
                    if c["meta"].get("cameras_vraies"):
                        chemin_vraies = os.path.join(essai, "cameras_vraies.json")
                        with open(chemin_vraies, "w", encoding="utf-8") as f:
                            json.dump({"cameras": c["meta"]["cameras_vraies"]}, f, indent=2, ensure_ascii=False)
                        vraies = ["--cameras-vraies", rel(chemin_vraies)]
                    if args.sim_glissement:                      # le même robot simulé qu'à la calibration
                        vraies += ["--sim-glissement"] + [f"{v:g}" for v in args.sim_glissement]
                    journal("Pour piloter ce robot simulé avec cette calibration :")
                    journal("  python -m scripts.piloter --simulation --depart 300 1000 0 "
                            f"--cameras {rel(os.path.join(base, 'config', 'cameras.json'))} "
                            f"--roues {rel(os.path.join(base, 'config', 'roues.json'))} "
                            f"--localisabilite {rel(os.path.join(base, 'donnees', 'localisabilite', 'localisabilite.csv'))} "
                            + " ".join(vraies))
                if sys.platform.startswith("win") and not simulation:
                    journal("Calcul fait sur le PC : copie le résultat sur le Pi (PowerShell, dans ce dossier) :")
                    journal("  scp -r config robotx@RobotX.local:~/localisation_tapis/")
                    journal("  scp -r donnees/localisabilite robotx@RobotX.local:~/localisation_tapis/donnees/")

    if not args.essai and args.garder_roulages > 0:
        try:
            ranger_roulages(essai, journal, args.garder_roulages)
        except OSError as e:
            journal(f"Rangement des vieux roulages impossible ({e}) : rien de grave, à refaire plus tard.")
    with open(os.path.join(essai, "rapport_calibration.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(journal.lignes) + "\n")
    with open(os.path.join(essai, "rapport_calibration.json"), "w", encoding="utf-8") as f:
        json.dump(rapport, f, indent=1, ensure_ascii=False, default=float)
    print(f"\nRapport : {rel(os.path.join(essai, 'rapport_calibration.txt'))}")
    sys.exit(0 if installe else 2)


if __name__ == "__main__":
    main()
