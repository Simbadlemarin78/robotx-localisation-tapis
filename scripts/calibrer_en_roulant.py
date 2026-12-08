"""
Calibration complète des caméras (et des roues) à partir d'une séquence
enregistrée par scripts/enregistrer_calibration.py. Ni damier, ni mètre.

Pour chaque caméra :
  0. amorçage par les tags ArUco du tapis (tapis/amorcage.py) : hauteur,
     inclinaison, roulis, image à l'envers ou non, direction regardée et
     position approximative sur le robot, SANS rien supposer du montage.
     Le montage de config/cameras.json ne sert plus que si la caméra n'a vu
     aucun tag (ou avec --amorcage config) ;
  1. localisation de chaque image avec ce montage ->
     couples (pixel caméra, point du tapis) ;
  2. optique : focale de la fiche technique (--focale fiche), ou focale et
     distorsion estimées sur les images (--focale libre, cv2.calibrateCamera) ;
  3. position 3D de la caméra au-dessus de la table, image par image
     (cv2.solvePnP) -> hauteur, inclinaison, roulis (médianes) ;
  4. en ligne droite (avance, recul) : lacet = direction regardée −
     direction du déplacement ;
  5. en tournant sur place : cercle décrit par la caméra -> centre du robot
     -> x_mm, y_mm de la caméra sur le robot.
On recommence avec le montage trouvé (les couples sont meilleurs), au moins
--passes fois, et jusqu'à ce que le montage ne bouge plus (4 passes au plus).

Roues : distance et angle mesurés par les caméras entre les arrêts, comparés
à ce que l'Arduino croit avoir fait -> corrections de DIAMETRE_MM et L_MM.
Crabe : même mesure sur l'aller-retour en crabe de la fin de la séquence
-> facteur_crabe (les rouleaux des roues mecanum glissent bien plus sur le
côté qu'en ligne droite). Un essai enregistré avant le 03/12/2026 n'a pas cet
aller-retour : le reste se calcule comme avant, sans facteur de crabe.

  python -m scripts.calibrer_en_roulant --essai donnees/calibration/essai1
  python -m scripts.calibrer_en_roulant --essai donnees/calibration/essai1 --focale libre --diametre 65 --l 150

Sortie : config/cameras_calibrees.json (même format que config/cameras.json :
à renommer en cameras.json après vérification), et, avec --focale libre, un
fichier optique par caméra (config/camera_<nom>_calibree.json).
scripts/calibrer_robot.py fait tout ça (et l'enregistrement, les contrôles et
l'installation) en une commande ; il appelle calibrer() ci-dessous.

Ce qu'il faut pour que l'amorçage marche : robot posé à sa pose de départ
(par défaut le centre de la table, cap 0 = vers le côté bleu, à 10 cm et 10°
près ; s'il est posé ailleurs, les passes suivantes partent de la pose de
départ vue par la caméra, voir depart_vu), et chaque caméra qui voit au moins un des 4 tags pendant la séquence
(le tour complet sur place les fait passer devant chaque caméra). Les noms
« avant » / « arriere » ne sont que des étiquettes : la direction réelle de
chaque caméra est mesurée (lacet), quel que soit son connecteur.
"""

import argparse
import copy
import csv
import json
import math
import os
import sys
from dataclasses import asdict

import cv2
import numpy as np

from tapis.amorcage import amorcer, pose_robot_a, poses_robot_estimees
from tapis.calibration import cercle, correspondances, deroule_deg, moyenne_angles_deg, pose_camera
from tapis.carte import charger_carte_grille
from tapis.config_cameras import depuis_liste, sauver_cameras
from tapis.localisation import Localisateur
from tapis.reperes import ecart_angle_deg, normaliser_angle_deg
from tapis.roues import equivalent_arduino

RACINE = os.path.join(os.path.dirname(__file__), "..")
DONNEES = os.path.join(RACINE, "donnees")
CONFIG = os.path.join(RACINE, "config")
INLIERS_MIN = 30          # images gardées pour la calibration (au moins 30 couples)
IMAGES_CALIBRATE_MAX = 60  # images utilisées pour estimer la focale (calcul en ~10 s)
PASSES_MAX = 4
MODELE_PAR_DEFAUT = "pi_camera_3"
# Montage « qui ne bouge plus » d'une passe à la suivante :
CONVERGENCE = {"hauteur": 2.0, "inclinaison": 0.2, "roulis": 0.3, "lacet": 0.3, "x_mm": 3.0, "y_mm": 3.0}
PHASES = ("arret0", "avance", "arret1", "rotation", "arret2", "recul", "arret3")
# Aller-retour en crabe, à la fin de la séquence depuis le 03/12/2026. Ses
# images ne servent QU'À mesurer le crabe : l'optique et le montage des caméras
# se calculent sur les 7 premières phases, exactement comme avant. Un crabe qui
# se passe mal ne peut donc pas abîmer la calibration des caméras.
PHASES_CRABE = ("crabe_gauche", "arret4", "crabe_droite", "arret5")
# (phase de crabe, arrêt d'avant, arrêt d'après)
TRAJETS_CRABE = (("crabe_gauche", "arret3", "arret4"), ("crabe_droite", "arret4", "arret5"))

# Alignement de la direction de deux caméras (accorder_lacets)
ACCORD_IMAGES_MIN = 10
ACCORD_ETENDUE_MAX_DEG = 1.0       # 0,7° environ sur les essais du vrai robot du 03/12/2026
ACCORD_ECART_MAX_DEG = 4.0         # au-delà : ce n'est plus un défaut de mesure

# Robot posé ailleurs qu'à --depart : au-delà, on le dit dans le rapport.
DEPART_ECART_MAX_MM = 100.0
DEPART_ECART_MAX_DEG = 10.0


def hors_crabe(images):
    """Les images de la séquence, sans celles de l'aller-retour en crabe."""
    return [l for l in images if l["phase"] not in PHASES_CRABE]


def lire_essai(dossier):
    with open(os.path.join(dossier, "sequence.json"), encoding="utf-8") as f:
        meta = json.load(f)
    images = list(csv.DictReader(open(os.path.join(dossier, "images.csv"))))
    vitesses = np.array([[float(v) for v in l] for l in list(csv.reader(open(os.path.join(dossier, "vitesses.csv"))))[1:]])
    return meta, images, vitesses


def robot_depuis_camera(x_cam, y_cam, direction, montage):
    """Pose du robot (x, y, cap) d'après la position de la caméra sur la
    table et la direction qu'elle regarde, pour ce montage."""
    cap = direction - montage.lacet_deg
    c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
    return (x_cam - (c * montage.x_mm - s * montage.y_mm), y_cam - (s * montage.x_mm + c * montage.y_mm),
            float(normaliser_angle_deg(cap)))


def depart_vu(poses, montage, depart, montage_amorce=None):
    """Pose de départ du robot (x, y, cap) d'après une caméra : médiane de ses
    poses pendant le premier arrêt (arret0) avec ce montage ; à défaut, d'après
    l'amorçage par les tags (son montage place la caméra par rapport au départ
    donné) ; None sinon.

    Pourquoi : quand le robot n'est pas posé à --depart, l'amorçage met
    l'écart dans le montage (x de 664 mm au lieu de 144 le 07/12/2026, robot
    posé au centre avec --depart 1000 1000 0). La première passe trouve le vrai
    montage ; la suivante doit donc partir de la vraie pose de départ, sinon
    elle cherche le robot au mauvais endroit et ne reconnaît plus rien."""
    debut = [p for _, phase, p in poses if phase == "arret0"]
    if len(debut) >= 2:
        r = np.array([robot_depuis_camera(p["x"], p["y"], p["direction"], montage) for p in debut])
        return (float(np.median(r[:, 0])), float(np.median(r[:, 1])),
                float(normaliser_angle_deg(moyenne_angles_deg(r[:, 2]))))
    if montage_amorce is not None:
        x0, y0, c0 = (float(v) for v in depart)
        c, s = math.cos(math.radians(c0)), math.sin(math.radians(c0))
        a = montage_amorce
        return robot_depuis_camera(x0 + c * a.x_mm - s * a.y_mm, y0 + s * a.x_mm + c * a.y_mm,
                                   c0 + a.lacet_deg, montage)
    return None


def ecart_depart(vu, depart):
    """(écart en mm, écart de cap en degrés) entre deux poses de départ."""
    return (math.hypot(vu[0] - float(depart[0]), vu[1] - float(depart[1])),
            abs(float(ecart_angle_deg(vu[2], float(depart[2])))))


def phrase_ecart_depart(vu, depart):
    """La phrase du rapport quand le robot n'était pas posé à --depart."""
    d_mm, d_deg = ecart_depart(vu, depart)
    return (f"le robot n'était pas posé à la position donnée par --depart ({float(depart[0]):.0f}, "
            f"{float(depart[1]):.0f}, cap {float(depart[2]):.0f}°) mais vers ({vu[0]:.0f}, {vu[1]:.0f}, "
            f"cap {vu[2]:.0f}°), à {d_mm / 10:.0f} cm et {d_deg:.0f}° de là. Le calcul continue avec la position "
            f"vue par les caméras ; la prochaine fois, pose-le à la position donnée (x compté depuis le bord "
            f"jaune, cap 0 = avant vers le côté bleu).")


def poses_une_camera(dossier, images, cam_robot, modele, depart, carte, focale, tourner=False, odometrie=None):
    """Une passe pour une caméra : liste de (t, phase, pose caméra), et (K, D).
    tourner : images de l'essai à l'envers, tournées de 180° à la lecture.
    odometrie : (phases, vitesses) de l'essai ; tant qu'aucune image n'est
    reconnue, la recherche suit alors la pose du robot prolongée depuis
    `depart` avec les vitesses de l'Arduino, au lieu de rester au départ."""
    from tapis.suivi import Suiveur
    # Sans stabilisation : la calibration mesure justement le montage (tapis/stabilisation.py).
    loc = Localisateur(carte, modele, cam_robot.montage, dossier_cache=DONNEES, stabilisation=False)
    if odometrie is not None:
        robot = poses_robot_estimees(depart, *odometrie)
        def predite(t):
            x, y, cap = pose_robot_a(robot, t)
            return float(x), float(y), float(normaliser_angle_deg(cap))
        suiveur = Suiveur(loc, pose_initiale=predite)
    else:
        suiveur = Suiveur(loc, pose_initiale=tuple(depart))
    couples = []
    for l in images:
        im = cv2.imread(os.path.join(dossier, l["fichier"]), cv2.IMREAD_GRAYSCALE)
        if tourner:
            im = cv2.rotate(im, cv2.ROTATE_180)
        etape = suiveur.traiter(im, float(l["t"]))
        r = etape.resultat
        if etape.accepte and r.n_inliers >= INLIERS_MIN:
            obj, img = correspondances(modele, cam_robot.montage, r)
            couples.append((float(l["t"]), l["phase"], obj, img))
    base = [c for c in couples if c[1] not in PHASES_CRABE]
    if len(base) < 10:
        raise RuntimeError(f"{cam_robot.nom} : seulement {len(base)} images reconnues sur {len(hors_crabe(images))}. "
                           "Vérifie la pose de départ du robot (--depart à l'enregistrement), que la caméra "
                           "voit bien le tapis (image nette, rien devant l'objectif), et l'amorçage affiché "
                           "plus haut.")
    K, D = modele.K.copy(), np.ravel(modele.distorsion).astype(float).copy()
    if focale == "libre":
        choix = base[::max(1, len(base) // IMAGES_CALIBRATE_MAX)]
        drapeaux = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO
                    | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3)
        _, K, D, _, _ = cv2.calibrateCamera([c[2].astype(np.float32) for c in choix],
                                            [c[3].astype(np.float32) for c in choix],
                                            (modele.largeur, modele.hauteur), K, np.zeros(5), flags=drapeaux)
        D = D.ravel()
    poses = []
    for t, phase, obj, img in couples:
        p = pose_camera(obj, img, K, D)
        if p is not None:
            poses.append((t, phase, p))
    return poses, K, D


def geometrie(poses, phases_meta, lacet_impose=None):
    """Montage de la caméra sur le robot d'après ses poses au-dessus de la table.
    lacet_impose : direction déjà connue (voir accorder_lacets)."""
    P = {k: np.array([p[2][k] for p in poses]) for k in ("x", "y", "hauteur", "direction", "inclinaison", "roulis")}
    phase = np.array([p[1] for p in poses])
    t = np.array([p[0] for p in poses])
    # Montage : sans les images de l'aller-retour en crabe (voir PHASES_CRABE).
    base = ~np.isin(phase, PHASES_CRABE)
    res = {"images": int(base.sum()),
           "residu_px_median": float(np.median([p[2]["residu_px"] for p in poses if p[1] not in PHASES_CRABE]))}
    for k in ("hauteur", "inclinaison", "roulis"):
        res[k] = float(np.median(P[k][base]))
        res[k + "_p5_p95"] = [round(float(v), 2) for v in np.percentile(P[k][base], [5, 95])]

    # Lacet : direction regardée − direction du déplacement en ligne droite.
    lacets = []
    for nom, sens in (("avance", 0.0), ("recul", 180.0)):
        m = phase == nom
        if m.sum() < 5:
            continue
        sx = np.polyfit(t[m], P["x"][m], 1)[0]
        sy = np.polyfit(t[m], P["y"][m], 1)[0]
        cap_robot = math.degrees(math.atan2(sy, sx)) + sens
        lacets += [float(ecart_angle_deg(d, cap_robot)) for d in P["direction"][m]]
    if not lacets:
        raise RuntimeError("Pas assez d'images en ligne droite pour le lacet.")
    lacet = moyenne_angles_deg(lacets)
    if lacet_impose is not None:
        lacet = lacet_impose
    res["lacet"] = float(normaliser_angle_deg(lacet))
    res["lacet_p5_p95"] = [round(float(v), 2) for v in np.percentile(
        [float(ecart_angle_deg(l, lacet)) + lacet for l in lacets], [5, 95])]

    # Position sur le robot : cercle décrit pendant le tour sur place.
    m = phase == "rotation"
    if m.sum() < 10:
        raise RuntimeError("Pas assez d'images pendant la rotation.")
    cx, cy, rayon = cercle(np.column_stack([P["x"][m], P["y"][m]]))
    caps = np.radians(P["direction"][m] - lacet)
    dx, dy = P["x"][m] - cx, P["y"][m] - cy
    X = np.cos(caps) * dx + np.sin(caps) * dy
    Y = -np.sin(caps) * dx + np.cos(caps) * dy
    res.update(x_mm=float(np.median(X)), y_mm=float(np.median(Y)),
               x_p5_p95=[round(float(v), 1) for v in np.percentile(X, [5, 95])],
               y_p5_p95=[round(float(v), 1) for v in np.percentile(Y, [5, 95])],
               centre_rotation=[round(cx, 1), round(cy, 1)], rayon=round(rayon, 1))

    # Roues : déplacement mesuré entre les arrêts (médianes des images à l'arrêt).
    def fixe(nom):
        mm = phase == nom
        return (float(np.median(P["x"][mm])), float(np.median(P["y"][mm]))) if mm.sum() >= 2 else None
    a = [fixe(f"arret{k}") for k in range(4)]
    res["avance_mesuree_mm"] = math.dist(a[0], a[1]) if a[0] and a[1] else None
    res["recul_mesure_mm"] = math.dist(a[2], a[3]) if a[2] and a[3] else None
    mm = np.isin(phase, ["arret1", "rotation", "arret2"])
    ordre = np.argsort(t[mm])
    d = deroule_deg(P["direction"][mm][ordre])
    ph = phase[mm][ordre]
    res["rotation_mesuree_deg"] = (float(np.median(d[ph == "arret2"]) - np.median(d[ph == "arret1"]))
                                   if (ph == "arret1").any() and (ph == "arret2").any() else None)

    # Crabe : déplacement du CENTRE du robot entre deux arrêts, vu dans le
    # repère du robot (x vers l'avant, y vers la gauche). On passe par le centre
    # parce que le cap peut tourner d'un degré pendant le crabe : la caméra, à
    # 15 cm du centre, se déplace alors de quelques millimètres de plus ou de moins.
    def centre(nom):
        mm = phase == nom
        if mm.sum() < 2:
            return None
        cap = moyenne_angles_deg(P["direction"][mm]) - lacet
        c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
        return (float(np.median(P["x"][mm])) - (c * res["x_mm"] - s * res["y_mm"]),
                float(np.median(P["y"][mm])) - (s * res["x_mm"] + c * res["y_mm"]), cap)

    for nom, avant, apres in TRAJETS_CRABE:
        a0, a1 = centre(avant), centre(apres)
        if a0 is None or a1 is None:
            res[nom + "_mesure_mm"] = res[nom + "_avance_mm"] = res[nom + "_rotation_deg"] = None
            continue
        cap = math.radians(moyenne_angles_deg([a0[2], a1[2]]))
        dx, dy = a1[0] - a0[0], a1[1] - a0[1]
        res[nom + "_mesure_mm"] = -math.sin(cap) * dx + math.cos(cap) * dy      # > 0 vers la gauche du robot
        res[nom + "_avance_mm"] = math.cos(cap) * dx + math.sin(cap) * dy       # > 0 vers l'avant
        res[nom + "_rotation_deg"] = float(ecart_angle_deg(a1[2], a0[2]))
    return res


def commande(vitesses, phases, debut, fin, colonne):
    """Intégrale de la vitesse appliquée (vitesses.csv) entre le début de la
    phase `debut` et la fin de la phase `fin`."""
    t0 = next(p["debut"] for p in phases if p["nom"] == debut)
    t1 = next(p["fin"] for p in phases if p["nom"] == fin)
    m = (vitesses[:, 0] > t0) & (vitesses[:, 0] <= t1)
    dt = np.diff(vitesses[:, 0], prepend=vitesses[0, 0])
    return float(np.sum(vitesses[m, colonne] * dt[m]))


def phases_prevues(meta):
    """Phases que l'enregistrement devait faire. Les essais d'avant le
    03/12/2026 ne le disent pas : c'était la séquence sans crabe."""
    return tuple(meta.get("phases_prevues") or PHASES)


def crabe_prevu(meta):
    return all(p in phases_prevues(meta) for p in PHASES_CRABE)


def phases_manquantes(meta):
    """Phases de la séquence absentes ou pas terminées (essai interrompu)."""
    finies = {p["nom"] for p in meta.get("phases", []) if "fin" in p}
    return [p for p in phases_prevues(meta) if p not in finies]


def mesurer_crabe(meta, vitesses, cameras, resultats):
    """Glissement en crabe d'un essai complet : ce que les caméras ont mesuré
    entre les arrêts, divisé par ce que l'Arduino croit avoir fait (une mesure
    par caméra et par sens). Renvoie les entrées « crabe » de roues.

    facteur_crabe : moyenne des mesures, None sans mesure. C'est
    scripts/calibrer_robot.py qui décide s'il est assez sûr pour être installé.
    derive_avant_crabe : avance parasite, en mm par mm de crabe vers la gauche
    (le robot ne part pas tout à fait à angle droit de son axe)."""
    sortie = {"crabe_prevu": crabe_prevu(meta), "facteur_crabe": None, "mesures_crabe": [],
              "crabe_gauche_arduino_mm": None, "crabe_droite_arduino_mm": None,
              "derive_avant_crabe": None, "rotation_crabe_deg": None}
    if not sortie["crabe_prevu"]:
        return sortie
    ph = meta["phases"]
    mesures, derives, rotations = [], [], []
    for nom, _, apres in TRAJETS_CRABE:
        ref = commande(vitesses, ph, nom, apres, 2)                # > 0 vers la gauche, < 0 vers la droite
        sortie[nom + "_arduino_mm"] = abs(ref)
        for c in cameras:
            g = resultats[c.nom]
            if g.get(nom + "_mesure_mm") is None or abs(ref) <= 1:
                continue
            mesures.append(g[nom + "_mesure_mm"] / ref)
            derives.append(g[nom + "_avance_mm"] / ref)
            rotations.append(abs(g[nom + "_rotation_deg"]))
    if mesures:
        sortie.update(mesures_crabe=mesures, facteur_crabe=float(np.mean(mesures)),
                      derive_avant_crabe=float(np.mean(derives)), rotation_crabe_deg=float(np.max(rotations)))
    return sortie


def accorder_lacets(sortie, journal=print):
    """Deux caméras rigides voient le même cap. Mais le lacet de chacune est
    mesuré en supposant que le robot roule tout droit : s'il tourne d'un degré
    en avançant, la caméra qui ne reconnaît le tapis que sur un bout du trajet
    a un lacet faux. On garde donc celui de la caméra qui a le plus d'images en
    ligne droite, et on aligne l'autre, par les images prises aux mêmes
    instants (hors crabe). Seulement si l'écart est CONSTANT : un écart qui
    change veut dire qu'une caméra bouge, et le contrôle doit le voir."""
    if len(sortie["cameras"]) != 2:
        return
    droites = {n: sum(p[1] in ("avance", "recul") for p in L) for n, L in sortie["poses"].items()}
    autre, ref = sorted(sortie["cameras"], key=lambda c: droites[c.nom])
    pr = {round(p[0], 3): p for p in sortie["poses"][ref.nom] if p[1] not in PHASES_CRABE}
    ecarts = [float(ecart_angle_deg(p[2]["direction"] - autre.montage.lacet_deg,
                                    pr[round(p[0], 3)][2]["direction"] - ref.montage.lacet_deg))
              for p in sortie["poses"][autre.nom] if round(p[0], 3) in pr]
    if len(ecarts) < ACCORD_IMAGES_MIN:
        journal(f"Direction des caméras : seulement {len(ecarts)} images prises en même temps, pas d'alignement.")
        return
    etendue = float(np.ptp(np.percentile(ecarts, [5, 95])))
    ecart = float(np.median(ecarts))
    if etendue > ACCORD_ETENDUE_MAX_DEG or abs(ecart) > ACCORD_ECART_MAX_DEG:
        journal(f"Direction des caméras : écart {ecart:+.2f}°, qui varie de {etendue:.2f}° : pas d'alignement.")
        return
    g = geometrie(sortie["poses"][autre.nom], sortie["meta"]["phases"], autre.montage.lacet_deg + ecart)
    sortie["resultats"][autre.nom].update(g, lacet_aligne_de_deg=ecart)
    m = autre.montage
    m.lacet_deg, m.x_mm, m.y_mm = g["lacet"], g["x_mm"], g["y_mm"]
    journal(f"Direction des caméras : {autre.nom} alignée sur {ref.nom}, {ecart:+.2f}° (écart constant à "
            f"{etendue:.2f}° près, {len(ecarts)} images).")


def _montage_passe(g):
    return {k: g[k] for k in CONVERGENCE}


def _ecart_passes(a, b):
    return {k: abs(float(ecart_angle_deg(a[k], b[k]))) if k == "lacet" else abs(a[k] - b[k]) for k in CONVERGENCE}


def calibrer(essai, focale="libre", passes=2, amorcage="tags", dossier_optique=CONFIG, journal=print):
    """Tout le calcul de la calibration d'un essai. N'écrit que les fichiers
    optiques (--focale libre) dans dossier_optique. Une caméra qui échoue
    n'arrête pas les autres : son message est dans « erreurs ».

    Renvoie un dict :
      meta, largeur, hauteur ;
      cameras : CameraRobot calibrées (caméras réussies seulement) ;
      resultats : {nom: mesures de geometrie() + images_total, passes, amorcage, champs, k1, k2} ;
      poses : {nom: [(t, phase, pose caméra)]} de la dernière passe ;
      erreurs : {nom: message} ;
      roues : distances et angles crus par l'Arduino, mesures des caméras,
              facteur_distance et facteur_rotation (signé : < 0 si le robot a
              tourné à l'envers ; None sans mesure), et les entrées de
              mesurer_crabe() (facteur_crabe None si l'essai n'a pas
              d'aller-retour en crabe ou si les caméras n'ont pas vu ses arrêts)."""
    meta, images, vitesses = lire_essai(essai)
    largeur, hauteur = (int(v) for v in meta["taille"].split("x"))
    carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    cameras = depuis_liste(meta["cameras"])
    sortie = {"meta": meta, "largeur": largeur, "hauteur": hauteur, "cameras": [], "resultats": {}, "poses": {},
              "erreurs": {}, "roues": None}

    # Anciens essais : l'enregistrement tournait déjà les images des caméras
    # marquées « retourner ». Nouveaux essais : images brutes du capteur.
    images_brutes = bool(meta.get("images_brutes", False))

    for cam in cameras:
        imgs = sorted((l for l in images if l["camera"] == cam.nom), key=lambda l: float(l["t"]))
        try:
            modele = cam.modele_camera(largeur, hauteur)
        except OSError:
            # Optique d'une calibration précédente, absente ici (essai copié sur
            # une autre machine) : on repart de la fiche technique.
            journal(f"{cam.nom} : optique {cam.modele} introuvable, départ de la fiche technique "
                    f"({MODELE_PAR_DEFAUT}).")
            cam.modele = MODELE_PAR_DEFAUT
            modele = cam.modele_camera(largeur, hauteur)
        courante = copy.deepcopy(cam)
        deja_tournees = (not images_brutes) and cam.retourner
        tourner = False
        info_amorcage = None
        montage_amorce = None
        depart = tuple(float(v) for v in meta["depart"])
        if amorcage == "tags":
            a = amorcer(essai, hors_crabe(imgs), modele, meta["depart"], meta["phases"], vitesses)
            if a is None:
                journal(f"{cam.nom} (connecteur {cam.index}) : aucun tag ArUco exploitable dans ses images ; "
                        "amorçage avec le montage de config/cameras.json.")
            else:
                m = a.montage
                montage_amorce = copy.deepcopy(m)
                courante.montage = m
                tourner = a.renversee
                sens_image = "à l'envers" if tourner else "à l'endroit"
                info_amorcage = {"images": a.n_images, "renversee": a.renversee, "montage": asdict(m),
                                 "dispersion": a.dispersion}
                journal(f"{cam.nom} (connecteur {cam.index}), amorçage par les tags ({a.n_images} images) : "
                        f"hauteur {m.hauteur_mm:.0f} mm, inclinaison {m.inclinaison_deg:.1f}°, "
                        f"roulis {m.roulis_deg:.1f}°, images {sens_image} ({a.n_renversees}/{a.n_total} vues à l'envers), "
                        f"lacet {m.lacet_deg:.0f}°, x {m.x_mm:.0f} mm, y {m.y_mm:.0f} mm "
                        f"(d'après les phases {', '.join(a.phases_position)})")
        # Montée à l'envers = image brute du capteur à l'envers.
        courante.retourner = deja_tournees != tourner
        historique = []
        try:
            for passe in range(PASSES_MAX):
                poses, K, D = poses_une_camera(essai, imgs, courante, modele, depart, carte, focale,
                                               tourner=tourner, odometrie=(meta["phases"], vitesses))
                g = geometrie(poses, meta["phases"])
                courante.montage.hauteur_mm, courante.montage.inclinaison_deg = g["hauteur"], g["inclinaison"]
                courante.montage.roulis_deg, courante.montage.lacet_deg = g["roulis"], g["lacet"]
                courante.montage.x_mm, courante.montage.y_mm = g["x_mm"], g["y_mm"]
                # Passe suivante : depuis la pose de départ vue avec ce montage.
                vu = depart_vu(poses, courante.montage, meta["depart"], montage_amorce)
                if vu is not None:
                    depart = vu
                modele = copy.deepcopy(modele)
                modele.K, modele.distorsion = K, D
                historique.append(_montage_passe(g))
                journal(f"{cam.nom}, passe {passe + 1} : {g['images']}/{len(hors_crabe(imgs))} images, résidu "
                        f"{g['residu_px_median']:.2f} px | hauteur {g['hauteur']:.1f} mm, inclinaison "
                        f"{g['inclinaison']:.2f}°, roulis {g['roulis']:.2f}°, lacet {g['lacet']:.2f}°, "
                        f"x {g['x_mm']:.1f} mm, y {g['y_mm']:.1f} mm")
                if passe + 1 >= passes and len(historique) >= 2:
                    e = _ecart_passes(historique[-1], historique[-2])
                    if all(e[k] <= CONVERGENCE[k] for k in CONVERGENCE):
                        break
        except RuntimeError as e:
            texte = str(e) if str(e).startswith(cam.nom + " :") else f"{cam.nom} : {e}"
            sortie["erreurs"][cam.nom] = texte.replace(f"{cam.nom} :", f"{cam.nom} (connecteur {cam.index}) :", 1)
            journal(sortie["erreurs"][cam.nom])
            continue
        g["images_total"] = len(hors_crabe(imgs))
        g["depart_vu"] = list(depart)
        d_mm, d_deg = ecart_depart(depart, meta["depart"])
        if d_mm > DEPART_ECART_MAX_MM or d_deg > DEPART_ECART_MAX_DEG:
            journal(f"{cam.nom} : ATTENTION, {phrase_ecart_depart(depart, meta['depart'])}")
        g["passes"] = historique
        g["ecart_dernieres_passes"] = _ecart_passes(historique[-1], historique[-2]) if len(historique) > 1 else None
        g["amorcage"] = info_amorcage
        g["champ_horizontal_deg"], g["champ_vertical_deg"] = modele.champs_deg()
        g["k1"], g["k2"] = float(D[0]), float(D[1])
        sortie["resultats"][cam.nom] = g
        sortie["poses"][cam.nom] = poses
        if focale == "libre":
            os.makedirs(dossier_optique, exist_ok=True)
            chemin = os.path.join(dossier_optique, f"camera_{cam.nom}_calibree.json")
            modele.nom = f"{cam.nom}_calibree"
            modele.sauver(chemin, essai=os.path.basename(os.path.normpath(essai)))
            courante.modele = os.path.relpath(chemin, RACINE).replace("\\", "/")
        sortie["cameras"].append(courante)

    accorder_lacets(sortie, journal)

    # Roues
    ph = meta["phases"]
    if sortie["cameras"] and not phases_manquantes(meta):
        av, re_ = commande(vitesses, ph, "avance", "arret1", 1), -commande(vitesses, ph, "recul", "arret3", 1)
        rot = math.degrees(commande(vitesses, ph, "rotation", "arret2", 3))
        res = sortie["resultats"]
        mesures_d = [res[c.nom][k] / ref for c in sortie["cameras"] for k, ref in
                     (("avance_mesuree_mm", av), ("recul_mesure_mm", re_)) if res[c.nom][k] and abs(ref) > 1]
        mesures_r = [res[c.nom]["rotation_mesuree_deg"] / rot for c in sortie["cameras"]
                     if res[c.nom]["rotation_mesuree_deg"] and abs(rot) > 1]
        sortie["roues"] = {"avance_arduino_mm": av, "recul_arduino_mm": re_, "rotation_arduino_deg": rot,
                           "mesures_distance": mesures_d, "mesures_rotation": mesures_r,
                           "facteur_distance": float(np.mean(mesures_d)) if mesures_d else None,
                           "facteur_rotation": float(np.mean(mesures_r)) if mesures_r else None}
        sortie["roues"].update(mesurer_crabe(meta, vitesses, sortie["cameras"], res))
    return sortie


def lignes_cameras(c):
    """Texte « === Caméras === » d'une calibration (résultat de calibrer())."""
    lignes = ["=== Caméras ==="]
    vraies = {v.nom: v for v in depuis_liste(c["meta"]["cameras_vraies"])} if c["meta"].get("cameras_vraies") else {}
    for cam in c["cameras"]:
        g, m = c["resultats"][cam.nom], cam.montage
        sens = "vers l'avant du robot" if abs(m.lacet_deg) < 45 else (
            "vers l'arrière du robot" if abs(m.lacet_deg) > 135 else "sur le côté")
        montee = "à l'envers" if cam.retourner else "à l'endroit"
        lignes.append(f"{cam.nom} : connecteur CAM/DISP {cam.index}, regarde {sens}, montée {montee}")
        lignes.append(f"   hauteur {m.hauteur_mm:.1f} mm (p5–p95 {g['hauteur_p5_p95']}), "
                      f"inclinaison {m.inclinaison_deg:.2f}° ({g['inclinaison_p5_p95']}), roulis {m.roulis_deg:.2f}°, "
                      f"lacet {m.lacet_deg:.2f}°, x {m.x_mm:.1f} mm, y {m.y_mm:.1f} mm, "
                      f"champ {g['champ_horizontal_deg']:.2f}° × {g['champ_vertical_deg']:.2f}°, k1 {g['k1']:.3f}")
        if cam.nom in vraies:
            v = vraies[cam.nom].montage
            vm = vraies[cam.nom].modele_camera(c["largeur"], c["hauteur"])
            lignes.append(f"   écart au vrai montage (simulation) : hauteur {m.hauteur_mm - v.hauteur_mm:+.1f} mm, "
                          f"inclinaison {m.inclinaison_deg - v.inclinaison_deg:+.3f}°, "
                          f"roulis {m.roulis_deg - v.roulis_deg:+.3f}°, "
                          f"lacet {float(ecart_angle_deg(m.lacet_deg, v.lacet_deg)):+.3f}°, x {m.x_mm - v.x_mm:+.1f} mm, "
                          f"y {m.y_mm - v.y_mm:+.1f} mm, "
                          f"focale {100 * (g['champ_horizontal_deg'] / vm.champs_deg()[0] - 1):+.2f} % (en champ)")
    if len(c["cameras"]) > 1:
        centres = [c["resultats"][cam.nom]["centre_rotation"] for cam in c["cameras"]]
        lignes.append(f"Centre du robot vu par chaque caméra pendant le tour : {centres} -> écart "
                      f"{math.dist(centres[0], centres[1]):.1f} mm (doit être petit : le robot est rigide)")
    return lignes


def lignes_roues(c, diametre=None, l=None, suggestions=True):
    """Texte « === Roues === » ; suggestions pour base_pilotee.ino (valeurs
    exactes si diametre et l sont donnés)."""
    r = c["roues"]
    if not r or r["facteur_distance"] is None or r["facteur_rotation"] is None:
        return ["=== Roues ===", "Pas de mesure des roues (séquence incomplète ou caméras sans images à l'arrêt)."]
    kd, kr = r["facteur_distance"], r["facteur_rotation"]
    lignes = ["=== Roues ===",
              f"Ligne droite : l'Arduino croit avoir fait {r['avance_arduino_mm']:.0f} mm puis "
              f"{r['recul_arduino_mm']:.0f} mm ; les caméras mesurent {kd:.4f} fois plus "
              f"({', '.join(f'{m:.4f}' for m in r['mesures_distance'])}).",
              f"Tour sur place : l'Arduino croit avoir tourné de {r['rotation_arduino_deg']:.1f}° ; les caméras "
              f"mesurent {kr:.4f} fois plus ({', '.join(f'{m:.4f}' for m in r['mesures_rotation'])})."]
    if kr < 0:
        lignes += ["", "  ATTENTION : le robot a tourné vers la DROITE (sens horaire) alors que l'Arduino lui demandait "
                       "de tourner vers la gauche.",
                   "  Le pilotage ne peut pas marcher ainsi. Dans base_pilotee.ino, change le signe des 4 valeurs de "
                   "PIVOT_G, téléverse,",
                   "  vérifie le sens avec scripts.tester_base, puis refais l'enregistrement. Les caméras ci-dessus "
                   "restent justes.", ""]
        kr = abs(kr)
    if not suggestions:
        pass
    elif diametre and l:
        e = equivalent_arduino(kd, kr, {"DIAMETRE_MM": diametre, "L_MM": l})
        lignes.append(f"  -> DIAMETRE_MM = {e['DIAMETRE_MM']:.2f}   (au lieu de {diametre})")
        lignes.append(f"  -> L_MM = {e['L_MM']:.1f}   (au lieu de {l} ; changer DIAMETRE_MM change aussi la rotation)")
    else:
        lignes.append(f"  -> nouveau DIAMETRE_MM = DIAMETRE_MM actuel × {kd:.4f}")
        lignes.append(f"  -> nouveau L_MM = L_MM actuel × {kd / kr:.4f}")
    gl = c["meta"].get("glissement_simule")
    if gl:
        lignes.append(f"   (simulation : glissement réglé à {gl[0]:.0%} en avant et {gl[2]:.0%} en rotation, "
                      f"soit des facteurs attendus {1 - gl[0]:.4f} et {1 - gl[2]:.4f})")
    kc = r.get("facteur_crabe")
    if not r.get("crabe_prevu"):
        lignes.append("Crabe : pas mesuré, cet essai a été enregistré avec l'ancienne séquence (sans aller-retour "
                      "en crabe).")
    elif kc is None:
        lignes.append("Crabe : pas mesuré, les caméras n'ont pas vu le robot aux arrêts de l'aller-retour en crabe.")
    else:
        lignes.append(f"Crabe : l'Arduino croit avoir fait {r['crabe_gauche_arduino_mm']:.0f} mm vers la gauche puis "
                      f"{r['crabe_droite_arduino_mm']:.0f} mm vers la droite ; les caméras mesurent {kc:.4f} fois "
                      f"cette distance ({', '.join(f'{m:.4f}' for m in r['mesures_crabe'])}).")
        lignes.append(f"   En crabe, le robot dérive de {100 * r['derive_avant_crabe']:+.1f} mm vers l'avant pour "
                      f"100 mm demandés vers la gauche, et son cap tourne de {r['rotation_crabe_deg']:.1f}° au plus "
                      "(pour information : le pilotage le rattrape avec les caméras).")
        if gl:
            lignes.append(f"   (simulation : glissement réglé à {gl[1]:.0%} en crabe, soit un facteur attendu "
                          f"{1 - gl[1]:.4f})")
    return lignes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--essai", required=True, help="dossier écrit par enregistrer_calibration")
    ap.add_argument("--focale", choices=("fiche", "libre"), default="libre",
                    help="fiche : focale de la fiche technique ; libre : estimée sur les images (avec la distorsion)")
    ap.add_argument("--passes", type=int, default=2)
    ap.add_argument("--amorcage", choices=("tags", "config"), default="tags",
                    help="tags : premier montage mesuré avec les tags ArUco (rien à renseigner) ; "
                         "config : montage de l'essai (config/cameras.json au moment de l'enregistrement)")
    ap.add_argument("--diametre", type=float, help="DIAMETRE_MM actuel de base_pilotee.ino")
    ap.add_argument("--l", type=float, help="L_MM actuel de base_pilotee.ino")
    ap.add_argument("--sortie", default=os.path.join(CONFIG, "cameras_calibrees.json"))
    args = ap.parse_args()
    cv2.setNumThreads(2)

    c = calibrer(args.essai, args.focale, args.passes, args.amorcage, journal=lambda s: print(s, flush=True))
    if c["erreurs"]:
        print("\nCalibration impossible :")
        for message in c["erreurs"].values():
            print("  " + message)
        sys.exit(1)
    manque = phases_manquantes(c["meta"])
    if manque:
        print(f"\nSéquence incomplète (phases manquantes : {', '.join(manque)}) : refais l'enregistrement.")
        sys.exit(1)
    print("\n" + "\n".join(lignes_cameras(c)))
    print("\n" + "\n".join(lignes_roues(c, args.diametre, args.l)))
    r = c["roues"]
    sauver_cameras(c["cameras"], args.sortie,
                   calibration={"essai": os.path.normpath(args.essai), "focale": args.focale,
                                "facteur_distance": r["facteur_distance"],
                                "facteur_rotation": abs(r["facteur_rotation"]) if r["facteur_rotation"] else None,
                                "facteur_crabe": r.get("facteur_crabe"),
                                "details": c["resultats"]})
    print(f"\nÉcrit : {args.sortie}. Vérifie les chiffres, puis remplace config/cameras.json par ce fichier.")


if __name__ == "__main__":
    main()
