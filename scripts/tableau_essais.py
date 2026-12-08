"""
Tableau cumulatif des essais réels : une ligne par essai (match ou série de
cibles cliquées), pour suivre les progrès et comparer chaque version du code
(ou de la calibration) à la précédente.

[PC] depuis le dossier localisation_tapis :
  python -m scripts.tableau_essais
lit tous les essais de CodePi/retours_pi/ (copiés du Pi par
scripts/rapatrier_pi.py) et écrit dans ce même dossier :
  tableau_essais.xlsx  feuilles « Essais » (une ligne par essai),
                       « Versions » (chaque version comparée à la précédente),
                       « Arrivées » (une ligne par cible), « Explications » ;
  tableau_essais.csv   la feuille « Essais », pour un autre programme ;
  progres_robot.html   la page des progrès (scripts/page_progres.py) : un
                       bouton par caractéristique, sa courbe essai après
                       essai ; elle se recharge seule toutes les 30 s.
Un même essai copié deux fois (même journal) ne compte qu'une fois.

Ce qui est mesuré (voir la feuille « Explications ») :
  - arrivées : cible atteinte ou non, dépassement le long de la direction
    d'approche, recul, erreur à l'arrivée mesurée par les caméras une fois le
    robot arrêté (à l'arrêt elles sont précises : sauts médians de 1,3 mm),
    durée des 50 derniers mm ;
  - mouvement : vitesses et accélérations demandées (consignes), vitesse
    estimée ;
  - localisation : reconnaissance de chaque caméra, tours avec une pose,
    écart entre caméras, temps « perdu » et « à l'estime », recalages,
    sauts de la position estimée, plus long trou sans pose en roulant ;
  - match : score, retour, fin de partie, dernière pose.
Tout est compté entre le premier et le dernier mouvement du robot (l'attente
avant le départ et après la fin ne compte pas).

Version et calibration : lues dans infos.json (écrit par scripts/piloter.py
depuis le 07/12/2026). Pour les essais plus anciens, dans notes_essais.json
(même dossier que le tableau), rempli à la main : clé = empreinte du journal
(colonne « empreinte du journal ») ou nom du dossier.

Comparaison (règle de Jean : la nouvelle version contre la précédente) :
pour chaque type d'essai (matchs, ou séries de cibles), chaque version
(code + calibration) est comparée à la version précédente du même type. Un
écart compte comme « mieux » ou « moins bien » s'il dépasse 2 fois son
incertitude (comme pour le banc du simulateur) ; sinon « pareil (dans le
bruit) ».
"""

import argparse
import csv
import datetime
import hashlib
import json
import math
import os
import re
import sys

import numpy as np

RACINE = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
RETOURS_PI = os.path.normpath(os.path.join(RACINE, "..", "..", "retours_pi"))
NOM_NOTES = "notes_essais.json"
NOM_TABLEAU = "tableau_essais"

SEUIL_DEPASSEMENT_MM = 5.0        # objectif de Jean : arriver à 5 mm près
DISTANCE_DIRECTION_MM = 60.0      # la direction d'approche est prise à partir de 60 mm de la cible
DISTANCE_FIN_APPROCHE_MM = 50.0   # « fin d'approche » : les 50 derniers mm
FENETRE_ARRET_S = (0.05, 1.2)     # erreur à l'arrivée : poses caméra prises 0,05 à 1,2 s après l'arrivée, robot arrêté
SAUT_MM = 20.0                    # saut de la position estimée, au-delà de ce que le robot a pu rouler
# Accélération et freinage réels, mesurés sur la position estimée (08/12/2026, demande de Jean) : pour
# chaque trajet (vitesse estimée au-dessus de TRAJET_V_MM_S pendant au moins TRAJET_DUREE_S, avec une
# consigne), pente de la vitesse entre TRAJET_V_MM_S et TRAJET_FRACTION de sa vitesse de croisière, au
# départ et à l'arrêt. Vitesse prise sur ± TRAJET_DEMI_S : assez long pour que les petits sauts de la
# position (quelques mm) ne la gonflent pas. Mesuré sur les essais du 03 au 08/12 : ~430 mm/s² au 90e
# centile quand le Pi demandait 400 ; ~445 quand il demandait 800 avec l'ancienne rampe Arduino (500).
TRAJET_V_MM_S = 40.0
TRAJET_DUREE_S = 0.6
TRAJET_FRACTION = 0.8
TRAJET_DEMI_S = 0.15
TRAJET_CONSIGNE_MM_S = 50.0       # vitesse demandée médiane pendant le trajet (sinon : un saut, pas un trajet)
LONGUEUR_MIN_MM = 20.0            # cibles plus proches que ça : ignorées (comme analyser_pilotage)
# Cible pas atteinte à cause d'un problème (le reste : nouvelle cible, décision de la partie, fin du match).
STATUTS_INTERRUPTION = ("perdu", "évitement", "STOP", "moteurs", "caméras")

# (clé, titre, sens) ; sens +1 : plus haut = mieux, -1 : plus bas = mieux, 0 : ni l'un ni l'autre.
COLONNES = [
    ("date", "date", 0),
    ("type", "type", 0),
    ("version", "version du code", 0),
    ("calibration", "calibration", 0),
    ("vmax_reglee", "vitesse max réglée (mm/s)", 0),
    ("score", "score (points)", +1),
    ("rentre", "rentré", 0),
    ("fin_partie_s", "fin de partie (s)", -1),
    ("derniere_pose_s", "dernière pose (s)", 0),
    ("poses", "poses réussies", +1),
    ("cibles", "cibles", 0),
    ("atteintes", "cibles atteintes", 0),
    ("atteintes_pct", "cibles atteintes (%)", +1),
    ("erreur_cam_med_mm", "erreur à l'arrivée, caméras (mm, médiane)", -1),
    ("erreur_cam_p90_mm", "erreur à l'arrivée, caméras (mm, 90 %)", -1),
    ("arrivees_5mm_pct", "arrivées à 5 mm près, caméras (%)", +1),
    ("depassees_pct", "dépassées de plus de 5 mm (%)", -1),
    ("depassement_moy_mm", "dépassement moyen (mm)", -1),
    ("depassement_max_mm", "dépassement max (mm)", -1),
    ("recul_max_mm", "recul max (mm)", -1),
    ("fin_approche_s", "durée des 50 derniers mm (s, médiane)", -1),
    ("vitesse_consigne_max", "vitesse max demandée (mm/s)", 0),
    ("vitesse_estimee_max", "vitesse max estimée (mm/s)", 0),
    ("acceleration_max", "accélération max demandée (mm/s²)", 0),
    ("freinage_max", "freinage max demandé (mm/s²)", 0),
    ("acceleration_estimee_max", "accélération max estimée (mm/s²)", 0),
    ("freinage_estime_max", "freinage max estimé (mm/s²)", 0),
    ("reco_avant_pct", "caméra avant reconnaît (%)", +1),
    ("reco_arriere_pct", "caméra arrière reconnaît (%)", +1),
    ("tours_pose_pct", "tours avec une pose (%)", +1),
    ("tours_par_s", "tours de localisation par s", +1),
    ("ecart_cameras_mm", "écart entre caméras (mm, médiane)", -1),
    ("perdu_pct", "temps perdu (%)", -1),
    ("estime_pct", "temps à l'estime (%)", -1),
    ("evitement_pct", "temps en évitement (%)", -1),
    ("episodes_perdu", "fois perdu", -1),
    ("recalages", "recalages", -1),
    ("sauts", "sauts de position > 20 mm", -1),
    ("sauts_par_min", "sauts > 20 mm par minute", -1),
    ("saut_max_mm", "plus grand saut (mm)", -1),
    ("trou_max_s", "plus long trou sans pose en roulant (s)", -1),
    ("innovation_med_mm", "écart caméra / estimation (mm, médiane)", -1),
    ("glissement_crabe", "glissement crabe appris (fin)", 0),
    ("duree_s", "durée de l'essai (s)", 0),
    ("facteurs_roues", "facteurs roues (distance / rotation / crabe)", 0),
    ("cameras_montage", "caméras : inclinaison avant / arrière (°)", 0),
    ("dossier", "dossier", 0),
    ("empreinte_journal", "empreinte du journal", 0),
    ("remarque", "remarque", 0),
]
TITRES = {k: t for k, t, _ in COLONNES}
SENS = {k: s for k, _, s in COLONNES}

EXPLICATIONS = {
    "date": "début de l'essai (infos.json ; « ~ » = estimée d'après l'heure du fichier).",
    "type": "match bleu / jaune (partie simulée sur le vrai robot) ou cibles (clics sur la page).",
    "version": "commit git du code (VERSION.json sur le Pi, écrit par installer_sur_pi) ; « modifié » = code changé depuis.",
    "calibration": "essai de calibration des caméras en service (config/cameras.json).",
    "vmax_reglee": "--vmax au lancement (le curseur de la page peut la changer ensuite).",
    "score": "points de la partie (partie.json).",
    "rentre": "le robot est revenu dans la salle du trône.",
    "fin_partie_s": "instant de « partie finie » (100 s au plus).",
    "derniere_pose_s": "instant de la dernière pose réussie.",
    "poses": "nombre de poses réussies dans la partie.",
    "cibles": "cibles (ou fins de chemin) à plus de 20 mm du point de départ.",
    "atteintes": "cibles où le robot a annoncé « arrivé ».",
    "atteintes_pct": "cibles où le robot a annoncé « arrivé », parmi les cibles atteintes ou interrompues par un "
                     "problème (perdu, évitement, STOP, journal fini en route). Une cible remplacée par une "
                     "nouvelle, ou laissée par la partie (changement de plan, fin du match), ne compte pas.",
    "erreur_cam_med_mm": "distance cible -> position vue par les caméras (médiane des poses prises robot arrêté, "
                         "jusqu'à 1,2 s après l'arrivée). Limitée par l'accord entre les deux caméras (colonne "
                         "« écart entre caméras »).",
    "erreur_cam_p90_mm": "90 % des arrivées sont à moins de cette distance (caméras, robot arrêté).",
    "arrivees_5mm_pct": "arrivées à 5 mm près ou mieux, mesurées par les caméras robot arrêté (objectif de Jean).",
    "depassees_pct": "arrivées où la position estimée est allée plus de 5 mm au-delà de la cible, le long de la "
                     "direction d'approche (prise à 60 mm de la cible).",
    "depassement_moy_mm": "moyenne du dépassement (0 quand le robot s'arrête avant).",
    "depassement_max_mm": "plus grand dépassement.",
    "recul_max_mm": "plus grand recul après un dépassement.",
    "fin_approche_s": "temps pour faire les 50 derniers mm avant « arrivé ».",
    "vitesse_consigne_max": "plus grande vitesse demandée à l'Arduino.",
    "vitesse_estimee_max": "plus grande vitesse de la position estimée (sur 0,5 s ; 99e centile, les sauts de "
                           "position la gonflent un peu).",
    "acceleration_max": "hausse de la vitesse demandée sur 0,1 s (99e centile ; l'Arduino limite à 500 mm/s²).",
    "freinage_max": "baisse de la vitesse demandée sur 0,1 s (99e centile, hors arrêts net à zéro).",
    "acceleration_estimee_max": "accélération RÉELLE du robot (position estimée) au départ de chaque trajet, de "
                                "40 mm/s à 80 % de sa vitesse de croisière (90e centile des trajets). Plus basse que "
                                "la demandée : le robot ne suit pas (rampe de l'Arduino, moteurs).",
    "freinage_estime_max": "freinage RÉEL du robot (position estimée) à la fin de chaque trajet, de 80 % de sa "
                           "vitesse de croisière à 40 mm/s (90e centile des trajets).",
    "reco_avant_pct": "part des tours de localisation où la caméra avant donne une pose.",
    "reco_arriere_pct": "part des tours de localisation où la caméra arrière donne une pose.",
    "tours_pose_pct": "part des tours où au moins une pose caméra est acceptée.",
    "tours_par_s": "tours de localisation par seconde (19 à 20 sur le Pi 5).",
    "ecart_cameras_mm": "écart entre les poses des deux caméras quand les deux réussissent.",
    "perdu_pct": "part du temps où le robot se dit perdu (il tourne, se recentre, attend).",
    "estime_pct": "part du temps où le robot roule sans pose caméra récente (pas moteurs seuls).",
    "evitement_pct": "part du temps où la garde refuse la consigne (pierre ou adversaire virtuels).",
    "episodes_perdu": "nombre de fois où le robot s'est dit perdu.",
    "recalages": "fois où l'estimation a été recalée sur les caméras (poses refusées mais cohérentes).",
    "sauts": "fois où la position estimée a sauté de plus de 20 mm en 20 ms, au-delà de ce que le robot a pu rouler.",
    "sauts_par_min": "les mêmes sauts, par minute d'essai (pour comparer des essais de durées différentes).",
    "saut_max_mm": "plus grand de ces sauts.",
    "trou_max_s": "plus long moment où le robot roulait sans pose caméra acceptée (âge de la dernière pose).",
    "innovation_med_mm": "écart médian entre une pose caméra et la position prévue par le filtre (Kalman).",
    "glissement_crabe": "facteur de glissement en crabe appris par le filtre à la fin (1 = aucun glissement).",
    "duree_s": "du premier au dernier mouvement du robot.",
    "facteurs_roues": "corrections des roues appliquées (config/roues.json).",
    "cameras_montage": "inclinaison des caméras dans config/cameras.json.",
    "dossier": "dossier de l'essai dans retours_pi.",
    "empreinte_journal": "somme de contrôle de journal_pilotage.csv (sert de clé dans notes_essais.json).",
    "remarque": "notes (notes_essais.json) et alertes.",
}


# ------------------------------------------------------------------ lecture
def lire_json(chemin):
    try:
        with open(chemin, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def lire_csv(chemin):
    """(en-tête, lignes). Les lignes qui n'ont pas autant de cases que l'en-tête sont laissées : la
    dernière ligne d'un journal coupé net (Pi éteint pendant l'écriture, scripts/piloter.py)."""
    with open(chemin, newline="", encoding="utf-8", errors="replace") as f:
        lignes = list(csv.reader(f))
    if not lignes:
        return [], []
    return lignes[0], [l for l in lignes[1:] if len(l) == len(lignes[0])]


def nombres(lignes, i):
    out = np.full(len(lignes), np.nan)
    if i is None:
        return out
    for k, l in enumerate(lignes):
        if i < len(l) and l[i] != "":
            try:
                out[k] = float(l[i])
            except ValueError:
                pass
    return out


def empreinte_fichier(chemin):
    h = hashlib.sha1()
    with open(chemin, "rb") as f:
        for bloc in iter(lambda: f.read(1 << 20), b""):
            h.update(bloc)
    return h.hexdigest()[:12]


def trouver_essais(racine):
    """Dossiers qui contiennent un journal_pilotage.csv (ou seulement un
    infos.json : essai arrêté brutalement), triés."""
    trouves = []
    for dossier, sous, fichiers in os.walk(racine):
        sous[:] = sorted(s for s in sous if not s.startswith("."))
        if "journal_pilotage.csv" in fichiers or "infos.json" in fichiers:
            trouves.append(dossier)
    return sorted(trouves)


def _mediane(v):
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    return float(np.median(v)) if v.size else math.nan


def _centile(v, q):
    v = np.asarray(v, float)
    v = v[~np.isnan(v)]
    return float(np.percentile(v, q)) if v.size else math.nan


def _r(v, n=1):
    return None if v is None or (isinstance(v, float) and math.isnan(v)) else round(float(v), n)


# ---------------------------------------------------------------- analyse
def vitesse_estimee(t, P, demi=TRAJET_DEMI_S):
    """Vitesse (mm/s) de la position estimée : déplacement entre t - demi et t + demi ;
    NaN quand il manque des poses autour."""
    ok = ~np.isnan(P[:, 0])
    t, P = t[ok], P[ok]
    if t.size < 3:
        return t, np.full(t.size, np.nan)
    a = np.searchsorted(t, t - demi)
    b = np.minimum(np.searchsorted(t, t + demi), len(t) - 1)
    dt = t[b] - t[a]
    v = np.hypot(*(P[b] - P[a]).T) / np.maximum(dt, 1e-3)
    return t, np.where(dt > 0.5 * demi, v, np.nan)


def acceleration_reelle(t, P, t_cmd, v_cmd):
    """(accélérations, freinages) réels en mm/s², un par trajet : voir TRAJET_*.
    Un trajet = vitesse estimée au-dessus de TRAJET_V_MM_S sans interruption, assez long, avec une
    consigne ; pente de la vitesse de TRAJET_V_MM_S à TRAJET_FRACTION de sa croisière (98e centile
    de sa vitesse), au départ et à l'arrêt."""
    tv, v = vitesse_estimee(t, P)
    acc, frein = [], []
    roule = np.nan_to_num(v) > TRAJET_V_MM_S
    i, n = 0, len(tv)
    while i < n:
        if not roule[i]:
            i += 1
            continue
        j = i
        while j < n and roule[j]:
            j += 1
        if 0 < i and j < n and tv[j - 1] - tv[i] >= TRAJET_DUREE_S:
            k = (t_cmd >= tv[i]) & (t_cmd <= tv[j - 1])
            if k.any() and np.nanmedian(v_cmd[k]) > TRAJET_CONSIGNE_MM_S:
                seg_t, seg_v = tv[i:j], v[i:j]
                croisiere = np.nanpercentile(seg_v, 98)
                haut = np.nonzero(seg_v >= TRAJET_FRACTION * croisiere)[0]
                dv = TRAJET_FRACTION * croisiere - TRAJET_V_MM_S
                if haut.size and dv > 50:
                    monte, descend = seg_t[haut[0]] - tv[i - 1], tv[j] - seg_t[haut[-1]]
                    if monte > 0.15:
                        acc.append(dv / monte)
                    if descend > 0.15:
                        frein.append(dv / descend)
        i = j
    return np.array(acc), np.array(frein)


def analyser_arrivees(t, P, C, cmd, statut, en_mouvement, tcam, xycam):
    """Une entrée par cible (segment de lignes qui ont la même cible)."""
    n = len(t)
    arrive = np.array([s.startswith("arriv") for s in statut])
    valide_c = ~np.isnan(C[:, 0])
    valide_p = ~np.isnan(P[:, 0])
    resultats = []
    k = 0
    while k < n:
        if not valide_c[k]:
            k += 1
            continue
        a = k
        while k < n and valide_c[k] and abs(C[k, 0] - C[a, 0]) < 1e-6 and abs(C[k, 1] - C[a, 1]) < 1e-6:
            k += 1
        b = k
        c = C[a]
        connues = np.nonzero(valide_p[a:b])[0]
        if connues.size == 0:
            continue
        a0 = a + int(connues[0])
        L = float(np.hypot(*(c - P[a0])))
        if L < LONGUEUR_MIN_MM:
            continue
        # Arrivée : passage à « arrivé » dans le segment, ou juste après (en partie, la ligne de
        # l'arrivée n'a plus de cible). Le statut peut rester « arrivé » au début du chemin suivant.
        k_arr = None
        for q in range(a0 + 1, min(b + 1, n)):
            if arrive[q] and not arrive[q - 1]:
                k_arr = q
                break
        r = {"cible_x": round(float(c[0])), "cible_y": round(float(c[1])), "longueur_mm": round(L),
             "t_debut": float(t[a0])}
        if k_arr is None:
            fin = [statut[q] for q in (b - 1, b) if q < n]
            if any(s.startswith(STATUTS_INTERRUPTION) for s in fin):
                r["issue"] = "interrompue"
            elif any(s.startswith("partie") for s in fin):
                r["issue"] = "abandonnée"           # décision de la partie, ou fin du match
            else:
                # Journal fini en route (programme arrêté, robot figé) : pas atteinte non plus.
                r["issue"] = "interrompue" if b >= n else "abandonnée"
            r["statut_fin"] = fin[-1] if fin else ""
            resultats.append(r)
            continue
        ta = float(t[k_arr])
        q = k_arr
        while q >= a0 and not valide_p[q]:
            q -= 1
        p_arr = P[q]
        # Direction d'approche : depuis le dernier point à plus de 60 mm de la cible.
        d = np.hypot(*(P[a0:k_arr + 1] - c).T)
        loin = np.nonzero(d >= DISTANCE_DIRECTION_MM)[0]
        j = a0 + int(loin[-1]) if loin.size else a0
        u = c - P[j]
        nu = float(np.hypot(*u))
        # Fenêtre après l'arrivée : tant que le robot reste arrêté, 1,2 s au plus.
        m = k_arr
        while m + 1 < n and t[m + 1] <= ta + FENETRE_ARRET_S[1] and not en_mouvement[m + 1]:
            m += 1
        depasse, recul = math.nan, math.nan
        if nu > 1.0:
            u = u / nu
            s = (P[j:m + 1] - c) @ u
            if np.any(~np.isnan(s)):
                depasse = max(0.0, float(np.nanmax(s)))
                km = int(np.nanargmax(s))
                recul = float(s[km] - np.nanmin(s[km:])) if depasse > 0.5 else 0.0
        proche = np.nonzero(d >= DISTANCE_FIN_APPROCHE_MM)[0]
        fin_approche = ta - float(t[a0 + int(proche[-1]) + 1]) if proche.size else math.nan
        err_cam = math.nan
        t1, t2 = ta + FENETRE_ARRET_S[0], float(t[m])
        if t2 >= t1 and tcam.size:
            sel = (tcam >= t1) & (tcam <= t2)
            if np.count_nonzero(sel) >= 1:
                med = np.median(xycam[sel], axis=0)
                err_cam = float(np.hypot(*(med - c)))
        r.update(issue="atteinte", duree_s=ta - float(t[a0]), fin_approche_s=fin_approche,
                 erreur_estimee_mm=float(np.hypot(*(p_arr - c))), erreur_cameras_mm=err_cam,
                 depassement_mm=depasse, recul_mm=recul, estime=statut[k_arr] != "arrivé")
        resultats.append(r)
    return resultats


def analyser_essai(dossier, notes=None, racine=None):
    """(ligne du tableau, liste des arrivées) pour un dossier d'essai."""
    notes = notes or {}
    racine = racine or os.path.dirname(dossier)
    rel = os.path.relpath(dossier, racine).replace(os.sep, "/")
    infos = lire_json(os.path.join(dossier, "infos.json")) or {}
    jp = os.path.join(dossier, "journal_pilotage.csv")
    ligne = {"dossier": rel, "remarque": []}
    empreinte = empreinte_fichier(jp) if os.path.exists(jp) else None
    ligne["empreinte_journal"] = empreinte
    note = notes.get(empreinte or "") or notes.get(rel) or notes.get(os.path.basename(dossier)) or {}

    # Identification : infos.json, sinon notes_essais.json.
    v = infos.get("version_code")
    if v:
        from tapis.essais import nom_version
        ligne["version"] = nom_version(v)
    else:
        ligne["version"] = note.get("version", "inconnue")
    cal = infos.get("calibration")
    if cal:
        from tapis.essais import nom_calibration
        ligne["calibration"] = nom_calibration(cal)
        cams = cal.get("cameras") or []
        ligne["cameras_montage"] = " / ".join(f"{c.get('inclinaison_deg')}" for c in cams) or None
    else:
        ligne["calibration"] = note.get("calibration", "inconnue")
        ligne["cameras_montage"] = note.get("cameras_montage")
    roues = infos.get("corrections_roues_appliquees") or note.get("corrections_roues")
    if roues:
        ligne["facteurs_roues"] = " / ".join("–" if roues.get(k) is None else f"{roues[k]:.4f}"
                                             for k in ("facteur_distance", "facteur_rotation", "facteur_crabe"))
    opts = infos.get("options") or {}
    ligne["vmax_reglee"] = opts.get("vmax", note.get("vmax"))
    mode = infos.get("mode") or note.get("mode")
    if note.get("remarque"):
        ligne["remarque"].append(note["remarque"])
    if (v or {}).get("code_modifie"):
        ligne["remarque"].append("code modifié depuis l'installation")

    if not os.path.exists(jp):
        ligne["remarque"].append("pas de journal : programme arrêté brutalement ?")
        ligne["date"] = (infos.get("debut") or "").replace("T", " ")[:16]
        ligne["type"] = mode
        return _finir(ligne), []

    entete, L = lire_csv(jp)
    col = {nom: i for i, nom in enumerate(entete)}
    t = nombres(L, col.get("t"))
    P = np.stack([nombres(L, col.get("x_est")), nombres(L, col.get("y_est"))], 1)
    C = np.stack([nombres(L, col.get("x_cible")), nombres(L, col.get("y_cible"))], 1)
    cmd = np.stack([nombres(L, col.get(n)) for n in ("vx", "vy", "w")], 1)
    cmd = np.nan_to_num(cmd)
    i_st = col.get("statut", len(entete) - 1)
    statut = [l[i_st] if i_st < len(l) else "" for l in L]
    v_cmd = np.hypot(cmd[:, 0], cmd[:, 1])
    en_mouvement = (v_cmd > 1.0) | (np.abs(cmd[:, 2]) > 0.01)

    # Date de début.
    if infos.get("debut"):
        ligne["date"] = infos["debut"].replace("T", " ")[:16]
    elif note.get("debut"):
        ligne["date"] = note["debut"]
    elif t.size:
        fin = datetime.datetime.fromtimestamp(os.path.getmtime(jp))
        ligne["date"] = "~" + (fin - datetime.timedelta(seconds=float(t[-1] - t[0]))).strftime("%Y-%m-%d %H:%M")

    # Partie (match) ?
    partie = lire_json(os.path.join(dossier, "partie.json"))
    if partie:
        mode = mode or partie.get("couleur")
        sc = partie.get("score") or {}
        ligne["score"] = sc.get("total")
        ligne["rentre"] = "oui" if (sc.get("retour") or 0) > 0 else "non"
        ev = partie.get("evenements") or []
        finie = [e[0] for e in ev if "partie finie" in str(e[1])]
        ligne["fin_partie_s"] = finie[0] if finie else None
        if not finie:
            ligne["remarque"].append(f"partie non finie ({partie.get('statut', '')})")
        poses = [e[0] for e in ev if re.search(r": posé", str(e[1]))]
        ligne["poses"] = len(poses)
        ligne["derniere_pose_s"] = poses[-1] if poses else None
    if mode in (None, "cibles") and not partie:
        mode = "cibles"
    ligne["type"] = {"bleu": "match bleu", "jaune": "match jaune"}.get(mode, mode)

    # Fenêtre de l'essai : du premier au dernier mouvement.
    bouge = np.nonzero(en_mouvement)[0]
    if bouge.size:
        i0, i1 = int(bouge[0]), int(bouge[-1])
        t0, t1 = float(t[i0]), float(t[i1]) + 1.0
    else:
        i0, i1, t0, t1 = 0, len(t) - 1, float(t[0]), float(t[-1])
        ligne["remarque"].append("le robot n'a pas bougé")
    dans = (t >= t0) & (t <= t1)
    ligne["duree_s"] = _r(t1 - t0 - (1.0 if bouge.size else 0.0), 1)

    # Journal des caméras.
    jc = os.path.join(dossier, "journal_cameras.csv")
    tcam = np.zeros(0)
    xycam = np.zeros((0, 2))
    if os.path.exists(jc):
        ec, LC = lire_csv(jc)
        cc = {nom: i for i, nom in enumerate(ec)}
        tc = nombres(LC, cc.get("t_image"))
        acc = nombres(LC, cc.get("accepte"))
        xc, yc = nombres(LC, cc.get("x")), nombres(LC, cc.get("y"))
        bon = (acc == 1) & ~np.isnan(xc)
        tcam, xycam = tc[bon], np.stack([xc[bon], yc[bon]], 1)
        fen = (tc >= t0) & (tc <= t1)
        nf = int(np.count_nonzero(fen))
        if nf:
            for nom, cle in (("avant", "reco_avant_pct"), ("arriere", "reco_arriere_pct")):
                if f"ok_{nom}" in cc:
                    ligne[cle] = _r(100 * np.nanmean(nombres(LC, cc[f"ok_{nom}"])[fen]), 1)
            ligne["tours_pose_pct"] = _r(100 * np.nanmean(acc[fen] == 1), 1)
            ligne["tours_par_s"] = _r(nf / max(t1 - t0, 1e-6), 1)
            ligne["ecart_cameras_mm"] = _r(_mediane(nombres(LC, cc.get("ecart_cameras_mm"))[fen]), 1)
            if "innovation_mm" in cc:
                ligne["innovation_med_mm"] = _r(_mediane(nombres(LC, cc["innovation_mm"])[fen]), 1)
            if "cameras_utilisees" in cc:
                ligne["recalages"] = sum(1 for l, f in zip(LC, fen)
                                         if f and "recalage" in l[cc["cameras_utilisees"]])
            if "glissement_crabe" in cc:
                g = nombres(LC, cc["glissement_crabe"])[fen]
                g = g[~np.isnan(g)]
                ligne["glissement_crabe"] = _r(g[-1], 3) if g.size else None
        # Plus long trou sans pose acceptée pendant que le robot roule : âge de la dernière pose
        # caméra (instant de prise de vue) aux instants où le robot roule.
        tm = t[dans & en_mouvement]
        if tm.size:
            k = np.searchsorted(tcam, tm, side="right") - 1
            derniere = np.where(k >= 0, tcam[np.maximum(k, 0)], t0)
            ligne["trou_max_s"] = _r(float(np.max(tm - np.maximum(derniere, t0))), 2)

    # Statuts : perdu, à l'estime, évitement.
    st = [s for s, f in zip(statut, dans) if f]
    if st:
        ligne["perdu_pct"] = _r(100 * sum(s.startswith("perdu") for s in st) / len(st), 1)
        ligne["estime_pct"] = _r(100 * sum("à l'estime" in s for s in st) / len(st), 1)
        ligne["evitement_pct"] = _r(100 * sum(s.startswith("évitement") for s in st) / len(st), 1)
        ligne["episodes_perdu"] = sum(1 for a, b in zip(st[:-1], st[1:])
                                      if b.startswith("perdu") and not a.startswith("perdu"))

    # Vitesses et accélérations.
    tw, vw = t[dans], v_cmd[dans]
    ligne["vitesse_consigne_max"] = _r(np.max(vw), 0) if vw.size else None
    if tw.size > 6:
        dv = (vw[5:] - vw[:-5]) / np.maximum(tw[5:] - tw[:-5], 1e-3)
        hausse = dv[dv > 0]
        baisse = -dv[(dv < 0) & (vw[5:] > 0)]
        # 99e centile : un pic isolé (consigne remise à zéro par la garde) ne compte pas.
        ligne["acceleration_max"] = _r(_centile(hausse, 99), 0) if hausse.size else None
        ligne["freinage_max"] = _r(_centile(baisse, 99), 0) if baisse.size else None
        Pw = P[dans]
        k = 25 if len(tw) > 50 else 1
        vest = np.hypot(*(Pw[k:] - Pw[:-k]).T) / np.maximum(tw[k:] - tw[:-k], 1e-3)
        ligne["vitesse_estimee_max"] = _r(_centile(vest, 99), 0)
        acc, frein = acceleration_reelle(tw, Pw, tw, vw)
        ligne["acceleration_estimee_max"] = _r(_centile(acc, 90), 0) if acc.size >= 3 else None
        ligne["freinage_estime_max"] = _r(_centile(frein, 90), 0) if frein.size >= 3 else None
        # Sauts : déplacement en une ligne au-delà de ce que le robot a pu rouler (vitesse demandée
        # la plus forte sur ± 0,3 s, le temps que l'Arduino freine).
        dp = np.hypot(*np.diff(Pw, axis=0).T)
        dtl = np.diff(tw)
        vmax_local = np.array([np.max(vw[max(0, q - 15):q + 16]) for q in range(len(vw) - 1)])
        exces = dp - vmax_local * dtl - 2.0
        ok = ~np.isnan(exces)
        ligne["sauts"] = int(np.count_nonzero(exces[ok] > SAUT_MM))
        if ligne.get("duree_s"):
            ligne["sauts_par_min"] = _r(60 * ligne["sauts"] / max(ligne["duree_s"], 1.0), 1)
        ligne["saut_max_mm"] = _r(max(0.0, float(np.max(exces[ok]))), 0) if np.any(ok) else None

    # Arrivées.
    arrivees = analyser_arrivees(t, P, C, cmd, statut, en_mouvement, tcam, xycam)
    for a in arrivees:
        a["dossier"] = rel
        a["date"] = ligne.get("date")
        a["version"] = ligne.get("version")
        a["calibration"] = ligne.get("calibration")
    ligne.update(resumer_arrivees(arrivees))
    return _finir(ligne), arrivees


def resumer_arrivees(arrivees):
    att = [a for a in arrivees if a["issue"] == "atteinte"]
    r = {"cibles": len(arrivees), "atteintes": len(att)}
    comptees = [a for a in arrivees if a["issue"] in ("atteinte", "interrompue")]
    if comptees:
        r["atteintes_pct"] = _r(100 * len(att) / len(comptees), 1)
    if att:
        d = np.array([a["depassement_mm"] for a in att], float)
        e = np.array([a["erreur_cameras_mm"] for a in att], float)
        d_ok = d[~np.isnan(d)]
        if d_ok.size:
            r["depassees_pct"] = _r(100 * np.mean(d_ok > SEUIL_DEPASSEMENT_MM), 1)
            r["depassement_moy_mm"] = _r(np.mean(d_ok), 1)
            r["depassement_max_mm"] = _r(np.max(d_ok), 1)
            r["recul_max_mm"] = _r(np.nanmax([a["recul_mm"] for a in att]), 1)
        e_ok = e[~np.isnan(e)]
        if e_ok.size:
            r["erreur_cam_med_mm"] = _r(np.median(e_ok), 1)
            r["erreur_cam_p90_mm"] = _r(np.percentile(e_ok, 90), 1)
            r["arrivees_5mm_pct"] = _r(100 * np.mean(e_ok <= SEUIL_DEPASSEMENT_MM), 1)
        r["fin_approche_s"] = _r(_mediane([a["fin_approche_s"] for a in att]), 2)
    return r


def _finir(ligne):
    ligne["remarque"] = " ; ".join(ligne.get("remarque") or [])
    return ligne


def tableau(racine=RETOURS_PI, notes=None):
    """(lignes triées par date, arrivées, doublons ignorés)."""
    if notes is None:
        notes = lire_json(os.path.join(racine, NOM_NOTES)) or {}
    notes = {k: v for k, v in notes.items() if not k.startswith("_")}
    lignes, arrivees, vus, doublons = [], [], {}, []
    for d in trouver_essais(racine):
        jp = os.path.join(d, "journal_pilotage.csv")
        if os.path.exists(jp):
            e = empreinte_fichier(jp)
            if e in vus:
                doublons.append((os.path.relpath(d, racine), vus[e]))
                continue
            vus[e] = os.path.relpath(d, racine)
        try:
            ligne, arr = analyser_essai(d, notes, racine)
        except Exception as ex:                 # un journal abîmé ne doit pas empêcher le tableau
            ligne, arr = _finir({"dossier": os.path.relpath(d, racine), "remarque": [f"analyse impossible : {ex!r}"]}), []
        lignes.append(ligne)
        arrivees += arr
    lignes.sort(key=lambda l: (str(l.get("date") or "").lstrip("~"), l["dossier"]))
    return lignes, arrivees, doublons


# ------------------------------------------------------------- comparaison
INDICATEURS_VERSION = [
    # (clé, titre, sens, source) : source « arrivees » = calculé sur toutes les arrivées de la version
    # (proportion ou médiane), « essais » = moyenne des essais.
    ("atteintes_pct", "cibles atteintes (%)", +1, "arrivees"),
    ("arrivees_5mm_pct", "arrivées à 5 mm près (%)", +1, "arrivees"),
    ("erreur_cam_med_mm", "erreur à l'arrivée (mm, médiane)", -1, "arrivees"),
    ("depassees_pct", "dépassées > 5 mm (%)", -1, "arrivees"),
    ("depassement_moy_mm", "dépassement moyen (mm)", -1, "arrivees"),
    ("fin_approche_s", "50 derniers mm (s)", -1, "arrivees"),
    ("score", "score (points)", +1, "essais"),
    ("fin_partie_s", "fin de partie (s)", -1, "essais"),
    ("perdu_pct", "temps perdu (%)", -1, "essais"),
    ("estime_pct", "temps à l'estime (%)", -1, "essais"),
    ("reco_avant_pct", "caméra avant (%)", +1, "essais"),
    ("reco_arriere_pct", "caméra arrière (%)", +1, "essais"),
    ("tours_pose_pct", "tours avec pose (%)", +1, "essais"),
    ("ecart_cameras_mm", "écart entre caméras (mm)", -1, "essais"),
    ("trou_max_s", "plus long trou (s)", -1, "essais"),
    ("sauts_par_min", "sauts > 20 mm par minute", -1, "essais"),
]


def _stat_arrivees(arr, cle):
    """(valeur, incertitude, n) sur les arrivées d'une version."""
    if cle == "atteintes_pct":
        x = [a["issue"] == "atteinte" for a in arr if a["issue"] in ("atteinte", "interrompue")]
        return _proportion(x)
    att = [a for a in arr if a["issue"] == "atteinte"]
    if cle == "arrivees_5mm_pct":
        return _proportion([a["erreur_cameras_mm"] <= SEUIL_DEPASSEMENT_MM for a in att
                            if not math.isnan(a["erreur_cameras_mm"])])
    if cle == "depassees_pct":
        return _proportion([a["depassement_mm"] > SEUIL_DEPASSEMENT_MM for a in att
                            if not math.isnan(a["depassement_mm"])])
    champ = {"erreur_cam_med_mm": "erreur_cameras_mm", "depassement_moy_mm": "depassement_mm",
             "fin_approche_s": "fin_approche_s"}[cle]
    v = np.array([a[champ] for a in att], float)
    v = v[~np.isnan(v)]
    if v.size == 0:
        return None, None, 0
    if cle == "depassement_moy_mm":
        return float(v.mean()), (float(v.std(ddof=1) / math.sqrt(v.size)) if v.size > 1 else None), v.size
    # Médiane : incertitude ≈ 1,25 × écart-type / √n.
    return float(np.median(v)), (1.25 * float(v.std(ddof=1)) / math.sqrt(v.size) if v.size > 1 else None), v.size


def _proportion(x):
    if not x:
        return None, None, 0
    p = sum(x) / len(x)
    return 100 * p, 100 * math.sqrt(max(p * (1 - p), 0.25 / len(x)) / len(x)), len(x)


def _stat_essais(lignes, cle):
    v = np.array([l.get(cle) for l in lignes if l.get(cle) is not None], float)
    if v.size == 0:
        return None, None, 0
    return float(v.mean()), (float(v.std(ddof=1) / math.sqrt(v.size)) if v.size > 1 else None), v.size


def comparer_versions(lignes, arrivees):
    """Une entrée par (type d'essai, version, calibration), dans l'ordre où
    les versions apparaissent ; chacune comparée à la précédente du même type."""
    groupes = {}
    for l in lignes:
        famille = "matchs" if str(l.get("type", "")).startswith("match") else "cibles"
        cle = (famille, l.get("version"), l.get("calibration"))
        groupes.setdefault(cle, []).append(l)
    sortie, precedente = [], {}
    for (famille, version, calib), ls in groupes.items():
        noms = {l["dossier"] for l in ls}
        arr = [a for a in arrivees if a["dossier"] in noms]
        g = {"famille": famille, "version": version, "calibration": calib, "essais": len(ls),
             "premier": min(str(l.get("date") or "") for l in ls), "arrivees": sum(a["issue"] == "atteinte" for a in arr),
             "valeurs": {}, "comparaison": {}}
        for cle, titre, sens, source in INDICATEURS_VERSION:
            g["valeurs"][cle] = _stat_arrivees(arr, cle) if source == "arrivees" else _stat_essais(ls, cle)
        p = precedente.get(famille)
        if p is not None:
            g["precedente"] = (p["version"], p["calibration"])
            for cle, titre, sens, source in INDICATEURS_VERSION:
                g["comparaison"][cle] = verdict(p["valeurs"][cle], g["valeurs"][cle], sens)
        precedente[famille] = g
        sortie.append(g)
    return sortie


def verdict(avant, apres, sens):
    """(écart, incertitude de l'écart, texte) ; « mieux » / « moins bien » si
    l'écart dépasse 2 fois son incertitude, sinon « pareil (dans le bruit) »."""
    (va, ia, na), (vb, ib, nb) = avant, apres
    if va is None or vb is None:
        return None, None, "pas de mesure"
    ecart = vb - va
    if ia is None or ib is None:
        return ecart, None, "pas assez de mesures pour conclure"
    inc = math.sqrt(ia ** 2 + ib ** 2)
    if sens == 0 or abs(ecart) <= 2 * inc:
        return ecart, inc, "pareil (dans le bruit)"
    return ecart, inc, "mieux" if ecart * sens > 0 else "moins bien"


# ------------------------------------------------------------------ écriture
def _valeur(v):
    if isinstance(v, float) and math.isnan(v):
        return None
    return v


def ecrire_csv(chemin, lignes):
    with open(chemin, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow([t for _, t, _ in COLONNES])
        for l in lignes:
            w.writerow(["" if _valeur(l.get(k)) is None else str(l.get(k)).replace(".", ",")
                        if isinstance(l.get(k), float) else l.get(k) for k, _, _ in COLONNES])


def ecrire_xlsx(chemin, lignes, arrivees, groupes):
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Font, PatternFill
    from openpyxl.utils import get_column_letter

    gras = Font(bold=True)
    vert = PatternFill("solid", fgColor="C6EFCE")
    rouge = PatternFill("solid", fgColor="FFC7CE")
    gris = PatternFill("solid", fgColor="EDEDED")
    entete_style = Alignment(wrap_text=True, vertical="top")

    wb = Workbook()
    ws = wb.active
    ws.title = "Essais"
    ws.append([t for _, t, _ in COLONNES])
    for l in lignes:
        ws.append([_valeur(l.get(k)) for k, _, _ in COLONNES])
    for c in ws[1]:
        c.font, c.alignment, c.fill = gras, entete_style, gris
    ws.row_dimensions[1].height = 60
    ws.freeze_panes = "E2"
    for i, (k, _, _) in enumerate(COLONNES, 1):
        ws.column_dimensions[get_column_letter(i)].width = {"date": 17, "type": 12, "version": 16, "calibration": 17,
                                                             "dossier": 34, "remarque": 50, "facteurs_roues": 24,
                                                             "cameras_montage": 14}.get(k, 11)
    ws.auto_filter.ref = ws.dimensions

    # Versions : une ligne par version, chaque indicateur avec son écart à la version précédente.
    wv = wb.create_sheet("Versions")
    wv.append(["Chaque version (code + calibration) comparée à la précédente du même type d'essai. "
               "« mieux » / « moins bien » : écart de plus de 2 fois son incertitude ; sinon « pareil »."])
    wv.append([])
    tete = ["type", "version du code", "calibration", "premier essai", "essais", "arrivées"]
    for _, titre, _, _ in INDICATEURS_VERSION:
        tete += [titre, "écart à la précédente"]
    wv.append(tete)
    for c in wv[3]:
        c.font, c.alignment, c.fill = gras, entete_style, gris
    wv.row_dimensions[3].height = 60
    for g in groupes:
        ligne = [g["famille"], g["version"], g["calibration"], g["premier"], g["essais"], g["arrivees"]]
        remplissages = []
        for cle, _, _, _ in INDICATEURS_VERSION:
            v, inc, n = g["valeurs"][cle]
            ligne.append(None if v is None else round(v, 1))
            comp = g["comparaison"].get(cle)
            if comp is None:
                ligne.append("")
                remplissages.append(None)
            else:
                ecart, ince, texte = comp
                if ecart is None:
                    ligne.append(texte)
                else:
                    ligne.append(f"{ecart:+.1f}" + (f" ± {ince:.1f}" if ince is not None else "") + f" : {texte}")
                remplissages.append(vert if texte == "mieux" else rouge if texte == "moins bien" else None)
        wv.append(ligne)
        r = wv.max_row
        for j, fill in enumerate(remplissages):
            if fill is not None:
                wv.cell(row=r, column=8 + 2 * j).fill = fill
    wv.freeze_panes = "D4"
    for i in range(1, len(tete) + 1):
        wv.column_dimensions[get_column_letter(i)].width = 11 if i > 6 and i % 2 == 1 else 16
    wv.column_dimensions["A"].width = 8

    # Arrivées.
    wa = wb.create_sheet("Arrivées")
    champs = [("date", "date"), ("dossier", "dossier"), ("version", "version"), ("cible_x", "cible x (mm)"),
              ("cible_y", "cible y (mm)"), ("longueur_mm", "longueur (mm)"), ("issue", "issue"),
              ("duree_s", "durée (s)"), ("fin_approche_s", "50 derniers mm (s)"),
              ("erreur_cameras_mm", "erreur caméras (mm)"), ("erreur_estimee_mm", "erreur estimée (mm)"),
              ("depassement_mm", "dépassement (mm)"), ("recul_mm", "recul (mm)"), ("statut_fin", "statut si pas arrivé")]
    wa.append([t for _, t in champs])
    for c in wa[1]:
        c.font, c.alignment, c.fill = gras, entete_style, gris
    for a in arrivees:
        wa.append([_r(a[k], 2) if isinstance(a.get(k), float) else a.get(k) for k, _ in champs])
    wa.freeze_panes = "D2"
    wa.auto_filter.ref = wa.dimensions
    for i, (k, _) in enumerate(champs, 1):
        wa.column_dimensions[get_column_letter(i)].width = 30 if k == "dossier" else 13

    # Explications.
    we = wb.create_sheet("Explications")
    we.append(["colonne", "ce qu'elle mesure", "mieux quand"])
    for c in we[1]:
        c.font, c.fill = gras, gris
    for k, t, s in COLONNES:
        we.append([t, EXPLICATIONS.get(k, ""), {1: "plus haut", -1: "plus bas"}.get(s, "")])
    we.column_dimensions["A"].width = 40
    we.column_dimensions["B"].width = 110
    we.column_dimensions["C"].width = 12
    wb.save(chemin)


def ecrire(racine=RETOURS_PI, notes=None):
    """Calcule et écrit le tableau ; renvoie (lignes, groupes, doublons, chemins)."""
    lignes, arrivees, doublons = tableau(racine, notes)
    groupes = comparer_versions(lignes, arrivees)
    chemins = [os.path.join(racine, NOM_TABLEAU + ".csv")]
    ecrire_csv(chemins[0], lignes)
    try:
        chemin = os.path.join(racine, NOM_TABLEAU + ".xlsx")
        ecrire_xlsx(chemin, lignes, arrivees, groupes)
        chemins.append(chemin)
    except ImportError:
        print("openpyxl absent : pas de .xlsx (pip install openpyxl), seulement le .csv.")
    except PermissionError:
        print(f"{NOM_TABLEAU}.xlsx est ouvert dans Excel : ferme-le puis relance (le .csv est à jour).")
    try:                                        # la page des progrès ne doit pas empêcher le tableau
        from scripts.page_progres import NOM_PAGE, ecrire_page
        chemins.append(ecrire_page(os.path.join(racine, NOM_PAGE), lignes, groupes))
    except Exception as e:
        print(f"Page des progrès pas écrite : {e!r}")
    return lignes, groupes, doublons, chemins


def resume_texte(l):
    """Une ligne lisible sur un essai."""
    morceaux = [f"{l.get('date') or '?'} {l.get('type') or ''}", f"version {l.get('version')}"]
    if l.get("score") is not None:
        morceaux.append(f"{l['score']} points" + (", rentré" if l.get("rentre") == "oui" else ""))
    for cle, fmt in (("atteintes_pct", "cibles atteintes {:.0f} %"), ("erreur_cam_med_mm", "erreur à l'arrivée {:.1f} mm"),
                     ("depassees_pct", "dépassées > 5 mm {:.0f} %"), ("perdu_pct", "perdu {:.1f} % du temps"),
                     ("reco_avant_pct", "caméra avant {:.0f} %"), ("reco_arriere_pct", "arrière {:.0f} %")):
        if l.get(cle) is not None:
            morceaux.append(fmt.format(l[cle]))
    return " | ".join(morceaux)


def texte_comparaison(g):
    if not g.get("comparaison"):
        return f"{g['famille']} : version {g['version']} ({g['calibration']}) : pas de version précédente à comparer."
    av, ap = g["precedente"], (g["version"], g["calibration"])
    lignes = [f"{g['famille']} : {ap[0]} ({ap[1]}, {g['essais']} essai(s)) comparée à {av[0]} ({av[1]}) :"]
    for cle, titre, _, _ in INDICATEURS_VERSION:
        ecart, inc, texte = g["comparaison"][cle]
        if ecart is None:
            continue
        v = g["valeurs"][cle][0]
        lignes.append(f"   {titre:32s} {v:8.1f}   écart {ecart:+.1f}" + (f" ± {inc:.1f}" if inc else "") + f"   {texte}")
    return "\n".join(lignes)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--dossier", default=RETOURS_PI, help="dossier des essais rapatriés (défaut CodePi/retours_pi)")
    args = ap.parse_args()
    if not os.path.isdir(args.dossier):
        raise SystemExit(f"Dossier introuvable : {args.dossier}")
    lignes, groupes, doublons, chemins = ecrire(args.dossier)
    for d, original in doublons:
        print(f"(déjà compté : {d} = {original})")
    print(f"{len(lignes)} essai(s) :")
    for l in lignes:
        print("  " + resume_texte(l))
    for famille in ("matchs", "cibles"):
        gs = [g for g in groupes if g["famille"] == famille]
        if gs:
            print()
            print(texte_comparaison(gs[-1]))
    print("\nTableau : " + " et ".join(chemins))


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    main()
