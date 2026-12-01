"""
Banc d'essai rapide de l'estimation de pose (sans images) : le robot simulé,
le régulateur et l'estimateur de scripts/piloter.py, avec des caméras qui
donnent la vraie pose + leurs défauts mesurés sur le vrai robot, en temps
simulé (des dizaines de trajets en quelques secondes, toujours les mêmes).

Défauts des caméras reproduits :
  - retard : une image arrive --retard s après sa prise de vue (+ jusqu'à
    --gigue s quand le processeur est chargé) ; avec --horodatage reception,
    elle est datée de son arrivée (ancien tapis/flux.py), avec capteur, de sa
    prise de vue ;
  - cadence : 30 images/s par caméra, non synchronisées ; un tour de
    localisation dure --calcul s (60 ms sur le Pi 5 avec deux caméras) ;
  - bruit : écart-type --bruit-arret à l'arrêt, + --bruit par 100 mm/s
    (vibrations ; essai 3 du 01/12 : 0,3–0,7 mm à l'arrêt, 4–7 mm à 100 mm/s) ;
  - désaccord entre caméras : chacune décalée de ±--desaccord/2 mm ;
  - échecs : chaque caméra rate --echecs de ses images.
Le robot simulé glisse (4 % en avant, 10 % en crabe, 6 % en rotation).
« ancien » = tout comme avant le 01/12/2026 (heure de réception, recalage
complet, régulateur sans limite de rotation en roulant vite).

  python -m scripts.banc_kalman                 # compare ancien / nouveau, plusieurs graines
  python -m scripts.banc_kalman --une kalman    # une seule configuration

Ce banc refait la boucle de commande de piloter.py (mêmes classes, même
logique d'arrivée et de « mesure fraîche ») sans fils ni horloge réelle ;
piloter.py --simulation reste l'essai complet, avec images et localisation.
"""

import argparse
import json
import math
import random

import numpy as np

from tapis.fusion import composer, ecart_poses, inverser
from tapis.kalman import FiltreKalman, bruit_mesure
from tapis.pilotage import AllerAuPoint, EstimateurPose, RobotSimule
from tapis.reperes import ecart_angle_deg, normaliser_angle_deg
from tapis.suivi import SAUT_MAX_DEG, SAUT_MAX_MM

DT = 0.02
MESURE_FRAICHE_S = 0.4
ESTIME_VITESSE_MAX = 150.0
PAUSE_APRES_ARRIVEE_S = 0.6
DELAI_MAX_CIBLE_S = 15.0
DESACCORD_MM, DESACCORD_DEG = 50.0, 3.0

SCENARIO = [(1300, 1000, 0), (1300, 1400, 0), (900, 1400, 0), (1500, 800, 90), (1500, 1100, 90),
            (2100, 1100, 90), (2100, 700, 180), (1200, 700, 180), (1600, 1300, None), (900, 1000, 0)]
DEPART = (700.0, 1000.0, 0.0)


class Camera:
    def __init__(self, nom, decalage_robot, rng, echecs):
        self.nom = nom
        self.decalage = decalage_robot           # erreur de montage : (dx, dy, dcap) dans le repère du robot
        self.phase = rng.uniform(0, 1 / 30)
        self.echecs = echecs


def essai(estimateur="kalman", horodatage="capteur", retard=0.05, gigue=0.03, calcul=0.06, bruit=4.0,
          bruit_arret=0.5, desaccord=10.0, echecs=0.15, vmax=200.0, graine=1, glissement=True,
          scenario=SCENARIO, limite_rotation=True, recalage=True, aveugle=None, bloque=None,
          glissement_robot=None, pousse=None, glissement_variable=False, a_freinage=300.0):
    """aveugle / bloque : (début, fin) en s, caméras aveugles / robot immobile
    malgré les consignes (moteurs sans courant, robot bloqué) ; pousse : (instant,
    dx, dy, dcap) le vrai robot est déplacé d'un coup (adversaire, ou odométrie
    fausse de 300 mm et 50° comme sur l'essai réel du 01/12 à 16h41) ; recalage : le
    recalage de piloter.py quand le robot est perdu (False = comme avant le 01/12)."""
    rng = random.Random(graine)
    robot = RobotSimule(DEPART, graine=graine, **({"glissement": glissement_robot} if glissement_robot else {}))
    glissement_normal = robot.glissement
    robot.t, robot.t_consigne = 0.0, -1e9
    robot.historique.clear()
    robot.historique.append((0.0, robot.pose_vraie, robot.vitesse))
    est = (FiltreKalman(glissement=glissement) if estimateur == "kalman" else EstimateurPose())
    if limite_rotation:
        ctl = AllerAuPoint(v_max=vmax, tol_mm=5.0, a_freinage=a_freinage)
    else:                                   # régulateur d'avant le 01/12
        ctl = AllerAuPoint(v_max=vmax, tol_mm=5.0, a_rotation_max=None, a_freinage=400.0)
    cams = [Camera("avant", (desaccord / 2, 0.0, 0.0), rng, echecs),
            Camera("arriere", (-desaccord / 2, 0.0, 0.0), rng, echecs)]
    cibles = list(scenario)
    t, cible, t_cible, pose_depart = 0.0, None, 0.0, None
    t_pause = 0.0
    fin_tour, tour = 0.0, None                    # tour de localisation en cours : (fin, mesures)
    estime = [0.0, 0.0]
    candidat, perdu_depuis = None, None
    stats = {"recalages": 0, "temps_perdu_s": 0.0}
    res, lignes = [], []
    trace = []                                    # (t, vraie, estimée, cible, commande)

    def prise(cam, t_tour):
        """Dernière image de cette caméra arrivée avant t_tour : (heure donnée, pose vue) ou None."""
        n = math.floor((t_tour - retard - cam.phase) * 30)
        t_c = cam.phase + n / 30
        if t_c < 0 or rng.random() < cam.echecs or (aveugle and aveugle[0] <= t_c < aveugle[1]):
            return None
        t_recu = t_c + retard + rng.uniform(0, gigue)
        if t_recu > t_tour:                       # pas encore arrivée : la précédente
            t_c -= 1 / 30
            t_recu = t_c + retard + rng.uniform(0, gigue)
        p, v = robot.pose_vraie_a(t_c)
        k = math.hypot(v[0], v[1]) / 100.0 + abs(v[2]) / 0.4
        s, s_deg = bruit_arret + bruit * k, 0.25 * k * bruit / 4.0
        p = composer(p, cam.decalage)
        p = (p[0] + rng.gauss(0, s), p[1] + rng.gauss(0, s), p[2] + rng.gauss(0, s_deg))
        return (t_c if horodatage == "capteur" else t_recu), p

    def fusion(mesures):
        """Comme tapis/fusion.py : poses ramenées au même instant, puis moyennées."""
        t_ref = max(m[0] for m in mesures)
        poses = []
        for tm, p in mesures:
            if est.pose is None or tm == t_ref:
                poses.append(p)
            else:
                d = composer(inverser(est.pose_a(t_ref)), est.pose_a(tm))
                poses.append(composer(p, inverser(d)))
        ecart = None
        if len(poses) == 2:
            ecart = ecart_poses(poses[0], poses[1])
            if ecart[0] > DESACCORD_MM or ecart[1] > DESACCORD_DEG:
                prevue = est.pose_a(t_ref)
                return t_ref, min(poses, key=lambda q: ecart_poses(q, prevue)[0]), 1, ecart
        x = sum(p[0] for p in poses) / len(poses)
        y = sum(p[1] for p in poses) / len(poses)
        c = poses[0][2] + sum(float(ecart_angle_deg(p[2], poses[0][2])) for p in poses) / len(poses)
        return t_ref, (x, y, float(normaliser_angle_deg(c))), len(poses), ecart

    def recaler(t_ref, pose):
        """Comme Pilote.recaler (scripts/piloter.py)."""
        nonlocal candidat
        c, candidat = candidat, (t_ref, pose)
        age = est.age_mesure(t_ref)
        if not recalage or c is None or age is None or age < 0.5 or not (0 < t_ref - c[0] < 1.0):
            return False
        d = composer(inverser(est.pose_a(c[0])), est.pose_a(t_ref))
        e = ecart_poses(composer(c[1], d), pose)
        if e[0] > 40.0 or e[1] > 5.0:
            return False
        candidat = None
        stats["recalages"] += 1
        return True

    while True:
        robot.glissement = (1.0, 1.0, 1.0) if bloque and bloque[0] <= t < bloque[1] else glissement_normal
        if pousse and pousse[0] <= t < pousse[0] + DT:
            p = robot.pose_vraie
            robot.pose_vraie = (p[0] + pousse[1], p[1] + pousse[2], float(normaliser_angle_deg(p[2] + pousse[3])))
        robot.avancer(t)
        # --- localisation : fin d'un tour -> correction ; puis tour suivant
        if tour is not None and t >= tour[0]:
            mesures = [m for m in tour[1] if m is not None]
            if mesures:
                t_ref, pose, n, ecart = fusion(mesures)
                if est.pose is None:
                    est.initialiser(t_ref, pose, bruit_mesure(robot.vitesse_reelle(), n, ecart))
                else:
                    prevue = est.pose_a(t_ref)
                    if (math.hypot(pose[0] - prevue[0], pose[1] - prevue[1]) <= SAUT_MAX_MM
                            and abs(ecart_angle_deg(pose[2], prevue[2])) <= SAUT_MAX_DEG):
                        est.corriger(t_ref, pose, bruit_mesure(robot.vitesse_reelle(), n, ecart))
                        estime = [0.0, 0.0]
                    elif recaler(t_ref, pose):
                        est.initialiser(t_ref, pose, bruit_mesure(robot.vitesse_reelle(), n, ecart))
                        estime = [0.0, 0.0]
            tour = None
        if tour is None:
            # La caméra avant cadence la boucle : on attend sa prochaine image (≤ 33 ms).
            debut = t + rng.uniform(0, 1 / 30)
            tour = (debut + calcul * rng.uniform(0.85, 1.25), [prise(c, debut) for c in cams])
        # --- commande (50 fois/s)
        vx, vy, w = robot.vitesse_reelle()
        est.predire(t, vx, vy, w)
        pose = est.pose
        estime[0] += math.hypot(vx, vy) * DT
        estime[1] += abs(math.degrees(w)) * DT
        commande = (0.0, 0.0, 0.0)
        if cible is None and pose is not None and t >= t_pause:
            if not cibles:
                break
            c = cibles.pop(0)
            if glissement_variable:
                # Comme sur le vrai robot (essai du 01/12, 16h58) : le glissement change
                # d'un trajet à l'autre (direction, sol, charge), le filtre doit le réapprendre.
                glissement_normal = (rng.uniform(0.0, 0.10), rng.uniform(0.05, 0.30), rng.uniform(0.0, 0.15))
            cible = (float(c[0]), float(c[1]), None if c[2] is None else float(c[2]))
            t_cible, pose_depart = t, robot.pose_vraie
            ctl.reinitialiser()
            k0 = len(trace)
        if cible is not None:
            age = est.age_mesure(t)
            fraiche = age is not None and age < MESURE_FRAICHE_S
            v_max = ctl.v_max
            if not fraiche:
                ctl.v_max = min(v_max, ESTIME_VITESSE_MAX)
            commande, arrive = ctl.consigne(pose, cible, DT)
            ctl.v_max = v_max
            if not fraiche and (estime[0] > 400.0 or estime[1] > 90.0):
                # Perdu (comme piloter.py) : on s'arrête et on attend une pose caméra.
                commande, arrive = (0.0, 0.0, 0.0), False
                ctl.reinitialiser()
            if arrive or t - t_cible > DELAI_MAX_CIBLE_S:
                robot.arreter()
                ctl.reinitialiser()
                res.append({"cible": cible, "depart": pose_depart, "t0": t_cible, "t_arrivee": t,
                            "arrive": arrive, "k0": k0, "k_arrivee": len(trace), "pose_est": pose})
                cible, t_pause = None, t + PAUSE_APRES_ARRIVEE_S
                commande = (0.0, 0.0, 0.0)
            else:
                robot.envoyer(*commande)
        trace.append((t, robot.pose_vraie, pose, cible, commande))
        t += DT
        if t > 400:
            break
    return mesurer(res, trace)


def mesurer(res, trace):
    """Par cible : dépassement, recul, inversions de consigne, erreurs, durée."""
    T = np.array([e[0] for e in trace])
    V = np.array([e[1][:2] for e in trace])
    E = np.array([e[2][:2] if e[2] is not None else (np.nan, np.nan) for e in trace])
    lignes = []
    for r in res:
        c = np.array(r["cible"][:2])
        p0 = np.array(r["depart"][:2])
        L = float(np.hypot(*(c - p0)))
        u = (c - p0) / max(L, 1e-9)
        k0, k1 = r["k0"], min(len(trace), r["k_arrivee"] + int(PAUSE_APRES_ARRIVEE_S / DT))
        s = (V[k0:k1] - p0) @ u
        dep = max(0.0, float(s.max() - L))
        km = int(np.argmax(s))
        recul = float(s[km] - s[km:].min()) if dep > 0.5 else 0.0
        cmds = [e[4] for e in trace[k0:r["k_arrivee"]]]
        caps = [math.radians(e[2][2]) for e in trace[k0:r["k_arrivee"]]]
        vt = np.array([(math.cos(a) * q[0] - math.sin(a) * q[1]) * u[0] + (math.sin(a) * q[0] + math.cos(a) * q[1]) * u[1]
                       for a, q in zip(caps, cmds)])
        signe = np.sign(vt[np.abs(vt) > 3.0])
        inv = int(np.sum(signe[1:] != signe[:-1])) if len(signe) > 1 else 0
        e_mvt = np.hypot(*(E[k0:r["k_arrivee"]] - V[k0:r["k_arrivee"]]).T)
        lignes.append({"L": L, "depassement": dep, "recul": recul, "inversions": inv, "arrive": r["arrive"],
                       "duree": r["t_arrivee"] - r["t0"],
                       "erreur_arrivee": float(np.hypot(*(V[r["k_arrivee"] - 1] - c))),
                       "erreur_apres_arret": float(np.hypot(*(V[k1 - 1] - c))),
                       "ecart_est_median": float(np.nanmedian(e_mvt)), "ecart_est_max": float(np.nanmax(e_mvt))})
    return lignes


def resumer(lignes):
    a = lambda k: np.array([l[k] for l in lignes], float)
    return {"cibles": len(lignes), "non_atteintes": int(sum(not l["arrive"] for l in lignes)),
            "depassement_moyen_mm": round(float(a("depassement").mean()), 1),
            "depassement_max_mm": round(float(a("depassement").max()), 1),
            "depassees_>5mm_%": round(100 * float((a("depassement") > 5).mean())),
            "recul_max_mm": round(float(a("recul").max()), 1),
            "inversions_par_cible": round(float(a("inversions").mean()), 2),
            "erreur_finale_mediane_mm": round(float(np.median(a("erreur_apres_arret"))), 1),
            "erreur_finale_max_mm": round(float(a("erreur_apres_arret").max()), 1),
            "ecart_estimation_median_mm": round(float(np.median(a("ecart_est_median"))), 1),
            "ecart_estimation_max_mm": round(float(a("ecart_est_max").max()), 1),
            "duree_moyenne_s": round(float(a("duree").mean()), 2)}


CONFIGS = {
    "ancien (heure de réception, recalage complet)": dict(estimateur="simple", horodatage="reception",
                                                          limite_rotation=False),
    "heure capteur + recalage complet": dict(estimateur="simple", horodatage="capteur"),
    "heure capteur + Kalman sans glissement": dict(estimateur="kalman", horodatage="capteur", glissement=False),
    "heure capteur + Kalman (nouveau)": dict(estimateur="kalman", horodatage="capteur"),
    "heure de réception + Kalman (repli)": dict(estimateur="kalman", horodatage="reception"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--graines", type=int, default=6)
    ap.add_argument("--vmax", type=float, default=200.0)
    ap.add_argument("--retard", type=float, default=0.05)
    ap.add_argument("--gigue", type=float, default=0.03)
    ap.add_argument("--calcul", type=float, default=0.06)
    ap.add_argument("--bruit", type=float, default=4.0)
    ap.add_argument("--bruit-arret", type=float, default=0.5)
    ap.add_argument("--desaccord", type=float, default=10.0)
    ap.add_argument("--echecs", type=float, default=0.15)
    ap.add_argument("--une", help="une seule configuration : nom court (ancien, capteur, kalman3, kalman, repli)")
    ap.add_argument("--sans-rotation", action="store_true", help="cibles sans changement de cap")
    ap.add_argument("--json", help="écrit les résumés dans ce fichier")
    args = ap.parse_args()
    courts = dict(zip(("ancien", "capteur", "kalman3", "kalman", "repli"), CONFIGS))
    configs = {courts[args.une]: CONFIGS[courts[args.une]]} if args.une else CONFIGS
    commun = dict(retard=args.retard, gigue=args.gigue, calcul=args.calcul, bruit=args.bruit,
                  bruit_arret=args.bruit_arret, desaccord=args.desaccord, echecs=args.echecs, vmax=args.vmax)
    print(f"Conditions : {json.dumps(commun, ensure_ascii=False)}, {args.graines} graines × {len(SCENARIO)} cibles")
    tout = {}
    scenario = [(x, y, None) for x, y, _ in SCENARIO] if args.sans_rotation else SCENARIO
    for nom, cfg in configs.items():
        lignes = []
        for g in range(1, args.graines + 1):
            lignes += essai(graine=g, scenario=scenario, **commun, **cfg)
        tout[nom] = resumer(lignes)
        print(f"\n{nom}\n   {json.dumps(tout[nom], ensure_ascii=False)}")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump({"conditions": commun, "resultats": tout}, f, indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
