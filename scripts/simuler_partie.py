"""
Partie simulée en accéléré, sans caméra ni robot : vérifie que la stratégie
se joue jusqu'au bout sans qu'aucune pierre (portée ou au sol) ne touche une
autre pierre, le robot, le bord ou l'adversaire, et dessine le résultat.

[PC] (depuis le dossier localisation_tapis) :
  python -m scripts.simuler_partie
  python -m scripts.simuler_partie --couleur bleu
  python -m scripts.simuler_partie --adversaire 1100 1000 0      # robot adverse immobile à cet endroit
Image : donnees/jeu/partie_<couleur>.png (carte, pierres, trajet du robot).
"""

import argparse
import math
import os
import time

import cv2
import numpy as np

from jeu import table2027 as T
from jeu.geometrie import chevauchent, distance_rects
from jeu.partie import ConducteurIdeal, ConducteurRealiste, Partie

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def jouer(couleur="jaune", adversaire=None, dt=0.05, duree_max=1200.0, vitesse=600.0, duree_match=0.0,
          bouger_adversaire=None, bavard=True, realiste=False):
    """Joue une partie avec le pilote parfait. Renvoie (partie, conducteur, collisions)."""
    depart = T.depart(couleur)
    cond = ConducteurRealiste(depart, vitesse, t=1000.0) if realiste else ConducteurIdeal(depart, vitesse=vitesse)
    partie = Partie(cond, couleur, duree_match=duree_match, journal=(print if bavard else (lambda s: None)))
    if adversaire is not None:
        partie.placer_adversaire(*adversaire)
    if realiste:
        cond.garde, dt = partie.mouvement_autorise, 0.02        # 50 consignes par seconde, comme piloter
    t = 1000.0
    partie.demarrer(t=t)
    collisions = []
    t_calcul = 0.0
    partie.ecart_min_adversaire = float("inf")
    while partie.etat == "en_cours" and t < 1000.0 + duree_max:
        t0 = time.perf_counter()
        partie.tick(t)
        t_calcul += time.perf_counter() - t0
        if bouger_adversaire is not None:
            bouger_adversaire(partie, t - 1000.0)
        # Le pilote parfait n'a pas de garde : on vérifie qu'elle n'aurait rien eu à faire.
        if not realiste and cond.cible is not None:
            ok, raison = partie.mouvement_autorise(cond.pose, _vitesse_vers(cond, dt), t)
            if not ok:
                cond.arreter_match()
                partie.note(f"garde : {raison}", t)
        cond.avancer(dt, t + dt) if realiste else cond.avancer(dt)
        with partie.verrou:
            partie.monde.poses_portees(cond.pose)
            if partie.monde.adversaire is not None:
                partie.ecart_min_adversaire = min(partie.ecart_min_adversaire, min(
                    distance_rects(r, partie.monde.adversaire) for r in partie.monde.empreinte(cond.pose)))
            c = partie.monde.collisions(cond.pose, 0.0, partie.exclusions, None, bords=True)
            if c:
                collisions.append((round(t - 1000.0, 2), cond.pose, c))
            for p in partie.monde.portees():
                for r, ids in partie.monde.obstacles(partie.exclusions):
                    if chevauchent(p.rect(), r):
                        collisions.append((round(t - 1000.0, 2), cond.pose, ["pierre portée", p.id, ids]))
        t += dt
    partie.temps_calcul_s = t_calcul
    partie.duree_simulee_s = t - 1000.0
    return partie, cond, collisions


def _vitesse_vers(cond, dt):
    """Consigne équivalente du pilote parfait (repère du robot)."""
    x, y, cap = cond.pose
    cx, cy, ccap = cond.cible
    d = math.hypot(cx - x, cy - y)
    v = min(cond.v, d / dt) if d > 1e-6 else 0.0
    a = math.atan2(cy - y, cx - x) - math.radians(cap)
    e = ((ccap - cap + 180.0) % 360.0) - 180.0
    w = max(-cond.w, min(cond.w, math.radians(e) / dt))
    return (v * math.cos(a), v * math.sin(a), w)


def dessiner(monde, trace, chemin_sortie, pose=None):
    fond = cv2.imread(os.path.join(DONNEES, "carte_couleur_1500.png"))
    if fond is None:
        fond = np.full((1000, 1500, 3), 200, np.uint8)
    k = fond.shape[1] / T.TABLE_X

    def px(x, y):
        return int(round(x * k)), int(round((T.TABLE_Y - y) * k))

    def rect(r, couleur, epaisseur=-1):
        pts = np.array([px(*c) for c in r.coins()], np.int32)
        if epaisseur < 0:
            cv2.fillConvexPoly(fond, pts, couleur, cv2.LINE_AA)
            cv2.polylines(fond, [pts], True, (40, 40, 40), 1, cv2.LINE_AA)
        else:
            cv2.polylines(fond, [pts], True, couleur, epaisseur, cv2.LINE_AA)

    for nom, z in T.murs(monde.couleur).items():
        rect(z, (255, 255, 255), 1)
    for nom, (x, y) in T.tours(monde.couleur).items():
        cv2.circle(fond, px(x, y), int(100 * k), (255, 255, 255), 1, cv2.LINE_AA)
    pts = np.array([px(p[0], p[1]) for p in trace[::5]], np.int32)
    if len(pts) > 1:
        cv2.polylines(fond, [pts], False, (0, 200, 255), 2, cv2.LINE_AA)
    couleurs = {"carriere": (110, 160, 210), "posee": (80, 200, 80), "portee": (60, 120, 230)}
    for p in sorted(monde.pierres, key=lambda p: p.niveau):
        rect(p.rect(), couleurs[p.etat])
    if pose is not None:
        for r in monde.empreinte(pose)[:1]:
            rect(r, (60, 60, 230), 2)
    if monde.adversaire is not None:
        rect(monde.adversaire, (200, 80, 200))
    cv2.imwrite(chemin_sortie, fond)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--couleur", choices=T.COULEURS, default="jaune")
    ap.add_argument("--adversaire", type=float, nargs=3, metavar=("X", "Y", "CAP"))
    ap.add_argument("--vitesse", type=float, default=600.0)
    ap.add_argument("--duree-match", type=float, default=100.0, help="100 = règlement ; 0 = sans limite")
    ap.add_argument("--ideal", action="store_true", help="pilote parfait (sans accélérations ni freinages)")
    args = ap.parse_args()
    partie, cond, collisions = jouer(args.couleur, args.adversaire, vitesse=args.vitesse,
                                     duree_match=args.duree_match, realiste=not args.ideal)
    print()
    print(f"État : {partie.etat} — {partie.statut}")
    s = partie.score_final or partie.monde.score(cond.pose)
    print(f"Score : {s['total']} points (construction {s['construction']}, retour {s['retour']})")
    for z, d in sorted(s["zones"].items()):
        print(f"  {z} : {d['pierres']} pierre(s), {d['points']} points" + (f" ({d['construction']})" if d["construction"] else ""))
    print(f"Durée simulée : {partie.duree_simulee_s:.0f} s à {args.vitesse:.0f} mm/s ; calcul : {partie.temps_calcul_s:.1f} s")
    print(f"Collisions : {len(collisions)}" + ("" if not collisions else f" (première : {collisions[0]})"))
    os.makedirs(os.path.join(DONNEES, "jeu"), exist_ok=True)
    sortie = os.path.join(DONNEES, "jeu", f"partie_{args.couleur}.png")
    dessiner(partie.monde, cond.trace, sortie, cond.pose)
    print("Image :", os.path.abspath(sortie))


if __name__ == "__main__":
    main()
