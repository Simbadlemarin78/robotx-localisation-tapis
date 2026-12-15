"""
Partie simulée en accéléré, sans caméra ni robot : vérifie que la stratégie
se joue jusqu'au bout sans qu'aucune pierre (portée ou au sol) ne touche une
autre pierre, le robot, le bord ou l'adversaire, et dessine le résultat.

Même déroulement, pas à pas (20 ms), que le simulateur en ligne
(simulateur/moteur.js, Match) : régulateur du robot, rampes de l'Arduino,
garde à chaque consigne. Un juge compte les contacts sans les tolérances de
la garde.

[PC] (depuis le dossier localisation_tapis) :
  python -m scripts.simuler_partie
  python -m scripts.simuler_partie --couleur bleu
  python -m scripts.simuler_partie --adversaire 1100 1000 0      # robot adverse immobile à cet endroit
  python -m scripts.simuler_partie --bruit 5                     # erreur de position de 5 mm
  python -m scripts.simuler_partie --ramassage --vitesse 250     # vraie partie de ramassage (config/ramassage.json)
  python -m scripts.simuler_partie --ramassage bord_bas_750 B1   # ... avec ce plan (paires carrière zone)
Image : donnees/jeu/partie_<couleur>.png (carte, pierres, trajet du robot).
"""

import argparse
import math
import os
import time

import cv2
import numpy as np

from jeu import table2027 as T
from jeu.geometrie import chevauchent, dans_rectangle_axes, distance_vraie
from jeu.partie import ConducteurSimule, Partie

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


def jouer(couleur="jaune", adversaire=None, dt=0.02, duree_max=130.0, vitesse=600.0, duree_match=100.0,
          bouger_adversaire=None, bavard=True, bruit=0.0, graine=1, actions=None, ramassage=None):
    """Joue une partie. Renvoie (partie, conducteur, contacts).
    contacts : liste de (instant, quoi), comptés par le juge.
    bouger_adversaire(partie, t) : appelée après chaque pas (t : l'instant atteint).
    ramassage : réglages de jeu/ramassage.py (vraie partie de ramassage : le plan seul, avec la vraie came)."""
    cond = ConducteurSimule(T.depart(couleur), vitesse, bruit=bruit, graine=graine, dt=dt)
    if ramassage is not None:
        from jeu import ramassage as R
        partie = Partie(cond, couleur, config=R.config_jeu(ramassage), duree_match=duree_match,
                        actions=R.actions(ramassage), plan_seul=True, fin_plan="retour", miroir_cotes=False,
                        journal=(print if bavard else (lambda s: None)))
    else:
        partie = Partie(cond, couleur, duree_match=duree_match, actions=actions,
                        journal=(print if bavard else (lambda s: None)))
    cond.garde = partie.mouvement_autorise
    if adversaire is not None:
        partie.placer_adversaire(*adversaire)
    t, contacts, dernier = 0.0, [], {}
    partie.demarrer(t=t)
    partie.ecart_min_adversaire = float("inf")
    t_calcul = 0.0

    def contact(quoi):
        avant = dernier.get(quoi)
        dernier[quoi] = t
        if avant is None or t - avant > 1.0:
            contacts.append((round(t, 2), quoi))
            partie.note("CONTACT : " + quoi, t)

    def juge(avant, apres):
        """Le robot touche-t-il quelque chose en allant de `avant` à `apres` ?
        Compté sans les tolérances de la garde (3 mm d'enfoncement tolérés,
        10 pour la pile qu'il est en train de prendre). Vrai : il bute (bord,
        adversaire) et ne bouge pas."""
        m = partie.monde
        parts = m.empreinte_robot()
        nous, etait = [r.place(apres) for r in parts], [r.place(avant) for r in parts]
        visee = set()
        if partie.phase == "trajet" and partie.a is not None and partie.a.type == "prendre" and partie.plan:
            visee = set(partie.plan.get("ids") or ())
        pierres = [(r, 10.0 if all(i in visee for i in ids) else 3.0) for r, ids in m.obstacles()]
        bute = False
        adv = m.adversaire
        if adv is not None and any(chevauchent(r, adv, 0.0) for r in nous):
            contact("notre robot touche l'adversaire")
            bute = True
        if any(chevauchent(r, o, tol) for o, tol in pierres for r in nous) and \
                not any(chevauchent(r, o, tol) for o, tol in pierres for r in etait):
            contact("notre robot touche une pierre")
        if not all(dans_rectangle_axes(r, -20.0, -20.0, T.TABLE_X + 20.0, T.TABLE_Y + 20.0) for r in nous):
            contact("notre robot touche le bord")
            bute = True
        return bute

    while partie.etat == "en_cours" and t < duree_max:
        t0 = time.perf_counter()
        partie.tick(t)
        t_calcul += time.perf_counter() - t0
        t += dt
        roulait = cond.conduite.vitesse() > 20.0
        cond.avancer(dt, t, juge)
        if bouger_adversaire is not None:
            m = partie.monde
            nous = [r.place(cond.pose_vraie()) for r in m.empreinte_robot()]
            touchait = m.adversaire is not None and any(chevauchent(r, m.adversaire, 0.0) for r in nous)
            bouger_adversaire(partie, t)
            if m.adversaire is not None and not touchait and any(chevauchent(r, m.adversaire, 0.0) for r in nous):
                contact("choc pendant que notre robot roulait" if roulait
                        else "l'adversaire nous rentre dedans (notre robot à l'arrêt)")
        if partie.monde.adversaire is not None:
            partie.ecart_min_adversaire = min(partie.ecart_min_adversaire, min(
                distance_vraie(r, partie.monde.adversaire) for r in partie.monde.empreinte(cond.pose_vraie())))
    partie.temps_calcul_s = t_calcul
    partie.duree_simulee_s = t
    return partie, cond, contacts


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
    ap.add_argument("--bruit", type=float, default=0.0, help="erreur de position simulée (mm)")
    ap.add_argument("--graine", type=int, default=1, help="tirage au hasard de l'erreur de position")
    ap.add_argument("--ramassage", nargs="*", metavar="CARRIERE_ZONE", default=None,
                    help="vraie partie de ramassage (jeu/ramassage.py) : paires carrière zone, ou rien (plan "
                         "de config/ramassage.json)")
    ap.add_argument("--config-ramassage", default="config/ramassage.json")
    args = ap.parse_args()
    ramassage = None
    if args.ramassage is not None:
        from jeu import ramassage as R
        chemin = args.config_ramassage if os.path.exists(args.config_ramassage) else \
            os.path.join(os.path.dirname(__file__), "..", args.config_ramassage)
        try:
            ramassage = R.charger(chemin, plan=R.lire_paires(args.ramassage))
        except ValueError as e:
            raise SystemExit(f"Ramassage impossible : {e}")
        for ligne in R.resume(ramassage):
            print(ligne)
    partie, cond, contacts = jouer(args.couleur, args.adversaire, vitesse=args.vitesse,
                                   duree_match=args.duree_match, bruit=args.bruit, graine=args.graine,
                                   ramassage=ramassage)
    print()
    print(f"État : {partie.etat} — {partie.statut}")
    s = partie.score_final or partie.monde.score(cond.pose_vraie())
    print(f"Score : {s['total']} points (construction {s['construction']}, retour {s['retour']})")
    for z, d in sorted(s["zones"].items()):
        print(f"  {z} : {d['pierres']} pierre(s), {d['points']} points" + (f" ({d['construction']})" if d["construction"] else ""))
    print(f"Durée simulée : {partie.duree_simulee_s:.1f} s à {args.vitesse:.0f} mm/s ; calcul : {partie.temps_calcul_s:.1f} s "
          f"(décision la plus longue : {partie.calcul_max_ms:.0f} ms)")
    print(f"Contacts : {len(contacts)}" + ("" if not contacts else f" (premier : {contacts[0]})"))
    os.makedirs(os.path.join(DONNEES, "jeu"), exist_ok=True)
    sortie = os.path.join(DONNEES, "jeu", f"{'ramassage' if ramassage else 'partie'}_{args.couleur}.png")
    dessiner(partie.monde, cond.trace, sortie, cond.pose_vraie())
    print("Image :", os.path.abspath(sortie))


if __name__ == "__main__":
    main()
