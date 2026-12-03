"""
Le simulateur en ligne (moteur.js) décide-t-il comme le code du robot (jeu/) ?

[PC] (depuis le dossier localisation_tapis) :
  python -m simulateur.verifier            # tout (quelques minutes)
  python -m simulateur.verifier --court    # les cartes et 7 matchs

1. Cartes de l'espace libre : mêmes cases, pour des chargements et des
   adversaires tirés au hasard.
2. Matchs entiers, joués des deux côtés pas à pas (20 ms) : adversaire absent,
   immobile à 18 endroits, ou en mouvement (les matchs de Jean dans
   simulateur/retours/, et 8 au hasard ; la trajectoire de l'adversaire dans
   le simulateur est rejouée au robot Python), et 4 matchs avec une erreur de
   position de 5 mm (même tirage au hasard des deux côtés).
   Pour chaque match : les points, la durée, et si les gestes (prises, poses,
   quarts de tour, pierres posées par terre pour rentrer) sont les mêmes, dans
   le même ordre et aux mêmes instants.
"""

import argparse
import base64
import json
import os
import random
import subprocess

import numpy as np

from jeu.monde import Monde
from jeu.planificateur import Planificateur
from scripts.simuler_partie import jouer

JOUER = os.path.join(os.path.dirname(__file__), "jouer.cjs")
PILES = (("avant", "centre_bas"), ("droite_avant", "bord_bas_1250"), ("droite_arriere", "bord_bas_750"),
         ("gauche_avant", "bord_haut_1250"), ("gauche_arriere", "bord_haut_750"))


def node(*args):
    r = subprocess.run(["node", JOUER, *args], capture_output=True, check=True)
    return r.stdout


def cartes(n=12):
    alea = random.Random(5)
    diff = seul_js = seul_py = total = 0
    for _ in range(n):
        piles = [p for p in PILES if alea.random() < 0.5]
        adv = [alea.uniform(300, 2700), alea.uniform(300, 1700), alea.uniform(0, 360)]
        m = Monde()
        for e, c in piles:
            m.prendre(e, [p.id for p in m.carriere(c)], (1000, 1000, 0))
        m.placer_adversaire(*adv)
        pl = Planificateur(m)
        py = pl._cartes(30.0, (), 40.0).ravel()
        js = np.frombuffer(base64.b64decode(node("carte", json.dumps({"piles": piles, "adversaire": adv}))), np.uint8) > 0
        total += py.size
        diff += int((py != js).sum())
        seul_js += int((js & ~py).sum())
        seul_py += int((py & ~js).sum())
    print(f"Cartes : {100 * diff / total:.3f} % de cases différentes "
          f"({seul_js} libres seulement en JS, {seul_py} seulement en Python, sur {total})", flush=True)
    return diff


def gestes(evenements):
    return [(t, x) for t, x in evenements
            if "pris (" in x or "posé (" in x or x.startswith("Quart") or "je pose par terre" in x]


def comparer(nom, options, bouger=None, couleur="jaune", adversaire=None, **reglages):
    js = json.loads(node(json.dumps(options)))
    partie, cond, contacts = jouer(couleur, adversaire, duree_match=100.0, bavard=False,
                                   bouger_adversaire=bouger(js) if bouger else None, **reglages)
    s = partie.score_final["total"]
    a, b = gestes(js["evenements"]), gestes(partie.historique)
    memes = [x for _, x in a] == [x for _, x in b]
    ecart = max((abs(x[0] - y[0]) for x, y in zip(a, b)), default=0.0) if memes else None
    print(f"{nom:34s} JS {js['points']:2d} pts {js['duree']:5.1f} s {len(js['contacts'])} contact(s) | "
          f"Python {s:2d} pts {partie.duree_simulee_s:5.1f} s {len(contacts)} contact(s), "
          f"décision la plus longue {partie.calcul_max_ms:4.0f} ms | "
          + (f"mêmes gestes (écart {ecart:.2f} s au plus)" if memes else "gestes DIFFÉRENTS"), flush=True)
    return memes, js["points"] == s, partie.calcul_max_ms


def suivre_js(js):
    """L'adversaire du match Python suit, pas à pas, celui du match JS."""
    traj = js["trajectoire"]

    def f(partie, t):
        x, y, c = traj[min(len(traj) - 1, int(round(t / 0.02)))]
        partie.placer_adversaire(x, y, c)
    return f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--court", action="store_true", help="les cartes et 7 matchs seulement")
    args = ap.parse_args()
    cartes()
    r = [comparer("sans adversaire, jaune", {"adversaire": None}),
         comparer("sans adversaire, bleu", {"adversaire": None, "couleur": "bleu"}, couleur="bleu")]
    for x in (900, 1200, 1500, 2100):
        for y in (400, 700, 1000, 1300, 1600):
            if (x == 1500 and y in (400, 1600)) or (args.court and (x, y) not in ((900, 1000), (1200, 700))):
                continue                      # posé sur une carrière
            r.append(comparer(f"immobile en ({x}, {y})", {"adversaire": [x, y, 0]}, adversaire=(x, y, 0)))
    retours = os.path.join(os.path.dirname(__file__), "retours")
    for f in sorted(os.listdir(retours))[:1 if args.court else None]:
        with open(os.path.join(retours, f), encoding="utf-8") as fichier:
            ordres = [[k * 0.02, x, y, cap] for k, x, y, cap in json.load(fichier)["ordres"]]
        r.append(comparer(f[:-5], {"ordres": ordres, "trajectoire": True}, suivre_js, adversaire=(2750, 1000, 180)))
    alea = random.Random(11)
    for k in range(8):
        ordres = [[t, alea.uniform(300, 2700), alea.uniform(200, 1800), alea.uniform(0, 360)] for t in range(2, 98, 6)]
        if not args.court:
            r.append(comparer(f"en mouvement no {k + 1}", {"ordres": ordres, "trajectoire": True}, suivre_js,
                              adversaire=(2750, 1000, 180)))
    # Étape 12, la porte : la pierre du linteau prise dans une autre carrière ; les piliers avant la tour
    # quand le temps manque ; la porte finie avant de rentrer.
    for nom, ordres in (("linteau pris ailleurs", [[40, 1750, 1600, 0]]),
                        ("la porte avant la tour", [[50, 1500, 1250, 0], [64, 2750, 1000, 0]]),
                        ("second voyage retardé", [[52, 1300, 1500, 0], [70, 2750, 1000, 0]])):
        if not args.court or nom == "la porte avant la tour":
            r.append(comparer(nom, {"ordres": ordres, "trajectoire": True}, suivre_js, adversaire=(2750, 1000, 180)))
    for g in range(1, 2 if args.court else 5):
        r.append(comparer(f"erreur de position 5 mm, tirage {g}", {"adversaire": None, "bruit": 5, "graine": g},
                          bruit=5.0, graine=g))
    print(f"\nMêmes gestes : {sum(a for a, _, _ in r)}/{len(r)} ; mêmes points : {sum(b for _, b, _ in r)}/{len(r)} ; "
          f"décision Python la plus longue : {max(c for _, _, c in r):.0f} ms")


if __name__ == "__main__":
    main()
