"""
Le simulateur en ligne (moteur.js) décide-t-il comme le code du robot (jeu/) ?

[PC] (depuis le dossier localisation_tapis) :
  python -m simulateur.verifier

1. Cartes de l'espace libre : mêmes cases, pour des chargements et des
   adversaires tirés au hasard.
2. Matchs entiers : adversaire absent, immobile à 18 endroits, ou en mouvement
   (les matchs de Jean dans simulateur/retours/, et 8 au hasard ; la trajectoire
   de l'adversaire dans le simulateur est rejouée au robot Python).
"""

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
        py = pl._cartes(30.0, (), 70.0).ravel()
        js = np.frombuffer(base64.b64decode(node("carte", json.dumps({"piles": piles, "adversaire": adv}))), np.uint8) > 0
        total += py.size
        diff += int((py != js).sum())
        seul_js += int((js & ~py).sum())
        seul_py += int((py & ~js).sum())
    print(f"Cartes : {100 * diff / total:.3f} % de cases différentes "
          f"({seul_js} libres seulement en JS, {seul_py} seulement en Python, sur {total})")


def gestes(evenements):
    return [x for _, x in evenements if "pris (" in x or "posé (" in x or x.startswith("Quart")]


def comparer(nom, options, bouger=None, couleur="jaune", adversaire=None):
    js = json.loads(node(json.dumps(options)))
    partie, cond, col = jouer(couleur, adversaire, duree_match=100.0, bavard=False, realiste=True,
                              bouger_adversaire=bouger(js) if bouger else None)
    s = partie.score_final["total"]
    memes = gestes(js["evenements"]) == gestes(partie.historique)
    print(f"{nom:34s} JS {js['points']:2d} pts {js['duree']:5.1f} s | Python {s:2d} pts {partie.duree_simulee_s:5.1f} s | "
          f"{'mêmes gestes' if memes else 'gestes DIFFÉRENTS'}", flush=True)
    return memes, js["points"] == s


def suivre_js(js):
    """L'adversaire du match Python suit, pas à pas, celui du match JS."""
    traj = js["trajectoire"]

    def f(partie, t):
        x, y, c = traj[min(len(traj) - 1, int(round(t / 0.02)) + 1)]
        partie.placer_adversaire(x, y, c)
    return f


def main():
    cartes()
    r = [comparer("sans adversaire, jaune", {"adversaire": None}),
         comparer("sans adversaire, bleu", {"adversaire": None, "couleur": "bleu"}, couleur="bleu")]
    for x in (900, 1200, 1500, 2100):
        for y in (400, 700, 1000, 1300, 1600):
            if x == 1500 and y in (400, 1600):
                continue                      # posé sur une carrière
            r.append(comparer(f"immobile en ({x}, {y})", {"adversaire": [x, y, 0]}, adversaire=(x, y, 0)))
    retours = os.path.join(os.path.dirname(__file__), "retours")
    for f in sorted(os.listdir(retours)):
        with open(os.path.join(retours, f), encoding="utf-8") as fichier:
            ordres = [[k * 0.02, x, y, cap] for k, x, y, cap in json.load(fichier)["ordres"]]
        r.append(comparer(f[:-5], {"ordres": ordres, "trajectoire": True}, suivre_js, adversaire=(2750, 1000, 180)))
    alea = random.Random(11)
    for k in range(8):
        ordres = [[t, alea.uniform(300, 2700), alea.uniform(200, 1800), alea.uniform(0, 360)] for t in range(2, 98, 6)]
        r.append(comparer(f"en mouvement no {k + 1}", {"ordres": ordres, "trajectoire": True}, suivre_js,
                          adversaire=(2750, 1000, 180)))
    print(f"\nMêmes gestes : {sum(a for a, _ in r)}/{len(r)} ; mêmes points : {sum(b for _, b in r)}/{len(r)}")


if __name__ == "__main__":
    main()
