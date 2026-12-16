"""
Vraie partie de ramassage (15/12/2026) : le vrai robot prend de VRAIES
pierres avec la came à ventouses et les pose dans notre château, tout seul,
pendant les 100 s du match.

C'est la partie de jeu/partie.py, en « plan seul » : le robot ne fait que les
actions du plan (config/ramassage.json), dans l'ordre, sans en inventer
d'autres (le moteur de partie imagine aussi des piles de côté et une face
linteau qui n'existent pas sur le vrai robot). Une fois le plan fait, ou s'il
n'a plus le temps, il rentre dans la salle du trône (10 points), puis tout
s'arrête. Le reste est le moteur de partie habituel : chemins qui évitent les
30 pierres de la table (aux places du règlement) et l'adversaire virtuel,
dernière ligne droite en crabe contre la pile, garde, arrêt à 100 s.

Chaque tour du plan :
  1. la came se met en position de prise en route ;
  2. le robot colle la face des ventouses contre la pile de la carrière (les
     3 pierres couchées), les pompes s'allument juste avant le contact ;
  3. la pile tenue, la came passe en position de transport ;
  4. le robot porte la pile jusqu'à la zone de mur, la came redescend, les
     pompes s'éteignent : 3 pierres couchées dans une zone de mur = un mur,
     8 points (règlement : 1 par pierre + 5) ;
  5. il s'écarte de la pile posée, et va à la carrière suivante.

La came est un emplacement de pile du moteur de partie, placé là où elle est
vraiment sur le robot :
  - flanc gauche (15/12/2026, provisoire) : l'emplacement « gauche_avant »
    (pile le long du robot, à gauche) ;
  - flanc droit : « droite_avant » ;
  - avant : « avant » (pile en travers, devant).
Pour le bleu, rien n'est retourné : la came reste du côté où elle est
vissée (le moteur de partie, lui, passe les piles de gauche à droite pour un
robot symétrique).

Le corps du robot pour les chemins : un rectangle centré sur le centre du
robot, assez large pour contenir la came (2 x la distance du centre à la face
des ventouses) : un peu plus large que le vrai robot du côté sans came, donc
prudent.
"""

import copy
import json
import os

from . import table2027 as T
from .monde import charger_config
from .strategie import Action

CHEMIN_RAMASSAGE = os.path.join(os.path.dirname(__file__), "..", "config", "ramassage.json")

# Côté de la came -> emplacement du moteur de partie, cap de la pile tenue (repère robot), direction où le
# robot s'écarte de la pile (repère robot).
COTES_CAME = {
    "gauche": ("gauche_avant", 0.0, (0.0, -1.0)),
    "droite": ("droite_avant", 0.0, (0.0, 1.0)),
    "avant": ("avant", 90.0, (-1.0, 0.0)),
}

RAMASSAGE_DEFAUT = {
    "robot": {"long_mm": 280.0, "larg_mm": 250.0},     # largeur mesurée par Jean le 16/12/2026
    "came": {
        "cote": "gauche",
        "face_ventouses_mm": 185.0,     # du centre du robot à la face des ventouses (au repos), came en prise
                                        # (16/12/2026 : 250 / 2 + 60 mm mesurés par Jean)
        "decalage_mm": -82.0,           # milieu des ventouses : devant (+) ou derrière (-) le centre (gauche/droite) ;
                                        # à gauche (+) ou à droite (-) du centre (came à l'avant)
        "enfoncement_mm": 5.0,          # le robot s'approche de ça en plus : les ventouses s'écrasent contre la pile
        "pierres": 3,                   # pierres prises d'un coup (la pile entière d'une carrière)
    },
    "plan": [
        ["bord_bas_750", "B1"],
        ["bord_haut_750", "B2"],
        # 16/12/2026 : avec la came 82 mm en arrière du centre, bord_haut_1250 (jaune) et bord_bas_1750
        # (bleu) ne se prennent plus sans heurter la pile du centre voisine : les piles du centre à la place.
        ["centre_bas", "D1"],
        ["centre_haut", "D2"],
    ],
}


def lire_paires(mots):
    """Le plan donné dans la commande (« bord_bas_750 B1 centre_bas D1 ») -> [[carrière, zone], ...] ;
    rien -> None (le plan du fichier). Les noms sont ceux du jaune ; minuscules et majuscules acceptées."""
    if not mots:
        return None
    if len(mots) % 2:
        raise ValueError("le plan se donne par paires « carrière zone », par exemple : bord_bas_750 B1 "
                         f"(reçu : {' '.join(mots)})")
    return [[mots[i].lower(), mots[i + 1].upper()] for i in range(0, len(mots), 2)]


def charger(chemin=CHEMIN_RAMASSAGE, plan=None, face_mm=None, decalage_mm=None):
    """config/ramassage.json par-dessus les valeurs par défaut (clé absente = défaut). `plan`, `face_mm`,
    `decalage_mm` : ceux de la commande, à la place de ceux du fichier."""
    r = copy.deepcopy(RAMASSAGE_DEFAUT)
    if chemin and os.path.exists(chemin):
        with open(chemin, encoding="utf-8") as f:
            lu = json.load(f)
        for cle, val in lu.items():
            if cle.startswith("_"):
                continue
            if isinstance(val, dict) and isinstance(r.get(cle), dict):
                r[cle].update({k: v for k, v in val.items() if not k.startswith("_")})
            else:
                r[cle] = val
    if plan is not None:
        r["plan"] = plan
    if face_mm is not None:
        r["came"]["face_ventouses_mm"] = float(face_mm)
    if decalage_mm is not None:
        r["came"]["decalage_mm"] = float(decalage_mm)
    verifier(r)
    return r


def verifier(r):
    """Lève ValueError, avec un message clair, si le réglage ne peut pas marcher."""
    c = r["came"]
    if c["cote"] not in COTES_CAME:
        raise ValueError(f"config/ramassage.json : came.cote = « {c['cote']} » ; attendu : {', '.join(COTES_CAME)}")
    if not 50.0 <= float(c["face_ventouses_mm"]) <= 400.0:
        raise ValueError("config/ramassage.json : came.face_ventouses_mm doit être entre 50 et 400 mm "
                         f"(lu : {c['face_ventouses_mm']})")
    if not 1 <= int(c["pierres"]) <= T.PIERRES_PAR_CARRIERE:
        raise ValueError(f"config/ramassage.json : came.pierres doit être entre 1 et {T.PIERRES_PAR_CARRIERE}")
    if not r["plan"]:
        raise ValueError("le plan est vide")
    vues = set()
    for i, tour in enumerate(r["plan"], 1):
        if len(tour) != 2:
            raise ValueError(f"plan, tour {i} du plan : attendu [carrière, zone], lu {tour}")
        carriere, zone = tour
        if carriere not in T.CARRIERES:
            raise ValueError(f"plan, tour {i} : carrière inconnue « {carriere} » "
                             f"(au choix : {', '.join(T.CARRIERES)})")
        if zone not in T.MURS_JAUNE:
            raise ValueError(f"plan, tour {i} : « {zone} » n'est pas une zone de mur "
                             f"(au choix : {', '.join(T.MURS_JAUNE)} ; les tours demandent des pierres debout)")
        if carriere in vues:
            raise ValueError(f"plan : la carrière « {carriere} » est deux fois dans le plan")
        vues.add(carriere)


def emplacement(r):
    """Nom de l'emplacement du moteur de partie qui est la vraie came."""
    return COTES_CAME[r["came"]["cote"]][0]


def config_jeu(r, chemin_jeu=None):
    """La config du moteur de partie (jeu/monde.py) pour le vrai robot : son corps, et l'emplacement de
    la came là où elle est vraiment. Les autres emplacements restent (le moteur en a besoin) mais aucune
    action du plan ne s'en sert."""
    cfg = charger_config(chemin_jeu) if chemin_jeu else charger_config()
    c, rob = r["came"], r["robot"]
    nom, cap, deg = COTES_CAME[c["cote"]]
    face, decalage = float(c["face_ventouses_mm"]), float(c["decalage_mm"])
    # Centre de la pile tenue : contre la face des ventouses, moins l'écrasement des ventouses.
    centre = face + T.PIERRE_LARG / 2 - float(c["enfoncement_mm"])
    e = cfg["emplacements"][nom]
    if c["cote"] == "avant":
        e.update({"x": centre, "y": decalage})
        long_, larg = max(float(rob["long_mm"]), 2 * face), float(rob["larg_mm"])
    else:
        e.update({"x": decalage, "y": centre if c["cote"] == "gauche" else -centre})
        long_, larg = float(rob["long_mm"]), max(float(rob["larg_mm"]), 2 * face)
    e.update({"cap": cap, "pierres": int(c["pierres"]), "degagement": list(deg),
              "nom": f"came ({c['cote']})"})
    cfg["robot"] = {"long_mm": long_, "larg_mm": larg}
    return cfg


def actions(r):
    """Le plan en actions du moteur de partie, écrit pour le jaune (le bleu : carrières retournées par
    symétrie, zones de son propre château)."""
    nom = emplacement(r)
    sortie = []
    for i, (carriere, zone) in enumerate(r["plan"], 1):
        sortie.append(Action("prendre", nom, carriere, titre=f"Tour {i} : la came prend la carrière {carriere}"))
        sortie.append(Action("poser", nom, zone, titre=f"Tour {i} : mur {zone}"))
    return sortie


def resume(r, cfg=None):
    """Quelques lignes pour le terminal : ce que le robot va faire, avec quoi."""
    cfg = cfg or config_jeu(r)
    c, rob = r["came"], cfg["robot"]
    e = cfg["emplacements"][emplacement(r)]
    plan = " ; ".join(f"{carriere} -> {zone}" for carriere, zone in r["plan"])
    return [f"Ramassage : came sur le flanc {c['cote']}" if c["cote"] != "avant" else "Ramassage : came à l'avant",
            f"  face des ventouses à {float(c['face_ventouses_mm']):.0f} mm du centre, milieu décalé de "
            f"{float(c['decalage_mm']):.0f} mm, écrasement {float(c['enfoncement_mm']):.0f} mm ; centre de la pile "
            f"tenue en ({e['x']:.0f} ; {e['y']:.0f}) mm (repère robot)",
            f"  corps du robot pour les chemins : {rob['long_mm']:.0f} x {rob['larg_mm']:.0f} mm",
            f"  plan (écrit pour le jaune) : {plan}, puis retour dans la salle du trône"]
