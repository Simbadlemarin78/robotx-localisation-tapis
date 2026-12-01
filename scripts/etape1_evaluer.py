"""
Étape 1c : évalue le localisateur sur un dossier de vues dont la vraie
pose est dans le nom de fichier.

Pour chaque image : estimation de départ = vraie pose + bruit uniforme
±100 mm / ±10° (graine tirée du nom), puis localisation.

Chiffres relevés (rapport JSON + résumé à l'écran) :
  - taux de réussite (pose acceptée) et rejets par motif ;
  - FAUSSES POSES : acceptées mais fausses de plus de 20 mm ou 2° — le
    chiffre le plus important, car le filtre de Kalman leur fera confiance ;
  - erreurs de position et de cap sur les poses acceptées ;
  - temps par étape, sur UN seul thread (comme la mesure de Ludovic) ;
  - nombre d'inliers ; réussite selon la part de l'image qui voit le tapis.

Usage :
  python -m scripts.etape1_evaluer --vues donnees/vues_etape1
  python -m scripts.etape1_evaluer --seuil 0.0002 --grille 4 --etiquette seuil_0.0002
"""

import argparse
import json
import os

import cv2
import numpy as np

from tapis import parametres as P
from tapis.camera import CAMERAS, Montage
from tapis.carte import charger_carte_grille
from tapis.evaluation import erreurs, pose_depart_bruitee, pose_depuis_nom, stats
from tapis.localisation import Localisateur

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
SEUIL_FAUSSE_POSE_MM = 20.0
SEUIL_FAUSSE_POSE_DEG = 2.0


def evaluer(dossier, seuil=None, grille=None, marge=None, ajustement=None,
            inliers_min=None, verbeux=True):
    if seuil is not None:
        P.AKAZE_SEUIL = seuil
    if inliers_min is not None:
        P.INLIERS_MIN_A_2MM = inliers_min * (grille or P.GRILLE_MM_PAR_PX) ** 2 / 4.0
    s = grille or P.GRILLE_MM_PAR_PX
    with open(os.path.join(dossier, "config.json")) as f:
        config = json.load(f)
    cam = CAMERAS[config["camera"]]()
    montage = Montage(**config["montage"])
    loc = Localisateur(charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"), s),
                       cam, montage, mm_par_px=s, dossier_cache=DONNEES,
                       marge_fenetre_mm=marge,
                       ajustement=ajustement)

    noms = sorted(n for n in os.listdir(dossier) if n.endswith(".png"))
    lignes = []
    for nom in noms:
        vraie = pose_depuis_nom(nom)
        depart = pose_depart_bruitee(nom, vraie)
        image = cv2.imread(os.path.join(dossier, nom), cv2.IMREAD_GRAYSCALE)
        r = loc.localiser(image, depart)
        ligne = {"nom": nom, "vraie": vraie, "depart": depart, "succes": r.succes,
                 "raison": r.raison, "n_inliers": r.n_inliers, "n_appariements": r.n_appariements,
                 "n_points_image": r.n_points_image, "n_points_fenetre": r.n_points_carte_fenetre,
                 "etalement_mm": r.etalement_mm, "echelle": r.echelle,
                 "temps_ms": r.temps_ms, "fraction_sur_tapis": config["fraction_sur_tapis"].get(nom)}
        if r.succes:
            e_pos, e_cap = erreurs(r.pose, vraie)
            ligne.update(pose=r.pose, erreur_mm=e_pos, erreur_deg=e_cap,
                         fausse=bool(e_pos > SEUIL_FAUSSE_POSE_MM or e_cap > SEUIL_FAUSSE_POSE_DEG))
        lignes.append(ligne)

    ok = [l for l in lignes if l["succes"]]
    bonnes = [l for l in ok if not l["fausse"]]
    fausses = [l for l in ok if l["fausse"]]
    rejets = {}
    for l in lignes:
        if not l["succes"]:
            motif = l["raison"].split(" (")[0]
            rejets[motif] = rejets.get(motif, 0) + 1
    par_fraction = {}
    for nom_tranche, lo, hi in (("tapis >= 90 %", 0.9, 1.01), ("tapis 50-90 %", 0.5, 0.9),
                                ("tapis < 50 %", 0.0, 0.5)):
        sel = [l for l in lignes if lo <= (l["fraction_sur_tapis"] or 0) < hi]
        if sel:
            par_fraction[nom_tranche] = {"n": len(sel), "reussite": sum(l["succes"] and not l.get("fausse") for l in sel) / len(sel)}

    resume = {
        "reglages": {"grille_mm_par_px": s, "akaze_seuil": P.AKAZE_SEUIL,
                     "marge_fenetre_mm": loc.marge_fenetre_mm, "ajustement": loc.ajustement,
                     "inliers_min": loc.inliers_min, "camera": config["camera"],
                     "montage": config["montage"], "redressement": loc.redresseur.resume(),
                     "n_points_carte": len(loc.points_carte)},
        "n_images": len(lignes),
        "acceptees": len(ok),
        "bonnes": len(bonnes),
        "fausses": len(fausses),
        "taux_bonnes": len(bonnes) / len(lignes),
        "rejets": rejets,
        "erreur_position_mm": stats([l["erreur_mm"] for l in bonnes]),
        "erreur_cap_deg": stats([l["erreur_deg"] for l in bonnes]),
        "fausses_poses": [{"nom": l["nom"], "erreur_mm": round(l["erreur_mm"], 1),
                           "erreur_deg": round(l["erreur_deg"], 2), "n_inliers": l["n_inliers"],
                           "etalement_mm": round(l["etalement_mm"])} for l in fausses],
        "inliers_poses_acceptees": stats([l["n_inliers"] for l in ok]),
        "inliers_bonnes": stats([l["n_inliers"] for l in bonnes]),
        "temps_ms": {k: stats([l["temps_ms"][k] for l in lignes])
                     for k in lignes[0]["temps_ms"]},
        "points_fenetre": stats([l["n_points_fenetre"] for l in lignes]),
        "part_carte_ecartee_par_fenetre": 1 - float(np.mean([l["n_points_fenetre"] for l in lignes])) / len(loc.points_carte),
        "reussite_selon_part_de_tapis_vue": par_fraction,
    }
    if verbeux:
        afficher(resume)
    return resume, lignes


def afficher(r):
    g = r["reglages"]
    print(f"--- grille {g['grille_mm_par_px']:g} mm/px, seuil AKAZE {g['akaze_seuil']:g}, "
          f"marge fenêtre {g['marge_fenetre_mm']:g} mm, ajustement {g['ajustement']}, "
          f"inliers min {g['inliers_min']}, {g['n_points_carte']} points dans la carte")
    print(f"Bonnes poses : {r['bonnes']}/{r['n_images']} ({r['taux_bonnes']:.1%}) ; "
          f"FAUSSES poses acceptées : {r['fausses']} ; rejets : {r['rejets']}")
    if r["erreur_position_mm"]:
        e, c = r["erreur_position_mm"], r["erreur_cap_deg"]
        print(f"Erreur position : moyenne {e['moyenne']:.2f} mm, p95 {e['p95']:.2f}, max {e['max']:.2f}")
        print(f"Erreur cap      : moyenne {c['moyenne']:.3f}°, p95 {c['p95']:.3f}, max {c['max']:.3f}")
    t = r["temps_ms"]
    print("Temps (1 thread, moyenne ms) : " +
          ", ".join(f"{k} {v['moyenne']:.1f}" for k, v in t.items()) + f" ; total p95 {t['total']['p95']:.1f}")
    if r["inliers_bonnes"]:
        i = r["inliers_bonnes"]
        print(f"Inliers (bonnes poses) : moyenne {i['moyenne']:.0f}, min {i['min']:.0f}, médiane {i['mediane']:.0f}")
    print(f"Fenêtre : écarte {r['part_carte_ecartee_par_fenetre']:.0%} des points de la carte")
    print("Réussite selon la part de l'image qui voit le tapis : " +
          ", ".join(f"{k} : {v['reussite']:.0%} (n={v['n']})" for k, v in r["reussite_selon_part_de_tapis_vue"].items()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vues", default=os.path.join(DONNEES, "vues_etape1"))
    ap.add_argument("--seuil", type=float, help="seuil AKAZE (défaut : parametres.py)")
    ap.add_argument("--grille", type=float, help="mm/px de la grille de travail")
    ap.add_argument("--marge", type=float, help="marge de la fenêtre (mm)")
    ap.add_argument("--ajustement", choices=["similitude", "rigide"])
    ap.add_argument("--inliers-min", type=int, help="seuil d'inliers sur la grille de travail")
    ap.add_argument("--etiquette", default="defaut")
    args = ap.parse_args()
    cv2.setNumThreads(1)
    resume, lignes = evaluer(args.vues, args.seuil, args.grille, args.marge, args.ajustement,
                             args.inliers_min)
    dossier = os.path.join(DONNEES, "resultats")
    os.makedirs(dossier, exist_ok=True)
    with open(os.path.join(dossier, f"etape1_{args.etiquette}.json"), "w") as f:
        json.dump({"resume": resume, "images": lignes}, f, indent=1)


if __name__ == "__main__":
    main()
