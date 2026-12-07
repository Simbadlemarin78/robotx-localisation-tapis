"""
Analyse d'un essai de pilotage (donnees/pilotage/ : journal_pilotage.csv,
journal_cameras.csv) : pour chaque cible, le robot l'a-t-il dépassée, et
a-t-il reculé ensuite ? Marche en simulation (on y connaît la vraie pose) et
sur le vrai robot (on n'a que la pose estimée et les consignes).

  python -m scripts.analyser_pilotage                  # le dernier essai de donnees/pilotage/
  python -m scripts.analyser_pilotage --dossier donnees/pilotage/2026-12-07_09h12m05_bleu

(Tous les essais d'un coup, une ligne par essai : scripts/tableau_essais.py.)

Par cible (le long de la ligne départ -> cible) :
  - dépassement : de combien le robot est allé au-delà de la cible (mm) ;
  - recul : distance parcourue en marche arrière ensuite (mm) ;
  - inversions : nombre de fois où la consigne de vitesse a changé de sens
    le long de la ligne (0 = arrivée propre) ;
  - erreur à l'arrivée (vraie en simulation, estimée sinon) et durée.
"""

import argparse
import csv
import json
import math
import os

import numpy as np


def lire(chemin):
    with open(chemin, newline="", encoding="utf-8", errors="ignore") as f:
        lignes = list(csv.reader(f))
    return lignes[0], lignes[1:]


def nombre(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def analyser(dossier):
    entete, lignes = lire(os.path.join(dossier, "journal_pilotage.csv"))
    col = {n: i for i, n in enumerate(entete)}
    A = np.array([[nombre(l[col[n]]) for n in ("t", "x_est", "y_est", "cap_est", "x_cible", "y_cible", "vx", "vy",
                                                 "w")] for l in lignes])
    vrai = "x_vrai" in col
    V = np.array([[nombre(l[col[n]]) for n in ("x_vrai", "y_vrai")] for l in lignes]) if vrai else None
    t, est, cible, cmd = A[:, 0], A[:, 1:3], A[:, 4:6], A[:, 6:9]
    cap = np.radians(A[:, 3])
    # Segments : lignes consécutives avec la même cible.
    segments, debut = [], None
    for k in range(len(A) + 1):
        c = cible[k] if k < len(A) else (math.nan, math.nan)
        if debut is not None and (k == len(A) or np.isnan(c[0]) or np.any(np.abs(c - cible[debut]) > 1e-6)):
            segments.append((debut, k))
            debut = None
        if debut is None and k < len(A) and not np.isnan(c[0]):
            debut = k
    resultats = []
    for a, b in segments:
        fin = b                                       # + l'arrêt qui suit l'arrivée, tant qu'il n'y a pas de cible
        while fin < len(A) and np.isnan(cible[fin, 0]):
            fin += 1
        fin = min(fin, len(A) - 1)
        pos = V if vrai else est
        # Position de départ : première ligne du trajet où la pose est connue
        # (un clic peut arriver avant la première pose, ou pendant que le robot est perdu).
        connues = [k for k in range(a, b) if not np.isnan(pos[k, 0])]
        if not connues:
            continue
        a = connues[0]
        p0, c = pos[a], cible[a]
        L = float(np.hypot(*(c - p0)))
        if L < 20:
            continue
        u = (c - p0) / L
        s = (pos[a:fin + 1] - p0) @ u
        depasse = max(0.0, float(np.nanmax(s) - L))
        k_max = int(np.nanargmax(s))
        recul = float(s[k_max] - np.nanmin(s[k_max:])) if depasse > 0.5 else 0.0
        # Consigne le long de la ligne (repère table), et ses changements de sens.
        vt = np.stack([np.cos(cap) * cmd[:, 0] - np.sin(cap) * cmd[:, 1],
                       np.sin(cap) * cmd[:, 0] + np.cos(cap) * cmd[:, 1]], 1)[a:b] @ u
        signe = np.sign(vt[np.abs(vt) > 3.0])
        inversions = int(np.sum(signe[1:] != signe[:-1]))
        arrive = b - 1
        err_vraie = float(np.hypot(*(V[fin] - c))) if vrai else None
        err_est = float(np.hypot(*(est[arrive] - c))) if not np.isnan(est[arrive, 0]) else float("nan")
        ecart_est = (np.hypot(*(est[a:b] - V[a:b]).T) if vrai else None)
        resultats.append({"cible": [round(float(c[0])), round(float(c[1]))], "longueur_mm": round(L),
                          "duree_s": round(float(t[b - 1] - t[a]), 2), "depassement_mm": round(depasse, 1),
                          "recul_mm": round(recul, 1), "inversions": inversions,
                          "erreur_finale_vraie_mm": None if err_vraie is None else round(err_vraie, 1),
                          "erreur_finale_estimee_mm": None if math.isnan(err_est) else round(err_est, 1),
                          "ecart_estimation_median_mm": None if ecart_est is None else round(float(np.median(ecart_est)), 1),
                          "ecart_estimation_max_mm": None if ecart_est is None else round(float(ecart_est.max()), 1)})
    resume = {"cibles": len(resultats)}
    if resultats:
        d = np.array([r["depassement_mm"] for r in resultats])
        resume.update(depassement_max_mm=float(d.max()), depassement_moyen_mm=round(float(d.mean()), 1),
                      cibles_depassees_de_plus_de_5mm=int((d > 5).sum()),
                      recul_max_mm=max(r["recul_mm"] for r in resultats),
                      inversions_total=sum(r["inversions"] for r in resultats),
                      duree_totale_s=round(sum(r["duree_s"] for r in resultats), 1))
        if vrai:
            resume["erreur_finale_vraie_max_mm"] = max(r["erreur_finale_vraie_mm"] for r in resultats)
            e = np.hypot(*(est - V).T)
            bouge = np.hypot(cmd[:, 0], cmd[:, 1]) > 20
            resume["ecart_estimation_en_roulant_mm"] = {
                "median": round(float(np.nanmedian(e[bouge])), 1), "p95": round(float(np.nanpercentile(e[bouge], 95)), 1),
                "max": round(float(np.nanmax(e[bouge])), 1)}
    return resultats, resume


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dossier", default=None,
                    help="dossier d'un essai (défaut : le plus récent de donnees/pilotage/)")
    args = ap.parse_args()
    if args.dossier is None:
        from tapis.essais import DOSSIER_PILOTAGE, dernier_essai
        args.dossier = dernier_essai(DOSSIER_PILOTAGE)
        if args.dossier is None:
            raise SystemExit(f"Aucun essai dans {DOSSIER_PILOTAGE}.")
        print("Essai :", args.dossier)
    resultats, resume = analyser(args.dossier)
    print(f"{'cible':>14} {'long.':>6} {'durée':>6} {'dépasse':>8} {'recul':>6} {'inv.':>4} {'err. vraie':>10} {'err. est.':>9}")
    for r in resultats:
        ev = "–" if r["erreur_finale_vraie_mm"] is None else f"{r['erreur_finale_vraie_mm']:.1f}"
        print(f"{str(r['cible']):>14} {r['longueur_mm']:6d} {r['duree_s']:6.2f} {r['depassement_mm']:8.1f} "
              f"{r['recul_mm']:6.1f} {r['inversions']:4d} {ev:>10} "
              + ("–" if r['erreur_finale_estimee_mm'] is None else f"{r['erreur_finale_estimee_mm']:9.1f}"))
    print(json.dumps(resume, ensure_ascii=False))
    with open(os.path.join(args.dossier, "analyse_arrivees.json"), "w", encoding="utf-8") as f:
        json.dump({"resume": resume, "cibles": resultats}, f, indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
