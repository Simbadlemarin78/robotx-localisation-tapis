"""
Installe sur le Pi les fichiers de code qui ont changé dans git, sans jamais
écraser ce qui n'existe que sur le Pi.

[PC] (depuis le dossier localisation_tapis, PC sur le partage iPhone) :
  python -m scripts.installer_sur_pi --essai     # regarde seulement
  python -m scripts.installer_sur_pi             # sauvegarde, copie, tests

Ce qu'il fait :
  1. liste les fichiers modifiés entre `--base` (le commit supposé installé
     sur le Pi : 454e8a7, état du 01/12) et l'état actuel du dossier ;
  2. compare chaque fichier du Pi à la version de base (fins de ligne
     ignorées) : si le Pi a une version différente (modifiée sur place),
     il S'ARRÊTE sans rien copier ;
  3. sauvegarde les fichiers remplacés dans ~/sauvegardes/<nom>/ sur le Pi ;
  4. copie les fichiers (jamais config/, sauf les fichiers de config
     nouveaux et absents du Pi ; jamais donnees/) ;
  5. lance les tests sur le Pi (python3 -m pytest -q tests).
Il ne lance rien qui fasse bouger le robot.
"""

import argparse
import datetime
import hashlib
import os
import subprocess
import sys

RACINE = os.path.join(os.path.dirname(__file__), "..")
DOSSIER_PI = "~/localisation_tapis"

SCRIPT_EMPREINTES = r'''
import hashlib, os, sys
for f in sys.argv[1:]:
    if os.path.exists(f):
        print(f, hashlib.sha256(open(f, "rb").read().replace(b"\r\n", b"\n")).hexdigest())
    else:
        print(f, "absent")
'''


def empreinte(octets):
    return hashlib.sha256(octets.replace(b"\r\n", b"\n")).hexdigest()


def git(*args):
    return subprocess.run(["git", *args], cwd=RACINE, capture_output=True, check=True).stdout


def ssh(hote, commande, entree=None, verifier=True):
    r = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", hote, commande],
                       input=entree, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if verifier and r.returncode != 0:
        raise SystemExit(f"Échec sur le Pi ({commande[:60]}…) : {r.stderr.strip() or r.stdout.strip()}")
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hote", default="robotx@172.20.10.7")
    ap.add_argument("--base", default="454e8a7", help="commit git supposé installé sur le Pi (vérifié fichier par fichier)")
    ap.add_argument("--essai", action="store_true", help="comparer seulement, ne rien copier")
    ap.add_argument("--nom", default=None, help="nom du dossier de sauvegarde sur le Pi")
    args = ap.parse_args()

    modifies = [f for f in git("diff", "--name-only", args.base, "--").decode().split() if f]
    modifies += [f for f in git("ls-files", "--others", "--exclude-standard").decode().split() if f]
    fichiers = []
    for f in sorted(set(modifies)):
        if f.startswith("donnees/") or not os.path.exists(os.path.join(RACINE, f)):
            continue
        fichiers.append(f)
    if not fichiers:
        print("Rien à installer : le dossier est identique à", args.base)
        return

    print(f"Connexion à {args.hote}…", flush=True)
    r = ssh(args.hote, f"cd {DOSSIER_PI} && python3 - " + " ".join(fichiers), entree=SCRIPT_EMPREINTES)
    sur_pi = dict(l.split(" ", 1) for l in r.stdout.strip().splitlines())

    a_copier, a_sauver, conflits = [], [], []
    print(f"\n{'fichier':45s} sur le Pi")
    for f in fichiers:
        local = empreinte(open(os.path.join(RACINE, f), "rb").read())
        pi = sur_pi.get(f, "absent")
        try:
            base = empreinte(git("show", f"{args.base}:{f}"))
        except subprocess.CalledProcessError:
            base = "absent"
        if f.startswith("config/") and pi != "absent":
            etat = "réglage du Pi : gardé tel quel"
        elif pi == local:
            etat = "déjà à jour"
        elif pi == "absent":
            etat = "nouveau : sera copié"
            a_copier.append(f)
        elif pi == base:
            etat = "sera remplacé (sauvegardé avant)"
            a_copier.append(f)
            a_sauver.append(f)
        else:
            etat = "MODIFIÉ SUR LE PI : rien ne sera copié"
            conflits.append(f)
        print(f"{f:45s} {etat}")
    if conflits:
        raise SystemExit("\nArrêt : ces fichiers ont été modifiés sur le Pi depuis la dernière installation : "
                         + ", ".join(conflits) + ". Rapatrie-les d'abord.")
    if not a_copier:
        print("\nRien à copier.")
        return
    if args.essai:
        print(f"\nEssai seulement : {len(a_copier)} fichier(s) seraient copiés, {len(a_sauver)} sauvegardés.")
        return

    nom = args.nom or "avant_" + datetime.datetime.now().strftime("%Y-%m-%d_%Hh%M")
    if a_sauver:
        ssh(args.hote, f"cd {DOSSIER_PI} && mkdir -p ~/sauvegardes/{nom} && cp --parents {' '.join(a_sauver)} ~/sauvegardes/{nom}/")
        print(f"\nSauvegarde sur le Pi : ~/sauvegardes/{nom}/ ({len(a_sauver)} fichiers)")
    dossiers = sorted({os.path.dirname(f) for f in a_copier if os.path.dirname(f)})
    if dossiers:
        ssh(args.hote, f"cd {DOSSIER_PI} && mkdir -p {' '.join(dossiers)}")
    for f in a_copier:
        r = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", os.path.join(RACINE, f),
                            f"{args.hote}:{DOSSIER_PI}/{f}"], capture_output=True, text=True)
        if r.returncode != 0:
            raise SystemExit(f"Échec de la copie de {f} : {r.stderr.strip()}")
    print(f"Copiés : {len(a_copier)} fichier(s).")
    print("Tests sur le Pi…", flush=True)
    r = ssh(args.hote, f"cd {DOSSIER_PI} && python3 -m pytest -q tests 2>&1 | tail -3", verifier=False)
    print(r.stdout.strip())
    if "failed" in r.stdout or "error" in r.stdout.lower():
        sys.exit(1)


if __name__ == "__main__":
    main()
