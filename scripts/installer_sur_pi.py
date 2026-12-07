"""
Installe sur le Pi les fichiers de code qui ont changé dans git, sans jamais
écraser ce qui n'existe que sur le Pi.

[PC] (depuis le dossier localisation_tapis, PC sur le partage iPhone) :
  python -m scripts.installer_sur_pi --essai     # regarde seulement
  python -m scripts.installer_sur_pi             # sauvegarde, copie, tests

Ce qu'il fait :
  1. liste les fichiers modifiés entre `--base` (le commit installé sur le
     Pi : lu dans ~/localisation_tapis/VERSION.json, que cet installateur
     écrit depuis le 07/12/2026 ; à défaut 99654de, installé le 03/12) et
     l'état actuel du dossier ;
  2. compare chaque fichier du Pi à la version de base (fins de ligne
     ignorées) : si le Pi a une version différente (modifiée sur place),
     il S'ARRÊTE sans rien copier ;
  3. sauvegarde les fichiers remplacés dans ~/sauvegardes/<nom>/ sur le Pi ;
  4. copie les fichiers (jamais config/, sauf les fichiers de config
     nouveaux et absents du Pi ; jamais donnees/) ;
  5. écrit ~/localisation_tapis/VERSION.json (commit installé, date,
     empreinte du code) : scripts/piloter.py le recopie dans le infos.json
     de chaque essai, et la prochaine installation part de ce commit ;
  6. lance les tests sur le Pi (python3 -m pytest -q tests).
Il ne lance rien qui fasse bouger le robot.
"""

import argparse
import datetime
import hashlib
import json
import os
import subprocess
import sys

RACINE = os.path.join(os.path.dirname(__file__), "..")
DOSSIER_PI = "~/localisation_tapis"
# Commit installé sur le Pi le 03/12/2026 (étape 16), avant que VERSION.json existe.
BASE_PAR_DEFAUT = "99654de"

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


def sans_clavier(entree):
    """Arguments de subprocess.run pour ssh et scp : sans rien à envoyer, leur
    entrée est vide (DEVNULL). Sinon, lancés depuis un PowerShell, ils lisent
    le clavier : sous Windows, ssh attend alors une touche avant de rendre la
    main, même quand la commande est finie sur le Pi (installation bloquée
    le 07/12/2026)."""
    return {"input": entree} if entree is not None else {"stdin": subprocess.DEVNULL}


def ssh(hote, commande, entree=None, verifier=True, timeout=120):
    try:
        r = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", hote, commande],
                           capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout,
                           **sans_clavier(entree))
    except subprocess.TimeoutExpired:
        raise SystemExit(f"Le Pi ne répond plus ({commande[:60]}…) au bout de {timeout} s : PC et Pi toujours "
                         "sur le partage iPhone ? Relance l'installation.")
    if verifier and r.returncode != 0:
        raise SystemExit(f"Échec sur le Pi ({commande[:60]}…) : {r.stderr.strip() or r.stdout.strip()}")
    return r


def base_installee(hote):
    """Commit noté dans VERSION.json sur le Pi, sinon BASE_PAR_DEFAUT."""
    r = ssh(hote, f"cat {DOSSIER_PI}/VERSION.json", verifier=False)
    try:
        commit = json.loads(r.stdout)["commit"]
        print(f"Version installée sur le Pi (VERSION.json) : {commit}")
        return commit
    except (ValueError, KeyError, TypeError):
        if r.returncode == 255:
            raise SystemExit(f"Pi injoignable ({hote}) : PC et Pi sur le partage iPhone ?")
        print(f"Pas de VERSION.json sur le Pi : je pars de {BASE_PAR_DEFAUT} (installé le 03/12/2026).")
        return BASE_PAR_DEFAUT


def noter_version(hote, base):
    """Écrit VERSION.json sur le Pi : commit du dossier du PC (et les
    fichiers de code modifiés sans commit), date, empreinte du code du Pi."""
    commit = git("rev-parse", "--short=7", "HEAD").decode().strip()
    modifs = [l[3:] for l in git("status", "--porcelain", "--untracked-files=all").decode().splitlines()
              if l[3:].startswith(("tapis/", "jeu/", "scripts/"))]
    r = ssh(hote, f"cd {DOSSIER_PI} && python3 -c 'from tapis.essais import empreinte_code; print(empreinte_code())'",
            verifier=False)
    v = {"commit": commit, "branche": git("rev-parse", "--abbrev-ref", "HEAD").decode().strip(),
         "installe_le": datetime.datetime.now().isoformat(timespec="seconds"), "base_precedente": base,
         "empreinte_code": r.stdout.strip() if r.returncode == 0 else None}
    if modifs:
        v["modifie_sans_commit"] = modifs
    ssh(hote, f"cat > {DOSSIER_PI}/VERSION.json", entree=json.dumps(v, indent=1, ensure_ascii=False) + "\n")
    print(f"Version notée sur le Pi : {commit}" + (" (avec des modifications sans commit)" if modifs else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hote", default="robotx@172.20.10.7")
    ap.add_argument("--base", default=None,
                    help="commit git installé sur le Pi (défaut : celui de VERSION.json sur le Pi, sinon "
                         f"{BASE_PAR_DEFAUT}) ; vérifié fichier par fichier")
    ap.add_argument("--essai", action="store_true", help="comparer seulement, ne rien copier")
    ap.add_argument("--nom", default=None, help="nom du dossier de sauvegarde sur le Pi")
    args = ap.parse_args()
    if args.base is None:
        print(f"Lecture de la version installée sur le Pi ({args.hote})…", flush=True)
        args.base = base_installee(args.hote)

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
        if not args.essai:
            noter_version(args.hote, args.base)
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
                            f"{args.hote}:{DOSSIER_PI}/{f}"], capture_output=True, text=True,
                           stdin=subprocess.DEVNULL)
        if r.returncode != 0:
            raise SystemExit(f"Échec de la copie de {f} : {r.stderr.strip()}")
    print(f"Copiés : {len(a_copier)} fichier(s).")
    noter_version(args.hote, args.base)
    print("Tests sur le Pi…", flush=True)
    r = ssh(args.hote, f"cd {DOSSIER_PI} && python3 -m pytest -q tests 2>&1 | tail -3", verifier=False,
            timeout=900)
    print(r.stdout.strip())
    if "failed" in r.stdout or "error" in r.stdout.lower():
        sys.exit(1)


if __name__ == "__main__":
    main()
