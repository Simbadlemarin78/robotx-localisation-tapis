"""
Un dossier par essai (match ou série de cibles), jamais écrasé, avec ce qu'il
faut pour comparer les essais entre eux : version du code et calibration.

Avant le 07/12/2026, scripts/piloter.py écrivait ses journaux dans
donnees/pilotage/ (ou dans le dossier --sortie) en écrasant l'essai d'avant.
Maintenant chaque lancement écrit dans un dossier neuf :

  donnees/pilotage/2026-12-07_09h12m05_bleu/        (match, côté bleu)
  donnees/pilotage/2026-12-07_09h30m41_cibles/      (clics sur la page)
  donnees/pilotage/2026-12-07_09h40m02_jaune_essai3/ (avec --nom essai3)

Dans ce dossier, piloter écrit dès le départ infos.json (heure, options,
version du code, calibration des caméras et des roues), puis à la fin les
journaux et, en dernier, resume.json : un dossier qui a resume.json est
complet (scripts/rapatrier_pi.py s'en sert pour ne pas copier un match en
cours).

Version du code : VERSION.json, écrit sur le Pi par scripts/installer_sur_pi.py
(commit installé), sinon git (sur le PC). L'empreinte du code (somme de
contrôle des fichiers .py de tapis/, jeu/ et scripts/) dit si le code a changé
depuis l'installation.
"""

import datetime
import hashlib
import json
import os
import re
import socket
import subprocess

RACINE = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
DOSSIER_PILOTAGE = os.path.join(RACINE, "donnees", "pilotage")
FICHIER_VERSION = os.path.join(RACINE, "VERSION.json")
DOSSIERS_CODE = ("tapis", "jeu", "scripts")
# Fichiers qui montrent qu'un dossier contient déjà un essai (à ne pas écraser).
FICHIERS_ESSAI = ("infos.json", "journal_pilotage.csv", "journal_cameras.csv", "resume.json")


def horodatage(instant=None):
    """2026-12-07_09h12m05 : se trie dans l'ordre chronologique."""
    return (instant or datetime.datetime.now()).strftime("%Y-%m-%d_%Hh%Mm%S")


def nettoyer(texte):
    """Morceau de nom de dossier sans espace ni caractère gênant."""
    return re.sub(r"[^0-9A-Za-z_.-]+", "-", str(texte)).strip("-.") or "essai"


def mode_essai(jeu=None, simulation=False):
    """« bleu », « jaune » (match) ou « cibles » (clics sur la page) ; préfixé
    de « sim_ » pour un robot simulé."""
    return ("sim_" if simulation else "") + (jeu or "cibles")


def nom_essai(instant, mode, nom=None):
    return horodatage(instant) + "_" + nettoyer(mode) + ("_" + nettoyer(nom) if nom else "")


def contient_essai(dossier):
    return any(os.path.exists(os.path.join(dossier, f)) for f in FICHIERS_ESSAI)


def dossier_libre(chemin):
    """chemin s'il n'existe pas ou ne contient pas d'essai, sinon chemin_2, _3..."""
    if not contient_essai(chemin):
        return chemin
    k = 2
    while contient_essai(f"{chemin}_{k}"):
        k += 1
    return f"{chemin}_{k}"


def choisir_dossier(sortie=None, mode="cibles", nom=None, instant=None, parent=DOSSIER_PILOTAGE):
    """Dossier où écrire les journaux d'un essai, jamais un dossier qui
    contient déjà un essai. Renvoie (dossier, message ou None).
      - sans sortie : parent/<date_heure>_<mode>[_<nom>] ;
      - sortie donnée et libre : sortie (comme avant) ;
      - sortie donnée qui contient déjà un essai : sortie_<date_heure>."""
    instant = instant or datetime.datetime.now()
    if not sortie:
        return dossier_libre(os.path.join(parent, nom_essai(instant, mode, nom))), None
    sortie = os.path.normpath(sortie)
    if not contient_essai(sortie):
        return sortie, None
    neuf = dossier_libre(sortie + "_" + horodatage(instant))
    return neuf, (f"{sortie} contient déjà un essai : je ne l'écrase pas, "
                  f"les journaux de celui-ci iront dans {neuf}")


def dernier_essai(parent=DOSSIER_PILOTAGE):
    """Le dossier d'essai le plus récent (journal_pilotage.csv le plus récent)
    parmi parent et ses sous-dossiers ; None s'il n'y en a pas."""
    candidats = []
    if os.path.isdir(parent):
        for d in [parent] + [os.path.join(parent, n) for n in os.listdir(parent)]:
            j = os.path.join(d, "journal_pilotage.csv")
            if os.path.isfile(j):
                candidats.append((os.path.getmtime(j), d))
    return max(candidats)[1] if candidats else None


# ------------------------------------------------------------- version du code
def empreinte_code(racine=RACINE):
    """Somme de contrôle des fichiers de code (.py et .html de tapis/, jeu/,
    scripts/), fins de ligne ignorées : la même sur le PC et sur le Pi pour le
    même code. 12 caractères."""
    h = hashlib.sha256()
    for d in DOSSIERS_CODE:
        base = os.path.join(racine, d)
        for dossier, sous, fichiers in os.walk(base):
            sous[:] = sorted(s for s in sous if s != "__pycache__" and not s.startswith("."))
            for f in sorted(fichiers):
                if not f.endswith((".py", ".html")):
                    continue
                chemin = os.path.join(dossier, f)
                rel = os.path.relpath(chemin, racine).replace(os.sep, "/")
                with open(chemin, "rb") as fh:
                    contenu = fh.read().replace(b"\r\n", b"\n")
                h.update(rel.encode() + b"\0" + hashlib.sha256(contenu).digest())
    return h.hexdigest()[:12]


def _git(racine, *args):
    r = subprocess.run(["git", *args], cwd=racine, capture_output=True, text=True, timeout=10)
    if r.returncode != 0:
        raise OSError(r.stderr.strip())
    return r.stdout.strip()


def version_code(racine=RACINE):
    """{"commit", "source", "empreinte_code", "code_modifie"?, ...} :
      - VERSION.json (écrit par installer_sur_pi) : commit installé, date ;
        code_modifie = le code a changé depuis (empreinte différente) ;
      - sinon git (PC) : commit, et code_modifie s'il y a des modifications
        non enregistrées ;
      - sinon commit None."""
    v = {"commit": None, "source": None}
    chemin = os.path.join(racine, "VERSION.json")
    empreinte = empreinte_code(racine)
    if os.path.exists(chemin):
        try:
            with open(chemin, encoding="utf-8") as f:
                v.update(json.load(f))
            v["source"] = "VERSION.json"
            if v.get("empreinte_code") and v["empreinte_code"] != empreinte:
                v["code_modifie"] = True
                v["empreinte_installee"] = v["empreinte_code"]
        except (OSError, ValueError):
            pass
    if v["source"] is None:
        try:
            v["commit"] = _git(racine, "rev-parse", "--short=7", "HEAD")
            v["branche"] = _git(racine, "rev-parse", "--abbrev-ref", "HEAD")
            modifs = [l[3:] for l in _git(racine, "status", "--porcelain", "--untracked-files=no").splitlines()]
            modifs = [m for m in modifs if m.startswith(DOSSIERS_CODE)]
            if modifs:
                v["code_modifie"] = True
                v["fichiers_modifies"] = modifs
            v["source"] = "git"
        except (OSError, subprocess.SubprocessError):
            pass
    v["empreinte_code"] = empreinte
    return v


def nom_version(v):
    """Texte court pour le tableau : « 1a2b3c4 », « 1a2b3c4 modifié »,
    « code e5f6a7b8c9d0 » (pas de commit connu)."""
    if not v:
        return "inconnue"
    if v.get("commit"):
        return v["commit"] + (" modifié" if v.get("code_modifie") else "")
    return "code " + str(v.get("empreinte_code") or "?")


# ---------------------------------------------------------------- calibration
def _lire_json(chemin):
    try:
        with open(chemin, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _relatif(chemin):
    try:
        return os.path.relpath(chemin, RACINE).replace(os.sep, "/")
    except ValueError:                      # autre lecteur (Windows)
        return chemin


def calibration_utilisee(chemin_cameras, chemin_roues=None):
    """Ce qui décrit la calibration en service : montage des caméras (et
    l'essai de calibration dont il vient), corrections des roues, et une
    empreinte des deux fichiers (change dès qu'une valeur change)."""
    h = hashlib.sha256()
    cams = _lire_json(chemin_cameras) if chemin_cameras else None
    roues = _lire_json(chemin_roues) if chemin_roues and os.path.exists(chemin_roues) else None
    for chemin in (chemin_cameras, chemin_roues):
        if chemin and os.path.exists(chemin):
            with open(chemin, "rb") as f:
                h.update(f.read().replace(b"\r\n", b"\n"))
    c = {"fichier_cameras": chemin_cameras and _relatif(chemin_cameras),
         "calibration_cameras": (cams or {}).get("calibration"),
         "cameras": [{k: cam.get(k) for k in ("nom", "index", "hauteur_mm", "inclinaison_deg", "roulis_deg",
                                              "lacet_deg", "x_mm", "y_mm", "retourner")}
                     for cam in (cams or {}).get("cameras", [])],
         "roues": roues,
         "empreinte": h.hexdigest()[:10]}
    return c


def nom_calibration(c):
    """Texte court : l'essai de calibration des caméras (dossier daté), sinon
    l'empreinte des fichiers."""
    if not c:
        return "inconnue"
    cal = c.get("calibration_cameras") or {}
    essai = cal.get("essai") or (c.get("roues") or {}).get("essai")
    if essai:
        return os.path.basename(str(essai).rstrip("/"))
    return "config " + str(c.get("empreinte") or "?")


def infos_essai(dossier, args, instant=None, version=None, calibration=None):
    """Contenu de infos.json, écrit au lancement de piloter."""
    instant = instant or datetime.datetime.now()
    options = {k: getattr(args, k, None) for k in ("vmax", "tolerance", "estimateur", "jeu", "duree_match",
                                                   "depart", "roues", "cameras", "simulation", "nom")}
    return {"dossier": os.path.basename(os.path.normpath(dossier)),
            "debut": instant.isoformat(timespec="seconds"),
            "mode": mode_essai(getattr(args, "jeu", None), getattr(args, "simulation", False)),
            "machine": socket.gethostname(),
            "commande": getattr(args, "ligne_de_commande", None),
            "options": options,
            "version_code": version if version is not None else version_code(),
            "calibration": calibration}


def ecrire_json(chemin, contenu):
    """Écrit d'abord un fichier temporaire, puis le renomme : jamais de
    fichier à moitié écrit."""
    tmp = chemin + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(contenu, f, indent=1, ensure_ascii=False, default=str)
    os.replace(tmp, chemin)
