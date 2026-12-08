"""
Copie sur le PC les journaux des essais faits sur le Pi, dès que le Pi est
joignable, puis met à jour le tableau des essais (scripts/tableau_essais.py).

[PC] depuis le dossier localisation_tapis (PC sur le partage iPhone) :
  python -m scripts.rapatrier_pi                 # une fois
  python -m scripts.rapatrier_pi --surveiller    # en continu, toutes les 20 s (Ctrl+C pour arrêter)
ou double-clic sur rapatrier_journaux.bat (même chose que --surveiller).

Ce qu'il fait à chaque passage :
  1. demande au Pi (ssh) la liste des essais de ~/localisation_tapis/donnees/
     pilotage/ (chaque dossier qui contient un journal ou un infos.json) et
     si scripts.piloter tourne ;
  2. copie (scp) chaque essai pas encore copié dans CodePi/retours_pi/<nom>/ :
     le nom du dossier daté sur le Pi (2026-12-07_09h12m05_bleu), ou, pour un
     dossier d'avant le 07/12 (donnees/pilotage/match1, ou les journaux posés
     directement dans donnees/pilotage/), la date du journal suivie de
     _pi_<nom> ;
  3. ne copie pas un essai en cours (pas encore de resume.json et piloter
     tourne) : il le prendra au passage suivant ;
  4. un essai déjà présent sur le PC (même journal, même s'il a été copié à
     la main sous un autre nom) n'est pas copié deux fois ;
  5. copie aussi les rapports des calibrations (fichiers .json et .txt de
     donnees/calibration/<essai>/, pas les images) dans retours_pi/calibrations/ ;
  6. s'il a copié un essai, refait le tableau et la page des progrès
     (retours_pi/progres_robot.html, à laisser ouverte dans le navigateur :
     elle se recharge seule) et affiche une ligne par nouvel essai, puis la
     comparaison de la dernière version à la précédente.
Avec --surveiller, le tableau et la page sont aussi refaits au démarrage.
Il ne supprime rien, ni sur le Pi ni sur le PC, et ne fait jamais bouger le robot.
Ce qui a déjà été copié est noté dans retours_pi/.rapatries.json.
"""

import argparse
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time

from scripts.installer_sur_pi import sans_clavier

RACINE = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
RETOURS_PI = os.path.normpath(os.path.join(RACINE, "..", "..", "retours_pi"))
HOTE = "robotx@172.20.10.7"
DOSSIER_PI = "localisation_tapis"          # dans le dossier personnel du Pi
NOM_INDEX = ".rapatries.json"
PERIODE_S = 20.0
ECART_HORLOGE_MAX_S = 120.0
NOM_SUR = re.compile(r"^[0-9A-Za-z_.\-/]+$")
EXTENSIONS_CALIBRATION = (".json", ".txt")
TAILLE_MAX_CALIBRATION = 2 * 1024 * 1024

# Exécuté sur le Pi (python3 -), argument : dossier du code, relatif au dossier personnel.
SCRIPT_LISTE = r'''
import json, os, subprocess, sys, time
base = os.path.join(os.path.expanduser("~"), sys.argv[1])
pilotage = os.path.join(base, "donnees", "pilotage")
calibration = os.path.join(base, "donnees", "calibration")
sortie = {"maintenant": time.time(), "essais": [], "calibrations": [], "piloter_en_cours": False}

def fichiers_de(d, garder=lambda n, t: True):
    f = {}
    for n in sorted(os.listdir(d)):
        p = os.path.join(d, n)
        if os.path.isfile(p) and not n.endswith(".tmp"):
            st = os.stat(p)
            if garder(n, st.st_size):
                f[n] = [st.st_size, int(st.st_mtime)]
    return f

if os.path.isdir(pilotage):
    for d, sous, noms in os.walk(pilotage):
        sous.sort()
        if "journal_pilotage.csv" in noms or "infos.json" in noms:
            e = {"rel": os.path.relpath(d, pilotage).replace(os.sep, "/"), "fichiers": fichiers_de(d)}
            if "infos.json" in noms:
                try:
                    i = json.load(open(os.path.join(d, "infos.json"), encoding="utf-8"))
                    e["infos"] = {k: i.get(k) for k in ("dossier", "debut", "fin", "mode")}
                except Exception:
                    pass
            sortie["essais"].append(e)
if os.path.isdir(calibration):
    for n in sorted(os.listdir(calibration)):
        d = os.path.join(calibration, n)
        if os.path.isdir(d):
            f = fichiers_de(d, lambda nom, taille: nom.endswith(%(ext)r) and taille <= %(taille)d)
            if f:
                sortie["calibrations"].append({"nom": n, "fichiers": f})
try:
    r = subprocess.run(["pgrep", "-f", "scripts[.]piloter"], capture_output=True)
    sortie["piloter_en_cours"] = r.returncode == 0
except OSError:
    pass
print(json.dumps(sortie))
''' % {"ext": EXTENSIONS_CALIBRATION, "taille": TAILLE_MAX_CALIBRATION}


def horodatage_local():
    return datetime.datetime.now().strftime("%H:%M:%S")


def dire(texte):
    print(f"[{horodatage_local()}] {texte}", flush=True)


class PiSSH:
    """Le Pi, joint par ssh et scp (clé du PC installée : aucun mot de passe)."""

    def __init__(self, hote=HOTE, dossier=DOSSIER_PI):
        self.hote, self.dossier = hote, dossier

    def _ssh(self, commande, entree=None, timeout=30):
        return subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", self.hote, commande],
                              capture_output=True, text=True, encoding="utf-8", errors="replace",
                              timeout=timeout, **sans_clavier(entree))

    def lister(self):
        """Contenu du Pi (dict de SCRIPT_LISTE), None si injoignable."""
        try:
            r = self._ssh(f"python3 - {self.dossier}", entree=SCRIPT_LISTE)
        except (subprocess.TimeoutExpired, OSError):
            return None
        if r.returncode != 0:
            return None
        try:
            return json.loads(r.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError):
            return None

    def copier(self, rel_distant, noms, destination):
        """Copie les fichiers `noms` du dossier rel_distant (relatif au
        dossier du code sur le Pi) dans destination ; vrai si tout est copié."""
        sources = [f"{self.hote}:{self.dossier}/{rel_distant}/{n}".replace("/./", "/") for n in noms]
        try:
            r = subprocess.run(["scp", "-q", "-p", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", *sources,
                                destination + os.sep], capture_output=True, text=True, timeout=300,
                               stdin=subprocess.DEVNULL)
        except (subprocess.TimeoutExpired, OSError) as e:
            dire(f"copie impossible ({e})")
            return False
        if r.returncode != 0:
            dire(f"copie impossible : {r.stderr.strip()}")
            return False
        return all(os.path.exists(os.path.join(destination, n)) for n in noms)


def lire_index(destination):
    try:
        with open(os.path.join(destination, NOM_INDEX), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def ecrire_index(destination, index):
    chemin = os.path.join(destination, NOM_INDEX)
    with open(chemin + ".tmp", "w", encoding="utf-8") as f:
        json.dump(index, f, indent=1, ensure_ascii=False, sort_keys=True)
    os.replace(chemin + ".tmp", chemin)


def empreinte(chemin):
    h = hashlib.sha1()
    with open(chemin, "rb") as f:
        for bloc in iter(lambda: f.read(1 << 20), b""):
            h.update(bloc)
    return h.hexdigest()


def journaux_locaux(destination):
    """{empreinte de journal_pilotage.csv : dossier relatif} pour tout ce qui est déjà sur le PC."""
    vus = {}
    for d, sous, noms in os.walk(destination):
        sous[:] = sorted(s for s in sous if not s.startswith("."))
        if "journal_pilotage.csv" in noms:
            vus.setdefault(empreinte(os.path.join(d, "journal_pilotage.csv")), os.path.relpath(d, destination))
    return vus


def cle_essai(e):
    f = e["fichiers"]
    if "journal_pilotage.csv" in f:
        taille, date = f["journal_pilotage.csv"]
        return f"{e['rel']}|{taille}|{date}"
    if "infos.json" in f:
        return f"{e['rel']}|infos|{f['infos.json'][1]}"
    return None


def nom_local(e):
    """Nom du dossier sur le PC : celui du Pi s'il est daté (infos.json), ou
    précédé de la date de début ; sinon la date du journal + _pi_ + le chemin
    sur le Pi (dossiers d'avant le 07/12/2026)."""
    infos = e.get("infos") or {}
    nom = infos.get("dossier")
    if nom and NOM_SUR.match(nom) and "/" not in nom:
        if re.match(r"^\d{4}-\d{2}-\d{2}_", nom):
            return nom
        try:
            return datetime.datetime.fromisoformat(infos["debut"]).strftime("%Y-%m-%d_%Hh%Mm%S") + "_" + nom
        except (KeyError, TypeError, ValueError):
            pass
    f = e["fichiers"]
    date = (f.get("journal_pilotage.csv") or f.get("infos.json") or [0, time.time()])[1]
    rel = "pilotage" if e["rel"] in (".", "") else e["rel"].replace("/", "_")
    return datetime.datetime.fromtimestamp(date).strftime("%Y-%m-%d_%Hh%Mm%S") + "_pi_" + re.sub(r"[^0-9A-Za-z_.-]", "-", rel)


def rapatrier_essais(pi, liste, destination, index):
    """Copie les essais nouveaux ; renvoie la liste des dossiers créés."""
    nouveaux, locaux = [], None
    for e in liste["essais"]:
        cle = cle_essai(e)
        if cle is None or cle in index:
            continue
        f = e["fichiers"]
        # Complet : resume.json, écrit en dernier, pas plus vieux que le journal (un dossier réutilisé
        # par l'ancien code garde le resume.json de l'essai d'avant pendant que le nouveau s'écrit).
        complet = "resume.json" in f and f["resume.json"][1] >= f.get("journal_pilotage.csv", [0, 0])[1]
        if not complet and liste.get("piloter_en_cours"):
            continue                                    # match en cours : au prochain passage
        if not NOM_SUR.match(e["rel"]):
            dire(f"{e['rel']} : nom de dossier avec des caractères spéciaux, à copier à la main")
            index[cle] = "ignoré (nom)"
            continue
        nom = nom_local(e)
        tmp = os.path.join(destination, ".copie_" + nom)
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(tmp)
        if not pi.copier("donnees/pilotage/" + e["rel"], sorted(f), tmp):
            shutil.rmtree(tmp, ignore_errors=True)
            continue                                     # réessayé au prochain passage
        jp = os.path.join(tmp, "journal_pilotage.csv")
        if os.path.exists(jp):
            if locaux is None:
                locaux = journaux_locaux(destination)
            e_sha = empreinte(jp)
            if e_sha in locaux:
                shutil.rmtree(tmp, ignore_errors=True)
                index[cle] = "déjà sur le PC : " + locaux[e_sha]
                ecrire_index(destination, index)
                continue
        if not complet:
            with open(os.path.join(tmp, "INCOMPLET.txt"), "w", encoding="utf-8") as fh:
                fh.write("Pas de resume.json sur le Pi : programme arrêté brutalement (Pi éteint sans Ctrl+C, "
                         "coupure, kill -9) ? Depuis le 08/12/2026, piloter écrit ses journaux toutes les 5 s : "
                         "seules les dernières secondes manquent. Avant, les journaux sont absents.\n")
        final = os.path.join(destination, nom)
        k = 2
        while os.path.exists(final):
            final = os.path.join(destination, f"{nom}_{k}")
            k += 1
        os.replace(tmp, final)
        index[cle] = os.path.basename(final)
        ecrire_index(destination, index)
        if os.path.exists(os.path.join(final, "journal_pilotage.csv")) and locaux is not None:
            locaux[empreinte(os.path.join(final, "journal_pilotage.csv"))] = os.path.basename(final)
        nouveaux.append(os.path.basename(final))
        dire(f"copié : {e['rel']} -> retours_pi/{os.path.basename(final)}"
             + ("" if complet else " (incomplet)"))
    return nouveaux


def rapatrier_calibrations(pi, liste, destination, index):
    n = 0
    for c in liste.get("calibrations", []):
        if not NOM_SUR.match(c["nom"]):
            continue
        manquants = [nom for nom, (taille, date) in c["fichiers"].items()
                     if index.get(f"calibration|{c['nom']}|{nom}") != f"{taille}|{date}"]
        if not manquants:
            continue
        dossier = os.path.join(destination, "calibrations", c["nom"])
        os.makedirs(dossier, exist_ok=True)
        if pi.copier(f"donnees/calibration/{c['nom']}", manquants, dossier):
            for nom in manquants:
                taille, date = c["fichiers"][nom]
                index[f"calibration|{c['nom']}|{nom}"] = f"{taille}|{date}"
            ecrire_index(destination, index)
            n += 1
            dire(f"rapport de calibration copié : retours_pi/calibrations/{c['nom']}")
    return n


def mettre_a_jour_tableau(destination, nouveaux):
    try:
        from scripts.tableau_essais import INDICATEURS_VERSION, ecrire, resume_texte, texte_comparaison
    except ImportError as e:
        dire(f"tableau pas mis à jour ({e})")
        return
    try:
        lignes, groupes, _, chemins = ecrire(destination)
    except Exception as e:                       # le rapatriement ne doit pas s'arrêter pour ça
        dire(f"tableau pas mis à jour : {e!r}")
        return
    for l in lignes:
        if l["dossier"].split("/")[0] in nouveaux:
            print("   " + resume_texte(l), flush=True)
    familles = {("matchs" if str(l.get("type", "")).startswith("match") else "cibles")
                for l in lignes if l["dossier"].split("/")[0] in nouveaux}
    for famille in sorted(familles):
        gs = [g for g in groupes if g["famille"] == famille]
        if gs:
            print(texte_comparaison(gs[-1]), flush=True)
    for c in chemins[1:]:
        dire(("page des progrès à jour : " if c.endswith(".html") else "tableau à jour : ") + c)


def passage(pi, destination, etat):
    """Un passage ; etat garde ce qui a déjà été dit (pour ne pas répéter)."""
    liste = pi.lister()
    if liste is None:
        if etat.get("joignable") is not False:
            dire(f"Pi injoignable ({pi.hote}) : PC et Pi sur le partage iPhone ? J'attends.")
        etat["joignable"] = False
        return []
    if etat.get("joignable") is not True:
        ecart = liste["maintenant"] - time.time()
        dire(f"Pi joignable : {len(liste['essais'])} essai(s) dans donnees/pilotage"
             + (" ; piloter tourne" if liste.get("piloter_en_cours") else ""))
        if abs(ecart) > ECART_HORLOGE_MAX_S:
            dire(f"ATTENTION : l'horloge du Pi a {ecart:+.0f} s d'écart avec le PC : les noms de dossier "
                 "seront datés de travers (sur le Pi : sudo date -s \"AAAA-MM-JJ HH:MM:SS\").")
    etat["joignable"] = True
    if liste.get("piloter_en_cours") != etat.get("piloter"):
        if etat.get("piloter") is not None:
            dire("piloter tourne sur le Pi (essai en cours)" if liste.get("piloter_en_cours")
                 else "piloter s'est arrêté sur le Pi")
        etat["piloter"] = liste.get("piloter_en_cours")
    os.makedirs(destination, exist_ok=True)
    index = lire_index(destination)
    nouveaux = rapatrier_essais(pi, liste, destination, index)
    rapatrier_calibrations(pi, liste, destination, index)
    if nouveaux:
        mettre_a_jour_tableau(destination, nouveaux)
    return nouveaux


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--hote", default=HOTE, help=f"utilisateur@adresse du Pi (défaut {HOTE})")
    ap.add_argument("--destination", default=RETOURS_PI, help="dossier du PC (défaut CodePi/retours_pi)")
    ap.add_argument("--surveiller", action="store_true", help="recommencer toutes les --periode secondes")
    ap.add_argument("--periode", type=float, default=PERIODE_S)
    args = ap.parse_args()
    pi = PiSSH(args.hote)
    etat = {}
    dire(f"Journaux copiés dans {args.destination}")
    if not args.surveiller:
        nouveaux = passage(pi, args.destination, etat)
        if etat.get("joignable"):
            dire(f"{len(nouveaux)} nouvel(s) essai(s) copié(s).")
        sys.exit(0 if etat.get("joignable") else 1)
    dire(f"Surveillance du Pi toutes les {args.periode:.0f} s (Ctrl+C pour arrêter).")
    mettre_a_jour_tableau(args.destination, set())   # la page des progrès est à jour dès le départ
    try:
        while True:
            try:
                passage(pi, args.destination, etat)
            except Exception as e:               # ne jamais s'arrêter en plein match pour une erreur passagère
                dire(f"erreur pendant le passage : {e!r} (je réessaie)")
            time.sleep(args.periode)
    except KeyboardInterrupt:
        dire("Arrêt de la surveillance.")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    main()
