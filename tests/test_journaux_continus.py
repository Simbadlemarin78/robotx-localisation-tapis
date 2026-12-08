"""Journaux écrits au fil de l'essai, et un dossier par match.

Le 08/12/2026 à 16h17, le Pi a été éteint sans Ctrl+C : piloter n'écrivait ses
journaux qu'en s'arrêtant, tout le match a été perdu (seul infos.json restait).
Maintenant ils sont complétés toutes les SAUVEGARDE_S secondes, et chaque
nouveau match de la même session va dans son propre dossier.

Lancer : python -m pytest -q tests/test_journaux_continus.py
"""

import csv
import json
import os
from types import SimpleNamespace

from scripts import piloter, tableau_essais


def faux_pilote(tmp_path, partie=None):
    """Juste ce que Journaux, resumer et avant_match lisent du pilote."""
    p = piloter.Pilote.__new__(piloter.Pilote)
    p.args = SimpleNamespace(simulation=False, jeu="jaune", nom=None)
    p.voies = [SimpleNamespace(nom="avant"), SimpleNamespace(nom="arriere")]
    p.journal, p.journal_cameras, p.arrivees = [], [], []
    p.partie, p.recalages, p.corrections_roues = partie, 0, None
    p.estimateur = SimpleNamespace(pose=(1000.0, 1000.0, 0.0))
    p.journaux, p.match_dans_dossier = None, False
    return p


def ligne_pilotage(t):
    return [t, 1000.0, 1000.0, 0.0, 1200.0, 1000.0, 100.0, 0.0, 0.0, "en route"]


def ligne_cameras(pilote, t):
    l = [t]
    for _ in pilote.voies:
        l += [1, 120]
    l += [1, 1000.0, 1000.0, 0.0, 5.0, 0.2, 2, 30.0, 3.0, 1.0, 0.01, "", 4.0, 1.0, 1.0, 1.0]
    for _ in pilote.voies:
        l += [0.0, 0.0]
    return l


def lire(chemin):
    with open(chemin, newline="", encoding="utf-8") as f:
        return list(csv.reader(f))


def test_journaux_ecrits_au_fil_de_l_essai(tmp_path):
    pilote = faux_pilote(tmp_path)
    dossier = str(tmp_path / "essai")
    j = piloter.Journaux(pilote, dossier, {"dossier": "essai"}, piloter.datetime.datetime.now())
    pilote.journaux = j
    # Dès le lancement : infos.json et les en-têtes, comme avant.
    assert json.load(open(os.path.join(dossier, "infos.json"), encoding="utf-8"))["dossier"] == "essai"
    entete_p, entete_c = piloter.entetes(pilote)
    assert lire(os.path.join(dossier, "journal_pilotage.csv")) == [entete_p]
    assert len(entete_c) == len(ligne_cameras(pilote, 0.0))

    for k in range(3):
        pilote.journal.append(ligne_pilotage(0.02 * k))
        pilote.journal_cameras.append(ligne_cameras(pilote, 0.05 * k))
    pilote.arrivees.append({"cible": [1200.0, 1000.0, None]})
    j.sauver()
    # En plein match (Pi qu'on éteindrait maintenant) : les lignes sont déjà sur le disque.
    assert len(lire(os.path.join(dossier, "journal_pilotage.csv"))) == 1 + 3
    assert len(lire(os.path.join(dossier, "journal_cameras.csv"))) == 1 + 3
    assert len(json.load(open(os.path.join(dossier, "arrivees.json"), encoding="utf-8"))) == 1
    assert not os.path.exists(os.path.join(dossier, "resume.json"))      # pas fini : rapatrier attend

    for k in range(3, 5):
        pilote.journal.append(ligne_pilotage(0.02 * k))
    j.sauver()
    j.sauver()                                                          # rien de nouveau : rien d'ajouté
    lignes = lire(os.path.join(dossier, "journal_pilotage.csv"))
    assert [float(l[0]) for l in lignes[1:]] == [0.0, 0.02, 0.04, 0.06, 0.08]   # pas de doublon

    pilote.journal_cameras.append(ligne_cameras(pilote, 0.15))
    resume = j.finir()
    assert resume["tours_de_localisation"] == 4
    assert len(lire(os.path.join(dossier, "journal_cameras.csv"))) == 1 + 4
    infos = json.load(open(os.path.join(dossier, "infos.json"), encoding="utf-8"))
    assert "fin" in infos and "duree_s" in infos
    # resume.json en dernier : jamais plus vieux que le journal (rapatrier_pi le juge complet).
    assert os.path.getmtime(os.path.join(dossier, "resume.json")) >= \
        os.path.getmtime(os.path.join(dossier, "journal_pilotage.csv"))
    pilote.journal.append(ligne_pilotage(1.0))
    j.sauver()                                                          # fini : on n'y touche plus
    assert len(lire(os.path.join(dossier, "journal_pilotage.csv"))) == 1 + 5
    assert j.finir() is None


def test_ligne_coupee_par_une_coupure(tmp_path):
    """Pi éteint pendant l'écriture : la dernière ligne peut être coupée net ; le tableau l'ignore."""
    chemin = tmp_path / "journal_pilotage.csv"
    chemin.write_text("t,x_est,y_est\n0.0,1,2\n0.02,1,2\n0.04,1", encoding="utf-8")
    entete, lignes = tableau_essais.lire_csv(str(chemin))
    assert entete == ["t", "x_est", "y_est"] and len(lignes) == 2


class FaussePartie:
    statut = "partie finie"

    def __init__(self):
        self.numero = 1

    def bilan(self):
        return {"match": self.numero}


def test_un_dossier_par_match(tmp_path):
    partie = FaussePartie()
    pilote = faux_pilote(tmp_path, partie)
    premier = str(tmp_path / "2026-12-08_14h26m00_jaune")
    pilote.journaux = piloter.Journaux(pilote, premier, {"dossier": "x", "debut": "avant"},
                                       piloter.datetime.datetime.now())
    # Premier match : rien à terminer, on reste dans le dossier du lancement.
    pilote.avant_match()
    assert pilote.journaux.dossier == premier
    pilote.match_dans_dossier = True
    pilote.journal.append(ligne_pilotage(0.0))
    pilote.journal_cameras.append(ligne_cameras(pilote, 0.0))
    ancienne_liste = pilote.journal

    # Pas localisé : le match ne démarrera pas, le dossier ne change pas.
    pilote.estimateur.pose = None
    pilote.avant_match()
    assert pilote.journaux.dossier == premier
    pilote.estimateur.pose = (1000.0, 1000.0, 0.0)

    # Deuxième match : le premier est fini (resume.json), la suite va dans un dossier neuf.
    pilote.avant_match()
    second = pilote.journaux.dossier
    assert second != premier and os.path.dirname(second) == str(tmp_path)
    assert os.path.exists(os.path.join(premier, "resume.json"))
    assert json.load(open(os.path.join(premier, "partie.json"), encoding="utf-8")) == {"match": 1}
    assert len(lire(os.path.join(premier, "journal_pilotage.csv"))) == 1 + 1
    assert pilote.journal == [] and pilote.journal is not ancienne_liste
    infos = json.load(open(os.path.join(second, "infos.json"), encoding="utf-8"))
    assert infos["match_numero"] == 2 and infos["match_precedent"] == os.path.basename(premier)
    assert "fin" not in infos and infos["debut"] != "avant"
    assert not pilote.match_dans_dossier

    # Ce que le robot écrit maintenant va dans le nouveau dossier seulement.
    pilote.journal.append(ligne_pilotage(5.0))
    pilote.journaux.sauver()
    assert [l[0] for l in lire(os.path.join(second, "journal_pilotage.csv"))[1:]] == ["5.0"]
    assert len(lire(os.path.join(premier, "journal_pilotage.csv"))) == 1 + 1
