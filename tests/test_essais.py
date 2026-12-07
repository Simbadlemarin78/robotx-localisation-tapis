"""Un dossier par essai (tapis/essais.py), tableau des essais
(scripts/tableau_essais.py) et rapatriement des journaux du Pi
(scripts/rapatrier_pi.py)."""

import csv
import datetime
import json
import math
import os
import shutil
import subprocess
import sys
import types

import pytest

from scripts import page_progres, rapatrier_pi, tableau_essais
from tapis import essais

INSTANT = datetime.datetime(2026, 12, 7, 9, 12, 5)


# ------------------------------------------------------------ dossier de sortie
def test_dossier_date_et_jamais_ecrase(tmp_path):
    d, message = essais.choisir_dossier(None, "bleu", None, INSTANT, parent=str(tmp_path))
    assert os.path.basename(d) == "2026-12-07_09h12m05_bleu" and message is None
    os.makedirs(d)
    open(os.path.join(d, "infos.json"), "w").write("{}")
    d2, _ = essais.choisir_dossier(None, "bleu", None, INSTANT, parent=str(tmp_path))
    assert os.path.basename(d2) == "2026-12-07_09h12m05_bleu_2"
    d3, _ = essais.choisir_dossier(None, "cibles", "essai 3/b", INSTANT, parent=str(tmp_path))
    assert os.path.basename(d3) == "2026-12-07_09h12m05_cibles_essai-3-b"
    assert essais.mode_essai("jaune", True) == "sim_jaune" and essais.mode_essai(None) == "cibles"


def test_sortie_donnee_pas_ecrasee(tmp_path):
    sortie = str(tmp_path / "match1")
    d, message = essais.choisir_dossier(sortie, "jaune", None, INSTANT)
    assert d == os.path.normpath(sortie) and message is None          # libre : utilisé tel quel (comme avant)
    os.makedirs(sortie)
    open(os.path.join(sortie, "journal_pilotage.csv"), "w").write("t\n")
    d, message = essais.choisir_dossier(sortie, "jaune", None, INSTANT)
    assert d == os.path.normpath(sortie) + "_2026-12-07_09h12m05" and "écrase pas" in message


def test_dernier_essai(tmp_path):
    for nom, date in (("a", 100), ("b", 300), ("c", 200)):
        os.makedirs(tmp_path / nom)
        j = tmp_path / nom / "journal_pilotage.csv"
        j.write_text("t\n")
        os.utime(j, (date, date))
    assert os.path.basename(essais.dernier_essai(str(tmp_path))) == "b"
    assert essais.dernier_essai(str(tmp_path / "absent")) is None


def ecrire_code(racine, texte="x = 1\n"):
    for d in essais.DOSSIERS_CODE:
        os.makedirs(os.path.join(racine, d), exist_ok=True)
    with open(os.path.join(racine, "tapis", "a.py"), "w", newline="") as f:
        f.write(texte)


def test_empreinte_et_version(tmp_path):
    ecrire_code(str(tmp_path))
    e1 = essais.empreinte_code(str(tmp_path))
    ecrire_code(str(tmp_path), "x = 1\r\n")                       # fins de ligne Windows : même code
    assert essais.empreinte_code(str(tmp_path)) == e1
    (tmp_path / "VERSION.json").write_text(json.dumps({"commit": "abc1234", "empreinte_code": e1}))
    v = essais.version_code(str(tmp_path))
    assert v["commit"] == "abc1234" and v["source"] == "VERSION.json" and not v.get("code_modifie")
    assert essais.nom_version(v) == "abc1234"
    ecrire_code(str(tmp_path), "x = 2\n")                         # code changé sur le Pi depuis l'installation
    v = essais.version_code(str(tmp_path))
    assert v["code_modifie"] and essais.nom_version(v) == "abc1234 modifié"


def test_calibration_utilisee(tmp_path):
    cams = {"cameras": [{"nom": "avant", "inclinaison_deg": 28.75, "lacet_deg": -1.1}],
            "calibration": {"essai": "donnees/calibration/2026-12-03_17h49", "date": "03/12/2026 17:55"}}
    (tmp_path / "cameras.json").write_text(json.dumps(cams))
    (tmp_path / "roues.json").write_text(json.dumps({"facteur_distance": 1.0062}))
    c = essais.calibration_utilisee(str(tmp_path / "cameras.json"), str(tmp_path / "roues.json"))
    assert essais.nom_calibration(c) == "2026-12-03_17h49"
    assert c["cameras"][0]["inclinaison_deg"] == 28.75 and c["roues"]["facteur_distance"] == 1.0062
    c2 = essais.calibration_utilisee(str(tmp_path / "cameras.json"), None)
    assert c2["empreinte"] != c["empreinte"] and c2["roues"] is None


# ------------------------------------------------------------------ tableau
def faux_essai(dossier, depasse=12.0, cible=(1000.0, 500.0), jeu=False, decalage_camera=3.0, debut=10.0):
    """Journal d'un trajet en ligne droite de (500, 500) vers la cible : le
    robot dépasse de `depasse` mm, revient, annonce « arrivé », reste arrêté
    1 s. Les caméras voient la position estimée + decalage_camera en x.
    jeu : comme en partie, la ligne de l'arrivée n'a plus de cible."""
    os.makedirs(dossier, exist_ok=True)
    lignes, cam = [], []
    t = debut
    x = 500.0
    y = cible[1]

    def ligne(statut, vx, c=True):
        lignes.append([round(t, 3), round(x, 1), y, 0.0, cible[0] if c else "", cible[1] if c else "",
                       round(vx), 0, 0.0, statut])

    for _ in range(5):                                            # attente avant le départ
        ligne("prêt : clique sur la carte", 0, c=False)
        t += 0.02
    while x < cible[0] + depasse:                                 # aller, jusqu'au-delà de la cible
        ligne("en route", 200)
        x += 4.0
        t += 0.02
    while x > cible[0] + 1.0:                                     # retour lent
        ligne("en route", -50)
        x -= 1.0
        t += 0.02
    ligne("arrivé", 0, c=not jeu)
    t_arr = t
    for _ in range(50):
        t += 0.02
        ligne("arrivé", 0, c=False)
    k = 0
    tc = debut
    while tc < t:
        cam.append([round(tc, 3), 1, 50, k % 2, 30, 1, round(x + decalage_camera, 1) if tc > t_arr else "", y, 0.0,
                    10.0, 0.1, "avant+arriere", 45.0, 3.0, 1.0, 0.05, "capteur", 2.0, 1.0, 0.85, 1.0])
        tc += 0.05
        k += 1
    with open(os.path.join(dossier, "journal_pilotage.csv"), "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([["t", "x_est", "y_est", "cap_est", "x_cible", "y_cible", "vx", "vy", "w", "statut"]]
                                + lignes)
    with open(os.path.join(dossier, "journal_cameras.csv"), "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([["t_image", "ok_avant", "inliers_avant", "ok_arriere", "inliers_arriere", "accepte",
                                  "x", "y", "cap", "ecart_cameras_mm", "ecart_cameras_deg", "cameras_utilisees",
                                  "calcul_ms", "innovation_mm", "mahalanobis2", "age_images_s", "horodatage",
                                  "incertitude_mm", "glissement_avance", "glissement_crabe",
                                  "glissement_rotation"]] + cam)
    if jeu:
        partie = {"couleur": "bleu", "statut": "partie finie (de retour dans la salle du trône) : 62 points",
                  "score": {"total": 62, "retour": 10},
                  "evenements": [[0.0, "début"], [4.9, "Côté droit : pris (3 pierres)"],
                                 [36.8, "Mur du fond B1 : posé (3 pierres)"], [99.5, "partie finie : 62 points"]]}
        with open(os.path.join(dossier, "partie.json"), "w", encoding="utf-8") as f:
            json.dump(partie, f)


def test_analyse_d_un_essai(tmp_path):
    faux_essai(str(tmp_path / "e1"), depasse=12.0)
    ligne, arrivees = tableau_essais.analyser_essai(str(tmp_path / "e1"), {}, str(tmp_path))
    assert len(arrivees) == 1 and arrivees[0]["issue"] == "atteinte"
    a = arrivees[0]
    assert a["depassement_mm"] == pytest.approx(12.0, abs=1.5)
    assert a["recul_mm"] == pytest.approx(11.0, abs=1.5)
    assert a["erreur_cameras_mm"] == pytest.approx(4.0, abs=0.6)    # 1 mm d'arrêt + 3 mm de caméra
    assert ligne["type"] == "cibles" and ligne["atteintes_pct"] == 100.0 and ligne["depassees_pct"] == 100.0
    assert ligne["vitesse_consigne_max"] == 200 and ligne["reco_avant_pct"] == 100.0
    assert ligne["reco_arriere_pct"] == pytest.approx(50.0, abs=3)
    assert ligne["glissement_crabe"] == 0.85 and ligne["sauts"] == 0
    assert ligne["date"].startswith("~")                          # pas d'infos.json : date estimée


def test_analyse_en_partie(tmp_path):
    faux_essai(str(tmp_path / "m"), depasse=0.0, jeu=True)
    ligne, arrivees = tableau_essais.analyser_essai(str(tmp_path / "m"), {}, str(tmp_path))
    assert [a["issue"] for a in arrivees] == ["atteinte"]           # arrivée sur la ligne sans cible
    assert arrivees[0]["depassement_mm"] < 1.0
    assert ligne["type"] == "match bleu" and ligne["score"] == 62 and ligne["rentre"] == "oui"
    assert ligne["fin_partie_s"] == 99.5 and ligne["poses"] == 1 and ligne["derniere_pose_s"] == 36.8


def test_tableau_doublons_notes_et_comparaison(tmp_path):
    faux_essai(str(tmp_path / "ancien"), depasse=12.0, debut=10.0)
    shutil.copytree(tmp_path / "ancien", tmp_path / "copie" / "ancien")    # copié deux fois : compté une fois
    for k in range(3):
        faux_essai(str(tmp_path / f"nouveau{k}"), depasse=0.0, debut=20.0 + k)
        infos = {"dossier": f"nouveau{k}", "debut": f"2026-12-07T09:1{k}:00", "mode": "cibles",
                 "version_code": {"commit": "fedcba9", "empreinte_code": "x"},
                 "calibration": {"calibration_cameras": {"essai": "donnees/calibration/2026-12-07_08h30"},
                                 "cameras": [{"inclinaison_deg": 28.0}, {"inclinaison_deg": 16.0}]},
                 "corrections_roues_appliquees": {"facteur_distance": 1.0, "facteur_rotation": 1.01,
                                                  "facteur_crabe": None},
                 "options": {"vmax": 600}}
        (tmp_path / f"nouveau{k}" / "infos.json").write_text(json.dumps(infos), encoding="utf-8")
    e = tableau_essais.empreinte_fichier(str(tmp_path / "ancien" / "journal_pilotage.csv"))
    notes = {e: {"debut": "2026-12-01 14:57", "version": "vieille", "calibration": "2026-12-01_14h45",
                 "remarque": "avant Kalman"}}
    (tmp_path / "notes_essais.json").write_text(json.dumps(notes), encoding="utf-8")
    lignes, groupes, doublons, chemins = tableau_essais.ecrire(str(tmp_path))
    assert len(lignes) == 4 and len(doublons) == 1
    assert [l["version"] for l in lignes] == ["vieille", "fedcba9", "fedcba9", "fedcba9"]
    assert lignes[0]["remarque"] == "avant Kalman" and lignes[1]["calibration"] == "2026-12-07_08h30"
    assert lignes[1]["facteurs_roues"] == "1.0000 / 1.0100 / –" and lignes[1]["cameras_montage"] == "28.0 / 16.0"
    assert [g["version"] for g in groupes] == ["vieille", "fedcba9"]
    ecart, inc, texte = groupes[1]["comparaison"]["depassement_moy_mm"]
    assert ecart == pytest.approx(-12.0, abs=1.5)
    assert texte == "pas assez de mesures pour conclure"           # un seul essai avant : pas d'incertitude
    assert all(os.path.exists(c) for c in chemins)
    texte = tableau_essais.texte_comparaison(groupes[1])
    assert "fedcba9" in texte and "vieille" in texte
    # La page des progrès est refaite avec le tableau.
    page = os.path.join(str(tmp_path), page_progres.NOM_PAGE)
    assert page in chemins
    D = lire_donnees_page(page)
    assert len(D["essais"]) == 4 and [v["version"] for v in D["versions"]] == ["vieille", "fedcba9"]
    assert [e["v"] for e in D["essais"]] == [1, 2, 2, 2]
    assert D["essais"][1]["valeurs"]["depassement_moy_mm"] == pytest.approx(0.0, abs=1.5)
    g = D["groupes"][1]
    assert g["v"] == 2 and g["precedente"] == 1 and g["essais"] == 3
    assert g["comparaison"]["depassement_moy_mm"][2] == "pas assez de mesures pour conclure"
    assert g["valeurs"]["sauts_par_min"][2] == 3                          # moyenne des 3 essais de la version


def lire_donnees_page(chemin):
    texte = open(chemin, encoding="utf-8").read()
    debut = texte.index('<script type="application/json" id="donnees">') + len('<script type="application/json" id="donnees">')
    return json.loads(texte[debut:texte.index("</script>", debut)])


def test_page_progres_sans_nan_ni_balise(tmp_path):
    # Valeurs absentes ou NaN : null dans la page ; « </script> » dans une remarque ne casse pas la page.
    lignes = [{"date": "~2026-12-03 14:40", "type": "match jaune", "version": "abc", "calibration": "c1",
               "dossier": "m1", "remarque": "fin </script><b>", "score": 60, "erreur_cam_med_mm": float("nan")},
              {"date": "2026-12-07 09:12", "type": "cibles", "version": "abc", "calibration": "c2",
               "dossier": "c", "remarque": "", "depassees_pct": 12.5}]
    page = page_progres.ecrire_page(str(tmp_path / "p.html"), lignes, [], datetime.datetime(2026, 12, 7, 9, 30))
    D = lire_donnees_page(page)
    assert D["essais"][0]["valeurs"]["erreur_cam_med_mm"] is None and D["essais"][0]["valeurs"]["score"] == 60
    assert D["essais"][0]["approx"] and D["essais"][0]["date"] == "2026-12-03 14:40"
    assert D["essais"][0]["remarque"] == "fin </script><b>"
    assert [e["famille"] for e in D["essais"]] == ["matchs", "cibles"]
    assert [v["v"] for v in D["versions"]] == [1, 2]                      # même code, autre calibration
    assert D["genere"] == "2026-12-07 09:30:00" and not os.path.exists(page + ".tmp")
    boutons = {i["cle"]: i for i in D["indicateurs"]}
    assert boutons["erreur_cam_p90_mm"]["court"] == "erreur à l'arrivée, caméras (90 %)"
    assert boutons["erreur_cam_p90_mm"]["unite"] == "mm" and boutons["erreur_cam_p90_mm"]["objectif"] == 5.0
    assert boutons["acceleration_max"]["unite"] == "mm/s²" and boutons["score"]["sens"] == 1


def test_verdict():
    assert tableau_essais.verdict((10.0, 1.0, 20), (5.0, 1.0, 20), -1)[2] == "mieux"
    assert tableau_essais.verdict((10.0, 1.0, 20), (5.0, 1.0, 20), +1)[2] == "moins bien"
    assert tableau_essais.verdict((10.0, 2.0, 20), (8.0, 2.0, 20), -1)[2] == "pareil (dans le bruit)"
    assert tableau_essais.verdict((None, None, 0), (8.0, 2.0, 20), -1)[2] == "pas de mesure"


# -------------------------------------------------------------- rapatriement
class PiLocal:
    """Le « Pi » est un dossier local : même script de liste, copie par shutil."""

    def __init__(self, racine, en_cours=False):
        self.racine, self.en_cours, self.hote = str(racine), en_cours, "local"

    def lister(self):
        r = subprocess.run([sys.executable, "-", os.path.join(self.racine, "localisation_tapis")],
                           input=rapatrier_pi.SCRIPT_LISTE, capture_output=True, text=True, encoding="utf-8")
        d = json.loads(r.stdout.strip().splitlines()[-1])
        d["piloter_en_cours"] = self.en_cours
        return d

    def copier(self, rel, noms, destination):
        for n in noms:
            shutil.copy2(os.path.join(self.racine, "localisation_tapis", rel, n), destination)
        return True


def essai_sur_pi(pi, nom, infos=True, fini=True, **kw):
    d = os.path.join(pi, "localisation_tapis", "donnees", "pilotage", nom)
    faux_essai(d, **kw)
    if infos:
        with open(os.path.join(d, "infos.json"), "w", encoding="utf-8") as f:
            json.dump({"dossier": nom, "debut": "2026-12-07T09:12:05", "mode": "cibles"}, f)
    if fini:
        with open(os.path.join(d, "resume.json"), "w", encoding="utf-8") as f:
            json.dump({}, f)
    return d


def test_rapatrier(tmp_path, capsys):
    pi_dossier, pc = tmp_path / "pi", tmp_path / "retours_pi"
    essai_sur_pi(pi_dossier, "2026-12-07_09h12m05_cibles")
    essai_sur_pi(pi_dossier, "2026-12-07_09h20m00_cibles", fini=False, debut=30.0)          # en cours
    vieux = essai_sur_pi(pi_dossier, "match1", infos=False, debut=50.0)                     # d'avant le 07/12
    os.makedirs(pc / "2026-12-03_1510" / "match1")
    shutil.copy2(os.path.join(vieux, "journal_pilotage.csv"), pc / "2026-12-03_1510" / "match1")  # déjà copié à la main
    cal = pi_dossier / "localisation_tapis" / "donnees" / "calibration" / "2026-12-07_08h30"
    os.makedirs(cal)
    (cal / "rapport.json").write_text("{}")
    (cal / "image.png").write_bytes(b"x")

    etat = {}
    nouveaux = rapatrier_pi.passage(PiLocal(pi_dossier, en_cours=True), str(pc), etat)
    assert nouveaux == ["2026-12-07_09h12m05_cibles"] and etat["joignable"]
    assert os.path.exists(pc / "2026-12-07_09h12m05_cibles" / "journal_pilotage.csv")
    assert not os.path.exists(pc / "2026-12-07_09h20m00_cibles")                          # en cours : pas copié
    assert os.path.exists(pc / "calibrations" / "2026-12-07_08h30" / "rapport.json")
    assert not os.path.exists(pc / "calibrations" / "2026-12-07_08h30" / "image.png")
    assert os.path.exists(pc / "tableau_essais.csv")
    index = json.loads((pc / ".rapatries.json").read_text(encoding="utf-8"))
    assert any(v.startswith("déjà sur le PC") for v in index.values())

    # Programme arrêté sans resume.json : copié quand même, marqué incomplet. Rien d'autre à refaire.
    nouveaux = rapatrier_pi.passage(PiLocal(pi_dossier, en_cours=False), str(pc), etat)
    assert nouveaux == ["2026-12-07_09h20m00_cibles"]
    assert os.path.exists(pc / "2026-12-07_09h20m00_cibles" / "INCOMPLET.txt")
    assert rapatrier_pi.passage(PiLocal(pi_dossier), str(pc), etat) == []


def test_rapatrier_pi_injoignable(tmp_path, capsys):
    pi = types.SimpleNamespace(hote="robotx@0.0.0.0", lister=lambda: None)
    etat = {}
    assert rapatrier_pi.passage(pi, str(tmp_path), etat) == [] and etat["joignable"] is False
    assert "injoignable" in capsys.readouterr().out
    rapatrier_pi.passage(pi, str(tmp_path), etat)
    assert capsys.readouterr().out == ""                         # dit une seule fois


def test_nom_local_des_vieux_dossiers():
    e = {"rel": ".", "fichiers": {"journal_pilotage.csv": [10, datetime.datetime(2026, 12, 3, 15, 0).timestamp()]}}
    assert rapatrier_pi.nom_local(e) == "2026-12-03_15h00m00_pi_pilotage"
    e = {"rel": "match1", "fichiers": {}, "infos": {"dossier": "match1", "debut": "2026-12-07T09:12:05"}}
    assert rapatrier_pi.nom_local(e) == "2026-12-07_09h12m05_match1"


def test_ssh_et_scp_sans_clavier(monkeypatch, tmp_path):
    """ssh et scp ne lisent jamais le clavier : sous Windows, lancé depuis un
    PowerShell, ssh attendait une touche avant de rendre la main (installation
    bloquée le 07/12/2026)."""
    from scripts import installer_sur_pi
    appels = []

    def faux_run(cmd, **kw):
        appels.append((cmd[0], kw))
        return subprocess.CompletedProcess(cmd, 0, "{}", "")

    monkeypatch.setattr(subprocess, "run", faux_run)
    installer_sur_pi.ssh("robotx@0.0.0.0", "cat VERSION.json")
    installer_sur_pi.ssh("robotx@0.0.0.0", "python3 -", entree="print(1)")
    pi = rapatrier_pi.PiSSH("robotx@0.0.0.0")
    pi._ssh("ls")
    pi.copier(".", ["a.csv"], str(tmp_path))
    for programme, kw in appels:
        assert kw.get("input") is not None or kw.get("stdin") is subprocess.DEVNULL, (programme, kw)
    assert appels[1][1]["input"] == "print(1)"
    assert [p for p, _ in appels] == ["ssh", "ssh", "ssh", "scp"]
