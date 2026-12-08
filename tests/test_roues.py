"""Corrections des roues appliquées par le Pi (tapis/roues.py)."""

import json
import math

import pytest

from tapis.pilotage import RobotSimule
from tapis.roues import RouesCorrigees, charger_roues, constantes_arduino, equivalent_arduino, sauver_roues

INO = """
const float MICROPAS      = 8.0;
const float DIAMETRE_MM   = {d};   // diamètre des roues mecanum
const float L_MM          = {l};  // demi-empattement + demi-voie
"""


def ecrire_ino(chemin, d, l):
    chemin.write_text(INO.format(d=d, l=l), encoding="utf-8")
    return str(chemin)


def test_constantes_arduino(tmp_path):
    assert constantes_arduino(ecrire_ino(tmp_path / "b.ino", 64.26, 167.5)) == {"DIAMETRE_MM": 64.26, "L_MM": 167.5}
    assert constantes_arduino(str(tmp_path / "absent.ino")) is None


def test_equivalent_arduino():
    # Changer DIAMETRE_MM change aussi la rotation : L_MM × fd / fr.
    e = equivalent_arduino(0.96, 0.94, {"DIAMETRE_MM": 65.0, "L_MM": 150.0})
    assert e == {"DIAMETRE_MM": 62.4, "L_MM": pytest.approx(150 * 0.96 / 0.94, abs=0.05)}


def test_sans_fichier_aucune_correction(tmp_path):
    fd, fr, fc, message = charger_roues(str(tmp_path / "roues.json"))
    assert (fd, fr, fc) == (1.0, 1.0, None) and "aucune correction" in message


def test_sauver_puis_charger(tmp_path):
    ino = ecrire_ino(tmp_path / "b.ino", 65, 150)
    chemin = str(tmp_path / "roues.json")
    sauver_roues(chemin, 0.957, 0.94, essai="essai", chemin_ino=ino)
    d = json.load(open(chemin, encoding="utf-8"))
    assert d["mesure_avec"] == {"DIAMETRE_MM": 65.0, "L_MM": 150.0}
    fd, fr, fc, message = charger_roues(chemin, chemin_ino=ino)
    assert (fd, fr) == pytest.approx((0.957, 0.94))
    assert fc is None and "pas de facteur de crabe" in message         # calibration sans aller-retour en crabe


def test_facteur_crabe_sauve_puis_charge(tmp_path):
    ino = ecrire_ino(tmp_path / "b.ino", 65, 150)
    chemin = str(tmp_path / "roues.json")
    sauver_roues(chemin, 1.005, 1.012, essai="essai", chemin_ino=ino, facteur_crabe=0.79)
    assert json.load(open(chemin, encoding="utf-8"))["facteur_crabe"] == 0.79
    fd, fr, fc, message = charger_roues(chemin, chemin_ino=ino)
    assert (fd, fr, fc) == pytest.approx((1.005, 1.012, 0.79)) and "crabe × 0.7900" in message


def test_ancien_fichier_sans_facteur_crabe(tmp_path):
    """Un roues.json écrit avant l'étape 15 n'a pas la clé : rien ne change."""
    chemin = tmp_path / "roues.json"
    chemin.write_text(json.dumps({"facteur_distance": 0.96, "facteur_rotation": 0.94}), encoding="utf-8")
    fd, fr, fc, _ = charger_roues(str(chemin), chemin_ino=str(tmp_path / "absent.ino"))
    assert (fd, fr, fc) == (0.96, 0.94, None)


def test_facteur_crabe_aberrant_ignore_seul(tmp_path):
    """Un crabe invraisemblable est ignoré, les deux autres facteurs restent."""
    chemin = tmp_path / "roues.json"
    chemin.write_text(json.dumps({"facteur_distance": 0.96, "facteur_rotation": 0.94, "facteur_crabe": 0.3}),
                      encoding="utf-8")
    fd, fr, fc, message = charger_roues(str(chemin), chemin_ino=str(tmp_path / "absent.ino"))
    assert (fd, fr, fc) == (0.96, 0.94, None) and "ignoré" in message


def test_pas_de_correction_si_arduino_change(tmp_path):
    """Mesuré avec 65 / 150, puis DIAMETRE_MM changé dans le .ino : les
    facteurs ne valent plus, ils ne sont pas appliqués."""
    ino = ecrire_ino(tmp_path / "b.ino", 65, 150)
    chemin = str(tmp_path / "roues.json")
    sauver_roues(chemin, 0.96, 0.94, chemin_ino=ino)
    ecrire_ino(tmp_path / "b.ino", 62.4, 150)
    fd, fr, fc, message = charger_roues(chemin, chemin_ino=ino)
    assert (fd, fr, fc) == (1.0, 1.0, None) and "refais scripts.calibrer_robot" in message


def test_facteurs_aberrants_ignores(tmp_path):
    chemin = tmp_path / "roues.json"
    chemin.write_text(json.dumps({"facteur_distance": 0.5, "facteur_rotation": 1.0}), encoding="utf-8")
    fd, fr, fc, message = charger_roues(str(chemin), chemin_ino=str(tmp_path / "absent.ino"))
    assert (fd, fr, fc) == (1.0, 1.0, None) and "plausibles" in message


class FauxRobot:
    def __init__(self):
        self.envoye = None
        self.messages = ["PRET base_pilotee"]

    def envoyer(self, vx, vy, w):
        self.envoye = (vx, vy, w)

    def vitesse_reelle(self):
        return self.envoye


def test_enveloppe_divise_les_consignes_et_multiplie_les_vitesses():
    r = RouesCorrigees(FauxRobot(), 0.8, 0.5)
    r.envoyer(100, -40, 1.0)
    assert r.robot.envoye == pytest.approx((125, -50, 2.0))
    assert r.vitesse_reelle() == pytest.approx((100, -40, 1.0))
    assert r.messages == ["PRET base_pilotee"]                # le reste passe tel quel


def test_enveloppe_avec_facteur_de_crabe():
    """Le crabe a son facteur : la consigne vy est divisée par lui, pas par
    celui de la ligne droite."""
    r = RouesCorrigees(FauxRobot(), 1.0, 1.0, 0.8)
    r.envoyer(100, -40, 1.0)
    assert r.robot.envoye == pytest.approx((100, -50, 1.0))
    assert r.vitesse_reelle() == pytest.approx((100, -40, 1.0))


@pytest.mark.parametrize("corriger", [False, True])
def test_robot_qui_glisse_en_crabe(corriger):
    """Robot simulé qui ne fait que 79 % du crabe demandé (mesuré sur le vrai
    robot le 03/12/2026). Avec le facteur 0,79 il fait ce qu'on demande, et
    la vitesse lue est la vraie."""
    robot = RobotSimule((1500.0, 1000.0, 0.0), glissement=(0.0, 0.21, 0.0), bruit=0.0)
    r = RouesCorrigees(robot, 1.0, 1.0, 0.79) if corriger else robot
    t, estime = robot.t, 0.0
    for k in range(200):                              # 1 s de rampe, puis 1 s à vitesse constante
        t += 0.01
        r.envoyer(0.0, 200.0, 0.0)
        if k == 100:
            avant, estime = robot.pose_vraie, 0.0
        robot.avancer(t)
        estime += r.vitesse_reelle()[1] * 0.01
    fait = robot.pose_vraie[1] - avant[1]
    assert fait == pytest.approx(200.0 if corriger else 200.0 * 0.79, rel=1e-3)
    assert estime == pytest.approx(fait if corriger else fait / 0.79, rel=1e-3)


@pytest.mark.parametrize("corriger", [False, True])
def test_robot_qui_glisse_fait_ce_qu_on_demande(corriger):
    """Robot simulé qui glisse de 4 % en ligne droite et 6 % en rotation.
    Sans correction, il fait 4 % et 6 % de moins que demandé ; avec les
    facteurs 0,96 et 0,94, il fait ce qu'on demande, et la vitesse lue
    (pour l'estimation de la pose) est la vraie."""
    for consigne in ((150.0, 0.0, 0.0), (0.0, 0.0, 0.5)):
        robot = RobotSimule((1500.0, 1000.0, 0.0), bruit=0.0)
        r = RouesCorrigees(robot, 0.96, 0.94) if corriger else robot
        t = robot.t

        def rouler(duree):
            nonlocal t
            estime = 0.0
            for _ in range(int(round(duree / 0.01))):
                t += 0.01
                r.envoyer(*consigne)
                robot.avancer(t)
                v = r.vitesse_reelle()
                estime += (v[0] if consigne[0] else v[2]) * 0.01
            return estime

        rouler(1.0)                                   # fin des rampes
        avant = robot.pose_vraie
        estime = rouler(1.0)                          # 1 s à vitesse constante
        apres = robot.pose_vraie
        fait = apres[0] - avant[0] if consigne[0] else math.radians(apres[2] - avant[2])
        demande = consigne[0] if consigne[0] else consigne[2]
        glissement = 0.96 if consigne[0] else 0.94
        assert fait == pytest.approx(demande if corriger else demande * glissement, rel=1e-3)
        assert estime == pytest.approx(fait if corriger else fait / glissement, rel=1e-3)


class Enregistreur:
    def __init__(self):
        self.envoye = None

    def envoyer(self, vx, vy, w):
        self.envoye = (vx, vy, w)


def test_plafond_par_roue():
    """Aucune roue au-delà de roue_max : les trois vitesses sont réduites
    ensemble (le robot garde sa direction) ; en dessous, rien ne change."""
    bas = Enregistreur()
    r = RouesCorrigees(bas, 1.0, 1.0, 0.7, roue_max_mm_s=700.0, l_mm=226.0)
    r.envoyer(600.0, 0.0, 0.0)                              # tout droit, sous le plafond
    assert bas.envoye == pytest.approx((600.0, 0.0, 0.0)) and r.echelle == 1.0
    r.envoyer(400.0, 400.0, 0.0)                            # diagonale : 400 + 400 / 0,7 = 971 mm/s par roue
    vx, vy, w = bas.envoye
    assert abs(vx) + abs(vy) + 226.0 * abs(w) == pytest.approx(700.0)
    assert vy / vx == pytest.approx(1 / 0.7)                # même direction
    r.envoyer(300.0, 0.0, 1.5)                              # rotation comprise : 300 + 226 × 1,5 = 639 : passe
    assert bas.envoye == pytest.approx((300.0, 0.0, 1.5))
    sans = RouesCorrigees(Enregistreur(), 1.0, 1.0, 0.7)
    sans.envoyer(400.0, 400.0, 0.0)
    assert sans.robot.envoye == pytest.approx((400.0, 400.0 / 0.7, 0.0))
