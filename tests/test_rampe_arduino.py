"""Le Pi ne demande jamais plus d'accélération que la rampe de l'Arduino.

Essai du 08/12/2026 à 15h46 : l'Arduino avait encore l'ancien programme
(rampe de 500 mm/s²) et le Pi demandait 800 / 600 : le robot traînait derrière
la consigne et roulait jusqu'à 14 cm après « arrivé ».

Lancer : python -m pytest -q tests/test_rampe_arduino.py
"""

import os
import re

import pytest

from tapis.pilotage import MARGE_FREINAGE, RAMPE_ANCIEN_PROGRAMME, acceleration_permise, reglages_pret
from tapis.roues import CHEMIN_INO, constante_ino


def test_message_pret():
    assert reglages_pret("PRET base_pilotee accel=2000 vmax=1000 roue_pas_s=6500") == {
        "accel": 2000.0, "vmax": 1000.0, "roue_pas_s": 6500.0}
    assert reglages_pret("PRET base_pilotee") == {}                      # ancien programme
    assert reglages_pret("PRET base_pilotee accel=abc vmax=900") == {"vmax": 900.0}


def test_le_programme_annonce_sa_rampe():
    """Le message PRET de base_pilotee.ino donne bien ACCEL_MM_S2 sous le nom que lit le Pi."""
    if not os.path.exists(CHEMIN_INO):
        pytest.skip("base_pilotee.ino absent")
    texte = open(CHEMIN_INO, encoding="utf-8").read()
    assert re.search(r'Serial\.print\("PRET base_pilotee accel="\);\s*Serial\.print\(\(long\)ACCEL_MM_S2\);', texte)
    assert constante_ino("ACCEL_MM_S2") >= 1000.0


def test_acceleration_permise():
    # Programme à jour : 2 000 mm/s², la pire direction est le crabe (vy est divisé par 0,70).
    a, avert = acceleration_permise({"accel": 2000.0}, 0.99, 0.70)
    assert a == pytest.approx(1400.0) and avert is None
    # Ancien programme (PRET sans réglages) : 500 mm/s² supposés, avertissement.
    a, avert = acceleration_permise({}, 0.99, 0.70)
    assert a == pytest.approx(RAMPE_ANCIEN_PROGRAMME * 0.70) and "ANCIEN" in avert
    # Pas de message PRET du tout.
    a, avert = acceleration_permise(None, 1.0, None)
    assert a == pytest.approx(RAMPE_ANCIEN_PROGRAMME) and "PRET" in avert
    # Sans facteur de crabe : celui de la ligne droite.
    assert acceleration_permise({"accel": 1000.0}, 0.9, None)[0] == pytest.approx(900.0)


def test_piloter_reste_sous_la_rampe():
    """Ancien programme Arduino : les réglages de piloter (lancement et curseur de la page)
    restent sous ce que sa rampe laisse faire."""
    from scripts import piloter
    from tapis.pilotage import AllerAuPoint, ConduiteChemin

    pilote = piloter.Pilote.__new__(piloter.Pilote)         # sans caméras ni Arduino : seulement regler()
    freinage = 0.75 * 800.0
    pilote.rapport_freinage = 0.75
    pilote.accel_limite, _ = acceleration_permise({}, 0.99, 0.70)
    pilote.controleur = AllerAuPoint(a_max=800.0, a_freinage=freinage)
    pilote.conduite = ConduiteChemin(a_max=800.0, a_freinage=freinage)
    pilote.regler(accel=800.0)
    for r in (pilote.controleur, pilote.conduite.suivi):
        assert r.a_max == pytest.approx(350.0)
        assert r.a_freinage <= MARGE_FREINAGE * 350.0 + 1e-9
    pilote.regler(accel=2000.0)                                   # curseur de la page au maximum
    assert pilote.controleur.a_max == pytest.approx(350.0)
