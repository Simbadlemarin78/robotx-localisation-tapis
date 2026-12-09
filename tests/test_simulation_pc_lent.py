"""Simulation sur un PC plus lent que le Pi (09/12/2026).

Sur le PC de Jean, `piloter --simulation` ne localisait que 3 fois par seconde, avec des poses de
0,37 s à leur réception : la dernière pose avait presque toujours plus de 0,4 s (MESURE_FRAICHE_S),
donc le robot simulé roulait « à l'estime », bridé à 150 mm/s, même avec 1 000 mm/s² d'accélération.
"""

from collections import deque
from http.server import BaseHTTPRequestHandler
from types import SimpleNamespace

import pytest

import scripts.piloter as pil


def faux_pilote():
    p = SimpleNamespace(attente_poses=deque(maxlen=40), fin_tour=None, decalage_sim=0.0, decalage_annonce=None)
    p.seuil = lambda s: pil.Pilote.seuil(p, s)
    return p


def tours(monkeypatch, p, periode, age, n=20):
    """n tours de localisation, un toutes les `periode` s, images de `age` s à la fin du tour."""
    horloge = [1000.0]
    monkeypatch.setattr(pil.time, "monotonic", lambda: horloge[0])
    for k in range(n):
        horloge[0] = 1000.0 + periode * k
        pil.Pilote.mesurer_decalage(p, [(None, None, horloge[0] - age), (None, None, horloge[0] - age - 0.02)])


def test_pc_lent_seuils_decales(monkeypatch):
    p = faux_pilote()
    tours(monkeypatch, p, 0.32, 0.37)
    # Une pose a 0,37 + 0,32 = 0,69 s quand la suivante arrive, contre 0,18 s sur le Pi.
    assert p.decalage_sim == pytest.approx(0.69 - pil.POSE_ATTENDUE_PI_S, abs=1e-6)
    fraiche = p.seuil(pil.MESURE_FRAICHE_S)
    assert fraiche == pytest.approx(0.91, abs=1e-6)
    assert 0.69 < fraiche                         # en temps normal : pas à l'estime
    # Même marge que sur le Pi entre « juste avant la pose suivante » et « à l'estime ».
    assert fraiche - 0.69 == pytest.approx(pil.MESURE_FRAICHE_S - pil.POSE_ATTENDUE_PI_S, abs=1e-6)
    assert p.seuil(pil.RECHERCHE_GLOBALE_APRES_S) == pytest.approx(1.51, abs=1e-6)


def test_aussi_rapide_que_le_pi_rien_ne_change(monkeypatch):
    p = faux_pilote()
    tours(monkeypatch, p, 0.068, 0.11)
    assert p.decalage_sim == 0.0
    assert p.seuil(pil.MESURE_FRAICHE_S) == pil.MESURE_FRAICHE_S


def test_pc_beaucoup_trop_lent_decalage_borne(monkeypatch, capsys):
    p = faux_pilote()
    tours(monkeypatch, p, 1.5, 0.9)
    assert p.decalage_sim == pil.DECALAGE_SIM_MAX_S
    assert "PC trop lent" in capsys.readouterr().out


def test_pas_de_decalage_avant_quelques_tours(monkeypatch):
    p = faux_pilote()
    tours(monkeypatch, p, 0.32, 0.37, n=4)
    assert p.decalage_sim == 0.0


def test_un_seul_programme_par_port():
    # Sous Windows, un second piloter sur le même port prenait la page sans rien dire.
    a = pil.ServeurPage(("0.0.0.0", 0), BaseHTTPRequestHandler)
    port = a.server_address[1]
    try:
        with pytest.raises(SystemExit):
            pil.verifier_port_libre(port)
    finally:
        a.server_close()
    pil.verifier_port_libre(port)                 # libre à nouveau : pas d'arrêt
