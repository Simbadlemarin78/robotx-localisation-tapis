"""Filtre de Kalman (tapis/kalman.py) : pondération, compensation du retard, glissement, mesures aberrantes."""

import math
import random

import numpy as np
import pytest

from tapis.kalman import FiltreKalman, bruit_mesure
from tapis.pilotage import integrer

DT = 0.02


def rouler(filtre, t0, t1, v, pose_vraie, glissement=(1.0, 1.0, 1.0), historique=None):
    """Fait avancer le filtre (vitesse annoncée v) et la vraie pose (v × glissement)."""
    t = t0
    while t < t1 - 1e-9:
        t += DT
        pose_vraie = integrer(pose_vraie, v[0] * glissement[0], v[1] * glissement[1], v[2] * glissement[2], DT)
        filtre.predire(t, *v)
        if historique is not None:
            historique.append((t, pose_vraie))
    return t, pose_vraie


def vraie_a(historique, t):
    return min(historique, key=lambda e: abs(e[0] - t))[1]


def test_odometrie_seule_suit_les_vitesses():
    f = FiltreKalman()
    f.initialiser(0.0, (1000.0, 1000.0, 0.0))
    _, vraie = rouler(f, 0.0, 1.0, (200.0, 0.0, 0.5), (1000.0, 1000.0, 0.0))
    assert f.pose == pytest.approx(vraie, abs=1e-6)
    sx, sy, sc = f.incertitude()
    assert sx > 10.0 and sc > 1.0          # l'incertitude grandit en roulant


def test_mesure_ponderee_selon_la_confiance():
    # À l'arrêt, une mesure précise déplace beaucoup l'estimation ; une mesure
    # très bruitée (en roulant vite) la déplace peu.
    for R, attendu in ((bruit_mesure((0, 0, 0), 2), (0.6, 1.0)), (np.diag([400.0, 400.0, 1e-3]), (0.0, 0.3))):
        f = FiltreKalman()
        f.initialiser(0.0, (1000.0, 1000.0, 0.0))           # incertitude initiale 10 mm
        f.corriger(0.0, (1010.0, 1000.0, 0.0), R)
        part = (f.pose[0] - 1000.0) / 10.0
        assert attendu[0] <= part <= attendu[1]


def test_retard_compense_exactement():
    # Mesure prise à t = 0,90 s, connue à t = 1,00 s : même résultat que si
    # elle avait été appliquée à 0,90 s, avant les 5 pas suivants.
    v = (300.0, 50.0, 0.3)
    a, b = FiltreKalman(), FiltreKalman()
    for f in (a, b):
        f.initialiser(0.0, (500.0, 500.0, 10.0))
    R = bruit_mesure((300, 50, 0.3), 2)
    mesure = (775.0, 560.0, 25.0)
    rouler(a, 0.0, 0.9, v, (0, 0, 0))
    a.corriger(0.9, mesure, R)
    rouler(a, 0.9, 1.0, v, (0, 0, 0))
    rouler(b, 0.0, 1.0, v, (0, 0, 0))
    b.corriger(0.9, mesure, R)
    assert b.pose == pytest.approx(a.pose, abs=1e-6)
    assert np.allclose(a.P, b.P, atol=1e-9)
    assert b.pose_a(0.9) == pytest.approx(a.pose_a(0.9), abs=1e-6)


def test_mesure_retardee_mal_datee_tire_en_arriere():
    # Robot à 300 mm/s ; caméra parfaite mais image vieille de 80 ms.
    # Datée de la prise de vue : l'estimation reste juste. Datée de la
    # réception : elle est tirée ~vers l'arrière (c'était le défaut).
    erreurs = {}
    for datee_capteur in (True, False):
        f = FiltreKalman()
        f.initialiser(0.0, (500.0, 1000.0, 0.0))
        hist, vraie, t = [(0.0, (500.0, 1000.0, 0.0))], (500.0, 1000.0, 0.0), 0.0
        for k in range(30):
            t, vraie = rouler(f, t, t + 0.06, (300.0, 0.0, 0.0), vraie, historique=hist)
            t_prise = t - 0.08
            vue = vraie_a(hist, t_prise)
            f.corriger(t_prise if datee_capteur else t, vue, bruit_mesure((300, 0, 0), 2))
        erreurs[datee_capteur] = vraie[0] - f.pose[0]
    assert abs(erreurs[True]) < 1.0
    assert erreurs[False] > 8.0


def test_glissement_appris():
    # Le robot fait 8 % de moins que prévu en avant, 12 % en crabe : la
    # caméra le voit, le filtre l'apprend, et l'estimation reste juste
    # même quand la caméra s'arrête.
    rng = random.Random(3)
    f = FiltreKalman()
    vraie = (800.0, 600.0, 0.0)
    f.initialiser(0.0, vraie)
    hist, t = [(0.0, vraie)], 0.0
    g = (0.92, 0.88, 0.95)
    for k in range(60):
        v = (250.0, 0.0, 0.0) if (k // 10) % 2 == 0 else (0.0, 200.0 if (k // 20) % 2 == 0 else -200.0, 0.2)
        t, vraie = rouler(f, t, t + 0.06, v, vraie, glissement=g, historique=hist)
        vue = vraie_a(hist, t - 0.05)
        vue = (vue[0] + rng.gauss(0, 3), vue[1] + rng.gauss(0, 3), vue[2] + rng.gauss(0, 0.2))
        f.corriger(t - 0.05, vue, bruit_mesure(v, 2))
    ka, kc, kr = f.facteurs_glissement()
    assert ka == pytest.approx(0.92, abs=0.02) and kc == pytest.approx(0.88, abs=0.03)
    # 500 mm à l'estime, sans caméra :
    depart = f.pose
    _, vraie2 = rouler(f, t, t + 2.0, (250.0, 0.0, 0.0), vraie, glissement=g)
    assert math.hypot(f.pose[0] - vraie2[0], f.pose[1] - vraie2[1]) < 10.0
    assert abs(f.pose[0] - depart[0]) > 400


def test_mesure_aberrante_puis_reprise():
    f = FiltreKalman()
    f.initialiser(0.0, (1500.0, 1000.0, 0.0), bruit_mesure((0, 0, 0), 2))
    t = 0.0
    for k in range(20):                     # robot immobile, mesures cohérentes
        t, _ = rouler(f, t, t + 0.06, (0.0, 0.0, 0.0), (0, 0, 0))
        f.corriger(t, (1500.0, 1000.0, 0.0), bruit_mesure((0, 0, 0), 2))
    # Une fausse pose isolée à 60 mm : l'estimation bouge à peine.
    t, _ = rouler(f, t, t + 0.06, (0.0, 0.0, 0.0), (0, 0, 0))
    f.corriger(t, (1560.0, 1000.0, 0.0), bruit_mesure((0, 0, 0), 2))
    assert abs(f.pose[0] - 1500.0) < 5.0
    # Robot poussé de 60 mm : les mesures suivantes insistent, le filtre suit.
    for k in range(8):
        t, _ = rouler(f, t, t + 0.06, (0.0, 0.0, 0.0), (0, 0, 0))
        f.corriger(t, (1560.0, 1000.0, 0.0), bruit_mesure((0, 0, 0), 2))
    assert abs(f.pose[0] - 1560.0) < 3.0


def test_mesure_trop_vieille_ignoree():
    f = FiltreKalman(duree_historique_s=1.0)
    f.initialiser(0.0, (1000.0, 1000.0, 0.0))
    rouler(f, 0.0, 3.0, (100.0, 0.0, 0.0), (0, 0, 0))
    avant = f.pose
    info = f.corriger(0.5, (0.0, 0.0, 0.0))
    assert not info["acceptee"] and f.pose == avant


def test_cap_autour_de_180():
    f = FiltreKalman()
    f.initialiser(0.0, (1000.0, 1000.0, 179.0))
    f.corriger(0.0, (1000.0, 1000.0, -179.0), bruit_mesure((0, 0, 0), 2))
    assert abs(abs(f.pose[2]) - 180.0) < 1.5   # entre 179 et -179 en passant par 180, pas par 0



def test_rotation_limitee_en_roulant_vite():
    # Trajet de 2 m à 600 mm/s avec demi-tour : une fois lancé, le régulateur
    # ne demande pas plus de ~250 mm/s² de rotation du vecteur vitesse
    # (|v| × |w|) ; à l'arrêt, il tourne à pleine vitesse (1,5 rad/s).
    from tapis.pilotage import AllerAuPoint
    c, pose, pire = AllerAuPoint(v_max=600.0), (0.0, 0.0, 0.0), 0.0
    for _ in range(150):
        (vx, vy, w), _ = c.consigne(pose, (2000.0, 0.0, 180.0), 0.02)
        pose = integrer(pose, vx, vy, w, 0.02)
        v = math.hypot(vx, vy)
        if v > 300:
            pire = max(pire, v * abs(w))
    assert 0 < pire <= 270.0
    c = AllerAuPoint(v_max=600.0)
    for _ in range(50):
        (_, _, w), _ = c.consigne((0.0, 0.0, 0.0), (0.0, 0.0, 180.0), 0.02)
    assert abs(w) == pytest.approx(1.5)


def test_robot_immobile_malgre_les_consignes():
    # Essai réel du 01/12 à 16h12 : l'Arduino annonce 175 mm/s et 1,1 rad/s
    # pendant 20 s, mais les moteurs n'ont pas de courant ; les caméras voient
    # le robot immobile. Le filtre doit rester collé aux caméras (moins de
    # 150 mm, sinon piloter refuse leurs poses et le robot se croit perdu).
    rng = random.Random(5)
    f = FiltreKalman()
    vraie = (1556.0, 990.0, 2.4)
    f.initialiser(0.0, vraie, bruit_mesure((0, 0, 0), 1))
    t, pire = 0.0, 0.0
    for k in range(330):
        t, _ = rouler(f, t, t + 0.06, (175.0, 96.0, 1.1), vraie, glissement=(0.0, 0.0, 0.0))
        vue = (vraie[0] + rng.gauss(0, 2), vraie[1] + rng.gauss(0, 2), vraie[2] + rng.gauss(0, 0.1))
        f.corriger(t - 0.08, vue, bruit_mesure((175.0, 96.0, 1.1), 1))
        p = f.pose
        pire = max(pire, math.hypot(p[0] - vraie[0], p[1] - vraie[1]))
    assert pire < 150.0
    assert abs(((f.pose[2] - vraie[2]) + 180) % 360 - 180) < 20.0


def test_recalage_quand_les_cameras_insistent():
    # Estimation fausse de 300 mm et 50° (essai réel du 01/12, 16h41) : les
    # poses caméra sont refusées ; deux de suite qui s'accordent, plus de
    # 0,5 s après la dernière pose acceptée -> piloter repart d'elles.
    from types import SimpleNamespace
    from scripts.piloter import Pilote
    f = FiltreKalman()
    f.initialiser(0.0, (357.0, 777.0, -165.0))
    rouler(f, 0.0, 2.0, (0.0, 0.0, 0.0), (0, 0, 0))
    p = SimpleNamespace(estimateur=f, candidat=None, recalages=0, seuil=lambda s: s)
    vraie = (486.0, 1063.0, -113.0)
    assert not Pilote.recaler(p, 1.90, vraie)              # première : on attend la confirmation
    assert not Pilote.recaler(p, 1.95, (600.0, 900.0, -60.0))   # pas d'accord avec la précédente
    assert not Pilote.recaler(p, 1.97, vraie)
    assert Pilote.recaler(p, 2.00, (487.0, 1062.0, -113.2))
    assert p.recalages == 1
    # Juste après une pose acceptée, pas de recalage (une fausse pose isolée ne suffit pas).
    g = FiltreKalman()
    g.initialiser(1.9, (357.0, 777.0, -165.0))
    rouler(g, 1.9, 2.0, (0.0, 0.0, 0.0), (0, 0, 0))
    q = SimpleNamespace(estimateur=g, candidat=None, recalages=0, seuil=lambda s: s)
    Pilote.recaler(q, 1.95, vraie)
    assert not Pilote.recaler(q, 2.0, vraie)


def test_freinage_prevu_avec_marge():
    # À 300 mm de la cible, la vitesse visée suit √(2 × 300 × d) et pas √(2 × 400 × d).
    from tapis.pilotage import AllerAuPoint
    c = AllerAuPoint(v_max=600.0, tol_mm=5.0)
    cible = math.sqrt(2 * 300.0 * (300.0 - 2.5))     # 422 mm/s (487 avec 400 mm/s²)
    c.v_table = (cible, 0.0)
    (vx, vy, _), _ = c.consigne((0.0, 0.0, 0.0), (300.0, 0.0, None), 0.02)
    assert vx == pytest.approx(cible, abs=1.0)
