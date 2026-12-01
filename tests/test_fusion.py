"""Fusion de deux caméras (tapis/fusion.py) sur des points synthétiques à poses connues."""

import math

import numpy as np
import pytest

from tapis.fusion import DESACCORD_MM, appliquer, composer, fusionner, inverser
from tapis.localisation import Resultat


def mesure(pose_vraie, pts_robot, erreur=(0.0, 0.0, 0.0)):
    """Résultat d'une caméra qui verrait ces points depuis pose_vraie ;
    `erreur` décale la pose et les points table (caméra qui se trompe)."""
    pose_mesuree = composer(pose_vraie, erreur)
    r = Resultat(True, pose=pose_mesuree, n_inliers=len(pts_robot))
    r.points_robot = pts_robot
    r.points_table = appliquer(pose_mesuree, pts_robot)
    return r


RNG = np.random.default_rng(0)
AVANT = np.column_stack([RNG.uniform(400, 1500, 60), RNG.uniform(-500, 500, 60)])
ARRIERE = np.column_stack([RNG.uniform(-1500, -400, 40), RNG.uniform(-500, 500, 40)])


def test_composer_inverser():
    p = (1200.0, 800.0, 37.0)
    q = composer(p, inverser(p))
    assert q == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_deux_cameras_meme_instant():
    vraie = (1500.0, 1000.0, 30.0)
    t, pose, info = fusionner([("avant", 1.0, mesure(vraie, AVANT)), ("arriere", 1.0, mesure(vraie, ARRIERE))])
    assert pose == pytest.approx(vraie, abs=1e-6)
    assert info["cameras"] == ["avant", "arriere"] and info["desaccord"] is None and info["inliers"] == 100


def test_decalage_temporel_compense():
    # Le robot avance de 10 mm et tourne de 2° entre les deux images (33 ms à 300 mm/s).
    p1, p2 = (1000.0, 1000.0, 0.0), (1010.0, 1000.0, 2.0)
    trajet = {1.000: p1, 1.033: p2}
    mesures = [("avant", 1.000, mesure(p1, AVANT)), ("arriere", 1.033, mesure(p2, ARRIERE))]
    t, pose, _ = fusionner(mesures, pose_estimee_a=lambda t: trajet[t])
    assert t == 1.033 and pose == pytest.approx(p2, abs=1e-6)
    # Sans compensation, la pose fusionnée serait fausse de plusieurs mm :
    _, sans, _ = fusionner(mesures)
    assert math.hypot(sans[0] - p2[0], sans[1] - p2[1]) > 3.0


def test_camera_qui_se_trompe_ecartee():
    vraie = (1500.0, 1000.0, 0.0)
    fausse = mesure(vraie, ARRIERE, erreur=(200.0, 0.0, 0.0))       # 200 mm à côté
    mesures = [("avant", 1.0, mesure(vraie, AVANT)), ("arriere", 1.0, fausse)]
    _, pose, info = fusionner(mesures, pose_estimee_a=lambda t: (1505.0, 998.0, 0.5))
    assert info["cameras"] == ["avant"] and info["desaccord"][0] > DESACCORD_MM
    assert pose == pytest.approx(vraie, abs=1e-6)


def test_petit_desaccord_moyenne():
    # Caméra arrière décalée de 4 mm (erreur de montage) : on fusionne, la pose tombe entre les deux.
    vraie = (1500.0, 1000.0, 0.0)
    mesures = [("avant", 1.0, mesure(vraie, AVANT)), ("arriere", 1.0, mesure(vraie, ARRIERE, (4.0, 0.0, 0.0)))]
    _, pose, info = fusionner(mesures)
    assert info["desaccord"] is None and 0.0 < pose[0] - vraie[0] < 4.0
