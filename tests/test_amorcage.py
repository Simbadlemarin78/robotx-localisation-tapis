"""Amorçage par les tags ArUco (tapis/tags.py, tapis/amorcage.py) sur des images simulées à réponse connue."""

import math
import os

import cv2
import numpy as np
import pytest

from tapis.amorcage import poses_robot_estimees
from tapis.camera import CAMERAS, Montage
from tapis.carte import charger_gris
from tapis.simulation import SimulateurVue
from tapis.tags import pose_par_tags

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")


@pytest.fixture(scope="module")
def image_tags():
    """Caméra basse (155 mm, 27,7°, roulis −4,8°), 125 mm devant le centre du
    robot posé au centre de la table et tourné vers le côté bleu : elle voit
    les tags 21 et 23."""
    cam = CAMERAS["pi_camera_3"]().redimensionnee(1152, 648)
    m = Montage(hauteur_mm=155, inclinaison_deg=27.7, roulis_deg=-4.8, lacet_deg=-0.5, x_mm=125, y_mm=25)
    sim = SimulateurVue(charger_gris(os.path.join(DONNEES, "carte_0.5mm.png")), 0.5, cam, m, surechantillonnage=2)
    return cam, sim.rendre((1500.0, 1000.0, 0.0))


@pytest.mark.parametrize("a_l_envers", [False, True])
def test_pose_par_tags_sans_rien_supposer(image_tags, a_l_envers):
    """Un seul tag vu de loin et en rasant : quelques mm et une fraction de
    degré près, assez pour amorcer la calibration (qui affine ensuite)."""
    cam, image = image_tags
    if a_l_envers:                                   # caméra montée tête en bas
        image = cv2.rotate(image, cv2.ROTATE_180)
    p = pose_par_tags(image, cam.K, np.zeros(5))
    assert p is not None and set(p["tags"]) & {21, 23}
    assert p["renversee"] is a_l_envers
    assert p["hauteur"] == pytest.approx(155, abs=10)
    assert p["inclinaison"] == pytest.approx(27.7, abs=1.0)
    assert p["roulis"] == pytest.approx(-4.8, abs=1.0)          # pour l'image remise à l'endroit
    assert p["direction"] == pytest.approx(-0.5, abs=2.0)
    # Centre optique : 125 mm devant et 25 mm à gauche du centre du robot.
    assert (p["x"], p["y"]) == pytest.approx((1625, 1025), abs=25)


def test_poses_robot_estimees():
    phases = [{"nom": "arret0", "debut": 0.0}]
    t = np.arange(1, 501) * 0.02                     # 10 s à 50 lignes/s
    v = np.zeros((500, 4))
    v[:, 0] = t
    v[:250, 1] = 100.0                               # 5 s tout droit à 100 mm/s
    v[250:, 3] = math.pi / 5                         # puis un demi-tour en 5 s
    p = poses_robot_estimees((1500.0, 1000.0, 0.0), phases, v)
    assert p[249, 1:3] == pytest.approx((2000, 1000), abs=0.5)
    assert p[-1, 1:3] == pytest.approx((2000, 1000), abs=0.5)
    assert p[-1, 3] == pytest.approx(180.0, abs=0.1)
