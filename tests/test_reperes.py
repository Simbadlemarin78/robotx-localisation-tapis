"""
Vérification des conventions de repère sur des poses connues.

Lancer : python -m pytest -q tests
Les tests « bout en bout » ont besoin de la carte (étape 1a) ; sans elle,
ils sont sautés avec un message.

Ce que ces tests attrapent : biais de demi-pixel (2 mm à 4 mm/px), signe du
cap, décalage de 90°, oubli du décalage caméra / centre du robot, lacet de
la caméra ignoré, axe vertical de l'image mal inversé.
"""

import math
import os

import cv2
import numpy as np
import pytest

from tapis.camera import CAMERAS, ModeleCamera, Montage, pixel_vers_sol, sol_vers_pixel
from tapis.reperes import (GrilleRedressee, ecart_angle_deg, normaliser_angle_deg,
                           pixel_carte_vers_table, pose_depuis_transformation,
                           robot_vers_table, table_vers_pixel_carte, table_vers_robot)

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
CAPS = [0.0, 30.0, 90.0, 180.0, -90.0, -137.5]


def test_angles():
    assert normaliser_angle_deg(180.0) == 180.0
    assert normaliser_angle_deg(-180.0) == 180.0
    assert normaliser_angle_deg(190.0) == pytest.approx(-170.0)
    assert ecart_angle_deg(-179.0, 179.0) == pytest.approx(2.0)


def test_carte_pixel_centre():
    # Pixel (0, 0) d'une carte à 4 mm/px : coin haut-gauche du tapis,
    # centre à 2 mm du bord gauche et 2 mm du bord haut (y = 1998).
    x, y = pixel_carte_vers_table(0, 0, 4.0)
    assert (x, y) == pytest.approx((2.0, 1998.0))
    u, v = table_vers_pixel_carte(1234.5, 678.9, 4.0)
    assert pixel_carte_vers_table(u, v, 4.0) == pytest.approx((1234.5, 678.9))


def test_grille_redressee():
    g = GrilleRedressee(100.0, 800.0, 4.0, 300, 400)
    X, Y = g.pixel_vers_robot(0, 0)
    assert (X, Y) == pytest.approx((102.0, 798.0))
    # La réduction garde les bords : centre du pixel (0, 0) à s/2 du bord.
    g2 = g.reduite(2)
    assert g2.pixel_vers_robot(0, 0) == pytest.approx((104.0, 796.0))


def test_robot_table():
    # Robot en (1000, 500) tourné de 90° : son avant (+X) pointe vers +y.
    x, y = robot_vers_table(100.0, 0.0, (1000.0, 500.0, 90.0))
    assert (x, y) == pytest.approx((1000.0, 600.0))
    # Sa gauche (+Y) pointe alors vers −x.
    x, y = robot_vers_table(0.0, 100.0, (1000.0, 500.0, 90.0))
    assert (x, y) == pytest.approx((900.0, 500.0))
    assert table_vers_robot(900.0, 500.0, (1000.0, 500.0, 90.0)) == pytest.approx((0.0, 100.0))


def test_axe_optique():
    # Inclinaison 45°, hauteur 230 : le centre de l'image vise le sol à
    # 230 mm devant l'aplomb de la caméra, dans la direction du lacet.
    cam = ModeleCamera.depuis_champ("test", 1281, 721, 70.0)
    m = Montage(hauteur_mm=230.0, inclinaison_deg=45.0, lacet_deg=30.0, x_mm=200.0, y_mm=50.0)
    X, Y, ok = pixel_vers_sol(cam, m, [640.0], [360.0])
    assert ok[0]
    assert (X[0], Y[0]) == pytest.approx((200 + 230 * math.cos(math.radians(30)),
                                          50 + 230 * math.sin(math.radians(30))), abs=1e-6)
    # Le haut de l'image regarde plus loin que le bas.
    X, Y, _ = pixel_vers_sol(cam, m, [640.0, 640.0], [100.0, 700.0])
    assert np.hypot(X[0] - 200, Y[0] - 50) > np.hypot(X[1] - 200, Y[1] - 50)
    # La droite de l'image est à droite du robot (Y plus petit), lacet nul.
    m0 = Montage(lacet_deg=0.0, x_mm=0.0, y_mm=0.0)
    X, Y, _ = pixel_vers_sol(cam, m0, [100.0, 1180.0], [360.0, 360.0])
    assert Y[0] > 0 > Y[1]


def test_camera_aller_retour_avec_distorsion():
    cam = ModeleCamera.depuis_champ("test", 1280, 720, 70.0)
    cam.distorsion = np.array([-0.2, 0.05, 0.001, -0.001, 0.0])
    m = Montage(hauteur_mm=250.0, inclinaison_deg=40.0, roulis_deg=3.0, lacet_deg=-20.0,
                x_mm=150.0, y_mm=-40.0)
    u = np.array([100.0, 640.0, 1100.0, 300.0])
    v = np.array([200.0, 360.0, 650.0, 600.0])
    X, Y, ok = pixel_vers_sol(cam, m, u, v)
    assert ok.all()
    u2, v2, devant = sol_vers_pixel(cam, m, X, Y)
    assert devant.all()
    assert np.allclose(u2, u, atol=1e-3) and np.allclose(v2, v, atol=1e-3)


@pytest.mark.parametrize("cap", CAPS)
def test_pose_depuis_transformation(cap):
    # On fabrique la transformation exacte redressée -> carte pour une pose
    # connue, puis on vérifie qu'on retrouve la pose.
    s = 4.0
    g = GrilleRedressee(240.0, 1100.0, s, 320, 550)
    pose = (1234.0, 765.0, cap)
    src = np.array([[0.0, 0.0], [300.0, 10.0], [20.0, 500.0]], np.float32)
    X, Y = g.pixel_vers_robot(src[:, 0], src[:, 1])
    x, y = robot_vers_table(X, Y, pose)
    u, v = table_vers_pixel_carte(x, y, s)
    M = cv2.getAffineTransform(src, np.stack([u, v], axis=1).astype(np.float32))
    xr, yr, tr = pose_depuis_transformation(M.astype(float), g, s)
    assert (xr, yr) == pytest.approx(pose[:2], abs=1e-2)
    assert ecart_angle_deg(tr, cap) == pytest.approx(0.0, abs=1e-3)


# --------------------------------------------------------------- bout en bout
POSES_CONNUES = [(1500.0, 1000.0, 0.0), (1500.0, 1000.0, 90.0), (1300.0, 1000.0, 180.0),
                 (1700.0, 1100.0, -90.0), (1100.0, 900.0, 37.5), (1900.0, 1200.0, -137.5)]


@pytest.fixture(scope="module")
def outils():
    chemin_hd = os.path.join(DONNEES, "carte_0.5mm.png")
    if not os.path.exists(chemin_hd):
        pytest.skip("Carte absente : lancer python -m scripts.etape1_preparer_carte --pdf ...")
    from tapis.carte import charger_carte_grille, charger_gris
    from tapis.simulation import SimulateurVue
    carte_hd = charger_gris(chemin_hd)
    carte_grille = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    return carte_hd, carte_grille, SimulateurVue


@pytest.mark.parametrize("lacet", [0.0, 180.0])
@pytest.mark.parametrize("pose", POSES_CONNUES)
def test_bout_en_bout(outils, pose, lacet):
    """Vue simulée à une pose connue, estimation de départ exacte :
    l'erreur doit être sub-millimétrique, sans biais de signe ni de 90°.
    Caméra décalée du centre du robot (x = 200, y = −30) pour vérifier
    que le décalage est bien pris en compte."""
    from tapis.localisation import Localisateur
    carte_hd, carte_grille, SimulateurVue = outils
    cam = CAMERAS["ludovic_ov9281"]()
    m = Montage(lacet_deg=lacet, x_mm=200.0, y_mm=-30.0)
    sim = SimulateurVue(carte_hd, 0.5, cam, m)
    loc = Localisateur(carte_grille, cam, m, dossier_cache=DONNEES)
    r = loc.localiser(sim.rendre(pose), pose)
    assert r.succes, r.raison
    assert math.hypot(r.pose[0] - pose[0], r.pose[1] - pose[1]) < 2.0, r.pose
    assert abs(ecart_angle_deg(r.pose[2], pose[2])) < 0.2, r.pose
