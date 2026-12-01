"""Outils de calibration (tapis/calibration.py) sur des données synthétiques à réponse connue."""

import math

import numpy as np
import pytest

from tapis.calibration import cercle, deroule_deg, pose_camera
from tapis.camera import CAMERAS, Montage, sol_vers_pixel
from tapis.reperes import robot_vers_table


def test_cercle():
    a = np.linspace(0, 2 * math.pi, 50, endpoint=False)
    pts = np.column_stack([1980 + 128 * np.cos(a), 1000 + 128 * np.sin(a)])
    pts += np.random.default_rng(0).normal(0, 0.5, pts.shape)
    cx, cy, r = cercle(pts)
    assert (cx, cy, r) == pytest.approx((1980, 1000, 128), abs=0.3)


def test_deroule():
    d = deroule_deg([170, -175, -160, 10, 175, -170])
    assert np.all(np.diff(d) > 0) and d[-1] - d[0] == pytest.approx(380)


@pytest.mark.parametrize("roulis", [0.8, -0.6])
def test_pose_camera_retrouve_le_montage(roulis):
    cam = CAMERAS["pi_camera_3"]().redimensionnee(1152, 648)
    m = Montage(hauteur_mm=342, inclinaison_deg=31.3, roulis_deg=roulis, lacet_deg=0.0, x_mm=0.0, y_mm=0.0)
    robot = (1000.0, 800.0, 30.0)
    X, Y = np.meshgrid(np.linspace(400, 1400, 12), np.linspace(-500, 500, 12))
    u, v, devant = sol_vers_pixel(cam, m, X.ravel(), Y.ravel())
    dans = devant & (u >= 0) & (u < 1152) & (v >= 0) & (v < 648)
    x, y = robot_vers_table(X.ravel()[dans], Y.ravel()[dans], robot)
    obj = np.column_stack([x, y, np.zeros(dans.sum())])
    img = np.column_stack([u[dans], v[dans]])
    p = pose_camera(obj, img, cam.K, np.zeros(5))
    assert p["hauteur"] == pytest.approx(342, abs=0.01)
    assert p["inclinaison"] == pytest.approx(31.3, abs=1e-3)
    assert p["roulis"] == pytest.approx(roulis, abs=1e-3)       # même signe que Montage.roulis_deg
    assert p["direction"] == pytest.approx(30.0, abs=1e-3)      # cap du robot + lacet
    assert (p["x"], p["y"]) == pytest.approx(robot[:2], abs=0.01)
