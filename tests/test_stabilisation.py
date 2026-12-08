"""Stabilisation logicielle des caméras (tapis/stabilisation.py).

Lancer : python -m pytest -q tests/test_stabilisation.py
Le test « bout en bout » a besoin de la carte ; sans elle, il est sauté.
"""

import dataclasses
import math
import os
import random

import numpy as np
import pytest

from tapis.camera import Montage
from tapis.reperes import robot_vers_table
from tapis.stabilisation import Stabilisateur, rigide_pondere

DONNEES = os.path.join(os.path.dirname(__file__), "..", "donnees")
MONTAGE = Montage(hauteur_mm=340, inclinaison_deg=33.0, roulis_deg=2.5, lacet_deg=4.4, x_mm=145, y_mm=-12)
POSE = (1200.0, 800.0, 30.0)


def points_vus(montage_vrai, n=40, graine=1, bruit_mm=1.0):
    """Points du sol vus par une caméra montée comme montage_vrai, mais remis
    au sol avec MONTAGE (ce que fait le redressement) ; et leur vraie place sur
    la table quand le robot est à POSE."""
    rng = np.random.default_rng(graine)
    d = rng.uniform(250, 1300, n)
    a = np.radians(rng.uniform(-30, 30, n))
    G = np.stack([MONTAGE.x_mm + d * np.cos(a), MONTAGE.y_mm + d * np.sin(a)], axis=1)
    vrai = Stabilisateur(montage_vrai, 854, 4)
    suppose = Stabilisateur(MONTAGE, 854, 4)
    P = suppose.sol(vrai.rayons(G), 0.0, 0.0) + rng.normal(0, bruit_mm, (n, 2))
    x, y = robot_vers_table(G[:, 0], G[:, 1], POSE)
    return P, np.stack([x, y], axis=1)


def erreur(pose):
    return math.hypot(pose[0] - POSE[0], pose[1] - POSE[1])


def test_rotation_comme_le_montage():
    rng = random.Random(3)
    for _ in range(20):
        m = Montage(hauteur_mm=330, inclinaison_deg=rng.uniform(20, 45), roulis_deg=rng.uniform(-5, 5),
                    lacet_deg=rng.choice([0.0, 4.4, 178.4]), x_mm=140, y_mm=-10)
        di, dr = rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05)
        m2 = dataclasses.replace(m, inclinaison_deg=m.inclinaison_deg + math.degrees(di),
                                 roulis_deg=m.roulis_deg + math.degrees(dr))
        assert np.allclose(Stabilisateur(m, 854, 4).rotation(di, dr), m2.rotation_camera_vers_robot(), atol=1e-12)


@pytest.mark.parametrize("di, dr", [(1.0, 0.0), (-1.5, 0.8), (0.7, -1.2)])
def test_camera_penchee_corrigee(di, dr):
    vrai = dataclasses.replace(MONTAGE, inclinaison_deg=MONTAGE.inclinaison_deg + di, roulis_deg=MONTAGE.roulis_deg + dr)
    P, T = points_vus(vrai)
    R, t = rigide_pondere(P, T, np.ones(len(P)))
    assert math.hypot(t[0] - POSE[0], t[1] - POSE[1]) > 20.0       # sans correction : plusieurs cm
    st = Stabilisateur(MONTAGE, 854, 4).estimer(P, T)
    assert st.appliquee and st.mesuree
    assert st.inclinaison_deg == pytest.approx(di, abs=0.1)
    assert st.roulis_deg == pytest.approx(dr, abs=0.15)
    assert erreur(st.pose) < 3.0


def test_montage_juste_pas_de_correction_inventee():
    P, T = points_vus(MONTAGE, bruit_mm=1.5)
    st = Stabilisateur(MONTAGE, 854, 4).estimer(P, T)
    assert abs(st.inclinaison_deg) < 0.1 and abs(st.roulis_deg) < 0.1
    assert erreur(st.pose) < 2.0


def test_peu_de_points_garde_la_correction_precedente():
    vrai = dataclasses.replace(MONTAGE, inclinaison_deg=MONTAGE.inclinaison_deg + 1.0)
    P, T = points_vus(vrai)
    s = Stabilisateur(MONTAGE, 854, 4)
    s.image_suivante()
    assert not s.estimer(P[:5], T[:5]).appliquee                   # rien de mesuré avant : pas de correction
    st = s.estimer(P, T)
    s.retenir(st)
    s.image_suivante()
    st2 = s.estimer(P[:5], T[:5])                                   # image suivante, 5 points seulement
    assert st2.appliquee and not st2.mesuree
    assert st2.inclinaison_deg == pytest.approx(st.inclinaison_deg)
    assert erreur(st2.pose) < 5.0


def test_bout_en_bout_camera_penchee():
    """Vue simulée d'une caméra qui plonge de 1° de plus que son montage :
    ~50 mm d'erreur sans stabilisation, quelques mm avec."""
    chemin_hd = os.path.join(DONNEES, "carte_0.5mm.png")
    if not os.path.exists(chemin_hd):
        pytest.skip("Carte absente : lancer python -m scripts.etape1_preparer_carte --pdf ...")
    from tapis.camera import CAMERAS
    from tapis.carte import charger_carte_grille, charger_gris
    from tapis.localisation import Localisateur
    from tapis.simulation import SimulateurVue
    cam = CAMERAS["ludovic_ov9281"]()
    m = Montage(x_mm=200.0, y_mm=-30.0)
    sim = SimulateurVue(charger_gris(chemin_hd), 0.5, cam, dataclasses.replace(m, inclinaison_deg=m.inclinaison_deg + 1.0))
    carte = charger_carte_grille(os.path.join(DONNEES, "carte_1mm.png"))
    pose = (1300.0, 1000.0, 180.0)
    image = sim.rendre(pose)
    sans = Localisateur(carte, cam, m, dossier_cache=DONNEES, stabilisation=False).localiser(image, pose)
    avec = Localisateur(carte, cam, m, dossier_cache=DONNEES, stabilisation=True).localiser(image, pose)
    assert sans.succes and avec.succes
    assert math.hypot(sans.pose[0] - pose[0], sans.pose[1] - pose[1]) > 15.0
    assert math.hypot(avec.pose[0] - pose[0], avec.pose[1] - pose[1]) < 4.0
    assert avec.stabilisation.inclinaison_deg == pytest.approx(1.0, abs=0.15)
