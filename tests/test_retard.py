"""Mesure du retard d'une caméra sur un essai (tapis/retard.py), sur des données synthétiques."""

import math
import random

import numpy as np
import pytest

from tapis.retard import retard_camera, trajectoire_odometrie

PHASES = [("arret0", 0, 0, 1.5), ("avance", 100, 0, 5.0), ("arret1", 0, 0, 1.5), ("rotation", 0, 0.4, 15.7),
          ("arret2", 0, 0, 1.5), ("recul", -100, 0, 5.0), ("arret3", 0, 0, 1.5)]


def essai_synthetique(retard, bruit_mm=1.0, bruit_deg=0.1, graine=0):
    """Vitesses (rampes de 500 mm/s² et 4 rad/s²) toutes les 20 ms, et poses
    vues par une caméra à 6 images/s, montrant le robot `retard` s plus tôt."""
    rng = random.Random(graine)
    t, v, w, vit, phases = 0.0, 0.0, 0.0, [], []
    for nom, vc, wc, duree in PHASES:
        phases.append({"nom": nom, "debut": t, "fin": t + duree})
        while t < phases[-1]["fin"]:
            v += max(-10.0, min(10.0, vc - v))
            w += max(-0.08, min(0.08, wc - w))
            t += 0.02
            vit.append((t, v, 0.0, w))
    vit = np.array(vit)
    to, xo, yo, co = trajectoire_odometrie(vit, 0.0)
    mesures = []
    for ti in np.arange(0.1, t - 0.1, 1 / 6):
        tv = ti - retard
        x, y, c = np.interp(tv, to, xo), np.interp(tv, to, yo), math.degrees(np.interp(tv, to, co))
        nom = [p["nom"] for p in phases if p["debut"] <= ti][-1]
        mesures.append((ti, nom, (1500 + x + rng.gauss(0, bruit_mm), 1000 + y + rng.gauss(0, bruit_mm),
                                  c + rng.gauss(0, bruit_deg))))
    return mesures, vit, phases


@pytest.mark.parametrize("retard", [0.0, 0.06, 0.12])
def test_retard_retrouve(retard):
    mesures, vit, phases = essai_synthetique(retard)
    estime, segments = retard_camera(mesures, vit, phases)
    assert estime == pytest.approx(retard, abs=0.02)
    assert all(s.fiable for s in segments)
