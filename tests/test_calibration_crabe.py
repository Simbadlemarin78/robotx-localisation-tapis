"""Mesure du glissement en crabe par la calibration (scripts/calibrer_en_roulant.py),
sur une séquence fabriquée dont on connaît la réponse : pas d'images, seulement
les poses que la caméra aurait mesurées et les vitesses que l'Arduino aurait renvoyées."""

import math

import numpy as np
import pytest

from scripts.calibrer_en_roulant import (PHASES, PHASES_CRABE, crabe_prevu, geometrie, mesurer_crabe,
                                         phases_manquantes)
from scripts.enregistrer_calibration import sequence
from tapis.camera import Montage
from tapis.config_cameras import CameraRobot
from tapis.pilotage import integrer

PERIODE = 0.02


def rouler(glissement_crabe=0.21, derive=0.07, rotation_par_mm=0.003, crabe=True):
    """Joue la séquence de calibration avec un robot qui glisse en crabe :
    il ne fait que (1 − glissement_crabe) du crabe que l'Arduino croit faire,
    avance un peu en même temps (derive, par mm de crabe demandé) et tourne
    (rotation_par_mm, degrés par mm de crabe demandé).
    Renvoie (meta, vitesses, {phase: [(t, pose vraie)]})."""
    pose, t, vitesses, phases, vues = (1500.0, 1000.0, 0.0), 0.0, [], [], []
    for nom, vx, vy, w, duree in sequence():
        if not crabe and nom in PHASES_CRABE:
            continue
        phases.append({"nom": nom, "debut": t})
        for k in range(int(round(duree / PERIODE))):
            vrai = (vx + derive * vy, vy * (1 - glissement_crabe), w + math.radians(rotation_par_mm) * vy)
            pose = integrer(pose, *vrai, PERIODE)
            t += PERIODE
            vitesses.append((t, vx, vy, w))
            if k % 8 == 0:
                vues.append((t, nom, pose))
        phases[-1]["fin"] = t
    meta = {"phases": phases}
    if crabe:
        meta["phases_prevues"] = [p[0] for p in sequence()]
    return meta, np.array(vitesses), vues


def poses_camera(vues, montage):
    """Ce que tapis.calibration.pose_camera donnerait pour chaque pose du robot."""
    sortie = []
    for t, phase, (x, y, cap) in vues:
        c, s = math.cos(math.radians(cap)), math.sin(math.radians(cap))
        sortie.append((t, phase, {"x": x + c * montage.x_mm - s * montage.y_mm,
                                  "y": y + s * montage.x_mm + c * montage.y_mm,
                                  "hauteur": montage.hauteur_mm, "inclinaison": montage.inclinaison_deg,
                                  "roulis": montage.roulis_deg, "direction": cap + montage.lacet_deg,
                                  "residu_px": 0.5}))
    return sortie


AVANT = CameraRobot("avant", 1, "pi_camera_3", Montage(hauteur_mm=156, inclinaison_deg=30.5, roulis_deg=0.0,
                                                       lacet_deg=0.0, x_mm=120.0, y_mm=20.0))
ARRIERE = CameraRobot("arriere", 0, "pi_camera_3", Montage(hauteur_mm=157, inclinaison_deg=22.1, roulis_deg=0.0,
                                                           lacet_deg=180.0, x_mm=-110.0, y_mm=-15.0))


def test_la_sequence_finit_par_un_aller_retour_en_crabe():
    noms = [p[0] for p in sequence()]
    assert tuple(noms) == PHASES + PHASES_CRABE
    gauche, droite = [p for p in sequence() if p[0].startswith("crabe")]
    assert gauche[1] == droite[1] == 0 and gauche[3] == droite[3] == 0      # ni avance ni rotation demandées
    assert gauche[2] > 0 > droite[2] and gauche[2] * gauche[4] == pytest.approx(-droite[2] * droite[4])


@pytest.mark.parametrize("glissement", [0.21, 0.10, 0.0])
def test_facteur_de_crabe_retrouve(glissement):
    meta, vitesses, vues = rouler(glissement)
    assert crabe_prevu(meta) and phases_manquantes(meta) == []
    resultats = {cam.nom: geometrie(poses_camera(vues, cam.montage), meta["phases"]) for cam in (AVANT, ARRIERE)}
    for cam in (AVANT, ARRIERE):                # le montage est retrouvé malgré les phases en plus
        g = resultats[cam.nom]
        assert (g["x_mm"], g["y_mm"]) == pytest.approx((cam.montage.x_mm, cam.montage.y_mm), abs=1.0)
    r = mesurer_crabe(meta, vitesses, [AVANT, ARRIERE], resultats)
    assert r["crabe_prevu"] and len(r["mesures_crabe"]) == 4               # 2 caméras × 2 sens
    assert r["mesures_crabe"] == pytest.approx([1 - glissement] * 4, abs=0.005)
    assert r["facteur_crabe"] == pytest.approx(1 - glissement, abs=0.005)
    assert r["crabe_gauche_arduino_mm"] == pytest.approx(400.0, abs=1.0)
    assert r["crabe_droite_arduino_mm"] == pytest.approx(400.0, abs=1.0)
    assert r["derive_avant_crabe"] == pytest.approx(0.07, abs=0.01)        # avance parasite, pour information
    assert r["rotation_crabe_deg"] == pytest.approx(1.2, abs=0.1)          # 0,003°/mm × 400 mm


def test_ancien_essai_sans_crabe():
    """Un essai enregistré avant l'aller-retour en crabe se calcule comme avant."""
    meta, vitesses, vues = rouler(crabe=False)
    assert not crabe_prevu(meta) and phases_manquantes(meta) == []
    g = geometrie(poses_camera(vues, AVANT.montage), meta["phases"])
    assert g["crabe_gauche_mesure_mm"] is None and g["avance_mesuree_mm"] == pytest.approx(500.0, abs=1.0)
    r = mesurer_crabe(meta, vitesses, [AVANT], {"avant": g})
    assert not r["crabe_prevu"] and r["facteur_crabe"] is None and r["mesures_crabe"] == []


def test_arrets_du_crabe_pas_vus():
    """Caméras qui perdent le tapis pendant le crabe : pas de facteur, pas d'erreur."""
    meta, vitesses, vues = rouler()
    vues = [v for v in vues if v[1] not in ("arret4", "arret5")]
    resultats = {"avant": geometrie(poses_camera(vues, AVANT.montage), meta["phases"])}
    r = mesurer_crabe(meta, vitesses, [AVANT], resultats)
    assert r["crabe_prevu"] and r["facteur_crabe"] is None and r["mesures_crabe"] == []


def test_le_crabe_ne_change_pas_le_montage_des_cameras():
    """Les images de l'aller-retour en crabe ne servent qu'au crabe : même si
    elles sont mauvaises, hauteur, inclinaison et nombre d'images du montage
    sont ceux des 7 premières phases."""
    meta, _, vues = rouler()
    poses = poses_camera(vues, AVANT.montage)
    sans = geometrie([p for p in poses if p[1] not in PHASES_CRABE], meta["phases"])
    for _, phase, p in poses:
        if phase in PHASES_CRABE:
            p.update(hauteur=p["hauteur"] + 60.0, inclinaison=p["inclinaison"] + 5.0, residu_px=9.0)
    avec = geometrie(poses, meta["phases"])
    for k in ("images", "residu_px_median", "hauteur", "hauteur_p5_p95", "inclinaison", "inclinaison_p5_p95",
              "roulis", "lacet", "x_mm", "y_mm", "avance_mesuree_mm", "recul_mesure_mm", "rotation_mesuree_deg"):
        assert avec[k] == sans[k], k
    assert avec["crabe_gauche_mesure_mm"] == pytest.approx(0.79 * 400, abs=2.0)
    assert sans["crabe_gauche_mesure_mm"] is None
