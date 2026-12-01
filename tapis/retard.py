"""
Retard des caméras par rapport à l'odométrie, mesuré sur un essai enregistré
(scripts/enregistrer_calibration.py : images.csv, vitesses.csv, sequence.json).

Une image datée t montre en fait le robot là où il était à t − retard. On
compare donc la trajectoire vue par la caméra à celle que donnent les
vitesses de l'Arduino (intégrées), décalée de « retard » : le bon retard est
celui pour lequel les deux se superposent le mieux.

- En translation (phases arret0 + avance + arret1, et arret2 + recul + arret3) :
  pour chaque retard essayé, similitude (rotation, translation, échelle) entre
  les positions de l'odométrie à t − retard et celles de la caméra à t ; le
  résidu est minimal au bon retard. La similitude absorbe l'erreur de pose de
  départ (le robot est posé à quelques cm et degrés près) et le facteur des
  roues. Ce sont les démarrages et les arrêts qui fixent le retard : à
  vitesse constante, un retard ressemble à un décalage de départ, mais les
  arrêts avant et après, eux, ne bougent pas.
- En rotation (arret1 + rotation + arret2) : cap caméra = a + k × cap odométrie
  à t − retard, même principe.

Un retard positif veut dire : l'image est plus vieille que l'heure qu'on lui
donne. Avec l'heure de réception (ancien tapis/flux.py), on s'attend à
50–100 ms ; avec l'heure du capteur (SensorTimestamp), à quelques ms.
Les vitesses de l'Arduino arrivent elles-mêmes avec ~10 ms de retard (envoi
toutes les 20 ms + liaison série) : le chiffre mesuré est le retard de la
caméra MOINS celui de l'odométrie, c'est exactement ce qu'il faut corriger
pour que les deux concordent.
"""

import math
from dataclasses import dataclass, field

import numpy as np

RETARDS_ESSAYES = np.arange(-0.15, 0.3001, 0.002)
IMAGES_MIN_SEGMENT = 8


def trajectoire_odometrie(vitesses, t_debut=None):
    """vitesses : N×4 (t, vx, vy, w) en repère robot (mm/s, rad/s), chaque
    vitesse valant jusqu'à la ligne suivante. Renvoie (t, x, y, cap_rad) avec
    le cap « déroulé » (pas de saut à ±180°), départ (0, 0, 0)."""
    v = np.asarray(vitesses, float)
    if t_debut is not None:
        v = v[v[:, 0] >= t_debut - 1.0]
    t = v[:, 0]
    x, y, c = [0.0], [0.0], [0.0]
    for k in range(1, len(v)):
        dt = t[k] - t[k - 1]
        vx, vy, w = v[k - 1, 1:4]
        cm = c[-1] + 0.5 * w * dt
        x.append(x[-1] + (vx * math.cos(cm) - vy * math.sin(cm)) * dt)
        y.append(y[-1] + (vx * math.sin(cm) + vy * math.cos(cm)) * dt)
        c.append(c[-1] + w * dt)
    return t, np.array(x), np.array(y), np.array(c)


def _similitude_residu(a, b):
    """Résidu RMS (mm) de la meilleure similitude envoyant les points a sur b (N×2)."""
    ca, cb = a.mean(0), b.mean(0)
    A, B = a - ca, b - cb
    H = A.T @ B
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, d])
    R = Vt.T @ D @ U.T
    va = (A ** 2).sum()
    s = (S * np.diag(D)).sum() / va if va > 1e-9 else 1.0
    r = B - s * A @ R.T
    return float(np.sqrt((r ** 2).sum(1).mean())), float(s)


@dataclass
class Segment:
    nom: str
    type: str                      # "translation" ou "rotation"
    n_images: int
    retard_s: float = float("nan")
    residu: float = float("nan")    # mm (translation) ou degrés (rotation), au meilleur retard
    residu_sans_retard: float = float("nan")
    echelle: float = float("nan")   # facteur des roues vu par la caméra
    courbe: list = field(default_factory=list)   # (retard, résidu)
    fiable: bool = False


def _meilleur(retards, residus):
    k = int(np.argmin(residus))
    # Affinage parabolique autour du minimum.
    if 0 < k < len(retards) - 1:
        y0, y1, y2 = residus[k - 1], residus[k], residus[k + 1]
        den = y0 - 2 * y1 + y2
        if den > 1e-12:
            return float(retards[k] + 0.5 * (y0 - y2) / den * (retards[1] - retards[0])), k
    return float(retards[k]), k


def retard_translation(t_img, xy_img, odo, retards=RETARDS_ESSAYES, nom="translation"):
    t_o, x_o, y_o, _ = odo
    seg = Segment(nom, "translation", len(t_img))
    if len(t_img) < IMAGES_MIN_SEGMENT:
        return seg
    res, ech = [], []
    for r in retards:
        a = np.stack([np.interp(t_img - r, t_o, x_o), np.interp(t_img - r, t_o, y_o)], 1)
        e, s = _similitude_residu(a, xy_img)
        res.append(e)
        ech.append(s)
    res = np.array(res)
    seg.retard_s, k = _meilleur(retards, res)
    seg.residu, seg.echelle = float(res[k]), float(ech[k])
    seg.residu_sans_retard = float(np.interp(0.0, retards, res))
    seg.courbe = [(float(r), float(e)) for r, e in zip(retards, res)]
    # Fiable si le minimum est net (pas au bord de la plage) et le trajet assez long.
    longueur = float(np.ptp(xy_img[:, 0]) + np.ptp(xy_img[:, 1]))
    seg.fiable = 0 < k < len(retards) - 1 and longueur > 100.0
    return seg


def retard_rotation(t_img, cap_img_deg, odo, retards=RETARDS_ESSAYES, nom="rotation"):
    t_o, _, _, c_o = odo
    seg = Segment(nom, "rotation", len(t_img))
    if len(t_img) < IMAGES_MIN_SEGMENT:
        return seg
    cap = np.degrees(np.unwrap(np.radians(cap_img_deg)))
    res, ech = [], []
    for r in retards:
        a = np.degrees(np.interp(t_img - r, t_o, c_o))
        M = np.stack([np.ones_like(a), a], 1)
        coef, *_ = np.linalg.lstsq(M, cap, rcond=None)
        e = cap - M @ coef
        res.append(float(np.sqrt((e ** 2).mean())))
        ech.append(float(coef[1]))
    res = np.array(res)
    seg.retard_s, k = _meilleur(retards, res)
    seg.residu, seg.echelle = float(res[k]), float(ech[k])
    seg.residu_sans_retard = float(np.interp(0.0, retards, res))
    seg.courbe = [(float(r), float(e)) for r, e in zip(retards, res)]
    seg.fiable = 0 < k < len(retards) - 1 and float(np.ptp(cap)) > 30.0
    return seg


# Phases de la séquence de calibration regroupées en segments (un mouvement
# encadré de ses deux arrêts).
SEGMENTS = (("avance", "translation", ("arret0", "avance", "arret1")),
            ("rotation", "rotation", ("arret1", "rotation", "arret2")),
            ("recul", "translation", ("arret2", "recul", "arret3")))


def retard_camera(mesures, vitesses, phases):
    """mesures : liste de (t, phase, (x, y, cap°)) — pose du ROBOT vue par une
    caméra ; vitesses : N×4 ; phases : liste de dicts (nom, debut, fin).
    Renvoie (retard retenu en s ou None, liste de Segment)."""
    if not mesures:
        return None, []
    debut = min(float(p["debut"]) for p in phases) if phases else None
    odo = trajectoire_odometrie(vitesses, debut)
    t = np.array([m[0] for m in mesures], float)
    ph = np.array([m[1] for m in mesures])
    P = np.array([m[2] for m in mesures], float)
    segments = []
    for nom, typ, noms in SEGMENTS:
        sel = np.isin(ph, noms)
        if typ == "translation":
            segments.append(retard_translation(t[sel], P[sel, :2], odo, nom=nom))
        else:
            segments.append(retard_rotation(t[sel], P[sel, 2], odo, nom=nom))
    bons = [s for s in segments if s.fiable]
    if not bons:
        return None, segments
    # Moyenne pondérée par le nombre d'images.
    poids = np.array([s.n_images for s in bons], float)
    return float(np.sum(poids * [s.retard_s for s in bons]) / poids.sum()), segments
