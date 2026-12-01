"""
Les 4 tags ArUco imprimés sur le tapis : une mire gratuite, à position connue.

Dictionnaire DICT_4X4_50, 100 mm de côté, positions de la carte officielle
(lues sur table_FINALE_1.0.pdf et vérifiées sur donnees/carte_1mm.png) :
  20 : (600, 1400)   21 : (2400, 1400)   22 : (600, 600)   23 : (2400, 600)

Un seul tag vu suffit à calculer la position 3D complète de la caméra
au-dessus de la table (cv2.solvePnP sur ses 4 coins), sans rien savoir du
montage : hauteur, inclinaison, roulis, direction regardée, et même si la
caméra est montée à l'envers. Sert à :
  - scripts/mesurer_tags.py : mesurer un montage sur une vidéo ;
  - scripts/calibrer_en_roulant.py : point de départ de la calibration
    (tapis/amorcage.py), pour un robot dont on ne sait rien.
"""

import math

import cv2
import numpy as np

CENTRES = {20: (600.0, 1400.0), 21: (2400.0, 1400.0), 22: (600.0, 600.0), 23: (2400.0, 600.0)}
COTE_MM = 100.0
COTE_MIN_PX = 30.0       # côté moyen minimal d'un tag dans l'image (en dessous : trop imprécis)
RESIDU_MAX_PX = 2.0      # au-delà : coins mal détectés ou pose ambiguë, image ignorée


def coins_table(identifiant):
    """Coins dans l'ordre renvoyé par le détecteur (haut-gauche, haut-droite,
    bas-droite, bas-gauche, vus de dessus sur la carte), z = 0."""
    cx, cy = CENTRES[identifiant]
    d = COTE_MM / 2
    return np.array([[cx - d, cy + d, 0], [cx + d, cy + d, 0],
                     [cx + d, cy - d, 0], [cx - d, cy - d, 0]], np.float64)


def detecteur():
    aruco = cv2.aruco
    return aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_4X4_50), aruco.DetectorParameters())


def pose_par_tags(gris, K, D, det=None, cote_min_px=COTE_MIN_PX):
    """Position de la caméra au-dessus de la table d'après les tags vus dans
    l'image (niveaux de gris). Renvoie None si aucun tag exploitable, sinon
    un dict :
      x, y, hauteur (mm) : centre optique, repère table ;
      direction : cap sur la table de l'axe optique projeté au sol (°) ;
      inclinaison : axe optique sous l'horizontale (°) ;
      roulis : même convention que Montage.roulis_deg, calculé pour l'image
               remise à l'endroit ;
      renversee : True si l'image est à l'envers (caméra montée tête en bas
                  et image pas encore tournée) ;
      residu_px, tags, cote_px.
    Retourner l'image de 180° revient à changer le signe des axes x et y de
    la caméra (le point principal est au centre de l'image) : la position et
    l'axe optique ne changent pas, seul le « haut » de l'image s'inverse."""
    det = det or detecteur()
    coins, ids, _ = det.detectMarkers(gris)
    if ids is None:
        return None
    vus, cotes = [], []
    for k, t in enumerate(ids.ravel()):
        if int(t) not in CENTRES:
            continue
        c = cv2.arcLength(coins[k].reshape(4, 2).astype(np.float32), True) / 4
        if c >= cote_min_px:
            vus.append(k)
            cotes.append(c)
    if not vus:
        return None
    obj = np.vstack([coins_table(int(ids.ravel()[k])) for k in vus])
    img = np.vstack([coins[k].reshape(4, 2) for k in vus]).astype(np.float64)
    K, D = np.asarray(K, float), np.ravel(D).astype(float)
    methode = cv2.SOLVEPNP_IPPE if len(vus) == 1 else cv2.SOLVEPNP_SQPNP
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=methode)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    residu = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    if residu > RESIDU_MAX_PX:
        return None
    R, _ = cv2.Rodrigues(rvec)
    C = (-R.T @ tvec).ravel()                        # centre optique, repère table
    if C[2] <= 0:
        return None
    axe = R.T @ np.array([0.0, 0.0, 1.0])            # axe optique, repère table
    x_cam = R.T @ np.array([1.0, 0.0, 0.0])
    y_cam = R.T @ np.array([0.0, 1.0, 0.0])          # « bas » de l'image, repère table
    # Caméra à l'endroit : le bas de l'image regarde vers le sol (y_cam vers le bas).
    renversee = bool(y_cam[2] > 0)
    if renversee:
        x_cam = -x_cam
    return {"x": float(C[0]), "y": float(C[1]), "hauteur": float(C[2]),
            "direction": math.degrees(math.atan2(axe[1], axe[0])),
            "inclinaison": math.degrees(math.asin(float(np.clip(-axe[2], -1.0, 1.0)))),
            "roulis": math.degrees(math.asin(float(np.clip(-x_cam[2] / math.sqrt(max(1e-12, 1.0 - axe[2] ** 2)),
                                                           -1.0, 1.0)))),
            "renversee": renversee, "residu_px": residu,
            "tags": [int(ids.ravel()[k]) for k in vus], "cote_px": float(np.mean(cotes))}
