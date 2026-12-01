"""
Modèle de caméra (intrinsèques + distorsion) et montage sur le robot
(extrinsèques). Sert au redressement et au simulateur.

Repère CAMÉRA (convention OpenCV) : x vers la droite de l'image, y vers le
bas de l'image, z le long de l'axe optique (vers ce que la caméra regarde).

Montage, en repère robot (voir reperes.py) :
  - position (X, Y) de l'aplomb de la caméra et hauteur au-dessus du sol ;
  - lacet : direction regardée, 0° = vers l'avant du robot (+X),
    positif vers la gauche ;
  - inclinaison : angle de l'axe optique SOUS l'horizontale (45° chez Ludovic) ;
  - roulis : rotation autour de l'axe optique, positif dans le sens horaire
    vu depuis l'arrière de la caméra (l'image tourne alors dans le sens
    trigonométrique). À calibrer (étape 4), 0 par défaut.
"""

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class ModeleCamera:
    nom: str
    largeur: int
    hauteur: int
    K: np.ndarray                                   # matrice 3x3 des intrinsèques
    distorsion: np.ndarray = field(default_factory=lambda: np.zeros(5))
    global_shutter: bool = True

    @staticmethod
    def depuis_champ(nom, largeur, hauteur, champ_vertical_deg, global_shutter=True):
        """Caméra sténopé à pixels carrés, définie par son champ vertical."""
        f = (hauteur / 2.0) / math.tan(math.radians(champ_vertical_deg) / 2.0)
        K = np.array([[f, 0.0, (largeur - 1) / 2.0],
                      [0.0, f, (hauteur - 1) / 2.0],
                      [0.0, 0.0, 1.0]])
        return ModeleCamera(nom, largeur, hauteur, K, global_shutter=global_shutter)

    @staticmethod
    def depuis_champ_horizontal(nom, largeur, hauteur, champ_horizontal_deg, global_shutter=True):
        """Caméra sténopé à pixels carrés, définie par son champ horizontal
        (c'est le champ que donnent les fiches Raspberry Pi)."""
        f = (largeur / 2.0) / math.tan(math.radians(champ_horizontal_deg) / 2.0)
        vertical = math.degrees(2 * math.atan((hauteur / 2.0) / f))
        return ModeleCamera.depuis_champ(nom, largeur, hauteur, vertical, global_shutter)

    @staticmethod
    def depuis_fichier(chemin):
        """Caméra calibrée (fichier écrit par scripts/calibrer_damier.py)."""
        import json
        with open(chemin) as f:
            d = json.load(f)
        return ModeleCamera(d["nom"], int(d["largeur"]), int(d["hauteur"]),
                            np.array(d["K"], dtype=float), np.array(d["distorsion"], dtype=float),
                            global_shutter=bool(d.get("global_shutter", False)))

    def sauver(self, chemin, **extra):
        import json
        with open(chemin, "w") as f:
            json.dump({"nom": self.nom, "largeur": self.largeur, "hauteur": self.hauteur,
                       "K": self.K.tolist(), "distorsion": np.ravel(self.distorsion).tolist(),
                       "global_shutter": self.global_shutter,
                       "champs_deg": self.champs_deg(), **extra}, f, indent=1)

    def redimensionnee(self, largeur, hauteur):
        """Même caméra vue à une autre résolution (même champ, même mode
        capteur) : K est mis à l'échelle, la distorsion ne change pas."""
        sx, sy = largeur / self.largeur, hauteur / self.hauteur
        K = self.K.copy()
        K[0, 0] *= sx; K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
        K[1, 1] *= sy; K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
        return ModeleCamera(self.nom, largeur, hauteur, K, self.distorsion.copy(), self.global_shutter)

    def champs_deg(self):
        fx, fy = self.K[0, 0], self.K[1, 1]
        return (math.degrees(2 * math.atan(self.largeur / 2 / fx)),
                math.degrees(2 * math.atan(self.hauteur / 2 / fy)))


# Caméras connues. Les champs sont ceux des fiches techniques ; la vraie
# matrice K viendra de la calibration au damier (étape 4).
CAMERAS = {
    # Montage de Ludovic : OV9281 en 720p, champ vertical 70° (Discord).
    # Pixels carrés supposés -> champ horizontal ~102°.
    "ludovic_ov9281": lambda: ModeleCamera.depuis_champ(
        "ludovic_ov9281", 1280, 720, 70.0, global_shutter=True),
    # Raspberry Pi Camera v2 (IMX219), mode 1640x1232 (pleine image, binning 2x2),
    # champ 62,2° x 48,8°, obturateur roulant.
    "pi_camera_v2": lambda: ModeleCamera.depuis_champ(
        "pi_camera_v2", 1640, 1232, 48.8, global_shutter=False),
    # Raspberry Pi Camera Module 3 (IMX708), mode 2304x1296 (pleine image,
    # binning 2x2, 56 i/s max), obturateur roulant, mise au point motorisée.
    # Standard : 66° horizontal (fiche) -> 40,1° vertical en 16:9 ; vérifié
    # sur la vidéo Blender (calibration sur le tapis : 40,3°).
    "pi_camera_3": lambda: ModeleCamera.depuis_champ_horizontal(
        "pi_camera_3", 2304, 1296, 66.0, global_shutter=False),
    # Grand angle : 102° horizontal, forte distorsion -> calibrer au damier
    # avant usage (le modèle sténopé seul est faux sur les bords).
    "pi_camera_3_wide": lambda: ModeleCamera.depuis_champ_horizontal(
        "pi_camera_3_wide", 2304, 1296, 102.0, global_shutter=False),
}


def charger_camera(nom_ou_fichier):
    """Nom d'une caméra de CAMERAS, ou chemin d'un fichier de calibration."""
    if nom_ou_fichier in CAMERAS:
        return CAMERAS[nom_ou_fichier]()
    return ModeleCamera.depuis_fichier(nom_ou_fichier)


@dataclass
class Montage:
    hauteur_mm: float = 230.0       # Ludovic
    inclinaison_deg: float = 45.0   # Ludovic
    roulis_deg: float = 0.0
    lacet_deg: float = 0.0
    x_mm: float = 200.0             # face linteau : valeur provisoire, à mesurer
    y_mm: float = 0.0

    def rotation_camera_vers_robot(self):
        """Matrice R telle que v_robot = R · v_camera."""
        # Caméra horizontale regardant vers +X du robot :
        # x_cam = −Y (droite), y_cam = −Z (bas), z_cam = +X (avant).
        R0 = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])
        t = math.radians(self.inclinaison_deg)
        # Rotation autour de x_cam de −t : l'axe optique plonge vers le sol.
        Rx = np.array([[1.0, 0.0, 0.0],
                       [0.0, math.cos(t), math.sin(t)],
                       [0.0, -math.sin(t), math.cos(t)]])
        r = math.radians(self.roulis_deg)
        Rz_cam = np.array([[math.cos(r), -math.sin(r), 0.0],
                           [math.sin(r), math.cos(r), 0.0],
                           [0.0, 0.0, 1.0]])
        l = math.radians(self.lacet_deg)
        Rz_robot = np.array([[math.cos(l), -math.sin(l), 0.0],
                             [math.sin(l), math.cos(l), 0.0],
                             [0.0, 0.0, 1.0]])
        return Rz_robot @ R0 @ Rx @ Rz_cam

    def centre_optique_robot(self):
        return np.array([self.x_mm, self.y_mm, self.hauteur_mm])


def sol_vers_pixel(camera, montage, X, Y):
    """Points du sol (repère robot, mm) -> pixels caméra (avec distorsion).

    Renvoie (u, v, devant) ; devant = False pour les points derrière la caméra.
    """
    X = np.asarray(X, dtype=float).ravel()
    Y = np.asarray(Y, dtype=float).ravel()
    R = montage.rotation_camera_vers_robot()
    C = montage.centre_optique_robot()
    P = np.stack([X, Y, np.zeros_like(X)], axis=1)          # N x 3, robot
    Pc = (P - C) @ R                                        # = R^T (P − C)
    devant = Pc[:, 2] > 1e-6
    rvec = np.zeros(3)
    tvec = np.zeros(3)
    Pc_sur = Pc.copy()
    Pc_sur[~devant, 2] = 1.0                                # évite la division par 0
    uv, _ = cv2.projectPoints(Pc_sur.reshape(-1, 1, 3), rvec, tvec,
                              camera.K.astype(float), camera.distorsion.astype(float))
    uv = uv.reshape(-1, 2)
    return uv[:, 0], uv[:, 1], devant


def pixel_vers_sol(camera, montage, u, v):
    """Pixels caméra (avec distorsion) -> points du sol en repère robot (mm).

    Renvoie (X, Y, valide) ; valide = False si le rayon ne touche pas le sol
    (pixel au-dessus de l'horizon).
    """
    u = np.asarray(u, dtype=float).ravel()
    v = np.asarray(v, dtype=float).ravel()
    pts = np.stack([u, v], axis=1).reshape(-1, 1, 2)
    # Version itérative avec critère serré : undistortPoints seul s'arrête
    # trop tôt avec une forte distorsion (écart mesuré 0,017 px).
    # (OpenCV 4 : undistortPointsIter ; OpenCV 5 : argument criteria.)
    critere = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-12)
    K, D = camera.K.astype(float), camera.distorsion.astype(float)
    if hasattr(cv2, "undistortPointsIter"):
        norm = cv2.undistortPointsIter(pts, K, D, None, None, critere)
    else:
        norm = cv2.undistortPoints(pts, K, D, None, None, None, critere)
    norm = norm.reshape(-1, 2)
    rayons_cam = np.concatenate([norm, np.ones((len(norm), 1))], axis=1)
    R = montage.rotation_camera_vers_robot()
    C = montage.centre_optique_robot()
    rayons = rayons_cam @ R.T                               # = R · rayon
    valide = rayons[:, 2] < -1e-9                           # le rayon descend
    lam = np.where(valide, -C[2] / np.where(valide, rayons[:, 2], -1.0), np.nan)
    X = C[0] + lam * rayons[:, 0]
    Y = C[1] + lam * rayons[:, 1]
    return X, Y, valide
