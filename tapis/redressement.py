"""
Redressement au sol : image caméra -> vue de dessus, en repère robot, à la
même échelle (mm/px) que la carte.

La caméra est fixe sur le robot et le sol est plan : la correspondance
pixel caméra <-> point du sol ne change jamais. On la calcule UNE fois
(table de correspondance pour cv2.remap, distorsion comprise), puis chaque
image coûte un remap + une réduction.

Après redressement, une correspondance entre l'image et la carte n'est plus
qu'un déplacement rigide 2D (rotation + translation, échelle 1), et les
motifs ne sont plus déformés par la perspective : c'est ce qui rend
l'appariement viable (Ludovic).
"""

import cv2
import numpy as np

from . import parametres as P
from .camera import pixel_vers_sol, sol_vers_pixel
from .reperes import GrilleRedressee


class Redresseur:
    def __init__(self, camera, montage, mm_par_px=None, surechantillonnage=None,
                 portee_max_mm=None, erosion_mm=None):
        # None = valeur de parametres.py, lue ICI (et pas à l'import du
        # module), pour que les scripts de mesure puissent la changer.
        mm_par_px = P.GRILLE_MM_PAR_PX if mm_par_px is None else mm_par_px
        surechantillonnage = (P.REDRESSEMENT_SURECHANTILLONNAGE
                              if surechantillonnage is None else surechantillonnage)
        portee_max_mm = P.PORTEE_MAX_MM if portee_max_mm is None else portee_max_mm
        erosion_mm = P.MASQUE_EROSION_MM if erosion_mm is None else erosion_mm
        self.camera = camera
        self.montage = montage
        self.k = int(surechantillonnage)
        self.portee_max_mm = float(portee_max_mm)
        self.erosion_mm = float(erosion_mm)
        s = float(mm_par_px)
        s_fin = s / self.k

        # 1) Empreinte au sol : on projette une grille de pixels caméra.
        uu, vv = np.meshgrid(np.arange(0, camera.largeur, 4.0),
                             np.arange(0, camera.hauteur, 4.0))
        X, Y, ok = pixel_vers_sol(camera, montage, uu, vv)
        ok &= self._dans_portee(X, Y)
        if not ok.any():
            raise ValueError("La caméra ne voit pas le sol avec ce montage.")
        X, Y = X[ok], Y[ok]
        # Boîte englobante arrondie à la grille de travail (bords alignés
        # sur des multiples de s pour que la réduction tombe juste).
        x0 = np.floor(X.min() / s) * s
        x1 = np.ceil(X.max() / s) * s
        y0 = np.floor(Y.min() / s) * s
        y1 = np.ceil(Y.max() / s) * s
        largeur = int(round((x1 - x0) / s))
        hauteur = int(round((y1 - y0) / s))

        # 2) Grille fine (s / k) : table de correspondance pour cv2.remap.
        self.grille_fine = GrilleRedressee(x0, y1, s_fin, largeur * self.k, hauteur * self.k)
        self.grille = self.grille_fine.reduite(self.k)
        uf, vf = np.meshgrid(np.arange(self.grille_fine.largeur, dtype=float),
                             np.arange(self.grille_fine.hauteur, dtype=float))
        Xf, Yf = self.grille_fine.pixel_vers_robot(uf, vf)
        uc, vc, devant = sol_vers_pixel(camera, montage, Xf, Yf)
        valide = (devant
                  & (uc >= 0) & (uc <= camera.largeur - 1)
                  & (vc >= 0) & (vc <= camera.hauteur - 1)
                  & self._dans_portee(Xf.ravel(), Yf.ravel()))
        uc = np.where(valide, uc, -10.0)
        vc = np.where(valide, vc, -10.0)
        forme = (self.grille_fine.hauteur, self.grille_fine.largeur)
        self.map_u = uc.reshape(forme).astype(np.float32)
        self.map_v = vc.reshape(forme).astype(np.float32)
        # Version « virgule fixe » d'OpenCV : remap ~2x plus rapide.
        self.map1, self.map2 = cv2.convertMaps(self.map_u, self.map_v, cv2.CV_16SC2)

        # 3) Masque des pixels valides sur la grille de travail : un pixel
        # n'est valide que si tous ses sous-pixels le sont. On l'érode pour
        # ne pas détecter de points sur le bord artificiel de l'empreinte.
        masque_fin = valide.reshape(forme).astype(np.float32)
        masque = cv2.resize(masque_fin, (self.grille.largeur, self.grille.hauteur),
                            interpolation=cv2.INTER_AREA) > 0.999
        self.masque_valide = masque.astype(np.uint8) * 255
        r = int(round(erosion_mm / s))
        if r > 0:
            noyau = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
            self.masque_detection = cv2.erode(self.masque_valide, noyau)
        else:
            self.masque_detection = self.masque_valide.copy()

        # 4) Empreinte visible en repère robot (enveloppe convexe des pixels
        # valides) : sert à la fenêtre de recherche dans la carte.
        vs, us = np.nonzero(self.masque_valide)
        Xv, Yv = self.grille.pixel_vers_robot(us, vs)
        pts = np.stack([Xv, Yv], axis=1).astype(np.float32)
        self.empreinte_robot = cv2.convexHull(pts).reshape(-1, 2).astype(float)

    def _dans_portee(self, X, Y):
        dx = np.asarray(X) - self.montage.x_mm
        dy = np.asarray(Y) - self.montage.y_mm
        return np.hypot(dx, dy) <= self.portee_max_mm

    def redresser(self, image):
        """Image caméra (niveaux de gris ou couleur) -> image redressée
        uint8 sur la grille de travail (self.grille)."""
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if image.shape[:2] != (self.camera.hauteur, self.camera.largeur):
            raise ValueError(f"Image {image.shape[1]}x{image.shape[0]}, attendu "
                             f"{self.camera.largeur}x{self.camera.hauteur}")
        fine = cv2.remap(image, self.map1, self.map2, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        if self.k == 1:
            return fine
        return cv2.resize(fine, (self.grille.largeur, self.grille.hauteur),
                          interpolation=cv2.INTER_AREA)

    def resume(self):
        g = self.grille
        Xe, Ye = self.empreinte_robot[:, 0], self.empreinte_robot[:, 1]
        return {
            "taille_px": [g.largeur, g.hauteur],
            "mm_par_px": g.s,
            "empreinte_X_mm": [float(Xe.min()), float(Xe.max())],
            "empreinte_Y_mm": [float(Ye.min()), float(Ye.max())],
            "surface_visible_m2": float((self.masque_valide > 0).sum() * g.s * g.s / 1e6),
        }
