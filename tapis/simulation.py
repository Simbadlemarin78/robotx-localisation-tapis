"""
Simulateur de vue caméra (version minimale de l'étape 1).

Pour une pose du robot, on fabrique l'image que verrait la caméra en
projetant la carte haute définition par l'homographie inverse : pour
chaque pixel caméra, on cherche le point du sol qu'il voit (repère robot),
on le passe en repère table, puis on lit la carte à cet endroit.

Anti-repliement : un pixel caméra couvre ~0,4 mm de sol tout près et
~13 mm au loin. Lire une carte à 0,5 mm/px avec un seul échantillon par
pixel donnerait du repliement de spectre (des motifs qui n'existent pas)
au loin. On lit donc une pyramide de la carte (0,5 / 1 / 2 / 4 ... mm/px,
« mip-mapping ») au niveau adapté à la taille du pixel au sol, avec
interpolation entre deux niveaux et un sur-échantillonnage 2x2.
Limite connue : le filtre est isotrope (moyenne géométrique de l'empreinte
du pixel), un peu trop flou en travers et un peu trop net en profondeur.

L'étape 2 ajoutera : flou, bruit, luminosité, ombres, éléments de jeu.
"""

import cv2
import numpy as np

from . import parametres as P
from .camera import pixel_vers_sol
from .reperes import robot_vers_table, table_vers_pixel_carte

VALEUR_HORS_TAPIS = 176   # gris de la bordure (RAL 7032 en niveaux de gris)


class SimulateurVue:
    def __init__(self, carte_hd, s_hd, camera, montage, surechantillonnage=2):
        self.camera = camera
        self.montage = montage
        self.k = int(surechantillonnage)
        self.s_hd = float(s_hd)

        # Pyramide de la carte : niveau n à s_hd * 2^n mm/px.
        self.niveaux = [carte_hd.astype(np.float32)]
        while min(self.niveaux[-1].shape) > 64:
            h, w = self.niveaux[-1].shape
            self.niveaux.append(cv2.resize(self.niveaux[-1], (w // 2, h // 2),
                                           interpolation=cv2.INTER_AREA))

        # Points du sol vus par chaque sous-pixel (fixe : ne dépend pas de la pose).
        W, H, k = camera.largeur, camera.hauteur, self.k
        decal = (np.arange(k) + 0.5) / k - 0.5
        us = (np.arange(W)[None, :, None] + decal[None, None, :]).reshape(1, W * k)
        vs = (np.arange(H)[:, None, None] + decal[None, None, :]).reshape(H * k, 1)
        uu, vv = np.broadcast_to(us, (H * k, W * k)), np.broadcast_to(vs, (H * k, W * k))
        X, Y, ok = pixel_vers_sol(camera, montage, uu, vv)
        self.X = X.reshape(H * k, W * k)
        self.Y = Y.reshape(H * k, W * k)
        self.ok = ok.reshape(H * k, W * k)

        # Taille au sol d'un sous-pixel (mm) : racine de l'aire, via les
        # dérivées de (X, Y) par rapport à (u, v).
        Xs = np.where(self.ok, self.X, np.nan)
        Ys = np.where(self.ok, self.Y, np.nan)
        dXu, dXv = np.gradient(Xs, axis=1), np.gradient(Xs, axis=0)
        dYu, dYv = np.gradient(Ys, axis=1), np.gradient(Ys, axis=0)
        aire = np.abs(dXu * dYv - dXv * dYu)
        taille = np.sqrt(np.nan_to_num(aire, nan=1e6))
        niveau = np.log2(np.maximum(taille, 1e-6) / self.s_hd)
        self.niveau = np.clip(niveau, 0, len(self.niveaux) - 1).astype(np.float32)
        self.ok &= taille < 200.0   # au-delà : quasi horizon, on ne rend pas

    def rendre(self, pose):
        """Image caméra (uint8, niveaux de gris) pour la pose (x, y, cap°)."""
        x, y = robot_vers_table(self.X, self.Y, pose)
        n_bas = np.floor(self.niveau).astype(int)
        frac = self.niveau - n_bas
        sortie = np.zeros(self.X.shape, np.float32)
        for n in range(n_bas.min(), min(n_bas.max() + 2, len(self.niveaux))):
            poids = np.where(n_bas == n, 1.0 - frac, 0.0) + np.where(n_bas + 1 == n, frac, 0.0)
            if not poids.any():
                continue
            s = self.s_hd * 2 ** n
            u, v = table_vers_pixel_carte(x, y, s)
            lu = cv2.remap(self.niveaux[n], u.astype(np.float32), v.astype(np.float32),
                           cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                           borderValue=VALEUR_HORS_TAPIS)
            sortie += poids * lu
        sortie[~self.ok] = VALEUR_HORS_TAPIS
        img = cv2.resize(sortie, (self.camera.largeur, self.camera.hauteur),
                         interpolation=cv2.INTER_AREA)
        return np.clip(np.round(img), 0, 255).astype(np.uint8)

    def fraction_sur_tapis(self, pose):
        """Part des pixels caméra qui voient le tapis (et pas la bordure)."""
        x, y = robot_vers_table(self.X, self.Y, pose)
        dedans = self.ok & (x >= 0) & (x <= P.TABLE_X_MM) & (y >= 0) & (y <= P.TABLE_Y_MM)
        return float(dedans.mean())
