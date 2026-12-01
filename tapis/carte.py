"""
Carte de référence : image officielle du tapis en niveaux de gris.

- rasteriser_pdf : fichier d'impression officiel (table_FINALE_1.0.pdf du
  playmat.zip d'eurobot.org) -> PNG en niveaux de gris à s mm/px.
  Le PDF fait 8504 x 5670 pt = 3000 x 2000,25 mm : on force 3000 x 2000 mm
  (écart 0,25 mm sur 2 m, négligeable). Vérifié identique au rendu du SVG
  (écart moyen 0,3 niveau de gris, décalage < 0,001 px).
- charger_carte_grille : carte à 1 mm/px réduite sur la grille de travail.
- features_carte : keypoints + descripteurs de la carte, calculés une fois
  et mis en cache (fichier .npz à côté de la carte).

Pas de marge autour de la carte : Ludovic a mesuré qu'une marge crée des
keypoints de bord inutilisables (0,26 % appariés) et coûte 9 % de temps.
"""

import hashlib
import os
import shutil
import subprocess
import tempfile

import cv2
import numpy as np

from . import parametres as P
from .features import Points, creer_akaze, detecter


def rasteriser_pdf(chemin_pdf, chemin_png, mm_par_px):
    """Rastérise le PDF officiel en niveaux de gris (pdftoppm, poppler)."""
    if shutil.which("pdftoppm") is None:
        raise RuntimeError("pdftoppm introuvable : sudo apt install poppler-utils")
    largeur = int(round(P.TABLE_X_MM / mm_par_px))
    hauteur = int(round(P.TABLE_Y_MM / mm_par_px))
    with tempfile.TemporaryDirectory() as tmp:
        racine = os.path.join(tmp, "rendu")
        subprocess.run(["pdftoppm", "-png", "-singlefile",
                        "-scale-to-x", str(largeur), "-scale-to-y", str(hauteur),
                        chemin_pdf, racine], check=True)
        couleur = cv2.imread(racine + ".png", cv2.IMREAD_COLOR)
    assert couleur.shape[:2] == (hauteur, largeur), couleur.shape
    gris = cv2.cvtColor(couleur, cv2.COLOR_BGR2GRAY)
    cv2.imwrite(chemin_png, gris)
    return gris


def charger_gris(chemin):
    img = cv2.imread(chemin, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"{chemin} introuvable : lancer d'abord "
                                "python -m scripts.etape1_preparer_carte")
    return img


def reduire(carte, mm_par_px_source, mm_par_px_cible):
    """Réduction par moyenne de zone. Le facteur doit être entier pour que
    les bords des pixels restent alignés sur ceux de la table."""
    f = mm_par_px_cible / mm_par_px_source
    assert abs(f - round(f)) < 1e-9 and f >= 1, f"facteur non entier : {f}"
    f = int(round(f))
    if f == 1:
        return carte.copy()
    h, w = carte.shape
    return cv2.resize(carte, (w // f, h // f), interpolation=cv2.INTER_AREA)


def charger_carte_grille(chemin_carte_1mm, mm_par_px=None):
    mm_par_px = P.GRILLE_MM_PAR_PX if mm_par_px is None else mm_par_px
    return reduire(charger_gris(chemin_carte_1mm), P.CARTE_MM_PAR_PX, mm_par_px)


def _cle_cache(carte, mm_par_px):
    h = hashlib.sha1(carte.tobytes())
    h.update(repr((mm_par_px, P.AKAZE_SEUIL, P.AKAZE_DESCRIPTEUR_TYPE,
                   P.AKAZE_DESCRIPTEUR_TAILLE, P.AKAZE_DESCRIPTEUR_CANAUX,
                   cv2.__version__)).encode())
    return h.hexdigest()[:16]


def features_carte(carte_grille, mm_par_px, dossier_cache=None):
    """Keypoints et descripteurs de la carte, avec cache disque."""
    cle = _cle_cache(carte_grille, mm_par_px)
    if dossier_cache:
        chemin = os.path.join(dossier_cache, f"features_carte_{mm_par_px:g}mm_{cle}.npz")
        if os.path.exists(chemin):
            pts, _ = Points.charger(chemin)
            return pts
    pts = detecter(creer_akaze(), carte_grille)
    if dossier_cache:
        os.makedirs(dossier_cache, exist_ok=True)
        pts.sauver(chemin)
    return pts
