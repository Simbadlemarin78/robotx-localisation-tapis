"""
Tous les paramètres du système, en mm et en degrés.

Règle : un paramètre exprimé en pixels n'est JAMAIS écrit en dur ailleurs.
On l'écrit ici en mm et on le convertit avec les fonctions en bas de fichier,
qui suivent la grille de travail (piège documenté par Ludovic : un seuil en
pixels qui ne suit pas la grille rejette de bonnes poses pour une simple
raison arithmétique).

Chaque valeur est suivie de sa source : mesure de Ludovic (Robotronik /
Bidulab, Discord Eurobot, sept.-oct. 2026), mesure à nous (fichier de
résultats), ou « à mesurer ».
"""

import math

# --------------------------------------------------------------------------
# Table et carte
# --------------------------------------------------------------------------
TABLE_X_MM = 3000.0          # longueur, axe x (règlement)
TABLE_Y_MM = 2000.0          # largeur, axe y (règlement)

# Résolution de la carte de référence (image du tapis en niveaux de gris).
CARTE_MM_PAR_PX = 1.0        # Ludovic : carte à 1 mm/px (2000 x 3000 px)
# Résolution du rendu haute définition, utilisé seulement par le simulateur
# (la caméra voit le sol proche à ~0,4 mm/px, plus fin que 1 mm/px).
CARTE_SIMU_MM_PAR_PX = 0.5

# --------------------------------------------------------------------------
# Grille de travail
# --------------------------------------------------------------------------
# Ludovic : 4 mm/px -> 33 ms/image contre 56 ms à 2 mm/px, même précision,
# 427/428 images résolues (contre 424/428). 95 % à 6 mm/px, 85 % à 8 mm/px.
GRILLE_MM_PAR_PX = 4.0

# Le redressement se fait d'abord sur une grille plus fine, puis on réduit
# par moyenne de zone (INTER_AREA) : sans ça, le sol proche (vu à ~0,4 mm/px)
# serait sous-échantillonné brutalement (repliement de spectre).
REDRESSEMENT_SURECHANTILLONNAGE = 2
# Mesuré (étape 1, 300 vues propres) : x1 -> erreur max 4,5 mm ; x2 -> 2,2 mm,
# même temps ; x4 -> pas mieux, +9 ms. On garde 2.

# Portée maximale utilisée devant la caméra (distance au sol depuis
# l'aplomb de la caméra). Au-delà, un pixel caméra couvre beaucoup plus que
# la grille et l'erreur d'inclinaison grossit (1° ~ 5 cm à 80 cm).
PORTEE_MAX_MM = 1500.0
# Mesuré : 1500 (tout le champ) 240/300, 24 ms ; 1000 -> 237/300, 12 ms ;
# 700 -> 224/300, 6 ms. À revoir à l'étape 7 : le loin est la partie la plus
# sensible au tangage, et 1000 mm divise le temps par deux.

# Le bord de l'empreinte (passage image / noir) est un contraste artificiel :
# on n'y détecte pas de points. Même piège que la marge autour de la carte
# chez Ludovic (keypoints de bord appariés à 0,26 %).
MASQUE_EROSION_MM = 16.0
# Mesuré sur vues propres : 0, 16 ou 32 mm, aucune différence. Gardé par
# prudence pour l'étape 2 (bords réels de l'image, vignettage).

# --------------------------------------------------------------------------
# Détecteur AKAZE (descripteurs binaires MLDB)
# --------------------------------------------------------------------------
# Ludovic à 4 mm/px : AKAZE 0,56 mm moyen / 2,08 mm max / 49 ms,
# contre BRISK 1,10 / 5,5 / 64 ms, SIFT 1,81 / 3,08 / 50 ms, ORB 2,0 / ? / 45 ms.
AKAZE_SEUIL = 0.0002
# Ludovic : 0.001. Le tapis 2027 est un dessin vectoriel en aplats : à
# 4 mm/px, 0.001 ne trouve que 752 points sur toute la carte (79 % des
# carrés de 10 cm en ont moins de 3). Mesuré sur 300 vues :
#   0.001  -> 231/300, 90 inliers médians, 0,53 mm moyen, 17 ms
#   0.0005 -> 234/300, 158 inliers, 0,48 mm, 19 ms
#   0.0002 -> 240/300, 236 inliers, 0,39 mm, 24 ms   <- retenu
#   0.0001 -> 241/300, 270 inliers, 0,47 mm, 29 ms (plus lent, pas mieux)
AKAZE_DESCRIPTEUR_TYPE = 5       # 5 = MLDB (binaire, orienté)
AKAZE_DESCRIPTEUR_TAILLE = 0     # 0 = complet (486 bits = 61 octets).
AKAZE_DESCRIPTEUR_CANAUX = 3
AKAZE_OCTETS_ATTENDUS = 61       # vérifié par assertion (piège : taille
                                 # partielle -> descripteur d'1 octet muet)

# --------------------------------------------------------------------------
# Fenêtre de recherche autour de l'estimation de départ
# --------------------------------------------------------------------------
FENETRE_BALAYAGE_CAP_DEG = 15.0  # Ludovic : ±15° autour du cap estimé
FENETRE_PAS_CAP_DEG = 2.5        # pas du balayage (à mesurer)
FENETRE_MARGE_MM = 150.0         # dilatation de l'empreinte : couvre
                                 # l'erreur de position (±100 mm par axe).
# Mesuré : 0 ou 150 mm, même réussite sur vues propres ; 150 couvre
# l'incertitude par construction. La fenêtre écarte ~64 % des points.

# --------------------------------------------------------------------------
# Appariement
# --------------------------------------------------------------------------
RATIO_LOWE = 0.85                # Ludovic

# --------------------------------------------------------------------------
# RANSAC rigide (rotation + translation + échelle libre, contrôlée ensuite)
# --------------------------------------------------------------------------
RANSAC_TOLERANCE_MM = 6.0        # Ludovic
RANSAC_CONFIANCE = 0.999
RANSAC_ITERATIONS = 5000
RANSAC_AFFINAGE = 10

# Pose finale : RANSAC (similitude) sert à trier les inliers et à contrôler
# l'échelle ; la pose est ensuite recalculée sur les inliers avec échelle 1
# (« rigide ») ou gardée telle quelle (« similitude », comme Ludovic).
AJUSTEMENT_FINAL = "rigide"
# Mesuré (seuil 0.001) : similitude 0,53 mm moyen / 3,8 mm max ;
# rigide 0,39 / 3,0 mm. L'échelle libre amplifie l'erreur quand on
# extrapole jusqu'au centre du robot, qui est hors de l'image.

# Rejets de pose
INLIERS_MIN_A_2MM = 25           # Ludovic : 25 inliers à 2 mm/px,
INLIERS_MIN_ABSOLU = 6           # mis à l'échelle au carré, au moins 6
ECHELLE_MIN = 0.9
ECHELLE_MAX = 1.1
ETALEMENT_MIN_MM = 300.0         # inliers étalés sur moins de 300 mm :
                                 # signature d'une texture répétée

# --------------------------------------------------------------------------
# Stabilisation logicielle des caméras (tapis/stabilisation.py)
# --------------------------------------------------------------------------
# À chaque image, l'inclinaison et le roulis de la caméra sont mesurés sur
# les points reconnus et corrigés : les caméras vibrent sur leur support et
# la base penche quand elle accélère (dispersion 1,4-1,7° depuis le 07/12).
# Coupée pendant la calibration, qui mesure justement le montage fixe.
STABILISATION = True
STABILISATION_SIGMA_DEG = 2.0    # a priori sans image récente : correction de l'ordre de ±2°
STABILISATION_SUIVI_DEG = 0.15   # a priori d'une image à la suivante : σ² = 0,15² + 0,3²·k
STABILISATION_DERIVE_DEG = 0.3   # (k images depuis la dernière correction ; 0,34° à 15 images/s)
STABILISATION_MAX_DEG = 4.0      # au-delà : mesure jugée fausse, pas de correction
STABILISATION_INLIERS_MIN = 8    # moins de points : pas de correction (l'a priori tient les cas limites)
STABILISATION_BRUIT_PX = 1.0     # précision d'un point dans l'image caméra (px)
STABILISATION_HUBER = 2.5        # au-delà de 2,5 fois sa précision, un point compte moins
STABILISATION_GARDE_IMAGES = 15  # image sans mesure : correction précédente si elle a moins de 15 images (~1 s)
STABILISATION_SEUIL_CHI2 = 6.0   # nouvelle correction gardée si le χ² baisse d'au moins 6 (2 paramètres, ~5 %)

# --------------------------------------------------------------------------
# Estimation de départ simulée (évaluation)
# --------------------------------------------------------------------------
# Ludovic : bruit UNIFORME (plus pessimiste qu'une gaussienne) de ±100 mm
# et ±10°, graine dérivée du nom de l'image.
BRUIT_DEPART_MM = 100.0
BRUIT_DEPART_DEG = 10.0


# --------------------------------------------------------------------------
# Conversions mm -> pixels de la grille de travail
# --------------------------------------------------------------------------
def mm_vers_px(valeur_mm, mm_par_px=GRILLE_MM_PAR_PX):
    """Convertit une longueur en mm en pixels de la grille donnée."""
    return valeur_mm / mm_par_px


def inliers_minimum(mm_par_px=GRILLE_MM_PAR_PX):
    """Seuil d'inliers : 25 à 2 mm/px, mis à l'échelle au carré (le nombre
    de points détectés suit la surface en pixels), au moins 6.
    À 4 mm/px : 25 * (2/4)^2 = 6,25 -> 6."""
    return max(INLIERS_MIN_ABSOLU,
               int(round(INLIERS_MIN_A_2MM * (2.0 / mm_par_px) ** 2)))


def demi_balayage_rad():
    return math.radians(FENETRE_BALAYAGE_CAP_DEG)
