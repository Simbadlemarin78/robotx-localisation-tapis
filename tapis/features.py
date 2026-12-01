"""
Détection AKAZE (descripteurs binaires MLDB) et appariement.

Pièges documentés par Ludovic, évités ici :
- crossCheck=True dans BFMatcher ne renvoie qu'un voisin : le test de ratio
  devient impossible. On fait donc knn (2 voisins) dans les deux sens, le
  ratio dans les deux sens, puis la vérification mutuelle à la main.
- Des descripteurs flottants comparés en Hamming ne plantent pas, la
  précision baisse en silence : on vérifie le type (uint8) et la taille.
- Une descriptor_size partielle peut donner un descripteur d'un octet sans
  prévenir : on vérifie 61 octets (486 bits).
"""

import cv2
import numpy as np

from . import parametres as P


def creer_akaze():
    """AKAZE avec les paramètres de parametres.py.

    OpenCV 4.x : cv2.AKAZE_create. OpenCV 5.x : AKAZE est passé dans le
    module contrib, cv2.xfeatures2d.AKAZE_create (même signature).
    """
    if hasattr(cv2, "AKAZE_create"):
        fabrique = cv2.AKAZE_create
    elif hasattr(cv2, "xfeatures2d") and hasattr(cv2.xfeatures2d, "AKAZE_create"):
        fabrique = cv2.xfeatures2d.AKAZE_create
    else:
        raise ImportError("AKAZE introuvable : installer opencv-contrib-python "
                          "(OpenCV 5) ou python3-opencv (OpenCV 4).")
    return fabrique(descriptor_type=P.AKAZE_DESCRIPTEUR_TYPE,
                    descriptor_size=P.AKAZE_DESCRIPTEUR_TAILLE,
                    descriptor_channels=P.AKAZE_DESCRIPTEUR_CANAUX,
                    threshold=P.AKAZE_SEUIL)


class Points:
    """Points caractéristiques d'une image : positions (N x 2, pixels),
    descripteurs (N x 61, uint8), et attributs utiles au débogage."""

    def __init__(self, pts, desc, taille=None, angle=None, reponse=None, octave=None):
        self.pts = np.asarray(pts, dtype=np.float32).reshape(-1, 2)
        self.desc = desc if desc is not None else np.zeros((0, P.AKAZE_OCTETS_ATTENDUS), np.uint8)
        n = len(self.pts)
        self.taille = np.zeros(n, np.float32) if taille is None else np.asarray(taille, np.float32)
        self.angle = np.zeros(n, np.float32) if angle is None else np.asarray(angle, np.float32)
        self.reponse = np.zeros(n, np.float32) if reponse is None else np.asarray(reponse, np.float32)
        self.octave = np.zeros(n, np.int32) if octave is None else np.asarray(octave, np.int32)
        verifier_descripteurs(self.desc)

    def __len__(self):
        return len(self.pts)

    def sous_ensemble(self, indices):
        return Points(self.pts[indices], self.desc[indices], self.taille[indices],
                      self.angle[indices], self.reponse[indices], self.octave[indices])

    def sauver(self, chemin, **meta):
        np.savez_compressed(chemin, pts=self.pts, desc=self.desc, taille=self.taille,
                            angle=self.angle, reponse=self.reponse, octave=self.octave,
                            **meta)

    @staticmethod
    def charger(chemin):
        d = np.load(chemin)
        return Points(d["pts"], d["desc"], d["taille"], d["angle"], d["reponse"], d["octave"]), d


def verifier_descripteurs(desc):
    assert desc.dtype == np.uint8, (
        f"Descripteurs {desc.dtype} : il faut des descripteurs binaires uint8 "
        "pour la distance de Hamming (sinon la précision baisse sans erreur).")
    assert desc.ndim == 2 and desc.shape[1] == P.AKAZE_OCTETS_ATTENDUS, (
        f"Descripteurs de {desc.shape[1] if desc.ndim == 2 else '?'} octets, "
        f"attendu {P.AKAZE_OCTETS_ATTENDUS} (MLDB complet, 486 bits).")


def detecter(akaze, image, masque=None):
    kps, desc = akaze.detectAndCompute(image, masque)
    if not kps:
        return Points(np.zeros((0, 2)), None)
    return Points([k.pt for k in kps], desc,
                  [k.size for k in kps], [k.angle for k in kps],
                  [k.response for k in kps], [k.octave for k in kps])


def apparier(desc_image, desc_carte, ratio=None):
    """Appariement par force brute en Hamming.

    Garde la paire (i, j) si :
      - j est le plus proche voisin de i et passe le ratio de Lowe
        (d1 < ratio · d2), dans le sens image -> carte ;
      - i est le plus proche voisin de j et passe le ratio, dans le sens
        carte -> image (vérification mutuelle).
    Renvoie deux tableaux d'indices (image, carte).
    """
    ratio = P.RATIO_LOWE if ratio is None else ratio
    if len(desc_image) < 2 or len(desc_carte) < 2:
        return np.zeros(0, int), np.zeros(0, int)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)

    def meilleurs(da, db):
        best = np.full(len(da), -1, dtype=int)
        for m in bf.knnMatch(da, db, k=2):
            if len(m) == 2 and m[0].distance < ratio * m[1].distance:
                best[m[0].queryIdx] = m[0].trainIdx
        return best

    aller = meilleurs(desc_image, desc_carte)
    retour = meilleurs(desc_carte, desc_image)
    i = np.nonzero(aller >= 0)[0]
    j = aller[i]
    mutuel = retour[j] == i
    return i[mutuel], j[mutuel]
