"""
Localisateur : image caméra + estimation de départ -> pose absolue du robot.

Pipeline (approche de Ludovic, Robotronik / Bidulab, réimplémentée) :
  1. redressement au sol de l'image (vue de dessus, repère robot, s mm/px) ;
  2. AKAZE binaire sur l'image redressée (masque : empreinte valide érodée) ;
  3. fenêtre : on ne garde que les features de la carte que la caméra peut
     voir, d'après l'estimation de départ (empreinte au sol balayée en cap
     et dilatée) ;
  4. appariement Hamming, ratio de Lowe dans les deux sens + mutuel ;
  5. RANSAC (estimateAffinePartial2D : rotation, translation, échelle) ;
  6. trois rejets : trop peu d'inliers, échelle hors [0,9 ; 1,1],
     inliers trop regroupés ;
  7. pose du robot à partir de la transformation (voir reperes.py) ;
  8. stabilisation (tapis/stabilisation.py) : inclinaison et roulis de la
     caméra mesurés sur les inliers et corrigés dans la pose, puis les
     appariements rejetés par la similitude (souvent les points lointains,
     les plus décalés quand la caméra penche) sont repris s'ils tombent
     maintenant juste.
"""

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import parametres as P
from .carte import features_carte
from .features import apparier, creer_akaze, detecter
from .redressement import Redresseur
from .reperes import pixel_carte_vers_table, pose_depuis_transformation, robot_vers_table, table_vers_pixel_carte
from .stabilisation import Stabilisateur


@dataclass
class Resultat:
    succes: bool
    pose: tuple = None                 # (x_mm, y_mm, cap_deg) si succès
    raison: str = ""                   # motif de rejet
    n_points_image: int = 0
    n_points_carte_fenetre: int = 0
    n_appariements: int = 0
    n_inliers: int = 0
    etalement_mm: float = 0.0
    echelle: float = float("nan")
    residu_rms_mm: float = float("nan")
    temps_ms: dict = field(default_factory=dict)
    debug: dict = field(default_factory=dict)   # données pour la visualisation
    # Inliers (si succès), en mm : au sol dans le repère du robot, et sur la
    # table. C'est ce qui permet de fusionner plusieurs caméras (tapis/fusion.py).
    points_robot: np.ndarray = None
    points_table: np.ndarray = None
    # Stabilisation (tapis/stabilisation.py) : None si coupée ; sinon un objet
    # Stabilisation (inclinaison_deg, roulis_deg mesurés, appliquee, raison).
    stabilisation: object = None


class Localisateur:
    def __init__(self, carte_grille, camera, montage, mm_par_px=None, dossier_cache=None,
                 marge_fenetre_mm=None, ajustement=None, stabilisation=None):
        # None = valeur de parametres.py, lue à la construction.
        mm_par_px = P.GRILLE_MM_PAR_PX if mm_par_px is None else mm_par_px
        marge_fenetre_mm = P.FENETRE_MARGE_MM if marge_fenetre_mm is None else marge_fenetre_mm
        ajustement = P.AJUSTEMENT_FINAL if ajustement is None else ajustement
        # Stabilisation coupée pour la calibration : elle mesure le montage fixe,
        # et tapis/calibration.py retrouve les pixels avec le montage supposé.
        self.stabilisation = P.STABILISATION if stabilisation is None else bool(stabilisation)
        self.s = float(mm_par_px)
        self.carte = carte_grille
        self.redresseur = Redresseur(camera, montage, mm_par_px=self.s)
        self.stabilisateur = Stabilisateur(montage, camera.K[0, 0], self.s)
        self.akaze = creer_akaze()
        self.points_carte = features_carte(carte_grille, self.s, dossier_cache)
        # Piège Ludovic : si la carte n'a pas de points, la fenêtre est
        # court-circuitée en silence. On refuse de démarrer.
        assert len(self.points_carte) > 0, "Aucun point caractéristique dans la carte."
        self.marge_fenetre_mm = float(marge_fenetre_mm)
        self.empreinte_fenetre = dilater_polygone(self.redresseur.empreinte_robot,
                                                  self.marge_fenetre_mm)
        assert ajustement in ("similitude", "rigide")
        self.ajustement = ajustement
        self.inliers_min = P.inliers_minimum(self.s)
        self.tolerance_px = P.mm_vers_px(P.RANSAC_TOLERANCE_MM, self.s)

    # ------------------------------------------------------------ fenêtre
    def masque_fenetre(self, pose_depart):
        """Masque (taille de la carte) des zones de la table que la caméra
        peut voir si le robot est près de pose_depart : l'empreinte visible,
        dilatée de la marge de position (calculé une fois à l'init), placée
        à la pose de départ et balayée en cap."""
        x0, y0, t0 = pose_depart
        masque = np.zeros(self.carte.shape, np.uint8)
        Xe, Ye = self.empreinte_fenetre.T
        n = int(math.ceil(P.FENETRE_BALAYAGE_CAP_DEG / P.FENETRE_PAS_CAP_DEG))
        for dt in np.linspace(-P.FENETRE_BALAYAGE_CAP_DEG, P.FENETRE_BALAYAGE_CAP_DEG, 2 * n + 1):
            x, y = robot_vers_table(Xe, Ye, (x0, y0, t0 + dt))
            u, v = table_vers_pixel_carte(x, y, self.s)
            poly = np.round(np.stack([u, v], axis=1)).astype(np.int32)
            cv2.fillPoly(masque, [poly], 255)
        return masque

    def indices_dans_fenetre(self, masque):
        pts = self.points_carte.pts
        u = np.clip(np.round(pts[:, 0]).astype(int), 0, masque.shape[1] - 1)
        v = np.clip(np.round(pts[:, 1]).astype(int), 0, masque.shape[0] - 1)
        return np.nonzero(masque[v, u] > 0)[0]

    # ----------------------------------------------------------- principal
    def localiser(self, image, pose_depart, garder_debug=False):
        """pose_depart = (x, y, cap°) estimée, ou None pour chercher dans
        toute la carte (plus lent, et exposé aux symétries du tapis)."""
        t = {}
        t_debut = time.perf_counter()

        redressee = self.redresseur.redresser(image)
        t["redressement"] = time.perf_counter()
        self.stabilisateur.image_suivante()

        pts_img = detecter(self.akaze, redressee, self.redresseur.masque_detection)
        t["detection"] = time.perf_counter()

        if pose_depart is None:
            # Recherche globale (démarrage, robot perdu) : toute la carte.
            masque = None
            idx_fen = np.arange(len(self.points_carte))
        else:
            masque = self.masque_fenetre(pose_depart)
            idx_fen = self.indices_dans_fenetre(masque)
        carte_fen = self.points_carte.sous_ensemble(idx_fen)
        t["fenetre"] = time.perf_counter()

        i_img, i_fen = apparier(pts_img.desc, carte_fen.desc)
        t["appariement"] = time.perf_counter()

        res = Resultat(False, n_points_image=len(pts_img),
                       n_points_carte_fenetre=len(carte_fen), n_appariements=len(i_img))
        if garder_debug:
            res.debug = {"redressee": redressee, "points_image": pts_img,
                         "masque_fenetre": masque, "indices_fenetre": idx_fen,
                         "app_image": i_img, "app_carte": idx_fen[i_fen]}

        M, inliers = None, None
        if len(i_img) >= 3:
            src = pts_img.pts[i_img]
            dst = carte_fen.pts[i_fen]
            M, inl = cv2.estimateAffinePartial2D(
                src, dst, method=cv2.RANSAC,
                ransacReprojThreshold=self.tolerance_px,
                maxIters=P.RANSAC_ITERATIONS, confidence=P.RANSAC_CONFIANCE,
                refineIters=P.RANSAC_AFFINAGE)
            if M is not None:
                inliers = inl.ravel().astype(bool)
        t["ransac"] = time.perf_counter()

        res.temps_ms = self._durees(t_debut, t)
        if garder_debug:
            res.debug["inliers"] = inliers
            res.debug["M"] = M

        if M is None:
            res.raison = "pas de transformation"
            return res
        src_in, dst_in = src[inliers], dst[inliers]
        res.n_inliers = int(inliers.sum())
        res.echelle = float(math.hypot(M[0, 0], M[1, 0]))
        res.etalement_mm = etalement(src_in) * self.s

        # Les trois rejets.
        if res.n_inliers < self.inliers_min:
            res.raison = f"trop peu d'inliers ({res.n_inliers} < {self.inliers_min})"
            return res
        if not (P.ECHELLE_MIN <= res.echelle <= P.ECHELLE_MAX):
            res.raison = f"échelle {res.echelle:.3f} hors [{P.ECHELLE_MIN}, {P.ECHELLE_MAX}]"
            return res
        if res.etalement_mm < P.ETALEMENT_MIN_MM:
            res.raison = f"inliers regroupés ({res.etalement_mm:.0f} mm < {P.ETALEMENT_MIN_MM:.0f})"
            return res

        if self.ajustement == "rigide":
            M = ajustement_rigide(src_in, dst_in)
            if garder_debug:
                res.debug["M"] = M
        proj = src_in @ M[:, :2].T + M[:, 2]
        res.residu_rms_mm = float(np.sqrt(np.mean(np.sum((proj - dst_in) ** 2, axis=1)))) * self.s
        res.pose = pose_depuis_transformation(M, self.redresseur.grille, self.s)
        Xr, Yr = self.redresseur.grille.pixel_vers_robot(src_in[:, 0], src_in[:, 1])
        xt, yt = pixel_carte_vers_table(dst_in[:, 0], dst_in[:, 1], self.s)
        res.points_robot = np.stack([Xr, Yr], axis=1)
        res.points_table = np.stack([xt, yt], axis=1)
        if self.stabilisation:
            self._stabiliser(res, src, dst)
        res.succes = True
        return res

    def _stabiliser(self, res, src, dst):
        """Corrige res (pose, points_robot, points_table) de l'inclinaison et du
        roulis de la caméra mesurés sur cette image."""
        stab = self.stabilisateur
        st = stab.estimer(res.points_robot, res.points_table)
        res.stabilisation = st
        if not st.appliquee:
            return
        if not st.mesuree:                     # correction précédente appliquée telle quelle
            res.pose, res.points_robot = st.pose, st.points_robot
            return
        # Seconde passe : tous les appariements, remis au sol avec la caméra
        # corrigée ; on garde ceux qui tombent à moins de la tolérance du
        # RANSAC (ou de 2,5 fois leur précision, pour les points lointains).
        Xa, Ya = self.redresseur.grille.pixel_vers_robot(src[:, 0], src[:, 1])
        xa, ya = pixel_carte_vers_table(dst[:, 0], dst[:, 1], self.s)
        A, B = np.stack([Xa, Ya], axis=1), np.stack([xa, ya], axis=1)
        di, dr = math.radians(st.inclinaison_deg), math.radians(st.roulis_deg)
        Q = stab.sol(stab.rayons(A), di, dr)
        px, py = robot_vers_table(Q[:, 0], Q[:, 1], st.pose)
        err = np.hypot(px - B[:, 0], py - B[:, 1])
        tol = np.maximum(P.RANSAC_TOLERANCE_MM, 2.5 * stab.sigmas(A))
        garde = np.isfinite(err) & (err < tol)
        if garde.sum() > len(res.points_robot):
            st2 = stab.estimer(A[garde], B[garde], depart=(di, dr))
            if st2.mesuree:
                st2.residu_avant_mm = st.residu_avant_mm      # avant correction : celui des inliers du RANSAC
                st, res.points_table = st2, B[garde]
                res.stabilisation = st
        res.pose = st.pose
        res.points_robot = st.points_robot
        stab.retenir(st)

    @staticmethod
    def _durees(t0, t):
        out, prec = {}, t0
        for k, v in t.items():
            out[k] = (v - prec) * 1000.0
            prec = v
        out["total"] = (prec - t0) * 1000.0
        return out


def dilater_polygone(poly, marge_mm, n_directions=32):
    """Polygone convexe agrandi de marge_mm dans toutes les directions
    (somme de Minkowski avec un disque, approché par un polygone circonscrit)."""
    if marge_mm <= 0:
        return poly.copy()
    r = marge_mm / math.cos(math.pi / n_directions)
    a = np.linspace(0, 2 * math.pi, n_directions, endpoint=False)
    disque = np.stack([np.cos(a), np.sin(a)], axis=1) * r
    pts = (poly[:, None, :] + disque[None, :, :]).reshape(-1, 2).astype(np.float32)
    return cv2.convexHull(pts).reshape(-1, 2).astype(float)


def etalement(pts):
    """Plus grande distance entre deux points (pixels). Calculée sur
    l'enveloppe convexe pour rester rapide."""
    if len(pts) < 2:
        return 0.0
    h = cv2.convexHull(pts.astype(np.float32)).reshape(-1, 2)
    d = h[:, None, :] - h[None, :, :]
    return float(np.sqrt((d ** 2).sum(-1)).max())


def ajustement_rigide(src, dst):
    """Rotation + translation (échelle 1) au sens des moindres carrés
    (méthode de Kabsch / Umeyama sans échelle). Renvoie une matrice 2x3."""
    cs, cd = src.mean(0), dst.mean(0)
    H = (src - cs).T @ (dst - cd)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return np.hstack([R, (cd - R @ cs).reshape(2, 1)])
