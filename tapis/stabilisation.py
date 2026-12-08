"""
Stabilisation logicielle des caméras : à chaque image, mesurer de combien la
caméra penche par rapport à son montage, et en tenir compte dans la pose.

Le problème (mesuré le 07/12 et le 08/12/2026) : depuis le nouveau montage
des caméras, l'inclinaison mesurée image par image se disperse de 1,4 à 1,7°
(p5-p95) pendant la calibration, contre 0,4 à 0,7° le 03/12. Les caméras
vibrent sur leur support, et la base penche sur sa suspension quand elle
accélère ou freine. Or le redressement (tapis/redressement.py) suppose
l'inclinaison fixe de config/cameras.json : 1° d'erreur décale de ~20 mm un
point vu à 50 cm, de ~60 mm à 1 m, et pas du même décalage partout. Résultat
en match : les deux caméras en désaccord de 41 mm (28 mm le 03/12), deux à
trois fois plus de sauts de position, et des cibles dépassées.

La correction : les points reconnus (inliers) donnent, pour chacun, le rayon
de la caméra qui le voit (en refaisant le redressement à l'envers avec le
montage supposé) et sa vraie place sur la table (la carte). On cherche la
petite rotation de la caméra (inclinaison δi, roulis δr) qui fait le mieux
tomber ces rayons sur leur vraie place, en même temps que la pose du robot
(ajustement rigide). La caméra tourne autour de son centre optique ; le
lacet de la caméra ne se distingue pas du cap du robot : il n'est pas
cherché.

Pondération : un point lointain est vu de plus loin, sa place au sol est
moins précise (erreur au sol ≈ (h² + d²) / h par radian de rayon) ; chaque
point compte selon cette précision.

Suivi d'une image à l'autre : sur les vraies images du 07/12, la correction
est stable à ±0,02° pendant un arrêt et change de 0,3 à 0,8° d'un arrêt à
l'autre (la base se pose différemment, penche en accélérant). La correction
de l'image précédente sert donc d'a priori, d'autant moins serré que les
images se sont succédé sans mesure (σ² = σ0² + q·k, k images, plafonné à
STABILISATION_SIGMA_DEG) : une image avec peu de points ne fait plus sauter
la pose, et un vrai changement d'assiette est suivi en quelques images.
Au-delà de STABILISATION_MAX_DEG, la mesure est jugée fausse et l'image
garde la pose sans stabilisation.

Une correction n'est retenue que si elle explique nettement mieux les points
que la précédente (ou que pas de correction) : baisse du χ² d'au moins
STABILISATION_SEUIL_CHI2 pour 2 paramètres de plus. Sinon, avec un montage
juste, chercher deux angles de plus ne ferait qu'ajouter du bruit (~1-2 mm
sur une image à 50 points).

Pas de dépendance à la caméra elle-même (distorsion, image retournée) : tout
se passe sur les points du sol et la géométrie du montage.
"""

import dataclasses
import math

import numpy as np

from . import parametres as P
from .reperes import normaliser_angle_deg


@dataclasses.dataclass
class Stabilisation:
    inclinaison_deg: float = 0.0       # de combien la caméra plonge de PLUS que le montage
    roulis_deg: float = 0.0
    pose: tuple = None                 # pose du robot corrigée
    points_robot: np.ndarray = None    # inliers au sol, repère robot, corrigés
    residu_rms_mm: float = float("nan")
    residu_avant_mm: float = float("nan")   # sans correction, même pondération : pour comparer
    appliquee: bool = False            # pose corrigée (mesure de cette image ou correction précédente)
    mesuree: bool = False              # correction mesurée sur cette image
    raison: str = ""


def rigide_pondere(A, B, w):
    """R (2×2), t (2,) qui minimisent Σ w ‖R·A + t − B‖² (Kabsch pondéré)."""
    w = w / w.sum()
    ca, cb = w @ A, w @ B
    H = ((A - ca) * w[:, None]).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0
    R = Vt.T @ np.diag([1.0, d]) @ U.T
    return R, cb - R @ ca


class Stabilisateur:
    """Pour une caméra (un montage) : rayons des points du sol, puis
    recherche de (δi, δr)."""

    def __init__(self, montage, focale_px, mm_par_px):
        self.montage = montage
        self.C = montage.centre_optique_robot().astype(float)
        self.R0 = montage.rotation_camera_vers_robot()
        # R(δi, δr) = Rz_robot(lacet) · R_base · Rx(inclinaison + δi) · Rz_cam(roulis + δr),
        # la formule de Montage.rotation_camera_vers_robot, recalculée sans objet à chaque essai.
        l = math.radians(montage.lacet_deg)
        Rz_robot = np.array([[math.cos(l), -math.sin(l), 0.0], [math.sin(l), math.cos(l), 0.0], [0.0, 0.0, 1.0]])
        self.A = Rz_robot @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        self.t0 = math.radians(montage.inclinaison_deg)
        self.r0 = math.radians(montage.roulis_deg)
        self.f = float(focale_px)
        self.s = float(mm_par_px)
        self.sigma_prior = math.radians(P.STABILISATION_SIGMA_DEG)
        self.prior = np.zeros(2)       # correction retenue (rad), a priori de l'image suivante
        self.k = 10 ** 6               # images depuis la dernière correction retenue

    def image_suivante(self):
        """À appeler une fois par image : l'a priori se desserre."""
        self.k += 1

    def sigma_a_priori(self):
        s0, q = math.radians(P.STABILISATION_SUIVI_DEG), math.radians(P.STABILISATION_DERIVE_DEG)
        return min(math.sqrt(s0 * s0 + q * q * self.k), self.sigma_prior)

    def retenir(self, st):
        """La correction de cette image devient l'a priori des suivantes."""
        self.prior = np.radians([st.inclinaison_deg, st.roulis_deg])
        self.k = 0

    def rayons(self, points_robot):
        """Points du sol (repère robot, montage supposé) -> rayons en repère caméra."""
        Pr = np.column_stack([points_robot, np.zeros(len(points_robot))])
        return (Pr - self.C) @ self.R0                      # = R0ᵀ (P − C)

    def rotation(self, di, dr):
        """Rotation caméra -> robot quand la caméra plonge de δi et roule de δr (rad) de plus que le montage."""
        ct, st = math.cos(self.t0 + di), math.sin(self.t0 + di)
        cr, sr = math.cos(self.r0 + dr), math.sin(self.r0 + dr)
        Rx = np.array([[1.0, 0.0, 0.0], [0.0, ct, st], [0.0, -st, ct]])
        Rz = np.array([[cr, -sr, 0.0], [sr, cr, 0.0], [0.0, 0.0, 1.0]])
        return self.A @ Rx @ Rz

    def sol(self, rayons_cam, di, dr):
        """Rayons caméra -> points du sol (repère robot) si la caméra est
        tournée de (δi, δr) par rapport au montage. NaN si le rayon ne
        descend plus."""
        d = rayons_cam @ self.rotation(di, dr).T
        ok = d[:, 2] < -1e-9
        lam = np.where(ok, -self.C[2] / np.where(ok, d[:, 2], -1.0), np.nan)
        return np.column_stack([self.C[0] + lam * d[:, 0], self.C[1] + lam * d[:, 1]])

    def sigmas(self, points_robot):
        """Précision au sol de chaque point (mm)."""
        h = self.C[2]
        rho2 = (points_robot[:, 0] - self.C[0]) ** 2 + (points_robot[:, 1] - self.C[1]) ** 2
        par_px = (h * h + rho2) / (h * self.f)               # mm au sol par pixel caméra
        return np.sqrt((0.5 * self.s) ** 2 + (P.STABILISATION_BRUIT_PX * par_px) ** 2)

    def _residus(self, rayons_cam, table, w, di, dr, prior, sp):
        """Résidus pondérés (mm / précision) puis a priori ; R, t de l'ajustement rigide."""
        Q = self.sol(rayons_cam, di, dr)
        if not np.isfinite(Q).all():
            return None, None, None
        R, t = rigide_pondere(Q, table, w)
        e = (Q @ R.T + t - table) * np.sqrt(w)[:, None]
        r = np.concatenate([e.ravel(), [(di - prior[0]) / sp, (dr - prior[1]) / sp]])
        return r, R, t

    def _gauss_newton(self, rayons_cam, table, w, x, prior, sp, iterations):
        """(δi, δr) qui minimisent les résidus pondérés + l'a priori. Renvoie
        (x, r, R, t), ou None si un rayon ne descend plus."""
        r, R, t = self._residus(rayons_cam, table, w, *x, prior, sp)
        if r is None:
            x = np.zeros(2)
            r, R, t = self._residus(rayons_cam, table, w, *x, prior, sp)
            if r is None:
                return None
        h = 1e-5
        for _ in range(iterations):
            J = np.empty((len(r), 2))
            for k in range(2):
                xk = x.copy()
                xk[k] += h
                rk, _, _ = self._residus(rayons_cam, table, w, *xk, prior, sp)
                if rk is None:
                    return None
                J[:, k] = (rk - r) / h
            pas = np.linalg.lstsq(J, -r, rcond=None)[0]
            # Pas limité à 1° : on reste dans le domaine où le modèle est presque linéaire.
            norme = np.abs(pas).max()
            if norme > math.radians(1.0):
                pas *= math.radians(1.0) / norme
            x_new = x + pas
            r_new, R_new, t_new = self._residus(rayons_cam, table, w, *x_new, prior, sp)
            if r_new is None or r_new @ r_new > r @ r:
                break
            x, r, R, t = x_new, r_new, R_new, t_new
            if np.abs(pas).max() < math.radians(0.002):
                break
        return x, r, R, t

    def _resultat(self, out, rayons_cam, table, w, x):
        """Remplit out avec la correction x (rad) : points corrigés, pose."""
        Q = self.sol(rayons_cam, *x)
        R, t = rigide_pondere(Q, table, w)
        out.inclinaison_deg, out.roulis_deg = (float(math.degrees(v)) for v in x)
        out.points_robot = Q
        e = Q @ R.T + t - table
        out.residu_rms_mm = float(np.sqrt(np.sum(w * np.sum(e * e, axis=1)) / np.sum(w)))
        cap = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        out.pose = (float(t[0]), float(t[1]), float(normaliser_angle_deg(cap)))
        out.appliquee = True
        return out

    def estimer(self, points_robot, points_table, depart=None, iterations=8):
        """points_robot : inliers au sol (repère robot) calculés avec le
        montage supposé ; points_table : leur vraie place ; depart : (δi, δr)
        en radians d'où partir (défaut : l'a priori).

        Renvoie une Stabilisation : mesuree = correction mesurée sur cette
        image ; sinon, si une correction a été mesurée il y a peu
        (STABILISATION_GARDE_IMAGES), c'est elle qui est appliquée (trop peu
        de points pour mesurer, ou mesure jugée fausse) ; appliquee = False
        si rien n'a été corrigé."""
        out = Stabilisation()
        n = len(points_robot)
        recent = self.k <= P.STABILISATION_GARDE_IMAGES
        prior, sp = (self.prior, self.sigma_a_priori()) if recent else (np.zeros(2), self.sigma_prior)
        rayons_cam = self.rayons(points_robot)
        sig = self.sigmas(points_robot)
        w = 1.0 / sig ** 2
        Q0 = self.sol(rayons_cam, 0.0, 0.0)
        R0, t0 = rigide_pondere(Q0, points_table, w)
        e0 = Q0 @ R0.T + t0 - points_table
        out.residu_avant_mm = float(np.sqrt(np.sum(w * np.sum(e0 * e0, axis=1)) / np.sum(w)))

        def garder_precedente(raison):
            out.raison = raison
            if recent and np.isfinite(self.sol(rayons_cam, *self.prior)).all():
                self._resultat(out, rayons_cam, points_table, w, self.prior)
                out.raison += " : correction précédente gardée"
            return out

        if n < P.STABILISATION_INLIERS_MIN:
            return garder_precedente(f"trop peu de points ({n})")
        # Moindres carrés robustes (Huber, repondérés) : un point mal apparié
        # ne doit pas faire pencher la caméra.
        x = np.array(prior if depart is None else depart, float)
        wr = w
        for _ in range(3):
            gn = self._gauss_newton(rayons_cam, points_table, wr, x, prior, sp, iterations)
            if gn is None:
                return garder_precedente("rayons invalides")
            x, _, R, t = gn
            e = np.hypot(*(self.sol(rayons_cam, *x) @ R.T + t - points_table).T) / sig
            h = np.minimum(1.0, P.STABILISATION_HUBER / np.maximum(e, 1e-9))
            if np.all(h > 0.999):
                break
            wr = w * h
        di, dr = (math.degrees(v) for v in x)
        if max(abs(di), abs(dr)) > P.STABILISATION_MAX_DEG:
            return garder_precedente(f"correction trop grande ({di:+.1f}°, {dr:+.1f}°)")
        # La correction trouvée explique-t-elle nettement mieux les points que
        # celle d'avant (l'a priori) ? Sinon on garde celle d'avant.
        x_avant = np.asarray(prior, float)
        if np.isfinite(self.sol(rayons_cam, *x_avant)).all():
            gain = self.chi2(rayons_cam, points_table, wr, x_avant) - self.chi2(rayons_cam, points_table, wr, x)
            if gain < P.STABILISATION_SEUIL_CHI2:
                x = x_avant
                out.raison = f"pas de changement net (χ² -{gain:.1f})"
        self._resultat(out, rayons_cam, points_table, wr, x)
        out.mesuree = True
        return out

    def chi2(self, rayons_cam, table, w, x):
        """Somme des résidus² pondérés de l'ajustement rigide avec la correction x (sans l'a priori)."""
        Q = self.sol(rayons_cam, *x)
        R, t = rigide_pondere(Q, table, w)
        e = Q @ R.T + t - table
        return float(np.sum(w * np.sum(e * e, axis=1)))
