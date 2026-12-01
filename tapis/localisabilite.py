"""
Carte de localisabilité : pour une position (x, y) et un cap du robot, au
moins une des caméras arrive-t-elle à se localiser ? Lue dans le CSV de scripts/carte_localisabilite.py
(une grille de positions × 8 caps, calculée en simulation pour une configuration
de caméras donnée ; à recalculer si une caméra bouge).

Mesure (caméra à 350 mm, 30° sous l'horizontale, 1824 poses) : 100 % de
réussite quand la caméra regarde à moins de 45° de la direction du centre de
la table, 20 % quand elle regarde à l'opposé. Toute position a au moins un
cap qui marche.
"""

import csv
import json
import os

import numpy as np

from .reperes import ecart_angle_deg


class CarteLocalisabilite:
    def __init__(self, chemin_csv):
        lignes = list(csv.DictReader(open(chemin_csv)))
        self.xs = np.array(sorted({float(r["x"]) for r in lignes}))
        self.ys = np.array(sorted({float(r["y"]) for r in lignes}))
        self.caps = np.array(sorted({float(r["cap"]) for r in lignes}))
        self.ok_ = {(float(r["x"]), float(r["y"]), float(r["cap"])): r["succes"] == "1" for r in lignes}
        chemin_config = os.path.join(os.path.dirname(chemin_csv), "cameras.json")
        self.cameras = (json.load(open(chemin_config, encoding="utf-8"))["cameras"]
                        if os.path.exists(chemin_config) else None)

    def _point(self, x, y):
        return (float(self.xs[np.abs(self.xs - x).argmin()]), float(self.ys[np.abs(self.ys - y).argmin()]))

    def _cap_grille(self, cap):
        return float(self.caps[np.abs(ecart_angle_deg(self.caps, cap)).argmin()])

    def ok(self, x, y, cap):
        """Vrai si la caméra se localise au point de grille le plus proche,
        au cap de grille le plus proche."""
        return self.ok_[self._point(x, y) + (self._cap_grille(cap),)]

    def meilleur_cap(self, x, y, cap_voulu):
        """cap_voulu s'il marche, sinon le cap qui marche le plus proche de
        cap_voulu (None si aucun ne marche)."""
        if self.ok(x, y, cap_voulu):
            return float(cap_voulu)
        px, py = self._point(x, y)
        bons = [c for c in self.caps if self.ok_[(px, py, float(c))]]
        if not bons:
            return None
        return float(min(bons, key=lambda c: abs(float(ecart_angle_deg(c, cap_voulu)))))

    def memes_cameras(self, cameras, tol_mm=20.0, tol_deg=5.0):
        """Vrai si la carte a été calculée pour ces caméras (liste de
        CameraRobot), à tol_mm et tol_deg près ; None si inconnu."""
        if self.cameras is None:
            return None
        if len(self.cameras) != len(cameras):
            return False
        for a, c in zip(self.cameras, cameras):
            m = c.montage
            if (abs(a["hauteur_mm"] - m.hauteur_mm) > tol_mm or abs(a["x_mm"] - m.x_mm) > tol_mm
                    or abs(a["y_mm"] - m.y_mm) > tol_mm
                    or abs(a["inclinaison_deg"] - m.inclinaison_deg) > tol_deg
                    or abs(a["roulis_deg"] - m.roulis_deg) > tol_deg
                    or abs(a["lacet_deg"] - m.lacet_deg) > tol_deg):
                return False
        return True
