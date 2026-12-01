"""
Caméras du robot, décrites dans un fichier JSON (config/cameras.json) :

  {"cameras": [
    {"nom": "avant",   "index": 0, "modele": "pi_camera_3", "hauteur_mm": 350, "inclinaison_deg": 30,
     "roulis_deg": 0, "lacet_deg": 0,   "x_mm": 120,  "y_mm": 0, "retourner": false},
    {"nom": "arriere", "index": 1, "modele": "pi_camera_3", "hauteur_mm": 350, "inclinaison_deg": 30,
     "roulis_deg": 0, "lacet_deg": 180, "x_mm": -120, "y_mm": 0, "retourner": false}
  ]}

- index : connecteur du Raspberry Pi 5 (0 = CAM/DISP 0, 1 = CAM/DISP 1) ;
- lacet_deg : direction regardée, 0 = vers l'avant du robot, 180 = vers l'arrière ;
- x_mm, y_mm : position de l'objectif par rapport au centre du robot (X vers
  l'avant, Y vers la gauche) ; une caméra arrière a donc x_mm négatif ;
- hauteur, inclinaison (sous l'horizontale), roulis : à mesurer avec
  scripts/mesurer_tags.py, caméra par caméra ;
- retourner : caméra montée à l'envers (image tournée de 180°).
"""

import json
from dataclasses import dataclass

from .camera import Montage, charger_camera


@dataclass
class CameraRobot:
    nom: str
    index: int
    modele: str
    montage: Montage
    retourner: bool = False

    def modele_camera(self, largeur, hauteur):
        cam = charger_camera(self.modele)
        if (cam.largeur, cam.hauteur) != (largeur, hauteur):
            cam = cam.redimensionnee(largeur, hauteur)
        return cam

    def en_dict(self):
        m = self.montage
        return {"nom": self.nom, "index": self.index, "modele": self.modele, "hauteur_mm": m.hauteur_mm,
                "inclinaison_deg": m.inclinaison_deg, "roulis_deg": m.roulis_deg, "lacet_deg": m.lacet_deg,
                "x_mm": m.x_mm, "y_mm": m.y_mm, "retourner": self.retourner}


def charger_cameras(chemin):
    with open(chemin, encoding="utf-8") as f:
        donnees = json.load(f)
    cameras = depuis_liste(donnees["cameras"])
    if not cameras:
        raise ValueError(f"{chemin} : aucune caméra")
    return cameras


def sauver_cameras(cameras, chemin, **extra):
    with open(chemin, "w", encoding="utf-8") as f:
        json.dump({"cameras": [c.en_dict() for c in cameras], **extra}, f, indent=2, ensure_ascii=False)


def depuis_liste(liste):
    """Liste de dicts (format du fichier JSON) -> liste de CameraRobot."""
    cameras = []
    for i, c in enumerate(liste):
        montage = Montage(hauteur_mm=float(c["hauteur_mm"]), inclinaison_deg=float(c["inclinaison_deg"]),
                          roulis_deg=float(c.get("roulis_deg", 0.0)), lacet_deg=float(c.get("lacet_deg", 0.0)),
                          x_mm=float(c["x_mm"]), y_mm=float(c.get("y_mm", 0.0)))
        cameras.append(CameraRobot(nom=c.get("nom", f"camera{i}"), index=int(c.get("index", i)),
                                   modele=c.get("modele", "pi_camera_3"), montage=montage,
                                   retourner=bool(c.get("retourner", False))))
    return cameras
