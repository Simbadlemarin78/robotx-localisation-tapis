"""
Corrections des roues appliquées par le Pi (fichier config/roues.json).

Les roues mecanum glissent, et DIAMETRE_MM / L_MM de base_pilotee.ino ne sont
jamais tout à fait justes : quand l'Arduino croit avoir avancé de 500 mm, le
robot a peut-être fait 480 mm. La calibration en roulant le mesure avec les
caméras (scripts/calibrer_en_roulant.py) :
  facteur_distance = distance vraie / distance que l'Arduino croit avoir faite
  facteur_rotation = angle vrai / angle que l'Arduino croit avoir tourné

Au lieu de recopier des valeurs dans base_pilotee.ino et de téléverser, le Pi
corrige lui-même, dans les deux sens :
  - consigne envoyée à l'Arduino : vx / fd, vy / fd, w / fr  (le robot fait
    alors vraiment ce qu'on lui demande) ;
  - vitesse renvoyée par l'Arduino : vx × fd, vy × fd, w × fr  (ce que le robot
    fait vraiment, pour l'estimation de la pose entre deux images).
vy prend le facteur de la ligne droite (la séquence de calibration ne glisse
pas en crabe).

Les facteurs valent pour les DIAMETRE_MM et L_MM du programme Arduino au moment
de la mesure ; ils sont notés dans le fichier (lus dans arduino/base_pilotee/
base_pilotee.ino, qu'on suppose être le programme téléversé). Si ce fichier a
d'autres valeurs au chargement, les facteurs ne sont pas appliqués et un
message demande de refaire la calibration.
"""

import json
import os
import re

RACINE = os.path.join(os.path.dirname(__file__), "..")
CHEMIN_ROUES = os.path.join(RACINE, "config", "roues.json")
CHEMIN_INO = os.path.join(RACINE, "arduino", "base_pilotee", "base_pilotee.ino")
PLAGE_DISTANCE = (0.8, 1.25)       # au-delà : erreur de MICROPAS, de DIAMETRE_MM, ou mesure fausse
PLAGE_ROTATION = (0.7, 1.4)        # L_MM est souvent une estimation grossière


def constantes_arduino(chemin_ino=CHEMIN_INO):
    """{"DIAMETRE_MM": float, "L_MM": float} lus dans base_pilotee.ino ;
    None si le fichier ou une des deux valeurs manque."""
    try:
        texte = open(chemin_ino, encoding="utf-8", errors="ignore").read()
    except OSError:
        return None
    valeurs = {}
    for nom in ("DIAMETRE_MM", "L_MM"):
        m = re.search(r"const\s+float\s+" + nom + r"\s*=\s*([0-9]+(?:\.[0-9]*)?)", texte)
        if not m:
            return None
        valeurs[nom] = float(m.group(1))
    return valeurs


def equivalent_arduino(fd, fr, constantes):
    """Valeurs de base_pilotee.ino qui donneraient le même résultat sans
    correction par le Pi. Changer DIAMETRE_MM change aussi la vitesse des roues
    en rotation, d'où L_MM × fd / fr (et pas seulement L_MM / fr)."""
    if not constantes:
        return None
    return {"DIAMETRE_MM": round(constantes["DIAMETRE_MM"] * fd, 2),
            "L_MM": round(constantes["L_MM"] * fd / fr, 1)}


def sauver_roues(chemin, fd, fr, essai=None, date=None, chemin_ino=CHEMIN_INO):
    constantes = constantes_arduino(chemin_ino)
    d = {"facteur_distance": round(float(fd), 5), "facteur_rotation": round(float(fr), 5),
         "mesure_avec": constantes, "essai": essai, "date": date,
         "explication": "Le Pi envoie à l'Arduino vx/facteur_distance, vy/facteur_distance, w/facteur_rotation, "
                        "et multiplie par ces facteurs les vitesses que l'Arduino renvoie. Ne pas modifier "
                        "DIAMETRE_MM ni L_MM dans base_pilotee.ino en plus (ce serait corrigé deux fois).",
         "equivalent_base_pilotee": equivalent_arduino(fd, fr, constantes)}
    with open(chemin, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=2, ensure_ascii=False)
    return d


def charger_roues(chemin=CHEMIN_ROUES, chemin_ino=CHEMIN_INO):
    """(facteur_distance, facteur_rotation, message) ; (1, 1, message) si le
    fichier n'existe pas ou n'est pas utilisable."""
    if not chemin or not os.path.exists(chemin):
        return 1.0, 1.0, "Roues : pas de config/roues.json, aucune correction (lance scripts.calibrer_robot)."
    try:
        d = json.load(open(chemin, encoding="utf-8"))
        fd, fr = float(d["facteur_distance"]), float(d["facteur_rotation"])
    except (ValueError, KeyError, TypeError) as e:
        return 1.0, 1.0, f"Roues : {chemin} illisible ({e}), aucune correction."
    avant, maintenant = d.get("mesure_avec"), constantes_arduino(chemin_ino)
    if avant and maintenant and (abs(avant["DIAMETRE_MM"] - maintenant["DIAMETRE_MM"]) > 1e-6
                                 or abs(avant["L_MM"] - maintenant["L_MM"]) > 1e-6):
        # On pourrait recalculer les facteurs pour les nouvelles valeurs, mais
        # si le fichier .ino n'est pas celui qui est téléversé, on corrigerait
        # à tort : sans correction, l'erreur reste celle des roues (~1 %).
        return 1.0, 1.0, (f"Roues : {chemin} a été mesuré avec DIAMETRE_MM = {avant['DIAMETRE_MM']}, "
                          f"L_MM = {avant['L_MM']}, mais arduino/base_pilotee/base_pilotee.ino contient maintenant "
                          f"{maintenant['DIAMETRE_MM']}, {maintenant['L_MM']} ; aucune correction. Si ce sont bien "
                          "les valeurs téléversées, refais scripts.calibrer_robot.")
    if not (PLAGE_DISTANCE[0] <= fd <= PLAGE_DISTANCE[1] and PLAGE_ROTATION[0] <= fr <= PLAGE_ROTATION[1]):
        return 1.0, 1.0, (f"Roues : facteurs de {chemin} hors des valeurs plausibles (distance {fd:.3f}, "
                          f"rotation {fr:.3f}) ; aucune correction. Refais scripts.calibrer_robot.")
    return fd, fr, (f"Roues : corrections de {os.path.relpath(chemin)} appliquées par le Pi : distance × {fd:.4f}, "
                    f"rotation × {fr:.4f}.")


class RouesCorrigees:
    """Enveloppe un robot (LiaisonArduino ou RobotSimule) : consignes divisées
    par les facteurs, vitesses renvoyées multipliées. Le reste (arreter,
    couper, messages, pose_vraie...) passe tel quel."""

    def __init__(self, robot, facteur_distance=1.0, facteur_rotation=1.0):
        self.robot = robot
        self.fd, self.fr = float(facteur_distance), float(facteur_rotation)

    def envoyer(self, vx, vy, w):
        self.robot.envoyer(vx / self.fd, vy / self.fd, w / self.fr)

    def vitesse_reelle(self):
        vx, vy, w = self.robot.vitesse_reelle()
        return vx * self.fd, vy * self.fd, w * self.fr

    def __getattr__(self, nom):
        return getattr(self.robot, nom)
