"""
Corrections des roues appliquées par le Pi (fichier config/roues.json).

Les roues mecanum glissent, et DIAMETRE_MM / L_MM de base_pilotee.ino ne sont
jamais tout à fait justes : quand l'Arduino croit avoir avancé de 500 mm, le
robot a peut-être fait 480 mm. La calibration en roulant le mesure avec les
caméras (scripts/calibrer_en_roulant.py) :
  facteur_distance = distance vraie / distance que l'Arduino croit avoir faite
  facteur_rotation = angle vrai / angle que l'Arduino croit avoir tourné
  facteur_crabe    = distance vraie en crabe (sur le côté) / distance que
                     l'Arduino croit avoir faite en crabe

Au lieu de recopier des valeurs dans base_pilotee.ino et de téléverser, le Pi
corrige lui-même, dans les deux sens :
  - consigne envoyée à l'Arduino : vx / fd, vy / fc, w / fr  (le robot fait
    alors vraiment ce qu'on lui demande) ;
  - vitesse renvoyée par l'Arduino : vx × fd, vy × fc, w × fr  (ce que le robot
    fait vraiment, pour l'estimation de la pose entre deux images).

Le crabe a son propre facteur : les rouleaux des roues mecanum glissent bien
plus sur le côté qu'en ligne droite. Mesuré le 03/12/2026 sur 4 matchs du vrai
robot : il ne faisait que 79 % du crabe demandé (98 à 104 % en avant et en
arrière), et rattrapait l'écart à chaque déplacement (6 à 7 s par match en
simulation). Sans facteur_crabe dans le fichier (calibration faite avec
l'ancienne séquence, sans aller-retour en crabe), vy prend le facteur de la
ligne droite, comme avant.

Plafond par roue (08/12/2026) : les moteurs pas à pas décrochent quand une
roue dépasse ~800 mm/s (essai du 08/12 14h16 : 35 % des moments bloqués
au-delà, aucun entre 450 et 700). RouesCorrigees ralentit alors les trois
vitesses dans la même proportion (le robot garde sa direction), comme
l'Arduino au-delà de son propre plafond : tout droit le robot va jusqu'à
~roue_max, en crabe ~roue_max × facteur_crabe, en diagonale ~60 % de
roue_max. Le calcul est fait sur la consigne déjà corrigée, celle que
l'Arduino transforme en pas.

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
PLAGE_CRABE = (0.5, 1.25)          # en crabe les rouleaux glissent : 0,79 mesuré le 03/12/2026


def constante_ino(nom, chemin_ino=CHEMIN_INO):
    """Valeur de « const float NOM = ... ; » dans base_pilotee.ino, ou None."""
    try:
        texte = open(chemin_ino, encoding="utf-8", errors="ignore").read()
    except OSError:
        return None
    m = re.search(r"const\s+float\s+" + nom + r"\s*=\s*([0-9]+(?:\.[0-9]*)?)", texte)
    return float(m.group(1)) if m else None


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


def sauver_roues(chemin, fd, fr, essai=None, date=None, chemin_ino=CHEMIN_INO, facteur_crabe=None,
                 origine_crabe=None):
    """facteur_crabe : None si la calibration ne l'a pas mesuré (vy prend alors
    le facteur de la ligne droite). origine_crabe : d'où il vient (« mesuré par
    cet essai », ou « gardé de l'essai ... » quand la calibration n'a pas pu le
    mesurer et a gardé celui du fichier précédent)."""
    constantes = constantes_arduino(chemin_ino)
    d = {"facteur_distance": round(float(fd), 5), "facteur_rotation": round(float(fr), 5),
         "facteur_crabe": None if facteur_crabe is None else round(float(facteur_crabe), 5),
         "origine_crabe": None if facteur_crabe is None else origine_crabe,
         "mesure_avec": constantes, "essai": essai, "date": date,
         "explication": "Le Pi envoie à l'Arduino vx/facteur_distance, vy/facteur_crabe, w/facteur_rotation, "
                        "et multiplie par ces facteurs les vitesses que l'Arduino renvoie (sans facteur_crabe, "
                        "vy prend facteur_distance). Ne pas modifier DIAMETRE_MM ni L_MM dans base_pilotee.ino "
                        "en plus (ce serait corrigé deux fois).",
         "equivalent_base_pilotee": equivalent_arduino(fd, fr, constantes)}
    with open(chemin, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=2, ensure_ascii=False)
    return d


def charger_roues(chemin=CHEMIN_ROUES, chemin_ino=CHEMIN_INO):
    """(facteur_distance, facteur_rotation, facteur_crabe, message) ;
    (1, 1, None, message) si le fichier n'existe pas ou n'est pas utilisable.
    facteur_crabe vaut None quand le fichier n'en a pas, ou qu'il est hors des
    valeurs plausibles : vy prend alors le facteur de la ligne droite."""
    if not chemin or not os.path.exists(chemin):
        return 1.0, 1.0, None, "Roues : pas de config/roues.json, aucune correction (lance scripts.calibrer_robot)."
    try:
        d = json.load(open(chemin, encoding="utf-8"))
        fd, fr = float(d["facteur_distance"]), float(d["facteur_rotation"])
        fc = None if d.get("facteur_crabe") is None else float(d["facteur_crabe"])
    except (ValueError, KeyError, TypeError) as e:
        return 1.0, 1.0, None, f"Roues : {chemin} illisible ({e}), aucune correction."
    avant, maintenant = d.get("mesure_avec"), constantes_arduino(chemin_ino)
    if avant and maintenant and (abs(avant["DIAMETRE_MM"] - maintenant["DIAMETRE_MM"]) > 1e-6
                                 or abs(avant["L_MM"] - maintenant["L_MM"]) > 1e-6):
        # On pourrait recalculer les facteurs pour les nouvelles valeurs, mais
        # si le fichier .ino n'est pas celui qui est téléversé, on corrigerait
        # à tort : sans correction, l'erreur reste celle des roues (~1 %).
        return 1.0, 1.0, None, (f"Roues : {chemin} a été mesuré avec DIAMETRE_MM = {avant['DIAMETRE_MM']}, "
                                f"L_MM = {avant['L_MM']}, mais arduino/base_pilotee/base_pilotee.ino contient "
                                f"maintenant {maintenant['DIAMETRE_MM']}, {maintenant['L_MM']} ; aucune correction. "
                                "Si ce sont bien les valeurs téléversées, refais scripts.calibrer_robot.")
    if not (PLAGE_DISTANCE[0] <= fd <= PLAGE_DISTANCE[1] and PLAGE_ROTATION[0] <= fr <= PLAGE_ROTATION[1]):
        return 1.0, 1.0, None, (f"Roues : facteurs de {chemin} hors des valeurs plausibles (distance {fd:.3f}, "
                                f"rotation {fr:.3f}) ; aucune correction. Refais scripts.calibrer_robot.")
    message = (f"Roues : corrections de {os.path.relpath(chemin)} appliquées par le Pi : distance × {fd:.4f}, "
               f"rotation × {fr:.4f}")
    if fc is None:
        message += (" ; pas de facteur de crabe dans ce fichier (le crabe prend celui de la ligne droite : "
                    "refais scripts.calibrer_robot pour le mesurer).")
    elif not PLAGE_CRABE[0] <= fc <= PLAGE_CRABE[1]:
        message += (f" ; facteur de crabe {fc:.3f} hors des valeurs plausibles, ignoré (le crabe prend celui de "
                    "la ligne droite). Refais scripts.calibrer_robot.")
        fc = None
    else:
        message += f", crabe × {fc:.4f}."
    return fd, fr, fc, message


class RouesCorrigees:
    """Enveloppe un robot (LiaisonArduino ou RobotSimule) : consignes divisées
    par les facteurs, vitesses renvoyées multipliées. Le reste (arreter,
    couper, messages, pose_vraie...) passe tel quel.
    facteur_crabe None : vy prend le facteur de la ligne droite."""

    def __init__(self, robot, facteur_distance=1.0, facteur_rotation=1.0, facteur_crabe=None,
                 roue_max_mm_s=None, l_mm=None):
        self.robot = robot
        self.fd, self.fr = float(facteur_distance), float(facteur_rotation)
        self.fc = self.fd if facteur_crabe is None else float(facteur_crabe)
        # Plafond par roue (mm/s), None = pas de plafond. l_mm : celui de base_pilotee.ino.
        self.roue_max = None if not roue_max_mm_s else float(roue_max_mm_s)
        if self.roue_max is not None and l_mm is None:
            l_mm = (constantes_arduino() or {}).get("L_MM")
            if l_mm is None:
                raise ValueError("plafond par roue : L_MM introuvable dans base_pilotee.ino")
        self.l_mm = None if l_mm is None else float(l_mm)
        self.echelle = 1.0             # dernière réduction appliquée (1 = aucune)

    def roue_la_plus_rapide(self, vx, vy, w):
        """mm/s de la roue la plus rapide pour une consigne déjà corrigée : les
        quatre roues font vx ± vy ± L·w, avec les quatre combinaisons de signes."""
        return abs(vx) + abs(vy) + (self.l_mm or 0.0) * abs(w)

    def envoyer(self, vx, vy, w):
        a, b, c = vx / self.fd, vy / self.fc, w / self.fr
        self.echelle = 1.0
        if self.roue_max is not None:
            roue = self.roue_la_plus_rapide(a, b, c)
            if roue > self.roue_max:
                self.echelle = self.roue_max / roue
                a, b, c = a * self.echelle, b * self.echelle, c * self.echelle
        self.robot.envoyer(a, b, c)

    def vitesse_reelle(self):
        vx, vy, w = self.robot.vitesse_reelle()
        return vx * self.fd, vy * self.fc, w * self.fr

    def __getattr__(self, nom):
        return getattr(self.robot, nom)
