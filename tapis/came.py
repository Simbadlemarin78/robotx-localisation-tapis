"""
La came à ventouses (le « retournator » de la Team Pickup) : un servo qui
tourne la came, des pompes à vide qui font tenir les pierres sur les
ventouses.

Elle est commandée par une petite carte à part (arduino/came/came.ino, Arduino
Uno ou Nano), branchée en USB sur le Pi à côté de l'Arduino de la base. La base
n'est pas touchée.

Trois couches :
  - LiaisonCame : la liaison série avec la carte (une commande par ligne, voir
    came.ino), plus un signe de vie toutes les 0,25 s (sans lui, la carte coupe
    tout au bout de 1 s) ;
  - CameSimulee : la même chose sans matériel (simulation, essais sur le PC) ;
  - Came : ce que la partie demande, en mots (« aspirer », « lacher »,
    « basculer »...), traduit en angles et en pompes d'après config/came.json.

Les angles du servo pour chaque position (transport, prise, bascule) se
règlent sans mesurer : scripts/tester_came.py --regler fait tourner la came
degré par degré, et enregistre l'angle quand la position est bonne à l'œil.

Les angles sont de VRAIS degrés. La carte, elle, ne connaît que la place du
servo sur sa course, notée de 0 (impulsion la plus courte) à 180 (la plus
longue) ; `course_servo_deg` (config/came.json) dit combien de vrais degrés fait
cette course : 180 ou 270 selon le modèle du servo. La conversion est faite ici
(LiaisonCame), pas dans la carte : changer de servo ne demande pas de
téléverser.
"""

import copy
import glob
import json
import os
import threading
import time
from collections import deque

CHEMIN_CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "came.json")
POSITIONS = ("transport", "prise", "bascule")

REGLAGES_DEFAUT = {
    # Course du servo : vrais degrés entre l'impulsion la plus courte et la plus longue (180 ou 270 selon le modèle).
    "course_servo_deg": 180.0,
    # Angles du servo (vrais degrés, de 0 à course_servo_deg) : valeurs d'attente, à régler avec
    # scripts/tester_came.py --regler.
    "angles_deg": {"transport": 90.0, "prise": 90.0, "bascule": 0.0},
    # Facultatif : "pose" dans angles_deg = angle où la came redescend avant de lâcher (came qui soulève
    # la pile en transport). Absent : les pompes s'éteignent là où est la came.
    "vitesse_servo_deg_s": 120.0,      # le servo tourne au plus à cette vitesse, en vrais degrés (0 : d'un coup)
    "temps_vide_s": 0.6,               # pompes allumées au contact : la pile est tenue au bout de ce temps
    "temps_lacher_s": 0.4,             # pompes éteintes : la pile est lâchée au bout de ce temps
    "temps_bascule_s": 1.0,            # quart de tour de la came
    # Commande au clavier (scripts/tester_came.py --clavier) : une touche = un angle ; au_demarrage = la touche
    # dont l'angle est pris au lancement. Les touches a et q sont réservées aux pompes.
    "touches": {},
}


# ----------------------------------------------------------- réglages
def charger_reglages(chemin=CHEMIN_CONFIG):
    """config/came.json par-dessus les valeurs par défaut (clé absente = défaut)."""
    r = copy.deepcopy(REGLAGES_DEFAUT)
    if chemin and os.path.exists(chemin):
        with open(chemin, encoding="utf-8") as f:
            lu = json.load(f)
        for cle, val in lu.items():
            if cle.startswith("_"):
                continue
            if isinstance(val, dict) and isinstance(r.get(cle), dict):
                r[cle].update({k: v for k, v in val.items() if not k.startswith("_")})
            else:
                r[cle] = val
    return r


def enregistrer_angle(position, angle, chemin=CHEMIN_CONFIG):
    """Écrit l'angle d'une position dans config/came.json (le reste du fichier,
    commentaires compris, est gardé)."""
    if position not in POSITIONS:
        raise ValueError(f"position inconnue : {position} (attendu : {', '.join(POSITIONS)})")
    lu = {}
    if os.path.exists(chemin):
        with open(chemin, encoding="utf-8") as f:
            lu = json.load(f)
    angles = lu.setdefault("angles_deg", {})
    angles[position] = round(float(angle), 1)
    angles["_source"] = (f"Réglés sur la came avec scripts/tester_came.py --regler (dernier : {position}, "
                         f"le {time.strftime('%d/%m/%Y à %Hh%M')}).")
    with open(chemin, "w", encoding="utf-8") as f:
        json.dump(lu, f, ensure_ascii=False, indent=2)
        f.write("\n")


# ------------------------------------------------------ liaison série
def lire_etat(ligne):
    """« E <pompes> <angle> <angle visé> <vanne> <millis> » -> dict, ou None.
    angle : None tant que le servo n'a reçu aucune commande (-1 sur la ligne)."""
    mots = ligne.split()
    if len(mots) != 6 or mots[0] != "E":
        return None
    try:
        p, a, v, va, ms = int(mots[1]), float(mots[2]), float(mots[3]), int(mots[4]), int(mots[5])
    except ValueError:
        return None
    return {"pompes": p == 1, "angle": None if a < 0 else a, "vise": v, "vanne": va == 1, "millis": ms}


class LiaisonCame:
    """Liaison USB série avec arduino/came/came.ino.

    `serie` : objet déjà ouvert qui a write/readline (essais sans matériel) ;
    sinon le port est ouvert ici (python3-serial).
    `course_deg` : vrais degrés que fait le servo sur toute sa course (180 ou
    270). Angles et vitesses sont donnés et rendus ici en vrais degrés ; la
    carte reçoit la place sur la course, de 0 à 180.

    Si l'USB saute (16/12/2026 : surcharge des ports USB du Pi quand les
    pompes tournent), le port est rouvert toutes les `rebrancher_s` secondes
    (`ouvrir` : fonction qui l'ouvre ; par défaut, quand `serie` n'est pas
    donné). Quand la carte a redit PRET, le dernier angle et la dernière
    vitesse demandés lui sont redonnés ; les pompes, non (ce sont elles qui
    ont pu faire sauter l'USB, et la pile est de toute façon tombée)."""

    nom = "carte de la came"

    def __init__(self, port=None, debit=115200, serie=None, signe_de_vie_s=0.25, attente_pret_s=4.0,
                 course_deg=180.0, ouvrir=None, rebrancher_s=0.5):
        self.course_deg = float(course_deg)
        if ouvrir is None and serie is None:
            import serial                # importé ici : la simulation n'en a pas besoin
            ouvrir = lambda: serial.Serial(port, debit, timeout=0.1)  # noqa: E731
        if serie is None:
            serie = ouvrir()
        self.port = port
        self.serie = serie
        self._ouvrir, self.rebrancher_s = ouvrir, rebrancher_s
        self.verrou_liaison = threading.Lock()
        self.coupures = 0
        self._derniers = {}              # dernier ordre « A » (angle) et « M » (vitesse), redonnés après une coupure
        self.verrou = threading.Lock()
        self.messages = deque(maxlen=50)
        self._etat, self.t_etat = None, None
        self.pret = threading.Event()
        self.en_marche = True
        self.signe_de_vie_s = signe_de_vie_s
        threading.Thread(target=self._lire, daemon=True).start()
        # L'ouverture du port redémarre l'Uno : on attend son message de démarrage.
        if attente_pret_s and not self.pret.wait(timeout=attente_pret_s):
            self.messages.append("pas de message « PRET came » (programme came.ino téléversé ? bon port ?)")
        threading.Thread(target=self._vivre, daemon=True).start()

    def _lire(self):
        while self.en_marche:
            serie = self.serie
            if serie is None:            # coupure : _rebrancher rouvre le port
                time.sleep(0.05)
                continue
            try:
                ligne = serie.readline()
            except Exception as e:      # câble débranché, USB coupé
                if not self._perdue(serie, e):
                    return
                continue
            ligne = (ligne.decode(errors="ignore") if isinstance(ligne, bytes) else ligne).strip()
            if not ligne:
                continue
            e = lire_etat(ligne)
            if e is not None:
                with self.verrou:
                    self._etat, self.t_etat = e, time.monotonic()
                continue
            if ligne.startswith("PRET"):
                if ligne.split()[1:2] == ["came"]:
                    self.pret.set()
                    if self.coupures:    # la carte a redémarré après une coupure : on lui redonne sa position
                        for ordre in list(self._derniers.values()):
                            self._ecrire(ordre)
                else:
                    self.messages.append(f"ce port n'est pas la carte de la came : « {ligne} »")
            self.messages.append(ligne)

    def _vivre(self):
        while self.en_marche:
            self._ecrire("?")
            time.sleep(self.signe_de_vie_s)

    def _perdue(self, serie, erreur):
        """L'USB a sauté. True : le port sera rouvert ; False : impossible (pas de fonction `ouvrir`)."""
        if self._ouvrir is None:
            self.messages.append(f"liaison perdue : {erreur}")
            return False
        with self.verrou_liaison:
            if self.serie is not serie:          # déjà vu par l'autre fil
                return True
            self.serie = None
            self.coupures += 1
            self.pret.clear()
        message = f"liaison perdue ({erreur}) : je rouvre {self.port}"
        self.messages.append(message)
        print("Came :", message, flush=True)
        try:
            serie.close()
        except Exception:
            pass
        threading.Thread(target=self._rebrancher, daemon=True).start()
        return True

    def _rebrancher(self):
        while self.en_marche:
            time.sleep(self.rebrancher_s)
            try:
                serie = self._ouvrir()
            except Exception:
                continue                         # la carte n'est pas encore revenue
            with self.verrou_liaison:
                self.serie = serie
            message = f"liaison rétablie sur {self.port} (coupure n° {self.coupures})"
            self.messages.append(message)
            print("Came :", message, flush=True)
            return

    def _ecrire(self, texte):
        if texte[:2] in ("A ", "M "):
            self._derniers[texte[0]] = texte
        serie = self.serie
        if serie is None:
            return
        try:
            with self.verrou:
                serie.write((texte + "\n").encode())
        except Exception as e:
            self.messages.append(f"écriture impossible : {e}")
            if self._ouvrir is not None:
                self._perdue(serie, e)

    def pompes(self, oui):
        self._ecrire("P 1" if oui else "P 0")

    def angle(self, a):
        a = min(self.course_deg, max(0.0, float(a)))
        self._ecrire(f"A {a * 180.0 / self.course_deg:.1f}")

    def vitesse(self, deg_s):
        self._ecrire(f"M {max(0.0, float(deg_s)) * 180.0 / self.course_deg:.0f}")

    def lacher(self):
        self._ecrire("L")

    def couper(self):
        self._ecrire("O")

    def etat(self):
        """Dernier état reçu : pompes, angle (None : servo pas encore commandé),
        vise, vanne, frais (reçu il y a moins de 0,5 s). Angles en vrais degrés."""
        with self.verrou:
            e = dict(self._etat) if self._etat else {"pompes": False, "angle": None, "vise": None, "vanne": False}
            e["frais"] = self.t_etat is not None and time.monotonic() - self.t_etat < 0.5
        for cle in ("angle", "vise"):
            if e.get(cle) is not None:
                e[cle] = round(e[cle] * self.course_deg / 180.0, 1)
        return e

    def fermer(self):
        self.couper()
        self.en_marche = False
        time.sleep(0.05)
        try:
            self.serie.close()
        except Exception:
            pass


class CameSimulee:
    """La carte de la came sans matériel : mêmes commandes, le servo tourne à
    la vitesse réglée (horloge : time.monotonic, ou une autre pour les essais)."""

    nom = "came simulée"

    def __init__(self, horloge=time.monotonic, course_deg=180.0):
        self.course_deg = float(course_deg)
        self.horloge = horloge
        self.messages = deque(["PRET came (simulée)"], maxlen=50)
        self.pret = threading.Event()
        self.pret.set()
        self._pompes, self._vanne = False, False
        self._angle, self._vise, self._t = None, None, horloge()
        self._vitesse = 120.0
        self.commandes = []              # (instant, commande), pour les essais

    def _avancer(self):
        t = self.horloge()
        dt, self._t = max(0.0, t - self._t), t
        if self._angle is not None and self._vise is not None and self._angle != self._vise:
            pas = 1e9 if self._vitesse <= 0 else self._vitesse * dt
            d = self._vise - self._angle
            self._angle = self._vise if abs(d) <= pas else self._angle + (pas if d > 0 else -pas)

    def _noter(self, c):
        self._avancer()
        self.commandes.append((self.horloge(), c))

    def pompes(self, oui):
        self._noter("P 1" if oui else "P 0")
        self._pompes = bool(oui)
        if oui:
            self._vanne = False

    def angle(self, a):
        self._noter(f"A {float(a):.1f}")
        a = min(self.course_deg, max(0.0, float(a)))
        self._vise = a
        if self._angle is None:
            self._angle = a

    def vitesse(self, deg_s):
        self._noter(f"M {float(deg_s):.0f}")
        self._vitesse = max(0.0, float(deg_s))

    def lacher(self):
        self._noter("L")
        self._pompes = False

    def couper(self):
        self._noter("O")
        self._pompes, self._vanne, self._angle = False, False, None

    def etat(self):
        self._avancer()
        return {"pompes": self._pompes, "angle": None if self._angle is None else round(self._angle, 1),
                "vise": self._vise, "vanne": self._vanne, "frais": True}

    def fermer(self):
        self.couper()


# ----------------------------------------------- trouver la carte de la came
def ports_serie():
    """Ports série où une carte Arduino peut être branchée."""
    ports = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if not ports:                        # Windows (essais sur le PC)
        try:
            from serial.tools import list_ports
            ports = sorted(p.device for p in list_ports.comports())
        except ImportError:
            pass
    return ports


def identifier(port, attente_s=4.0, debit=115200):
    """Ce que la carte branchée sur ce port annonce au démarrage : « came »,
    « base_pilotee », autre chose, ou None (rien reçu). Ouvrir le port
    redémarre la carte."""
    import serial
    try:
        s = serial.Serial(port, debit, timeout=0.2)
    except Exception:
        return None
    try:
        fin = time.monotonic() + attente_s
        while time.monotonic() < fin:
            ligne = s.readline().decode(errors="ignore").strip()
            if ligne.startswith("PRET"):
                mots = ligne.split()
                return mots[1] if len(mots) > 1 else "?"
        return None
    finally:
        s.close()


def trouver_port_came(exclure=()):
    """Le port de la carte de la came (celle qui répond « PRET came »), ou
    None. Les ports de `exclure` (celui de la base, déjà ouvert) ne sont pas
    touchés."""
    for port in ports_serie():
        if port in exclure:
            continue
        if identifier(port) == "came":
            return port
    return None


def ouvrir(port="auto", simulation=False, exclure=(), course_deg=180.0):
    """La liaison avec la came : simulée, sur le port donné, ou trouvée toute
    seule (« auto ») parmi les ports série qui ne sont pas dans `exclure`.
    `course_deg` : course du servo en vrais degrés (réglage course_servo_deg)."""
    if simulation or port == "simulation":
        return CameSimulee(course_deg=course_deg)
    if port in (None, "", "auto"):
        port = trouver_port_came(exclure)
        if port is None:
            raise RuntimeError("carte de la came introuvable : aucun port série ne répond « PRET came ». "
                               "Câble USB branché sur le Pi ? Programme arduino/came/came.ino téléversé ?")
    return LiaisonCame(port, course_deg=course_deg)


# ------------------------------------------------------------ la came
class Came:
    """Ce que la partie (jeu/partie.py, par Pilote.actionner) demande à la
    came, traduit en commandes pour la carte.

    Gestes :
      preparer   avant d'aller prendre une pile : came en position de prise
      aspirer    fin de l'approche d'une prise : pompes allumées, came en prise
      pris       la pile est tenue : came en position de transport
      lacher     pose (ou pose par terre) : pompes éteintes, vanne ouverte ; avec un angle « pose »
                 réglé (angles_deg.pose), la came y redescend d'abord, et les pompes s'éteignent
                 quand elle y est (fil à part : la partie n'attend pas)
      basculer   quart de tour : came en position de bascule
      fin        fin du match (100 s) : tout coupé
      fin_essai  fin d'un essai (--essai-prise) : la came garde la pile
      couper     tout coupé
    """

    GESTES = ("preparer", "aspirer", "pris", "lacher", "basculer", "fin", "fin_essai", "couper")

    def __init__(self, liaison, reglages=None, journal=None):
        self.liaison = liaison
        self.reglages = reglages or charger_reglages()
        self.journal = journal or (lambda texte: print(texte, flush=True))
        self.dernier = None              # (geste, instant)
        self.vise = None                 # dernier angle demandé (vrais degrés), None : pas encore commandé
        self.n_geste = 0                 # un geste nouveau annule le lâcher différé d'avant
        self.liaison.vitesse(self.reglages["vitesse_servo_deg_s"])

    def angle_de(self, position):
        return float(self.reglages["angles_deg"][position])

    def angle_pose(self):
        """Angle où la came redescend avant de lâcher, ou None (lâcher là où elle est)."""
        a = self.reglages["angles_deg"].get("pose")
        return None if a is None else float(a)

    def aller(self, position):
        self.aller_angle(self.angle_de(position))

    def aller_angle(self, a):
        self.vise = float(a)
        self.liaison.angle(self.vise)

    def trajet_s(self, de, vers):
        """Temps que met le servo pour aller d'un angle à l'autre (vrais degrés), à la vitesse réglée.
        Angle de départ inconnu : toute la course."""
        v = float(self.reglages["vitesse_servo_deg_s"])
        if de is None:
            de = vers + float(self.reglages["course_servo_deg"])
        return 0.3 if v <= 0 else abs(float(vers) - float(de)) / v

    def _lacher_dans(self, delai, n):
        def lacher():
            time.sleep(delai)
            if self.n_geste == n:        # aucun autre geste depuis : on lâche
                self.liaison.lacher()
        threading.Thread(target=lacher, daemon=True).start()

    def geste(self, nom):
        if nom not in self.GESTES:
            raise ValueError(f"geste inconnu pour la came : {nom}")
        self.dernier = (nom, time.monotonic())
        self.n_geste += 1
        if nom in ("preparer", "aspirer"):
            self.aller("prise")
            if nom == "aspirer":
                self.liaison.pompes(True)
        elif nom == "pris":
            self.aller("transport")
        elif nom == "lacher":
            a, de = self.angle_pose(), self.vise
            if a is None or (de is not None and abs(a - de) < 0.5):
                self.liaison.lacher()
            else:                        # redescendre, puis lâcher quand la came y est
                self.aller_angle(a)
                self._lacher_dans(self.trajet_s(de, a) + 0.1, self.n_geste)
        elif nom == "basculer":
            self.aller("bascule")
        elif nom in ("fin", "couper"):
            self.liaison.couper()

    def duree(self, type_action):
        """Temps du geste (s) pour la partie : prendre, poser, basculer. Une pose avec un angle « pose »
        compte aussi la descente de la came (depuis la position de transport)."""
        poser = float(self.reglages["temps_lacher_s"])
        a = self.angle_pose()
        if a is not None:
            depart = self.vise if self.vise is not None else self.angle_de("transport")
            if abs(a - depart) >= 0.5:
                poser += self.trajet_s(depart, a) + 0.1
        return {"prendre": self.reglages["temps_vide_s"], "poser": poser,
                "basculer": self.reglages["temps_bascule_s"]}.get(type_action)

    def etat(self):
        e = self.liaison.etat()
        e["liaison"] = getattr(self.liaison, "nom", "?")
        return e

    def fermer(self):
        self.liaison.fermer()
