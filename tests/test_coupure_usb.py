"""Coupure de l'USB pendant une partie (16/12/2026 : les ports USB du Pi ont
sauté deux fois quand les pompes de la came tournaient, et piloter.py
s'arrêtait sur « write failed: [Errno 5] Input/output error »). Les liaisons
avec la base et avec la came ne doivent plus planter : elles rouvrent le port
et reprennent quand la carte a redémarré."""

import queue
import time

from tapis import came as C
from tapis.pilotage import LiaisonArduino

PRET_BASE = "PRET base_pilotee accel=2000 vmax=1000 roue_pas_s=6500"
PRET_CAME = "PRET came servo=9 pompes=5 vanne=-1"


class SerieFragile:
    """Port série en mémoire qu'on peut « débrancher » : ensuite, lire et
    écrire lèvent OSError(5), comme sur le Pi quand l'USB saute."""

    def __init__(self, lignes=()):
        self.entree = queue.Queue()
        for l in lignes:
            self.entree.put(l)
        self.ecrit = []
        self.coupee = False
        self.fermee = False

    def readline(self):
        if self.coupee:
            time.sleep(0.01)
            raise OSError(5, "Input/output error")
        try:
            return (self.entree.get(timeout=0.02) + "\n").encode()
        except queue.Empty:
            return b""

    def write(self, b):
        if self.coupee:
            raise OSError(5, "Input/output error")
        self.ecrit.append(b.decode())

    def close(self):
        self.fermee = True


class Fabrique:
    """Ouvre les ports l'un après l'autre ; None = la carte n'est pas encore revenue."""

    def __init__(self, *series):
        self.series = list(series)

    def __call__(self):
        s = self.series.pop(0)
        if s is None:
            raise OSError(2, "No such file or directory")
        return s


def attendre(condition, delai=2.0):
    fin = time.monotonic() + delai
    while time.monotonic() < fin:
        if condition():
            return True
        time.sleep(0.01)
    return False


def test_base_se_rebranche_apres_une_coupure():
    s1, s2 = SerieFragile([PRET_BASE]), SerieFragile()
    base = LiaisonArduino("/dev/ttyACM0", ouvrir=Fabrique(s1, None, s2), rebrancher_s=0.02, attente_pret_s=1.0)
    assert base.pret.is_set() and base.reglages["vmax"] == 1000.0
    assert base.envoyer(100, 0, 0.5) is True
    assert s1.ecrit == ["V 100 0 500\n"]
    s1.coupee = True
    assert base.envoyer(100, 0, 0.5) is False                  # plus d'exception : l'ordre est perdu, c'est tout
    assert base.arreter() is False
    assert base.coupures == 1 and s1.fermee
    assert attendre(lambda: base.serie is s2)                   # rouvert au 2e essai (le 1er : carte pas revenue)
    assert base.envoyer(50, 0, 0) is False                      # la carte redémarre : rien avant son PRET
    s2.entree.put(PRET_BASE)
    assert attendre(base.pret.is_set)
    assert base.envoyer(50, 0, 0) is True and s2.ecrit == ["V 50 0 0\n"]
    assert base.coupures == 1
    assert any("liaison perdue" in m for m in base.messages)
    assert any("liaison rétablie" in m for m in base.messages)


def test_base_sans_pret_apres_la_coupure():
    """Un programme qui ne dit pas PRET : les ordres reprennent quand même au bout de attente_pret_s."""
    s1, s2 = SerieFragile([PRET_BASE]), SerieFragile()
    base = LiaisonArduino("/dev/ttyACM0", ouvrir=Fabrique(s1, s2), rebrancher_s=0.02, attente_pret_s=0.3)
    s1.coupee = True
    base.arreter()
    assert attendre(lambda: base.serie is s2)
    assert base.arreter() is False
    time.sleep(0.35)
    assert base.arreter() is True and s2.ecrit == ["S\n"]


def test_came_se_rebranche_et_retrouve_sa_position():
    s1, s2 = SerieFragile([PRET_CAME]), SerieFragile()
    came = C.LiaisonCame("/dev/ttyUSB0", ouvrir=Fabrique(s1, None, s2), rebrancher_s=0.02, signe_de_vie_s=0.02,
                         attente_pret_s=1.0, course_deg=270.0)
    assert came.pret.is_set()
    came.vitesse(120)
    came.angle(225)
    came.pompes(True)
    s1.coupee = True
    assert attendre(lambda: came.coupures == 1)                 # vu par le signe de vie ou par la lecture
    assert attendre(lambda: came.serie is s2)
    s2.entree.put(PRET_CAME)
    assert attendre(lambda: "A 150.0\n" in s2.ecrit)
    came.fermer()
    ecrit = "".join(s2.ecrit)
    assert "M 80\n" in ecrit and "A 150.0\n" in ecrit           # angle et vitesse redonnés à la carte
    assert "P 1\n" not in ecrit                                  # les pompes, non
    assert came.coupures == 1


def test_came_donnee_par_un_objet_serie_ne_se_rebranche_pas():
    """Sans fonction pour rouvrir le port (essais), une coupure est seulement notée, comme avant."""
    s = SerieFragile([PRET_CAME])
    came = C.LiaisonCame(serie=s, signe_de_vie_s=0.02, attente_pret_s=1.0)
    s.coupee = True
    assert attendre(lambda: any("liaison perdue" in m for m in came.messages))
    came.angle(10)                                                # ne lève rien
    assert came.coupures == 0
    came.fermer()
