"""Déblocage (tapis/deblocage.py) : robot coincé dans un mouvement à deux roues (essais du 16/12/2026)."""
import math

from tapis.deblocage import Deblocage

DT = 0.02          # boucle de commande à 50 Hz
PERIODE_CAM = 0.1  # une pose caméra tous les 0,1 s


def rouler(d, commande, duree, t=0.0, pose=(500.0, 500.0, 0.0), suit=lambda c: c, reste=None):
    """Fait tourner le déblocage `duree` secondes avec la même consigne du suivi de chemin.
    suit(commande envoyée) -> ce que le robot fait vraiment (par défaut : il obéit ; None : bloqué).
    Renvoie (t, pose, envoyées, notes)."""
    x, y, cap = pose
    envoyees, notes, t_cam = [], [], t
    fin = t + duree
    while t < fin - 1e-9:
        if t >= t_cam - 1e-9:
            d.mesure(t, (x, y, cap))
            t_cam += PERIODE_CAM
        c, note = d.filtrer(t, commande, reste)
        envoyees.append(c)
        if note:
            notes.append(note)
        r = suit(c)
        if r is not None:
            vx, vy, w = r
            a = math.radians(cap)
            x += (vx * math.cos(a) - vy * math.sin(a)) * DT
            y += (vx * math.sin(a) + vy * math.cos(a)) * DT
            cap += math.degrees(w) * DT
        t += DT
    return t, (x, y, cap), envoyees, notes


BLOQUE = lambda c: None                          # le robot ne bouge pas, quoi qu'on lui envoie


def deux_roues(c):
    """Le robot du 16/12 : immobile quand seules deux roues tournent (pivot autour de l'avant,
    diagonale), il obéit sinon."""
    vx, vy, w = c
    roues = (vx + vy - 213.5 * w, vx - vy + 213.5 * w, vx - vy - 213.5 * w, vx + vy + 213.5 * w)
    m = max(abs(r) for r in roues)
    return None if sum(abs(r) < 0.3 * m for r in roues) >= 2 else c


PIVOT = (0.0, 125.0, -0.7)    # 16/12 12h16 : crabe + rotation, seules les deux roues arrière tournent


def test_robot_qui_obeit_rien_ne_change():
    d = Deblocage()
    for c in [PIVOT, (250.0, 0.0, 0.0), (100.0, -100.0, 0.0), (0.0, 0.0, 1.0)]:
        _, _, envoyees, notes = rouler(d, c, 5.0)
        assert notes == [] and all(e == c for e in envoyees)
    assert d.bilan() == {"declenches": 0, "reussis": 0}


def test_pivot_bloque_tourne_sur_place_puis_repart():
    d = Deblocage()
    # (Le vrai suivi de chemin change sa consigne quand le robot a tourné ; ici elle reste la même,
    # donc le robot se rebloque une seconde après : on s'arrête avant.)
    t, pose, envoyees, notes = rouler(d, PIVOT, 2.2, suit=deux_roues)
    assert len(notes) == 1 and "tourne sur place" in notes[0]
    # Un peu plus d'une seconde de consigne normale, puis la rotation seule (4 roues) : le robot tourne.
    k = envoyees.index((0.0, 0.0, -0.7))
    assert 0.9 <= k * DT <= 1.6
    assert d.reussis == 1 and d.mode() is None          # réussi : la consigne normale a repris
    assert envoyees[-1] == PIVOT
    assert abs(pose[2]) > 10


def test_rien_ne_bouge_essaie_une_autre_composante():
    d = Deblocage()
    _, _, envoyees, notes = rouler(d, PIVOT, 6.0, suit=BLOQUE)
    assert len(notes) >= 2
    assert "tourne sur place" in notes[0] and "crabe" in notes[1]
    assert (0.0, 125.0, 0.0) in envoyees                 # crabe seul : les quatre roues
    assert d.reussis == 0


def test_diagonale_bloquee_avance_puis_crabe():
    d = Deblocage()
    diag = (100.0, -100.0, 0.0)                           # avant gauche + arrière droite seules
    _, pose, envoyees, notes = rouler(d, diag, 2.2, suit=deux_roues)
    assert "avance" in notes[0]
    assert (100.0, 0.0, 0.0) in envoyees
    assert pose[0] > 525 and d.reussis == 1 and envoyees[-1] == diag


def test_pres_du_but_ou_trop_lent_rien():
    d = Deblocage()
    _, _, _, notes = rouler(d, PIVOT, 4.0, suit=BLOQUE, reste=50.0)    # ventouses contre la pile
    assert notes == []
    _, _, _, notes = rouler(Deblocage(), (30.0, 0.0, 0.05), 4.0, suit=BLOQUE)    # 41 mm/s « de roue »
    assert notes == []


def test_sans_camera_rien():
    d = Deblocage()
    t = 0.0
    while t < 4.0:
        c, note = d.filtrer(t, PIVOT)
        assert c == PIVOT and note is None
        t += DT


def test_reinitialiser_oublie_la_fenetre():
    d = Deblocage()
    t, pose, _, notes = rouler(d, PIVOT, 0.9, suit=BLOQUE)
    d.reinitialiser()                                     # recalage, geste...
    t, pose, _, notes2 = rouler(d, PIVOT, 0.9, t=t, pose=pose, suit=BLOQUE)
    assert notes == [] and notes2 == []


def test_vraie_sequence_du_16_12():
    """12h16m27, de 4 à 22 s : vy 125, w -0,7 ; le robot n'a bougé que de 0 à 12 mm toutes les 2 s.
    Avec le déblocage, il tourne sur place au bout d'une seconde environ."""
    d = Deblocage()
    _, _, envoyees, notes = rouler(d, (3.0, 125.0, -0.73), 2.0, suit=BLOQUE)
    assert notes and any(e[0] == 0.0 and e[1] == 0.0 and e[2] < -0.5 for e in envoyees)
