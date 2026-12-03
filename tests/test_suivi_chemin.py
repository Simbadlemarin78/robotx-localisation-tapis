"""Suivi d'un chemin entier (tapis/pilotage.py, SuiviChemin et ConduiteChemin) : le robot enchaîne
les lignes droites sans s'arrêter, tourne en roulant, et arrive où on lui a dit, au cap demandé."""

import math

from jeu.partie import ConducteurSimule
from tapis.reperes import ecart_angle_deg

DT = 0.02


def rouler(chemin, vitesse=600.0, duree_max=20.0, tol=(8.0, 2.0)):
    """Suit le chemin depuis sa première pose. Renvoie (conducteur, durée, vitesses relevées)."""
    cond = ConducteurSimule(chemin[0], vitesse, dt=DT)
    numero = cond.conduite.suivre(chemin, tol)
    t, vitesses = 0.0, []
    while cond.conduite.etat(numero) == "en_route" and t < duree_max:
        t += DT
        cond.avancer(DT, t)
        vitesses.append(cond.conduite.vitesse())
    assert cond.conduite.etat(numero) == "arrive", "le robot n'est pas arrivé"
    return cond, t, vitesses


def ecart(pose, but):
    return math.hypot(pose[0] - but[0], pose[1] - but[1]), abs(ecart_angle_deg(pose[2], but[2]))


def test_ligne_droite():
    chemin = [(500.0, 500.0, 0.0), (2500.0, 500.0, 0.0)]
    cond, t, vitesses = rouler(chemin)
    d, a = ecart(cond.pose_vraie(), chemin[-1])
    assert d <= 8.0 and a <= 2.0
    assert 590.0 < max(vitesses) <= 601.0            # il atteint sa vitesse, sans la dépasser
    assert t < 6.5                                   # 2 m : accélération, palier à 600 mm/s, freinage


def test_deux_lignes_sans_s_arreter_au_coin():
    """Un coin à 45° : le robot ralentit pour le prendre, il ne s'y arrête pas."""
    chemin = [(500.0, 500.0, 0.0), (1100.0, 500.0, 0.0), (1500.0, 900.0, 0.0)]
    cond, t, vitesses = rouler(chemin)
    d, a = ecart(cond.pose_vraie(), chemin[-1])
    assert d <= 8.0 and a <= 2.0
    milieu = vitesses[len(vitesses) // 5: -len(vitesses) // 5]
    assert min(milieu) > 100.0


def test_tourne_en_roulant():
    """Le cap change le long de la ligne droite (le robot est holonome) : pas d'arrêt pour tourner."""
    chemin = [(500.0, 500.0, 0.0), (1500.0, 500.0, 90.0)]
    cond, t, vitesses = rouler(chemin)
    d, a = ecart(cond.pose_vraie(), chemin[-1])
    assert d <= 8.0 and a <= 2.0
    assert t < 5.0


def test_rotation_sur_place_puis_ligne():
    chemin = [(500.0, 500.0, 0.0), (500.0, 500.0, 180.0), (900.0, 500.0, 180.0)]
    cond, t, vitesses = rouler(chemin)
    d, a = ecart(cond.pose_vraie(), chemin[-1])
    assert d <= 8.0 and a <= 2.0


def test_nouveau_chemin_en_route():
    """Un nouveau chemin donné pendant que le robot roule : il garde son élan et arrive au nouveau but."""
    cond = ConducteurSimule((500.0, 500.0, 0.0), 600.0, dt=DT)
    cond.conduite.suivre([(500.0, 500.0, 0.0), (1500.0, 500.0, 0.0)])
    t = 0.0
    while t < 1.2:
        t += DT
        cond.avancer(DT, t)
    assert cond.conduite.vitesse() > 300.0
    pose = cond.pose_actuelle()
    but = (pose[0] + 600.0, 900.0, 0.0)
    numero = cond.conduite.suivre([pose, (pose[0] + 300.0, 500.0, 0.0), but])
    while cond.conduite.etat(numero) == "en_route" and t < 20.0:
        t += DT
        cond.avancer(DT, t)
    assert cond.conduite.etat(numero) == "arrive"
    d, a = ecart(cond.pose_vraie(), but)
    assert d <= 8.0 and a <= 2.0


def test_recul_qui_derive_de_cote():
    """Vrai robot, 03/12/2026 : après le mur D2, recul de 10 cm en crabe, puis rotation sur place vers la
    carrière du centre. Le robot avançait aussi un peu en reculant (25 à 38 mm de dérive) : il dépassait le
    bout du recul à plus de 15 mm à côté, et restait arrêté jusqu'à la fin du match (consigne nulle, chemin
    « en route »). Ici, le même chemin, avec la même dérive : il doit aller au bout."""
    from tapis.pilotage import ConduiteChemin
    chemin = [(958.0, 1472.8, -45.0), (1028.5, 1543.3, -45.0), (1028.5, 1543.3, 0.0),
              (1215.0, 1500.0, 0.0), (1315.0, 1500.0, 0.0)]
    c = ConduiteChemin(v_max=600.0)
    numero = c.suivre(chemin, (5.0, 2.0), 0.0, None, 1)            # 1 : le premier tronçon est un recul
    x, y, cap = chemin[0]
    t = 0.0
    while c.etat(numero) == "en_route" and t < 15.0:
        (vx, vy, w), _ = c.consigne((x, y, cap), DT, t)
        if c.segment() == 0:
            vx += 0.35 * abs(vy)                                   # en crabe, le vrai robot avançait aussi
        a = math.radians(cap)
        x += (vx * math.cos(a) - vy * math.sin(a)) * DT
        y += (vx * math.sin(a) + vy * math.cos(a)) * DT
        cap += math.degrees(w) * DT
        t += DT
    assert c.etat(numero) == "arrive", f"robot arrêté en ({x:.0f}, {y:.0f}, {cap:.1f}°) au bout de {t:.1f} s"
    d, e = ecart((x, y, cap), chemin[-1])
    assert d < 5.0 and e < 2.0
