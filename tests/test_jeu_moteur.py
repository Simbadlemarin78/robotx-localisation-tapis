"""Partie simulée (dossier jeu/) : géométrie, table 2027, pierres, chemins."""

import math
import random

import pytest

from jeu import table2027 as T
from jeu.geometrie import Rect, chevauchent, composer, distance_rects
from jeu.monde import Monde, charger_config
from jeu.planificateur import Planificateur


# ------------------------------------------------------------ géométrie
def test_chevauchement_rectangles():
    a = Rect(0, 0, 100, 50)
    assert chevauchent(a, Rect(90, 0, 100, 50))           # 10 mm de recouvrement
    assert not chevauchent(a, Rect(100, 0, 100, 50))      # bord à bord : se touchent sans se recouvrir
    assert not chevauchent(a, Rect(0, 60, 100, 50))
    # Tourné de 45° : son coin entre dans a.
    assert chevauchent(a, Rect(95, 0, 100, 100, 45))
    assert not chevauchent(a, Rect(130, 0, 100, 100, 45))
    assert distance_rects(a, Rect(130, 0, 100, 50)) == pytest.approx(30)


def test_rectangle_porte_par_le_robot():
    pose = (1000, 500, 90)
    r = Rect(170, -225, 320, 110, 0).place(pose)          # pile avant droite
    assert (r.cx, r.cy) == pytest.approx((1225, 670))
    assert r.cap == 90
    assert composer(pose, (100, 0, 0))[:2] == pytest.approx((1000, 600))


# ---------------------------------------------------------------- table
def test_trente_pierres_dans_dix_carrieres_sans_chevauchement():
    m = Monde()
    assert len(m.pierres) == 30
    obstacles = m.obstacles()
    assert len(obstacles) == 10 and all(len(ids) == 3 for _, ids in obstacles)
    rects = [r for r, _ in obstacles]
    for i, a in enumerate(rects):
        c = a.coins()
        assert c[:, 0].min() >= 0 and c[:, 0].max() <= 3000 and c[:, 1].min() >= 0 and c[:, 1].max() <= 2000
        assert not any(chevauchent(a, b) for b in rects[i + 1:])


def test_chateau_bleu_symetrique_du_jaune():
    mj, mb = T.murs("jaune"), T.murs("bleu")
    for n in mj:
        assert mb[n].cx == pytest.approx(3000 - mj[n].cx) and mb[n].cy == pytest.approx(mj[n].cy)
    assert T.salle_du_trone("bleu") == (2500.0, 750.0, 3000.0, 1250.0)
    assert T.nom_miroir("bord_bas_750", "bleu") == "bord_bas_2250"


def test_config_par_defaut_et_fichier(tmp_path):
    f = tmp_path / "jeu.json"
    f.write_text('{"robot": {"long_mm": 250}, "marges_mm": {"adversaire": 200}}', encoding="utf-8")
    cfg = charger_config(str(f))
    assert cfg["robot"] == {"long_mm": 250, "larg_mm": 340.0}
    assert cfg["marges_mm"]["adversaire"] == 200 and cfg["marges_mm"]["planification"] == 30.0
    assert "avant" in cfg["emplacements"]


# --------------------------------------------------------------- pierres
def test_prendre_porter_poser():
    m = Monde()
    ids = [p.id for p in m.carriere("bord_bas_1250")]
    pose = (1080, 280, 0)                                   # pile avant droite sur la carrière
    m.prendre("droite_avant", ids, pose)
    assert len(m.empreinte_robot()) == 2                    # corps + une pile (3 pierres empilées)
    assert m.pierre(ids[0]).rect().cx == pytest.approx(1250) and m.pierre(ids[0]).rect().cy == pytest.approx(55)
    # La pile suit le robot.
    m.poses_portees((1080, 680, 0))
    assert m.pierre(ids[2]).y == pytest.approx(455)
    # Une pile portée ne traverse pas une autre pierre : la poser sur la carrière voisine est une collision.
    assert m.collisions((580, 280, 0))
    lachees = m.poser("droite_avant", (1080, 680, 0))
    assert sorted(lachees) == sorted(ids) and not m.portees()


def test_basculer_la_came():
    m = Monde()
    m.prendre("avant", [p.id for p in m.carriere("centre_bas")], (1315, 500, 0))
    assert m.peut_basculer()
    debout = m.basculer("avant")
    assert len(debout) == 3 and all(m.pierre(i).debout for i in debout)
    assert sorted(round(m.pierre(i).rel[1]) for i in debout) == [-110, 0, 110]
    m.prendre("gauche_avant", [p.id for p in m.carriere("bord_haut_750")], (920, 1720, 0))
    assert not m.peut_basculer()


def test_score_mur_tour_retour():
    m = Monde()
    murs, tours = T.murs("jaune"), T.tours("jaune")
    pile = m.carriere("bord_bas_750")
    for p in pile:                                          # un mur de 3 pierres couchées sur B1
        p.x, p.y, p.cap, p.etat = murs["B1"].cx, murs["B1"].cy, 0.0, "posee"
    p = m.carriere("bord_bas_1250")[0]                      # une pierre debout sur T3
    p.x, p.y, p.debout, p.etat = tours["T3"][0], tours["T3"][1], True, "posee"
    s = m.score()
    assert s["zones"]["B1"]["points"] == 8 and s["zones"]["T3"]["points"] == 6 and s["total"] == 14
    assert m.score((250, 1000, 0))["retour"] == 10           # entièrement dans la salle du trône
    assert m.score((450, 1000, 0))["retour"] == 5            # en partie
    assert m.score((1500, 1000, 0))["retour"] == 0


# ---------------------------------------------------------------- chemins
def _chemin_sans_collision(m, chemin, marge=0.0):
    pl = Planificateur(m)
    return all(pl.troncon_libre(a, b, marge) for a, b in zip(chemin, chemin[1:]))


def test_chemin_contourne_les_pierres():
    m = Monde()
    pl = Planificateur(m)
    chemin = pl.planifier((1300, 1000, 0), (1700, 500, 0))  # la carrière du centre est entre les deux
    assert chemin is not None and pl.dernier_calcul["methode"] == "A*"
    assert _chemin_sans_collision(m, chemin, 25.0)
    # Chaque tronçon est une translation pure ou une rotation pure.
    for a, b in zip(chemin, chemin[1:]):
        assert abs(a[2] - b[2]) < 1e-6 or math.hypot(b[0] - a[0], b[1] - a[1]) < 30


def test_robot_charge_et_adversaire():
    m = Monde()
    for e, c, pose in [("avant", "centre_bas", (1315, 500, 0)), ("droite_avant", "bord_bas_1250", (1080, 280, 0))]:
        m.prendre(e, [p.id for p in m.carriere(c)], pose)
    m.placer_adversaire(800, 1000, 0)
    pl = Planificateur(m)
    depart, but = (1100, 1500, 0), (500, 400, 180)          # l'adversaire est entre les deux
    chemin = pl.planifier(depart, but, marge_adversaire=150)
    assert chemin is not None
    assert _chemin_sans_collision(m, chemin)
    # Jamais à moins de 150 mm de l'adversaire, sauf au tout début : le robot
    # part de 30 mm de cette zone et a le droit de la frôler (60 mm) en s'éloignant.
    for n, (a, b) in enumerate(zip(chemin, chemin[1:])):
        marge = 55 if n == 0 else 145
        for k in range(21):
            q = (a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20, a[2] + ((b[2] - a[2] + 180) % 360 - 180) * k / 20)
            assert not any(chevauchent(r, m.adversaire.gonfle(marge)) for r in m.empreinte(q))
    # Adversaire posé sur l'arrivée : pas de chemin.
    m.placer_adversaire(500, 450, 0)
    assert pl.planifier(depart, but, marge_adversaire=150) is None


def test_depart_qui_depasse_de_la_table_d_un_rien():
    """La position mesurée met le robot 0,1 mm hors de la table (il longe le bord). Avant le
    02/12/2026, aucun chemin ne partait de là. Maintenant il repart, sans sortir davantage."""
    m = Monde()
    pl = Planificateur(m)
    demi = m.corps.long / 2
    depart = (demi - 0.1, 1000.0, 0.0)
    pl.lire(m, None)
    assert abs(pl.hors(depart) - 0.1) < 1e-9 and pl.hors((demi, 1000.0, 0.0)) < 1e-9
    assert pl.planifier(depart, (demi + 300.0, 1000.0, 0.0)) is not None           # vers l'intérieur
    assert pl.planifier(depart, (demi - 0.1, 1040.0, 0.0)) is not None             # le long du bord, 4 cm
    assert pl.planifier(depart, (demi - 2.0, 1040.0, 0.0)) is None                 # pas plus dehors
    assert pl.planifier(depart, (demi - 0.1, 1200.0, 0.0)) is None                 # ni dehors plus de 6 cm


def test_zone_fermee_par_des_pierres():
    """Arrivée libre mais entourée de pierres : refusée tout de suite, sans explorer la
    grille (avant le 02/12/2026 : jusqu'à 150 000 cases, 12 s sur le PC)."""
    m = Monde()
    for k, p in enumerate(m.pierres[:24]):                  # un anneau de pierres autour de (1500, 1000)
        a = math.radians(k * 15)
        p.x, p.y, p.cap, p.etat = 1500 + 560 * math.cos(a), 1000 + 560 * math.sin(a), k * 15 + 90, "posee"
    pl = Planificateur(m)
    assert not m.collisions((1500, 1000, 0), 30)
    assert pl.planifier((500, 1000, 0), (1500, 1000, 0)) is None
    assert pl.dernier_calcul["noeuds"] == 0


def test_verification_rapide_identique_a_la_verification_simple():
    """_poses_libres (tout un tronçon d'un coup) répond comme Monde.collisions pose par pose."""
    alea = random.Random(3)
    m = Monde()
    m.prendre("droite_avant", [p.id for p in m.carriere("bord_bas_1250")], (1080, 280, 0))
    m.placer_adversaire(1800, 900, 30)
    pl = Planificateur(m)
    vus = {True: 0, False: 0}
    for _ in range(300):
        a = (alea.uniform(150, 2850), alea.uniform(150, 1850), alea.uniform(0, 360))
        b = (a[0] + alea.uniform(-150, 150), a[1] + alea.uniform(-150, 150), a[2])
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 10))
        lent = all(pl.libre((a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, a[2]), 30.0, (), 150.0)
                   for i in range(n + 1))
        assert pl.troncon_libre(a, b, 30.0, (), 150.0) == lent
        vus[lent] += 1
    assert min(vus.values()) > 30
