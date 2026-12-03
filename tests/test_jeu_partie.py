"""Partie simulée (dossier jeu/) : match complet, robot adverse, garde.

Le robot d'essai (ConducteurSimule) roule avec le régulateur du vrai robot
(tapis/pilotage.py, SuiviChemin) et les rampes de l'Arduino ; le juge de
scripts/simuler_partie.py compte les contacts sans tolérance de marge."""

import pytest

from jeu import table2027 as T
from jeu.geometrie import dans_rectangle_axes
from jeu.monde import Monde
from jeu.partie import ConducteurSimule, Partie, plan_apres
from jeu.strategie import Action, couplage, poses_retour, strategie
from scripts.simuler_partie import jouer

CHATEAU = {"B1", "B2", "D1", "D2", "T1", "T2", "T3", "T4", "P"}


def poses(partie):
    """Instants des poses."""
    return [t for t, x in partie.historique if "posé (" in x]


# ------------------------------------------------------------ seul sur la table
@pytest.mark.parametrize("couleur", ["jaune", "bleu"])
def test_chateau_complet_sans_adversaire(couleur):
    """Les 4 murs, les 4 tours et la porte (79 points), puis le retour (10), sans rien toucher.
    Demande de Jean : tout le château en 92 s au plus."""
    partie, cond, contacts = jouer(couleur, bavard=False)
    s = partie.score_final
    assert contacts == [] and partie.etat == "finie"
    assert s["construction"] == 79 and s["retour"] == 10
    assert set(s["zones"]) == CHATEAU and s["pierres_portees"] == 0
    assert cond.evitements == 0                       # la garde n'a jamais eu à retenir le robot
    assert poses(partie)[-1] <= 90.0 and partie.duree_simulee_s <= 92.0


@pytest.mark.parametrize("graine", [1, 2])
def test_chateau_complet_avec_5_mm_d_erreur(graine):
    """Position connue à 5 mm près (comme avec les caméras) : même château, sans contact."""
    partie, cond, contacts = jouer("jaune", bruit=5.0, graine=graine, bavard=False)
    s = partie.score_final
    assert contacts == []
    assert s["total"] == 89 and set(s["zones"]) == CHATEAU
    assert poses(partie)[-1] <= 92.0


# ------------------------------------------------------------- robot adverse
def test_gene_de_8_s_devant_une_tour():
    """L'adversaire se met 8 s là où le robot doit poser la tour T2, puis repart. Avant, le robot
    posait le mur voisin à la place : la tour du fond ne pouvait plus être posée, la came gardait une
    pierre, donc pas de porte (50 points). Maintenant il déroule la suite du plan avant de changer
    d'ordre, et il garde l'ordre prévu.
    Étape 12 : avec ces 8 s de retard, tout finir laisse 2 s de marge. Le robot assure la porte
    (23 points) avant la tour T4 (6 points) : 83 points, rentré à 93,5 s. Il ne pose pas T4 ensuite :
    porte fermée, cette tour ne se pose plus que de dehors."""
    vu = {}

    def bouger(partie, t):
        if "la" not in vu and t >= 25.49:
            vu["la"] = True
            partie.placer_adversaire(420, 1375, 0)
        elif "la" in vu and "parti" not in vu and t >= 33.49:
            vu["parti"] = True
            partie.placer_adversaire(0, 0, 0, present=False)

    partie, cond, contacts = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    s = partie.score_final
    assert vu.get("parti") and contacts == []
    assert s["total"] == 83 and set(s["zones"]) == CHATEAU - {"T4"}
    assert s["retour"] == 10 and partie.duree_simulee_s <= 96.0
    assert partie.ecart_min_adversaire > 30


def test_linteau_pris_dans_une_autre_carriere():
    """À 58 s, l'adversaire se gare en (1750, 1650), devant la carrière où le robot devait prendre la
    pierre du linteau, et n'en bouge plus. Avant l'étape 12, le robot oubliait cette pierre : il
    posait la tour T4 et les piliers (2 points), fermait la porte sans linteau et rentrait à 79 s
    avec 68 points. Maintenant il va prendre la pierre du haut d'une autre carrière et finit la
    porte : 89 points, sans rien toucher."""
    vu = {}

    def bouger(partie, t):
        if "la" not in vu and t >= 58.0:
            vu["la"] = True
            partie.placer_adversaire(1750, 1650, 0)

    partie, cond, contacts = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    s = partie.score_final
    prises = [x for _, x in partie.historique if "(face linteau) : pris" in x]
    assert vu.get("la") and contacts == []
    assert len(prises) == 1 and "bord haut 1750" not in prises[0]
    assert s["total"] == 89 and set(s["zones"]) == CHATEAU
    assert partie.ecart_min_adversaire > 30


def test_la_porte_d_abord_quand_le_temps_manque():
    """La pierre du linteau à bord et la came debout (3 pierres) : s'il reste le temps de tout faire,
    l'ordre du plan (la tour T4, les piliers, le linteau) ; sinon les piliers d'abord, la porte vaut
    23 points et la tour 6. La tour se pose de dehors, à découvert : si l'adversaire roule à moins de
    1,2 m de cette place, le robot garde 3 s de marge de plus."""
    def partie_a(t):
        p = Partie(ConducteurSimule((1750, 1700, 90)), "jaune", journal=lambda s: None)
        p.demarrer(t=0.0)
        m = p.monde
        for e, c in (("avant", "centre_haut"), ("arriere", "bord_haut_1750")):
            ids = [x.id for x in m.carriere(c)]
            m.prendre(e, ids if e == "avant" else ids[-1:], (1750, 1700, 90))
        m.basculer("avant")
        p.nominal = [a for a in p.nominal if a.type == "poser" and (a.cible in ("T4", "P"))]
        return p, m, t

    p, m, t = partie_a(60.0)                              # 40 s : le temps de tout faire
    assert [a.cible for a in p.nominal] == ["T4", "P", "P"]
    assert p._porte_dabord(t, (1750, 1700, 90), m) is None
    p, m, t = partie_a(80.0)                              # 20 s : la porte d'abord
    a = p._porte_dabord(t, (1750, 1700, 90), m)
    assert a is not None and a.cible == "P" and a.pierre == "piliers"
    m.poser("arriere", (1750, 1700, 90), [x.id for x in m.portees("arriere")])
    assert p._porte_dabord(t, (1750, 1700, 90), m) is None    # sans la pierre du linteau : l'ordre du plan
    p, m, t = partie_a(74.0)                              # 26 s : le temps de tout faire, de justesse
    assert p._porte_dabord(t, (1750, 1700, 90), m) is None
    m.placer_adversaire(1500, 1300, 0)                    # l'adversaire roule à 45 cm de la place de la tour
    p.adv_fixe = False
    a = p._porte_dabord(t, (1750, 1700, 90), m)
    assert a is not None and a.pierre == "piliers"
    p.adv_fixe = True                                     # garé depuis 2 s : pas de marge en plus
    assert p._porte_dabord(t, (1750, 1700, 90), m) is None


def test_adversaire_qui_coupe_le_chemin():
    """L'adversaire se met sur le chemin du robot chargé et n'en bouge plus : le robot s'arrête,
    repasse ailleurs, et ne s'en approche jamais à moins de la marge d'arrêt (30 mm)."""
    vu = {"bouge": False}

    def bouger(partie, t):
        if not vu["bouge"] and len(partie.monde.portees()) >= 12 and partie.phase == "trajet" \
                and partie.a is not None and partie.a.type == "poser":
            vu["bouge"] = True
            pose = partie.cond.pose_actuelle()
            partie.placer_adversaire(pose[0] - 600, pose[1], 0)

    partie, cond, contacts = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    assert vu["bouge"] and contacts == []
    assert any("adversaire" in e[1] for e in partie.historique)
    assert partie.ecart_min_adversaire > 30
    assert partie.score_final["construction"] >= 16


def test_le_robot_ne_s_enferme_pas():
    """Adversaire garé en (1200, 400) tout le match. Avant, le robot posait la tour T2 depuis le
    coin de la table : la pierre encore sur sa came ne passait plus à côté d'elle, et il restait
    là 40 s, sans rentrer (28 points). Maintenant il vérifie avant de poser qu'il pourra ressortir."""
    partie, cond, contacts = jouer("jaune", (1200, 400, 0), bavard=False)
    s = partie.score_final
    assert contacts == []
    assert s["retour"] == 10 and s["total"] >= 44
    assert s["pierres_portees"] == 0


def test_adversaire_qui_vient_se_coller_pendant_une_prise():
    """L'adversaire vient se coller au robot pendant qu'il prend sa 3e pile, et n'en bouge plus.
    Avant, le robot attendait là que son recul se libère, jusqu'à la fin du match. Maintenant il
    s'écarte dans une direction libre, et il finit le château (avec un peu de retard)."""
    vu = {}

    def bouger(partie, t):
        if "la" not in vu and t >= 10.31:
            vu["la"] = True
            partie.placer_adversaire(1478, 405, 94)

    partie, cond, contacts = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    s = partie.score_final
    assert vu.get("la") and contacts == []
    assert any("je m'écarte" in e[1] for e in partie.historique)
    assert s["total"] == 89 and set(s["zones"]) == CHATEAU


def test_pile_portee_au_ras_du_bord():
    """Adversaire garé en (900, 400). Le robot prend une carrière du centre par le côté : la pile
    qu'il porte de l'autre côté longe alors le bord de la table, à 0 mm. Avant, une position mesurée
    0,1 mm plus loin suffisait pour qu'aucun chemin ne parte de là : il attendait 85 s, 0 point."""
    partie, cond, contacts = jouer("jaune", (900, 400, 0), bavard=False)
    s = partie.score_final
    assert contacts == []
    assert s["total"] >= 44 and s["retour"] == 10


@pytest.mark.parametrize("x", [900, 830])
def test_adversaire_gare_devant_notre_porte(x):
    """Match de Jean du 02/12/2026 : l'adversaire se gare devant notre château et n'en bouge plus.
    Le robot pose ce qu'il peut dans un autre ordre, sans contact, sans s'approcher à moins de la
    marge d'arrêt. Avant l'étape 11, il finissait chargé et à moitié rentré (5 points) : ses piles ne
    tenaient pas au centre de la salle du trône. Maintenant il se gare à une autre place de la salle,
    tout entier dedans (10 points)."""
    partie, cond, contacts = jouer("jaune", (x, 1000, 0), bavard=False)
    s = partie.score_final
    assert contacts == []
    assert s["construction"] >= 16 and s["retour"] == 10
    assert not any("bloqué depuis" in e[1] for e in partie.historique)
    assert partie.ecart_min_adversaire > 30


def test_places_dans_la_salle_du_trone():
    """Pour rentrer : le centre de la salle du trône d'abord (8 caps), puis des places décalées, où le
    corps du robot reste tout entier dans la salle (les 10 points sont les mêmes)."""
    m = Monde()
    x0, y0, x1, y1 = T.salle_du_trone("jaune")
    places = [q for q, _ in poses_retour(m)]
    assert places[:8] == [((x0 + x1) / 2, (y0 + y1) / 2, k * 45.0) for k in range(8)]
    assert len(places) > 8
    assert all(dans_rectangle_axes(m.corps.place(q), x0, y0, x1, y1) for q in places)


def test_pose_par_terre_pour_rentrer():
    """À 39,6 s, l'adversaire se gare en (902, 915), devant notre porte, et n'en bouge plus. Le robot
    est dehors avec 5 pierres (une pile de mur et 2 pierres sur la came) : chargé, il ne passe nulle
    part. Avant l'étape 11, il attendait là jusqu'à la fin (30 points). Maintenant, quand il reste
    juste le temps de rentrer, il pose par terre les 2 pierres de la came, contourne l'adversaire et
    rentre dans la salle du trône (40 points), sans rien toucher."""
    vu = {}

    def bouger(partie, t):
        if "la" not in vu and t >= 39.6:
            vu["la"] = True
            partie.placer_adversaire(902, 915, 100)

    partie, cond, contacts = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    s = partie.score_final
    lachers = [(t, x) for t, x in partie.historique if "je pose par terre" in x]
    assert vu.get("la") and contacts == []
    assert len(lachers) == 1 and "came (2 pierres)" in lachers[0][1]
    assert lachers[0][0] > 65.0                          # au dernier moment : d'ici là, l'adversaire peut encore bouger
    assert s["construction"] == 30 and s["retour"] == 10
    assert s["pierres_portees"] == 3                     # il n'a lâché que ce qui l'empêchait de passer
    assert partie.ecart_min_adversaire > 30


def test_quand_repenser_a_une_situation_bloquee():
    """Rien n'est possible : le robot y repense dans 5 s au plus, quand la patience permet autre
    chose, 20 s avant l'heure de rentrer (c'est là qu'il cherche quoi poser par terre) et à l'instant
    exact où il devra lâcher s'il a trouvé quoi. Pas toutes les 2 s : sur le robot, chaque recherche
    coûte du temps de calcul."""
    p = Partie(ConducteurSimule((1000, 1000, 0)), "jaune", journal=lambda s: None)
    p.demarrer(t=0.0)
    p.t_rien, p.t_ret = 60.0, 6.0                        # bloqué depuis 60 s ; il faut 6 s pour rentrer
    assert p._revoir(60.0) == pytest.approx(65.0)        # dans 5 s
    assert p._revoir(72.0) == pytest.approx(74.1)        # 20 s avant l'heure de rentrer (94 s)
    assert p._revoir(90.0) == pytest.approx(94.1)        # l'heure de rentrer
    p.deleste_a = 78.3                                   # il a trouvé quoi poser : à lâcher à 78,3 s
    assert p._revoir(76.0) == pytest.approx(78.4)
    p.deleste_a = 76.1                                   # c'est tout de suite : pas avant 0,5 s quand même
    assert p._revoir(76.0) == pytest.approx(76.5)
    p.deleste_a = 70.0                                   # instant passé : oublié
    assert p._revoir(76.0) == pytest.approx(81.0)


# ---------------------------------------------------------------------- garde
def test_garde_refuse_de_foncer_dans_une_pierre():
    cond = ConducteurSimule((1300, 500, 0))
    partie = Partie(cond, "jaune", journal=lambda s: None)
    # Le robot est à 200 mm de la carrière du centre (bord à x = 1445) et fonce dessus à 300 mm/s.
    ok, raison = partie.mouvement_autorise((1200, 500, 0), (300.0, 0.0, 0.0))
    assert not ok and "pierre" in raison
    assert partie.mouvement_autorise((1200, 500, 0), (-300.0, 0.0, 0.0))[0]     # s'en éloigner : permis
    partie.placer_adversaire(1000, 900, 0)
    ok, raison = partie.mouvement_autorise((1000, 500, 0), (0.0, 300.0, 0.0))  # droit sur l'adversaire
    assert not ok and "adversaire" in raison


def test_arret_net_a_100_s():
    """À 100 s, plus aucune consigne ne passe ; le robot s'arrête là où il est."""
    partie, cond, _ = jouer("jaune", vitesse=60.0, bavard=False)       # trop lent pour finir
    assert partie.etat == "finie" and partie.duree_simulee_s <= 100.1
    p = Partie(ConducteurSimule((1000, 1000, 0)), "jaune", journal=lambda s: None)
    p.demarrer(t=0.0)
    assert p.mouvement_autorise((1000, 1000, 0), (300.0, 0.0, 0.0), t=99.9)[0]
    ok, raison = p.mouvement_autorise((1000, 1000, 0), (300.0, 0.0, 0.0), t=100.0)
    assert not ok and raison == "fin du match"


# ------------------------------------------------------------------- le plan
def test_plan_apres():
    plan = strategie("jaune")
    # Une action faite quitte le plan, les autres restent dans l'ordre.
    apres = plan_apres(plan, plan[5])                       # « Mur du fond B1 »
    assert len(apres) == len(plan) - 1 and plan[5] not in apres and apres[5] is plan[6]
    # Une action qui n'est pas au plan (une pile posée ailleurs) ne change rien.
    assert plan_apres(plan, Action("poser", "gauche_avant", "D2")) is plan
    # La came rechargée ailleurs que prévu : cela remplace la prise prévue pour elle.
    apres = plan_apres(plan, Action("prendre", "avant", "bord_bas_1750"))
    assert [a.cible for a in apres if a.type == "prendre" and a.emplacement == "avant"] == ["centre_haut"]
    # Seconde prise de la came : les poses du premier chargement ne sont plus à faire.
    apres = plan_apres(plan, plan[13])                      # « La came prend la seconde carrière du centre »
    assert [a.cible for a in apres if a.type == "poser" and a.emplacement == "avant"] == ["T4", "P"]


def test_suite_du_plan_deroulee_de_tete():
    """Avant de changer d'ordre, le robot déroule la suite du plan : au départ, elle vaut tout le
    château (79 points), en un peu moins de 92 s."""
    cond = ConducteurSimule(T.depart("jaune"))
    partie = Partie(cond, "jaune", journal=lambda s: None)
    partie.demarrer(t=0.0)
    suite = partie._suite(partie.monde.copie(), partie.nominal, cond.pose_actuelle())
    temps, points = zip(*suite)
    assert points[-1] == 79 and list(temps) == sorted(temps) and 80.0 < temps[-1] < 92.0
    assert list(points) == sorted(points)


def test_couplage_une_chose_par_zone():
    assert couplage([["D1"], ["D1"]]) == 1                    # deux piles pour une seule zone
    assert couplage([["D1", "D2"], ["D1"]]) == 2              # la première cède D1 à la seconde
    assert couplage([[], ["B1"]]) == 1
