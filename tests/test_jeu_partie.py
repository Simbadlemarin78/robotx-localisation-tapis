"""Partie simulée (dossier jeu/) : match complet, robot adverse, garde."""

import pytest

from jeu.geometrie import distance_rects
from jeu.partie import ConducteurIdeal, Partie
from scripts.simuler_partie import jouer


# ----------------------------------------------------------------- match
@pytest.mark.parametrize("couleur", ["jaune", "bleu"])
def test_match_complet_sans_collision(couleur):
    partie, cond, collisions = jouer(couleur, bavard=False)
    assert collisions == []
    assert partie.etat == "finie"
    s = partie.score_final
    assert s["construction"] == 50 and s["retour"] == 10       # comme la vidéo (voyage 1) + retour
    assert set(s["zones"]) == {"B1", "B2", "D1", "D2", "T1", "T2", "T3"}
    assert s["pierres_portees"] == 0


def test_adversaire_qui_coupe_le_chemin():
    """L'adversaire se met sur le chemin du robot : il s'arrête, repasse ailleurs
    ou attend, et ne s'en approche jamais à moins de la marge d'arrêt."""
    vu = {"bouge": False}

    def bouger(partie, t):
        # Quand le robot part vers le château chargé, l'adversaire se place devant.
        if not vu["bouge"] and partie.i_action >= 5 and partie.phase == "trajet":
            vu["bouge"] = True
            pose = partie.cond.pose_actuelle()
            partie.placer_adversaire(pose[0] - 600, pose[1], 0)

    partie, cond, collisions = jouer("jaune", bouger_adversaire=bouger, bavard=False)
    assert vu["bouge"] and collisions == []
    assert any("adversaire" in e[1] for e in partie.historique)
    adv = partie.monde.adversaire
    for q in cond.trace[::5]:
        partie.monde.poses_portees(q)
        assert min(distance_rects(r, adv) for r in partie.monde.empreinte(q)) > 40


def test_garde_refuse_de_foncer_dans_une_pierre():
    cond = ConducteurIdeal((1300, 500, 0))
    partie = Partie(cond, "jaune")
    # Le robot est à 200 mm de la carrière du centre (bord à x = 1445) et fonce dessus à 300 mm/s.
    ok, raison = partie.mouvement_autorise((1200, 500, 0), (300.0, 0.0, 0.0))
    assert not ok and "pierre" in raison
    assert partie.mouvement_autorise((1200, 500, 0), (-300.0, 0.0, 0.0))[0]     # s'en éloigner : permis
    partie.placer_adversaire(1000, 900, 0)
    ok, raison = partie.mouvement_autorise((1000, 500, 0), (0.0, 300.0, 0.0))  # droit sur l'adversaire
    assert not ok and "adversaire" in raison


def test_arret_net_a_100_s():
    """À 100 s, plus aucune consigne ne passe, même si un calcul de chemin empêche
    la partie de s'en rendre compte ; le robot s'arrête là où il est."""
    partie, cond, _ = jouer("jaune", vitesse=60.0, realiste=True, duree_match=100.0, bavard=False)
    assert partie.etat == "finie" and partie.duree_simulee_s <= 100.1
    p = Partie(ConducteurIdeal((1000, 1000, 0)), "jaune")
    p.demarrer(t=0.0)
    assert p.mouvement_autorise((1000, 1000, 0), (300.0, 0.0, 0.0), t=99.9)[0]
    ok, raison = p.mouvement_autorise((1000, 1000, 0), (300.0, 0.0, 0.0), t=100.0)
    assert not ok and raison == "fin du match"


@pytest.mark.parametrize("couleur", ["jaune", "bleu"])
def test_match_realiste_a_600_mm_s(couleur):
    """Accélérations, freinages et garde du vrai robot : 60 points dans les 100 s."""
    partie, cond, collisions = jouer(couleur, realiste=True, duree_match=100.0, bavard=False)
    assert collisions == [] and partie.score_final["total"] == 60 and cond.evitements == 0
