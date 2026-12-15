"""Vraie partie de ramassage (jeu/ramassage.py) : la came prend de vraies pierres
dans les carrières du plan et les pose dans nos murs, puis le robot rentre."""

import json
import time

import pytest

from jeu import ramassage as R
from jeu import table2027 as T
from jeu.partie import ConducteurSimule, Partie
from scripts.simuler_partie import jouer
from tapis import came as C


class ConducteurAvecCame(ConducteurSimule):
    """Le robot d'essai, qui note les gestes demandés aux actionneurs."""

    def __init__(self, *a, duree_pose=None, emplacement_came=None, **k):
        super().__init__(*a, **k)
        self.gestes = []
        self.duree_pose, self.emplacement_came = duree_pose, emplacement_came

    def actionner(self, geste, emplacement):
        self.gestes.append((round(self.robot.t, 2), geste, emplacement))

    def duree_geste(self, type_action, emplacement):
        if self.duree_pose is None or emplacement != self.emplacement_came:
            return None
        return self.duree_pose if type_action == "poser" else None


def partie_ramassage(couleur="jaune", reglages=None, vitesse=250.0, bruit=0.0, duree_pose=None, duree_match=100.0):
    r = reglages or R.charger()
    cond = ConducteurAvecCame(T.depart(couleur), vitesse, bruit=bruit, duree_pose=duree_pose,
                              emplacement_came=R.emplacement(r))
    p = Partie(cond, couleur, config=R.config_jeu(r), duree_match=duree_match, actions=R.actions(r),
               plan_seul=True, fin_plan="retour", miroir_cotes=False, journal=lambda s: None)
    cond.garde = p.mouvement_autorise
    t = 0.0
    p.demarrer(t=t)
    while p.etat == "en_cours" and t < 130.0:
        p.tick(t)
        t += 0.02
        cond.avancer(0.02, t)
    return p, cond


def test_reglages_par_defaut_et_fichier():
    r = R.charger(None)
    assert r["came"]["cote"] == "gauche" and len(r["plan"]) == 4
    lu = R.charger()                                     # config/ramassage.json du dépôt
    assert all(z in T.MURS_JAUNE for _, z in lu["plan"])


@pytest.mark.parametrize("plan, message", [
    ([["bord_bas_9999", "B1"]], "carrière inconnue"),
    ([["bord_bas_750", "T1"]], "pas une zone de mur"),
    ([["bord_bas_750", "B1"], ["bord_bas_750", "B2"]], "deux fois"),
    ([], "vide"),
])
def test_plan_refuse(tmp_path, plan, message):
    chemin = tmp_path / "ramassage.json"
    chemin.write_text(json.dumps({"plan": plan}), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        R.charger(str(chemin))


def test_plan_donne_dans_la_commande():
    assert R.lire_paires([]) is None and R.lire_paires(None) is None
    assert R.lire_paires(["bord_bas_750", "b1", "Centre_Bas", "d1"]) == [["bord_bas_750", "B1"], ["centre_bas", "D1"]]
    with pytest.raises(ValueError, match="paires"):
        R.lire_paires(["bord_bas_750"])
    r = R.charger(None, plan=[["centre_haut", "P"]])
    assert [(a.type, a.cible) for a in R.actions(r)] == [("prendre", "centre_haut"), ("poser", "P")]
    with pytest.raises(ValueError, match="pas une zone de mur"):
        R.charger(None, plan=[["centre_haut", "T4"]])
    r = R.charger(None, face_mm=172, decalage_mm=-15)
    assert (r["came"]["face_ventouses_mm"], r["came"]["decalage_mm"]) == (172.0, -15.0)


def test_came_placee_la_ou_elle_est():
    r = R.charger(None)
    r["came"].update(face_ventouses_mm=150.0, decalage_mm=20.0, enfoncement_mm=5.0)
    cfg = R.config_jeu(r)
    e = cfg["emplacements"]["gauche_avant"]
    assert (e["x"], e["y"], e["cap"], e["degagement"]) == (20.0, 150.0 + 55.0 - 5.0, 0.0, [0.0, -1.0])
    assert cfg["robot"]["larg_mm"] == 300.0              # la came tient dans le corps du robot (2 x 150)
    r["came"]["cote"] = "avant"
    cfg = R.config_jeu(r)
    e = cfg["emplacements"]["avant"]
    assert (e["x"], e["y"], e["cap"]) == (200.0, 20.0, 90.0) and cfg["robot"]["long_mm"] == 300.0
    assert [a.emplacement for a in R.actions(r)] == ["avant"] * 8


@pytest.mark.parametrize("couleur", ["jaune", "bleu"])
def test_partie_de_ramassage(couleur):
    """4 piles prises par la came (flanc gauche) et posées dans 4 murs, puis retour : 42 points. Pour le
    bleu aussi, c'est la came du flanc GAUCHE qui travaille (rien n'est retourné)."""
    p, cond = partie_ramassage(couleur, bruit=5.0)
    s = p.score_final
    assert p.etat == "finie" and "salle du trône" in p.statut
    assert s["total"] == 42 and s["retour"] == 10 and s["pierres_portees"] == 0
    assert sorted(s["zones"]) == ["B1", "B2", "D1", "D2"]
    assert all(d["construction"] == "mur" for d in s["zones"].values())
    assert {e for _, _, e in cond.gestes} == {"gauche_avant", None}
    gestes = [g for _, g, _ in cond.gestes]
    assert gestes == ["preparer", "aspirer", "pris", "lacher"] * 4 + ["fin"]
    assert p.t_fin < 70.0


def test_vraie_pose_attend_la_came():
    """Avec la vraie came, le robot ne s'écarte pas de la pile posée avant la fin du lâcher (la came
    redescend, puis les pompes s'éteignent)."""
    r = R.charger(None)
    r["plan"] = [["bord_bas_750", "B1"]]
    p, cond = partie_ramassage(reglages=r, duree_pose=2.0)
    assert p.score_final["zones"]["B1"]["construction"] == "mur"
    # Le robot reste où il a lâché pendant les 2 s du geste, comptées depuis le lâcher (avant : depuis le
    # début de la fin de l'approche, il repartait 0,4 s trop tôt).
    i = int(round(next(t for t, g, _ in cond.gestes if g == "lacher") / 0.02))
    q0 = cond.trace[i]
    j = next(j for j in range(i, len(cond.trace))
             if abs(cond.trace[j][0] - q0[0]) + abs(cond.trace[j][1] - q0[1]) > 0.5)
    assert (j - i) * 0.02 >= 1.95


def test_plus_le_temps_rentre_quand_meme():
    """Trop lent pour tout le plan : le robot garde les murs faits et rentre avant la fin (10 points)."""
    p, cond = partie_ramassage(vitesse=100.0)
    s = p.score_final
    assert s["retour"] == 10 and 2 <= len(s["zones"]) < 4 and p.t_fin <= 100.0


def test_simuler_partie_ramassage():
    partie, cond, contacts = jouer("jaune", vitesse=250.0, bavard=False, ramassage=R.charger())
    assert partie.score_final["total"] == 42
    # Les seuls contacts : les ventouses qui s'écrasent contre la pile prise (enfoncement).
    assert all(q == "notre robot touche une pierre" for _, q in contacts)


def test_came_redescend_avant_de_lacher():
    r = C.charger_reglages(None)
    r["angles_deg"] = {"transport": 140.0, "prise": 225.0, "bascule": 140.0, "pose": 225.0}
    r["vitesse_servo_deg_s"] = 850.0                     # 85° en 0,1 s
    liaison = C.CameSimulee()
    came = C.Came(liaison, r)
    came.geste("preparer")
    came.geste("aspirer")
    came.geste("pris")
    assert abs(came.duree("poser") - (r["temps_lacher_s"] + 0.1 + 0.1)) < 1e-6
    came.geste("lacher")
    cmds = [c for _, c in liaison.commandes]
    assert cmds[-1] == "A 225.0" and "L" not in cmds      # d'abord redescendre
    time.sleep(0.4)
    assert [c for _, c in liaison.commandes][-1] == "L"   # puis lâcher
    # Un geste qui arrive avant la fin de la descente annule le lâcher différé.
    came.geste("aspirer")
    came.geste("pris")
    came.geste("lacher")
    came.geste("aspirer")
    time.sleep(0.4)
    assert [c for _, c in liaison.commandes][-2:] == ["A 225.0", "P 1"]


def test_came_sans_angle_de_pose_lache_tout_de_suite():
    r = C.charger_reglages(None)
    came = C.Came(C.CameSimulee(), r)
    came.geste("pris")
    came.geste("lacher")
    assert [c for _, c in came.liaison.commandes][-1] == "L"
    assert came.duree("poser") == r["temps_lacher_s"]
