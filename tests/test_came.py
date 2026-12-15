"""Came à ventouses : liaison avec la carte (arduino/came/came.ino), came
simulée, réglages, et gestes demandés par la partie (jeu/partie.py)."""

import json
import queue
import time

from jeu.partie import ConducteurSimule, Partie
from jeu.strategie import Action
from scripts import tester_came
from scripts.simuler_partie import jouer
from tapis import came as C


class SerieFactice:
    """Un port série en mémoire : ce que la carte « envoie » est mis dans
    `entree`, ce que le Pi écrit est gardé dans `ecrit`."""

    def __init__(self, lignes=()):
        self.entree = queue.Queue()
        for l in lignes:
            self.entree.put(l)
        self.ecrit = []

    def readline(self):
        try:
            return (self.entree.get(timeout=0.05) + "\n").encode()
        except queue.Empty:
            return b""

    def write(self, b):
        self.ecrit.append(b.decode())

    def close(self):
        pass


def test_lire_etat():
    assert C.lire_etat("E 1 87.5 90.0 0 1234") == {"pompes": True, "angle": 87.5, "vise": 90.0, "vanne": False,
                                                   "millis": 1234}
    assert C.lire_etat("E 0 -1.0 90.0 1 5")["angle"] is None          # servo pas encore commandé
    assert C.lire_etat("Q 1 2 3 4") is None and C.lire_etat("E 1 x 2 0 5") is None


def test_liaison_serie():
    s = SerieFactice(["PRET came servo=9 pompes=5 vanne=-1", "E 1 45.0 90.0 0 100"])
    l = C.LiaisonCame(serie=s, signe_de_vie_s=0.05, attente_pret_s=1.0)
    assert l.pret.is_set()
    time.sleep(0.2)
    e = l.etat()
    assert e["pompes"] and e["angle"] == 45.0 and e["vise"] == 90.0 and e["frais"]
    l.pompes(True)
    l.angle(30)
    l.lacher()
    l.fermer()
    ecrit = "".join(s.ecrit)
    assert "P 1\n" in ecrit and "A 30.0\n" in ecrit and "L\n" in ecrit and ecrit.endswith("O\n")
    assert ecrit.count("?\n") >= 2                       # signes de vie (sans eux, la carte coupe tout)


def test_servo_de_270_degres():
    """Servo dont la course fait 270° : on parle en vrais degrés, la carte reçoit la place sur la course
    (0 à 180). 135° réels = milieu de course = « A 90 »."""
    s = SerieFactice(["PRET came servo=9 pompes=5 vanne=-1", "E 0 60.0 90.0 0 100"])
    l = C.LiaisonCame(serie=s, signe_de_vie_s=0.05, attente_pret_s=1.0, course_deg=270.0)
    time.sleep(0.2)
    e = l.etat()
    assert e["angle"] == 90.0 and e["vise"] == 135.0                  # 60 et 90 sur la course -> vrais degrés
    l.vitesse(120)
    l.angle(135)
    l.angle(90)
    l.angle(400)                                                      # au-delà de la course : borné
    l.fermer()
    ecrit = "".join(s.ecrit)
    assert "M 80\n" in ecrit and "A 90.0\n" in ecrit and "A 60.0\n" in ecrit and "A 180.0\n" in ecrit
    sim = C.CameSimulee(course_deg=270.0)
    sim.angle(250.0)
    assert sim.etat()["angle"] == 250.0                               # la came simulée va jusqu'à 270°
    assert C.charger_reglages(None)["course_servo_deg"] == 180.0     # sans fichier : servo de 180°
    assert C.charger_reglages()["course_servo_deg"] in (180.0, 270.0)


def test_mauvaise_carte_signalee():
    s = SerieFactice(["PRET base_pilotee accel=2000 vmax=1000 roue_pas_s=6500"])
    l = C.LiaisonCame(serie=s, signe_de_vie_s=0.05, attente_pret_s=0.3)
    assert not l.pret.is_set()
    assert any("pas la carte de la came" in m for m in l.messages)
    l.fermer()


def test_came_simulee_tourne_a_la_vitesse_reglee():
    h = [0.0]
    c = C.CameSimulee(horloge=lambda: h[0])
    c.vitesse(100.0)
    c.angle(90.0)                                     # première commande : il y va d'un coup
    assert c.etat()["angle"] == 90.0
    c.angle(0.0)
    h[0] = 0.5
    assert abs(c.etat()["angle"] - 40.0) < 1e-6       # 100 °/s pendant 0,5 s
    h[0] = 2.0
    assert c.etat()["angle"] == 0.0
    c.pompes(True)
    assert c.etat()["pompes"]
    c.lacher()
    assert not c.etat()["pompes"]


def test_gestes_de_la_came():
    r = C.charger_reglages(None)
    r["angles_deg"] = {"transport": 80.0, "prise": 95.0, "bascule": 5.0}
    liaison = C.CameSimulee()
    came = C.Came(liaison, r)
    for g in ("preparer", "aspirer", "pris", "basculer", "lacher", "fin_essai", "fin"):
        came.geste(g)
    cmds = [c for _, c in liaison.commandes]
    assert cmds == ["M 120", "A 95.0", "A 95.0", "P 1", "A 80.0", "A 5.0", "L", "O"]
    assert came.duree("prendre") == r["temps_vide_s"] and came.duree("aller") is None


def test_reglages_et_enregistrement(tmp_path):
    chemin = tmp_path / "came.json"
    chemin.write_text(json.dumps({"_commentaire": "x", "angles_deg": {"prise": 70}, "temps_vide_s": 1.2}),
                      encoding="utf-8")
    r = C.charger_reglages(str(chemin))
    assert r["angles_deg"] == {"transport": 90.0, "prise": 70, "bascule": 0.0} and r["temps_vide_s"] == 1.2
    C.enregistrer_angle("bascule", 12.34, str(chemin))
    lu = json.loads(chemin.read_text(encoding="utf-8"))
    assert lu["_commentaire"] == "x" and lu["angles_deg"]["bascule"] == 12.3 and lu["angles_deg"]["prise"] == 70


def test_regler_les_angles(tmp_path):
    chemin = tmp_path / "came.json"
    r = C.charger_reglages(None)
    liaison = C.CameSimulee()
    tester_came.regler(liaison, r, str(chemin), lignes=["++", "+", "p", "--", "-", "-", "t", "60", "b", "a", "q"])
    a = json.loads(chemin.read_text(encoding="utf-8"))["angles_deg"]
    assert (a["prise"], a["transport"], a["bascule"]) == (101.0, 89.0, 60.0)
    assert ("P 1" in [c for _, c in liaison.commandes])
    # servo de 270° : le réglage va jusqu'à 270° (et pas plus)
    r["course_servo_deg"], r["angles_deg"]["transport"] = 270.0, 135.0
    liaison = C.CameSimulee(course_deg=270.0)
    tester_came.regler(liaison, r, str(chemin), lignes=["250", "++", "++", "++", "b", "q"])
    assert json.loads(chemin.read_text(encoding="utf-8"))["angles_deg"]["bascule"] == 270.0
    assert [c for _, c in liaison.commandes][0] == "A 135.0"


def test_commande_au_clavier():
    """--clavier : z et s déplacent la came, a allume les pompes, q les éteint sans arrêter,
    Ctrl+S arrête ; au lancement la came va à l'angle de la touche de départ."""
    r = C.charger_reglages(None)
    r["course_servo_deg"] = 270.0
    r["touches"] = {"_commentaire": "x", "z": 225.0, "s": 140.0, "au_demarrage": "z"}
    liaison = C.CameSimulee(course_deg=270.0)
    tester_came.clavier(liaison, r, touches=["a", "s", "q", "Z", "x", "", "\x13", "s"])
    assert [c for _, c in liaison.commandes] == ["A 225.0", "P 1", "A 140.0", "P 0", "A 225.0"]
    vrai = C.charger_reglages()["touches"]                         # les réglages de Jean
    assert (vrai["z"], vrai["s"], vrai["au_demarrage"]) == (225.0, 140.0, "z")


class ConducteurAvecCame(ConducteurSimule):
    """Le robot d'essai, qui note les gestes demandés aux actionneurs."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.gestes = []

    def actionner(self, geste, emplacement):
        self.gestes.append((round(self.robot.t, 2), geste, emplacement))


def test_essai_de_prise():
    """--essai-prise : prendre la carrière avec la came, revenir au point de départ, s'arrêter
    (sans plan seul, le robot continuait la partie tout seul)."""
    depart = (1000.0, 1000.0, 0.0)
    cond = ConducteurAvecCame(depart, 300.0)
    p = Partie(cond, "jaune", duree_match=0, plan_seul=True, journal=lambda s: None,
               actions=[Action("prendre", "avant", "centre_bas", titre="Essai")])
    cond.garde = p.mouvement_autorise
    t = 0.0
    p.demarrer(t=t)
    while p.etat == "en_cours" and t < 60.0:
        p.tick(t)
        cond.avancer(0.02, t + 0.02)
        t += 0.02
    assert p.etat == "finie" and "essai fini" in p.statut
    assert len(p.monde.portees("avant")) == 3                   # la came tient la pile
    assert [g for _, g, _ in cond.gestes] == ["preparer", "aspirer", "pris", "fin_essai"]
    t_aspirer, t_pris = cond.gestes[1][0], cond.gestes[2][0]
    assert 0.5 <= t_pris - t_aspirer <= 1.0                     # la came se range à la fin du geste
    v = cond.robot.pose_vraie
    assert abs(v[0] - depart[0]) < 15 and abs(v[1] - depart[1]) < 15   # revenu au point de départ


def test_match_complet_gestes_de_la_came():
    """Match complet : les gestes de la came suivent la partie, sans rien y changer (même château)."""
    import scripts.simuler_partie as S
    origine = S.ConducteurSimule
    S.ConducteurSimule = ConducteurAvecCame
    try:
        partie, cond, contacts = jouer("jaune", bavard=False)
    finally:
        S.ConducteurSimule = origine
    assert contacts == [] and partie.score_final["total"] == 89
    came = [g for _, g, e in cond.gestes if e in ("avant", None)]
    assert came.count("aspirer") == came.count("pris") == 2      # les deux carrières du centre
    assert came.count("basculer") == 2 and came[-1] == "fin"
    assert came.count("lacher") >= 4                              # tours, piliers...
    # Chaque prise : préparer, aspirer, puis pris ; jamais de pompes allumées pendant un quart de tour.
    for i, g in enumerate(came):
        if g == "aspirer":
            assert came[i - 1] == "preparer" and came[i + 1] == "pris"
