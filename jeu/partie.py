"""
Déroulement d'une partie simulée : choisit les actions, calcule les chemins,
les donne en entier au pilote, prend et pose les pierres virtuelles, évite le
robot adverse virtuel.

Le pilote (scripts/piloter.py, ou ConducteurSimule pour les essais) doit offrir :
  pose_actuelle() -> (x, y, cap) ou None
  arreter_match()                      tout arrêter (le chemin en cours est annulé)
  vitesse_max() -> mm/s
  conduite                             un tapis.pilotage.ConduiteChemin : chemins numérotés
  pose_vraie() -> (x, y, cap)          facultatif, simulations : où les pierres sont vraiment lâchées
  actionner(geste, emplacement)        facultatif : les vrais actionneurs (la came : tapis/came.py). Gestes :
                                       preparer, aspirer, pris, lacher, basculer, fin, fin_essai
  duree_geste(type, emplacement) -> s  facultatif : durée d'une prise ou d'une pose avec les vrais
                                       actionneurs (None : la durée de la simulation, T_ACTION_S). Une
                                       pose avec les vrais actionneurs se compte depuis l'arrêt du robot
                                       (le lâcher part à l'arrêt : la came redescend, puis les pompes
                                       s'éteignent)

Le robot ne s'arrête plus entre deux actions (étape 9, 02/12/2026) :
  - un chemin est donné en entier au pilote, qui arrondit les virages et
    tourne en roulant : le recul après le geste précédent (dans l'axe du
    robot), le trajet, puis la dernière ligne droite jusqu'à la pose de
    l'action, au contact des pierres visées ;
  - le geste (pompes, bras : 0,6 s) commence pendant la fin de l'approche ; la
    prise ou le lâcher se fait robot arrêté (0,2 s au moins) ;
  - la suite se décide 0,3 s avant la fin du geste ; le quart de tour de la
    came (1 s) se fait en roulant vers la tour suivante quand la pile reste
    au-dessus de la cour ;
  - quand le robot doit changer de route en roulant, le nouveau chemin part du
    point où il peut s'arrêter sur son chemin actuel : il ne freine que si le
    nouveau chemin repart dans une autre direction. Pendant le calcul, le
    pilote ne dépasse pas ce point (ConduiteChemin.borner).

Quelle action ? (_decider.) Le plan prévu (jeu/strategie.py) d'abord. S'il ne
passe pas maintenant, le robot choisit lui-même la meilleure action possible :
points gagnés par seconde, moins les points que l'action ferait perdre (une
pile posée peut condamner une zone voisine). Avant de prendre une pile, il
vérifie qu'il pourra encore la poser ; avant de poser, qu'il pourra encore
rentrer. Quand l'adversaire empêche tout, il se rapproche de sa prochaine
action en attendant ; après 5 s, il pose quand même ce qu'il peut. Un
adversaire immobile depuis 2 s est traité comme un obstacle durable, un
adversaire qui bouge comme un gêneur de passage (sa position dans 0,5 s est
prévue). À 100 s tout s'arrête ; le robot rentre juste avant (10 points), en
comptant le vrai chemin.

La garde (mouvement_autorise), appelée 50 fois par seconde par le pilote
avant chaque consigne, arrête le robot si, en freinant maintenant sur son
chemin, il toucherait une pierre ou s'approcherait trop de l'adversaire
(évitement obligatoire au règlement).

Deux fils se partagent ce fichier sur le vrai robot : la boucle de la partie
(`boucle`) et la boucle de commande du pilote (la garde). Les calculs longs
(chemins) se font sur une copie du monde, sans tenir `verrou`.

simulateur/moteur.js est le même programme en JavaScript, pour la page en
ligne : tout changement ici doit y être reporté (python -m simulateur.verifier).
"""

import math
import threading
import time

import numpy as np

from tapis.pilotage import ConduiteChemin, RobotSimule, integrer

from . import table2027 as T
from .geometrie import Rect, chevauchent, dans_rectangle_axes, distance_rects, vers_robot, vers_table
from .monde import Monde, charger_config
from .planificateur import BORD_CENTRE_MM, Planificateur, ecart_cap, interpoler
from .strategie import (COTES, COTES_CAME, NOM_EMPLACEMENT, SORTIE_LINTEAU_MM, Action, balayage_libre,
                        bascule_possible, couplage, pierre_came, piliers, porte_a_faire, poses_action,
                        strategie, zones_libres)

DUREE_MATCH_S = 100.0          # règlement : tout s'arrête ; 0 = sans limite (essais seulement)
T_ACTION_S = 0.6               # prendre ou poser : pompes et bras
T_BASCULE_S = 1.0              # quart de tour de la came
AVANCE_S = 0.3                 # la suite se décide avant la fin du geste
T_CONTACT_S = 0.2              # la prise ou le lâcher lui-même, robot arrêté
GESTE_A_MM, GESTE_V = 15.0, 60.0   # le geste commence à 15 mm du but, sous 60 mm/s
GESTE_ARRET = 20.0             # mm/s : les pierres ne sont prises ou lâchées que robot arrêté
REESSAI_S = 0.5                # rien de possible : nouvel essai
TOL_PASSAGE = (15.0, 3.0)      # mm, degrés : fin d'un chemin d'attente
TOL_ARRIVEE = (8.0, 2.0)       # fin d'un chemin sans geste
TOL_ACTION = (5.0, 2.0)        # pose où l'on prend / pose
T_GESTE, T_POSE = 3.0, 6.5     # s : approche + prendre ou poser + recul ; une pose, trajet compris
T_PORTE = 10.0                 # s : une fois devant la porte, poser les piliers, se retourner, poser le linteau
T_PORTE_LOIN = 13.0            # s : la même chose, comptée large, avant de partir chercher au loin la pierre du linteau
T_RISQUE, D_RISQUE = 3.0, 1200.0   # s, mm : marge de plus pour la tour avant la porte quand l'adversaire roule à moins de 1,2 m de sa place
T_LINTEAU = 6.0                # s : des piliers posés au linteau posé
MARGE_POSE = 8.0               # mm de jeu exigés pour dire qu'une pose reste possible (impasses)
# Piliers de la porte : le robot peut arriver de dehors, en marche arrière, par une ligne droite de
# 540 mm dans l'axe de la porte (8 mm au moins de chaque côté, 30 en temps normal), et s'arrêter
# pile à sa place. Il recule ensuite vers l'intérieur de la cour.
ENTREE_PORTE, MARGE_PORTE = 540.0, 8.0
MARGE_ETROITE = 10.0           # mm : écart aux pierres dans un passage étroit (porte du château)
ADV_FIXE_S = 2.0               # adversaire immobile depuis ce temps : obstacle durable
PATIENCE_S = 5.0               # sans rien d'autre de possible : accepter une action qui fait perdre des points
PATIENCE_PERTE_S = 12.0        # ... et une pose qui en coûte plus qu'elle n'en rapporte (le plan a ~10 s d'avance)
# Règle de Jean : après 7 s sans rien pouvoir faire, le robot a le droit de poser par terre ce qui l'empêche
# d'avancer (une pile de mur qui le rend trop large pour passer, une pierre restée sur la came qui empêche de
# la recharger). Jusqu'à 2 actions sans point (prendre, tourner la came) avant la pose que cela permet. Il
# lâche sur place, ou après une glissade en ligne droite de 10 à 30 cm s'il n'a pas la place là où il est.
T_BLOQUE_S = 7.0
SUITE_BLOQUE = 2
LACHERS = (("gauche_avant",), ("gauche_arriere",), ("droite_avant",), ("droite_arriere",), ("avant",), ("arriere",))   # pour avancer : un emplacement à la fois
GLISSADES = ((0.0, 0.0),) + tuple((x * d, y * d) for d in (100.0, 200.0, 300.0) for x, y in (
    (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)))
ECARTS_MM = (160.0, 110.0, 70.0, 40.0)   # pas essayés pour s'écarter d'un adversaire collé
FIN_PROCHE_S = 25.0            # en dessous, le robot qui n'a rien à faire rentre sans attendre
# Chargé, le robot ne peut pas rentrer : il pose par terre ce qui gêne, au dernier moment.
FENETRE_DELESTER_S = 20.0      # il y pense à partir de ce temps avant l'heure de rentrer
MARGE_DELESTER_S = 3.0         # avance gardée sur la durée comptée (lâchers + chemin)
T_LACHER_S = 2.5               # durée comptée pour un lâcher et son écart
GROUPES = (("gauche_avant", "gauche_arriere"), ("droite_avant", "droite_arriere"), ("avant",), ("arriere",))   # ce qui se lâche ensemble
# Durées comptées quand le robot déroule la suite du plan dans sa tête (s) : prendre, poser, quart de
# tour sur place ou ailleurs, et ce qu'il garde pour rentrer.
D_PRENDRE, D_POSER, D_BASCULE, D_BASCULE_AILLEURS, D_RETOUR = 4.0, 5.5, 0.5, 5.0, 3.0
INF = math.inf


def _retour(titre="Retour dans la salle du trône"):
    return Action("retour", titre=titre)


def _unitaire(v):
    n = math.hypot(v[0], v[1])
    return None if n < 1e-6 else (v[0] / n, v[1] / n)


def _longueur(chemin):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(chemin, chemin[1:]))


def _distance_point_segment(x, y, p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    n = dx * dx + dy * dy
    k = 0.0 if n < 1e-9 else max(0.0, min(1.0, ((x - p0[0]) * dx + (y - p0[1]) * dy) / n))
    return math.hypot(x - (p0[0] + k * dx), y - (p0[1] + k * dy))


def _depart(pose, prefixe, debut, recul=False, u=None, excl=(), direct=None, libre=False):
    """D'où partira le prochain chemin (voir Partie._depart). libre : le recul n'est pas obligé
    (pile entière prise, rien ne reste derrière)."""
    return {"pose": pose, "prefixe": prefixe, "debut": debut, "recul": recul, "u": u, "excl": list(excl),
            "direct": direct, "libre": libre}


def plan_apres(plan, a):
    """Le plan sans l'action qui vient d'être faite. Une prise remplace aussi
    ce que le plan prévoyait encore, avant elle, pour cet emplacement (les
    poses et le quart de tour du chargement précédent)."""
    i = next((j for j, b in enumerate(plan) if b.meme(a)), -1)
    if i < 0 and a.type == "prendre":
        i = next((j for j, b in enumerate(plan) if b.type == "prendre" and b.emplacement == a.emplacement), -1)
    if i < 0:
        return plan
    return [b for j, b in enumerate(plan)
            if j != i and not (a.type == "prendre" and j < i and b.emplacement == a.emplacement and b.type != "prendre")]


def interieur(couleur, pose):
    """Le robot (son centre) est-il dans la cour du château ?"""
    return (pose[0] if couleur == "jaune" else T.TABLE_X - pose[0]) < 850.0 and 500.0 < pose[1] < 1500.0


class Partie:
    def __init__(self, conducteur, couleur="jaune", config=None, duree_match=DUREE_MATCH_S, actions=None,
                 journal=None, plan_seul=False, fin_plan="depart", miroir_cotes=True):
        self.cond = conducteur
        # Essai (piloter --essai-prise) : le robot ne fait que les actions données, revient à son point de
        # départ, puis s'arrête (sans plan seul, il continue la partie tout seul après le plan).
        self.plan_seul = plan_seul
        # Plan seul, une fois le plan fait : « depart » (essai) revenir au point de départ, la came garde ce
        # qu'elle tient ; « retour » (vraie partie de ramassage, jeu/ramassage.py) rentrer dans la salle du
        # trône (10 points), puis tout couper.
        self.fin_plan = fin_plan
        # Pour le bleu, les emplacements de gauche passent à droite (robot symétrique) ; pas pour un vrai
        # mécanisme qui n'existe que d'un côté (la came du flanc gauche).
        self.miroir_cotes = miroir_cotes
        self.verrou = threading.RLock()
        self.config = config or charger_config()
        self.monde = Monde(self.config, couleur)
        self.planif = Planificateur(self.monde.copie())
        self.actions_modele = actions
        self.duree_match = float(duree_match or 0.0)
        self.ecrire = journal or (lambda texte: print(texte, flush=True))
        self.en_marche = True
        self.memo = {}                     # poses possibles déjà calculées (par état des pierres)
        self.calcul_ms, self.calcul_max_ms = 0.0, 0.0
        self.perdu = False                 # le pilote ne sait plus où est le robot (signaler_perdu)
        self.a_revoir = False              # la position du robot a sauté (chemin_a_revoir)
        self._reinitialiser_etat()

    # =========================================================== état
    def _reinitialiser_etat(self):
        self.etat = "pret"                 # pret | en_cours | pause | finie
        self.mode = None                   # match | clic
        self.nominal = []                  # le plan prévu : actions qui restent
        self.a_plan = None                 # la première action faisable du plan, à la dernière décision
        self.memo_suite = {}               # suites du plan déjà déroulées (par état des pierres)
        self.a = None                      # action en cours
        self.devie = False                 # l'action en cours n'est pas celle du plan prévu
        self.deja_devie = False            # le robot a quitté le plan prévu au moins une fois
        self.phase = None                  # calcul | trajet | action | attente | freinage
        self.plan = None                   # dict : P, Q, (R), ids, ex, type
        self.cible = None                  # chemin donné au pilote : (numéro, dernière pose)
        self.trajet = None                 # dict : n, n_recul, u_recul, approche, excl_r, excl_a
        self.recul = None                  # recul qui reste à faire : dict Q, u, excl, libre
        self.libre_a = 0.0                 # le robot ne repart pas avant cet instant (geste en cours)
        self.bloque_a = INF                # distance (mm) où l'adversaire coupe le chemin
        self.exclusions = set()            # pierres que la garde ignore (approche, recul)
        self.t0 = None
        self.t_fin = None
        self.t_action = 0.0
        self.t_retour = -9.0               # dernier essai de retour
        self.maison = None                 # rentré attendre : depuis quand l'adversaire était là où il est
        self.t_chemin = -9.0               # dernier calcul du vrai chemin de retour
        self.t_revue_retour = -9.0
        self.detour = 0.0                  # s de plus que la ligne droite pour rentrer
        self.t_rien = None                 # depuis quand rien n'est possible
        self.t_verif = -9.0
        self.t_coupe = -9.0                # dernière fois que l'adversaire a coupé le chemin
        self.t_rapproche = -9.0
        self.t_revue = -9.0
        self.t_repli = -9.0
        self.attente_notee = False
        self.adv_ref = None                # (x, y, cap, t) : où l'adversaire s'est arrêté
        self.adv_fixe = False              # immobile depuis ADV_FIXE_S
        self.adv_hist = []                 # (t, x, y) des 0,3 dernières secondes
        self.adv_vit = (0.0, 0.0)          # sa vitesse (mm/s)
        self.etat_avant_clic = None
        self.evenements = []
        self.historique = []
        self.depart_essai = None           # essai (plan seul) : où revenir une fois le plan fait
        self.statut = "partie prête : place le robot dans la salle du trône puis « Démarrer »"
        self.garde_info = None
        self.score_final = None
        self.echec = None                  # (signature, instant) : rien n'était possible
        self.marge_adv_plan = None         # écart à l'adversaire gardé par le chemin en cours
        self.marge_pierres = None          # écart aux pierres gardé par le chemin en cours (None : la marge normale)
        self.t_garde = None                # depuis quand la garde retient le robot
        self.bascule = None                # quart de tour de la came prévu en roulant : dict d0, L
        self.bascule_fin = 0.0             # le quart de tour de la came finit à cet instant
        self.t_geste = None                # début du geste (pendant la fin de l'approche)
        self.annonce_pris = None           # (emplacement, instant) : dire aux actionneurs que la pile est tenue
        self.t_pile = None                 # depuis quand l'adversaire est contre la pile à prendre
        self.ose = False                   # poser même si l'on ne peut plus rentrer ensuite
        self.t_ret = 0.0                   # temps de retour compté à la dernière décision
        self.t_deleste = -9.0              # dernière recherche de quoi poser par terre
        self.deleste = False               # le robot a posé des pierres par terre pour rentrer : il ne fait plus que rentrer
        self.deleste_a = None              # instant où il faudra lâcher (cherché trop tôt)
        self.deleste_vu = None             # situation (sig) où rien n'était possible : inutile de recalculer
        self.lache_vu = None               # situation (sig) où poser par terre ne débloquait rien
        self.blanc = False                 # décision rejouée à blanc (_avancerait) : _essayer ne lance rien
        if hasattr(self, "monde"):
            self.monde.adversaire_prevu = None

    def note(self, texte, t=None):
        t = time.monotonic() if t is None else t
        ecoule = 0.0 if self.t0 is None else t - self.t0
        self.evenements = (self.evenements + [[round(ecoule, 1), texte]])[-12:]
        self.historique.append([round(ecoule, 2), texte])
        self.ecrire(f"[partie {ecoule:5.1f} s] {texte}")

    # ============================================== ordres de la page
    def demarrer(self, couleur=None, duree_match=None, t=None):
        t = time.monotonic() if t is None else t
        with self.verrou:
            if self.cond.pose_actuelle() is None:
                self.statut = "impossible de démarrer : le robot n'est pas encore localisé"
                return False
            self.monde.reinitialiser(couleur or self.monde.couleur)     # nouvelle partie : pierres en place
            if duree_match is not None:
                self.duree_match = float(duree_match)
            adv = self.monde.adversaire
            self._reinitialiser_etat()
            self.monde.adversaire = adv
            self.mode = "match"
            # Le retour n'est pas dans la liste : il se décide à l'horloge.
            self.nominal = [a for a in strategie(self.monde.couleur, self.actions_modele, self.miroir_cotes)
                            if a.type != "retour"]
            self.etat, self.phase, self.t0 = "en_cours", "calcul", t
            self.depart_essai = self.cond.pose_actuelle() if self.plan_seul and self.fin_plan == "depart" else None
            self.note(f"début de la partie ({self.monde.couleur})" if not self.plan_seul else
                      f"début de {'la partie' if self.fin_plan == 'retour' else 'l’essai'} "
                      f"({self.monde.couleur} : {', '.join(a.titre or a.type for a in self.nominal)})", t)
        return True

    def pause(self):
        with self.verrou:
            if self.etat == "en_cours":
                pose = self.cond.pose_actuelle()
                if pose is not None:
                    self._retenir_recul(pose)
                self.cond.arreter_match()
                self.cible = None
                self.etat = "pause"
                self.statut = "pause"
                self.note("pause")

    def reprendre(self):
        with self.verrou:
            if self.etat == "pause":
                self.etat = "en_cours"
                if self.phase in ("trajet", "attente", "freinage"):
                    self.phase = "calcul"       # recalculer depuis là où le robot est
                self.note("reprise")

    def reinitialiser(self, couleur=None):
        with self.verrou:
            if self.etat == "en_cours":
                self.cond.arreter_match()
            adv = self.monde.adversaire
            self.monde.reinitialiser(couleur or self.monde.couleur)
            self.monde.adversaire = adv
            self._reinitialiser_etat()

    def placer_adversaire(self, x, y, cap=0.0, present=True):
        with self.verrou:
            x = min(max(float(x), 0.0), T.TABLE_X)
            y = min(max(float(y), 0.0), T.TABLE_Y)
            self.monde.placer_adversaire(x, y, float(cap), present)

    def aller_vers(self, x, y, cap=None, t=None):
        """Clic sur la carte hors match : y aller sans toucher les pierres ni l'adversaire."""
        with self.verrou:
            if self.etat == "en_cours" and self.mode == "match":
                return False
            if self.etat == "en_cours":           # déjà un clic en cours : on le remplace
                self.cond.arreter_match()
            else:
                self.etat_avant_clic = self.etat
            pose = self.cond.pose_actuelle()
            if pose is None:
                return False
            self.mode = "clic"
            caps = [float(cap)] if cap is not None else [pose[2]] + [k * 45.0 for k in range(8)]
            self.a = Action("aller", titre="Aller au point cliqué",
                            pose=[(float(x), float(y), c % 360.0) for c in caps])
            self.etat, self.phase = "en_cours", "calcul"
            self.cible, self.trajet, self.recul, self.exclusions = None, None, None, set()
            self.libre_a, self.bloque_a = 0.0, INF
        return True

    def arret_demande(self):
        """Bouton STOP de la page : le match se met en pause, un clic s'annule."""
        with self.verrou:
            if self.etat == "en_cours" and self.mode == "clic":
                self._fin_clic("annulé (STOP)")
            else:
                self.pause()

    # ============================================== ordres du pilote
    def signaler_perdu(self, perdu):
        """Le pilote (scripts/piloter.py) ne sait plus où est le robot : les
        caméras ne voient plus le tapis depuis trop longtemps, et il quitte son
        chemin pour le retrouver (il se tourne vers le centre de la table). La
        partie laisse ce chemin et attend ; quand le robot s'est retrouvé
        (perdu = False), elle repart de là où il est."""
        with self.verrou:
            self.perdu = bool(perdu)

    def chemin_a_revoir(self):
        """La position du robot vient de sauter (recalage sur les caméras) :
        le chemin en cours ne part plus de là où il est, il faut le recalculer."""
        with self.verrou:
            self.a_revoir = True

    def _quitter_chemin(self, t, pose):
        """Robot perdu ou position recalée : faut-il laisser le chemin en cours ?
        Vrai s'il faut attendre (robot perdu) avant de décider la suite."""
        if self.phase == "trajet" and self.cible is not None:
            self._retenir_recul(pose)            # comme un arrêt par la garde : le recul commencé sera fini d'abord
            self.cond.arreter_match()
            self.cible, self.t_garde, self.garde_info, self.phase = None, None, None, "freinage"
            self.note("robot perdu : j'attends de retrouver ma position" if self.perdu
                      else "position recalée sur les caméras : je recalcule mon chemin", t)
        self.a_revoir = False
        if self.perdu and self.phase in ("calcul", "freinage"):
            self.statut = "robot perdu : j'attends de retrouver ma position"
            return True
        return False

    # ===================================================== la garde
    def temps_ecoule(self, t=None):
        """Vrai dès que les 100 s du match sont passées."""
        t = time.monotonic() if t is None else t
        return (self.etat == "en_cours" and self.mode == "match" and self.duree_match > 0
                and self.t0 is not None and t - self.t0 >= self.duree_match)

    def _heurts(self, pose, dt):
        """Ce que la hitbox touche à cette pose : pierres (au contact près) et
        adversaire (gonflé de la marge d'arrêt, là où il est et là où il sera
        dans `dt` secondes s'il continue)."""
        m = self.monde
        touches = m.collisions(pose, 0.0, self.exclusions, None, bords=False)
        adv = m.adversaire
        if adv is not None:
            parts, ma = m.empreinte(pose), m.marges["arret_adversaire"]
            vx, vy = self.adv_vit
            zones = [adv.gonfle(ma)]
            if dt > 0 and math.hypot(vx, vy) > 40.0:
                zones.append(Rect(adv.cx + vx * dt, adv.cy + vy * dt, adv.long, adv.larg, adv.cap).gonfle(ma))
            if any(chevauchent(p, z) for z in zones for p in parts):
                touches.append("adversaire")
        return touches

    def mouvement_autorise(self, pose, commande, t=None, hors_chemin=False):
        """Faux (et la raison) si le match est fini, ou si, en freinant
        maintenant, la hitbox toucherait une pierre ou s'approcherait trop de
        l'adversaire (son déplacement est prévu). Appelée à chaque consigne :
        le robot s'arrête donc à 100 s même si un calcul de chemin est en
        cours. hors_chemin : la consigne ne suit pas le chemin de la partie
        (robot perdu qui se recentre)."""
        if self.temps_ecoule(t):
            return False, "fin du match"
        if pose is None:
            return True, None
        vx, vy, w = commande
        v = math.hypot(vx, vy)
        if v < 1.0 and abs(w) < 0.01:
            return True, None
        H = 0.15 + v / 450.0
        if hors_chemin:
            h = max(0.25, v / 800.0 + 0.15)
            previsions = [integrer(pose, vx, vy, w, h * k) for k in (0.34, 0.67, 1.0)]
        else:
            previsions = self.cond.conduite.previsions(pose, commande, v * 0.15 + v * v / 900.0 + 10.0)
        with self.verrou:
            apres, q = [], pose
            for k, q in enumerate(previsions):
                apres = self._heurts(q, H * (k + 1) / len(previsions))
                if apres:
                    break
            if not apres:
                self.garde_info = None
                return True, None
            avant = self._heurts(pose, 0.0)
            nouveaux = [c for c in apres if c not in avant]
            adv = self.monde.adversaire
            if not nouveaux and adv is not None and "adversaire" in avant:     # déjà trop près : seulement s'en éloigner
                def ecart(p):
                    return min(distance_rects(r, adv) for r in self.monde.empreinte(p))
                if ecart(q) < ecart(pose) - 0.5:
                    self.garde_info = "adversaire trop près"
                    return False, self.garde_info
            if not nouveaux:
                return True, None                        # déjà au contact : on le laisse se dégager
            self.garde_info = "adversaire trop près" if "adversaire" in nouveaux else "une pierre est sur le chemin"
            return False, self.garde_info

    # ===================================================== la boucle
    def boucle(self, periode=0.02):
        """Sur le robot : un tick toutes les 20 ms, comme dans les simulations."""
        while self.en_marche:
            t = time.monotonic()
            try:
                self.tick(t)
            except Exception as e:                       # ne jamais laisser le robot rouler sans contrôle
                self.cond.arreter_match()
                self.etat = "pause"
                self.statut = f"erreur dans la partie : {e!r} (pause)"
                self.note(self.statut)
            time.sleep(max(0.0, periode - (time.monotonic() - t)))

    def reste(self, t):
        """Secondes avant la fin du match (très grand s'il n'y a pas de limite)."""
        return self.duree_match - (t - self.t0) if self.duree_match and self.mode == "match" else 1e9

    def tick(self, t):
        pose = self.cond.pose_actuelle()
        if pose is None:
            return
        revoir = False
        with self.verrou:
            self.monde.poses_portees(pose)
            if self.etat != "en_cours":
                return
            if self.reste(t) <= 0:
                self._finir(t, pose, f"fin des {self.duree_match:.0f} s")
                return
            self._voir_adversaire(t)
            if self.annonce_pris is not None and t >= self.annonce_pris[1]:
                self._actionner("pris", self.annonce_pris[0])
                self.annonce_pris = None
            if (self.perdu or self.a_revoir) and self._quitter_chemin(t, pose):
                return
            if self.phase == "trajet" and self.cible is not None:
                self._maj_exclusions()
                # Il faut rentrer : on change de route, sauf dans la dernière ligne droite d'une prise ou d'une pose.
                revoir = (self.mode == "match" and self.a.type != "retour" and not self._en_approche()
                          and not self._finir_porte(t, pose)
                          and t - self.t_retour > 1.0 and t - self.t_revue_retour > 1.0)
        if revoir and self.reste(t) <= self._temps_retour(pose, t):
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "trajet":
                    self.t_revue_retour, self.phase = t, "calcul"
        phase = self.phase
        if phase == "calcul":
            debut = time.perf_counter()
            self._decider(t, pose)
            self.calcul_ms = (time.perf_counter() - debut) * 1000.0
            self.calcul_max_ms = max(self.calcul_max_ms, self.calcul_ms)
        elif phase == "trajet":
            self._suivre(t, pose)
        elif phase == "action" and t >= self.t_action - AVANCE_S:
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "action":
                    self._finie(t, pose)
        elif phase == "attente" and t >= self.t_action:
            self.phase = "calcul"
        elif phase == "freinage" and self.cond.conduite.vitesse() < 30.0:
            self.phase = "calcul"

    def _voir_adversaire(self, t):
        """Suit l'adversaire : garé (immobile depuis 2 s) ? sa vitesse ? où sera-t-il dans 0,5 s ?"""
        m, adv, r = self.monde, self.monde.adversaire, self.adv_ref
        if adv is None:
            self.adv_ref, self.adv_fixe, self.adv_hist, self.adv_vit = None, False, [], (0.0, 0.0)
            m.adversaire_prevu = None
            return
        if r is None or math.hypot(adv.cx - r[0], adv.cy - r[1]) > 40.0 or abs(ecart_cap(adv.cap, r[2])) > 8.0:
            self.adv_ref = (adv.cx, adv.cy, adv.cap, t)
        self.adv_fixe = t - self.adv_ref[3] >= ADV_FIXE_S
        h = self.adv_hist
        h.append((t, adv.cx, adv.cy))
        while len(h) > 1 and h[1][0] <= t - 0.3:
            h.pop(0)
        dt = t - h[0][0]
        vx = vy = 0.0
        if dt > 0.1:
            vx, vy = (adv.cx - h[0][1]) / dt, (adv.cy - h[0][2]) / dt
            n = math.hypot(vx, vy)
            if n > 700.0:
                vx, vy = vx * 700.0 / n, vy * 700.0 / n
        self.adv_vit = (vx, vy)
        m.adversaire_prevu = (Rect(adv.cx + 0.5 * vx, adv.cy + 0.5 * vy, adv.long, adv.larg, adv.cap)
                              if math.hypot(vx, vy) > 80.0 else None)

    def _finir_porte(self, t, pose):
        """La porte en cours (les piliers avec la pierre du linteau à bord, ou
        le linteau) vaut plus que le retour (21 points contre 10) : le robot
        ne l'abandonne pas pour rentrer tant qu'il lui reste le temps de la
        finir."""
        a = self.a
        if (a is None or a.type != "poser" or a.cible != "P" or not a.pierre
                or self.monde.emplacement_vide("arriere") or self.garde_info):
            return False
        d = _longueur(self.cond.conduite.reste(pose)) / (0.55 * self._vmax()) if self.cible is not None else 0.0
        return self.reste(t) > d + T_GESTE + (T_LINTEAU if a.pierre == "piliers" else 0.0)

    def _porte_avant_retour(self, t, pose, m):
        """À l'heure de rentrer : la porte d'abord, s'il reste le temps de la finir (même raison)."""
        if m.emplacement_vide("arriere") or self.deleste:
            return None
        x = "linteau" if porte_a_faire(m, "P") == "linteau" else "piliers"
        a = next((b for b in self.nominal if b.type == "poser" and b.cible == "P" and b.pierre == x
                  and self._faisable(m, b)), None)
        poses = self._poses(m, a) if a is not None else []
        if not poses:
            return None
        v = 0.55 * self._vmax()
        duree = min(math.hypot(o["P"][0] - pose[0], o["P"][1] - pose[1]) / v for o in poses)
        return a if self.reste(t) > duree + (T_PORTE if x == "piliers" else T_LINTEAU) else None

    def _porte_dabord(self, t, pose, m):
        """La porte avant la tour ? Avec la pierre du linteau à bord, renvoie
        l'action du plan à faire d'abord : le linteau dès que ses piliers sont
        posés ; les piliers quand il ne reste pas le temps de poser avant eux
        la pierre du milieu de la came sur sa tour (avec 3 s de marge de plus
        si l'adversaire roule tout près), ou quand cette tour n'a plus de
        place. Sinon rien : l'ordre du plan (la tour, les piliers, le
        linteau)."""
        if m.emplacement_vide("arriere"):
            return None
        etat = porte_a_faire(m, "P")

        def plan(x):
            return next((b for b in self.nominal if b.type == "poser" and b.cible == "P" and b.pierre == x
                         and self._faisable(m, b)), None)

        if etat == "linteau":
            return plan("linteau")
        pil = plan("piliers") if etat == "piliers" else None
        if pil is None or len(m.portees("avant")) < 3 or any(not m.emplacement_vide(e) for e in COTES):
            return None
        tour = next((b for b in self.nominal if b.type == "poser" and b.emplacement == "avant" and b.cible != "P"
                     and b.pierre == "centre" and self._faisable(m, b)), None)
        poses = self._poses(m, tour) if tour is not None else []
        if not poses:
            return pil
        v = 0.55 * self._vmax()

        def tps(o):
            return (math.hypot(o["P"][0] - pose[0], o["P"][1] - pose[1]) / v
                    + abs(math.radians(ecart_cap(o["P"][2], pose[2]))))

        o = min(poses, key=tps)
        duree, adv = tps(o), m.adversaire
        # La tour se pose de dehors, à découvert : si l'adversaire roule à moins de 1,2 m de cette place, il
        # peut venir gêner (vu au banc : la porte perdue). Le robot garde alors 3 s de marge de plus.
        risque = (adv is not None and not self.adv_fixe
                  and math.hypot(adv.cx - o["P"][0], adv.cy - o["P"][1]) < D_RISQUE)
        return pil if self.reste(t) < duree + T_POSE + 1.5 + T_PORTE + D_RETOUR + (T_RISQUE if risque else 0.0) else None

    def _en_approche(self):
        """Le robot est-il dans la dernière ligne droite d'une prise ou d'une pose ?"""
        tr = self.trajet
        return bool(tr) and tr["approche"] and self.cond.conduite.segment() >= tr["n"] - 1

    def _maj_exclusions(self):
        """Pierres que la garde ignore : celles qu'on vient de poser (pendant le
        recul), la pile qu'on va prendre (dernière ligne droite)."""
        tr, i = self.trajet, self.cond.conduite.segment()
        if i < tr["n_recul"]:
            self.exclusions = set(tr["excl_r"])
        elif tr["approche"] and i >= tr["n"] - 1:
            self.exclusions = set(tr["excl_a"])
        else:
            self.exclusions = set()

    # ================================================ outils de décision
    def _vmax(self):
        return self.cond.vitesse_max() if hasattr(self.cond, "vitesse_max") else 400.0

    def _pose_vraie(self):
        f = getattr(self.cond, "pose_vraie", None)
        return f() if callable(f) else None

    def _planifier(self, m, depart, buts, marge_adversaire, fluide=False, marge=None):
        self.planif.monde = m
        return self.planif.planifier(depart, buts, marge=marge, marge_adversaire=marge_adversaire, fluide=fluide)

    def _lire(self, m):
        """Prépare les vérifications rapides du planificateur pour ce monde."""
        self.planif.lire(m, (m.signature(), None if m.adversaire is None else m.adversaire.cle(),
                             None if m.adversaire_prevu is None else m.adversaire_prevu.cle()))

    def _zones_libres(self, m):
        cle = ("zones", m.signature())
        z = self.memo.get(cle)
        if z is None:
            z = self.memo[cle] = zones_libres(m)
        return z

    def _chez_soi(self, pose):
        x0, y0, x1, y1 = T.salle_du_trone(self.monde.couleur)
        return dans_rectangle_axes(self.monde.corps.place(pose), x0, y0, x1, y1)

    def _temps_retour(self, pose, t):
        """Temps qu'il faut pour rentrer dans la salle du trône. Dans les 30
        dernières secondes, le vrai chemin est recalculé toutes les 3 s (un
        détour peut être long) ; sinon, la ligne droite."""
        x0, y0, x1, y1 = T.salle_du_trone(self.monde.couleur)
        v = max(50.0, 0.5 * self._vmax())
        droit = math.hypot((x0 + x1) / 2 - pose[0], (y0 + y1) / 2 - pose[1]) / v + 3.0
        if self.reste(t) < 30.0 and t - self.t_chemin >= 3.0:
            self.t_chemin = t
            with self.verrou:
                m = self.monde.copie()
            buts = [o["Q"] for o in self._poses(m, _retour())]
            marge = m.marges["arret_adversaire"] + 2.0 if m.adversaire is not None else None
            chemin = self._planifier(m, pose, buts, marge) if buts else None
            if chemin is not None:
                d = 3.0 + sum(math.hypot(b[0] - a[0], b[1] - a[1]) / v + abs(math.radians(ecart_cap(b[2], a[2]))) + 0.5
                              for a, b in zip(chemin, chemin[1:]))
                self.detour = max(0.0, d - droit)
        return droit + self.detour

    # ------------------------------------- d'où partira le prochain chemin ?
    def _depart(self, t, pose):
        """- un geste vient de finir : du point de recul (le recul est le début
             du chemin suivant) ;
           - le robot roule : du point où il peut s'arrêter sur son chemin
             actuel (il ne s'arrête que si le nouveau chemin repart dans une
             autre direction) ; le pilote ne dépassera pas ce point avant
             d'avoir reçu le nouveau chemin ;
           - sinon : de là où il est.
        Renvoie un dict (pose, prefixe : les poses d'ici au point de départ,
        recul, u, excl, debut, direct), ou None s'il doit d'abord freiner."""
        c, tr, debut = self.cond.conduite, self.trajet, self.libre_a
        if self.recul is not None:
            # Le recul part de la position mesurée maintenant, dans l'axe du robot (u), sur la longueur
            # qui reste : une ligne tirée vers un point calculé plus tôt serait de travers de quelques
            # mm, et la pierre encore à bord frotterait celle qui vient d'être posée juste à côté.
            r = self.recul
            Q = r["Q"]
            if r["u"] is not None:
                dx, dy = vers_robot(pose, Q[0], Q[1])
                L = max(0.0, dx * r["u"][0] + dy * r["u"][1])
                qx, qy = vers_table(pose, r["u"][0] * L, r["u"][1] * L)
                Q = (qx, qy, pose[2])
            # Pile entière prise : rien ne reste derrière, le robot peut partir dans n'importe quelle direction.
            direct = _depart(pose, [pose], debut) if r.get("libre") else None
            return _depart(Q, [pose, Q], debut, True, r["u"], r["excl"], direct, bool(r.get("libre")))
        if self.cible is not None and tr is not None and c.etat(self.cible[0]) == "en_route":
            i, v = c.segment(), c.vitesse()
            if i < tr["n_recul"]:
                # Le reste du recul se fait parallèle à son axe, depuis la position mesurée maintenant.
                l, s = c.borner(pose, 1e9, tr["n_recul"]), c.troncon(i)
                if len(l) == 2 and s is not None and not s["rot"]:
                    r = max(0.0, s["L"] - ((pose[0] - s["p"][0]) * s["ux"] + (pose[1] - s["p"][1]) * s["uy"]))
                    l[1] = (pose[0] + r * s["ux"], pose[1] + r * s["uy"], pose[2])
                return _depart(l[-1], l, debut, True, tr["u_recul"], tr["excl_r"], None, bool(tr.get("libre_r")))
            if v > 30.0 and not self._en_approche():
                d = v * 0.25 + v * v / (2 * c.freinage()) + 20.0
                if self.bloque_a > d + 60.0:
                    l = c.borner(pose, d, tr["n"] - 1 if tr["approche"] else tr["n"])
                    return _depart(l[-1], l, debut)
                self.cond.arreter_match()
                self.cible, self.bloque_a, self.phase = None, INF, "freinage"
                return None
            self.cond.arreter_match()
        self.cible = None
        return _depart(pose, [pose], debut)

    def _retenir_recul(self, pose):
        """Le robot va être arrêté en plein geste (garde, pause) : note le recul
        qui lui reste à faire, dans l'axe, pour repartir sans frotter."""
        tr, c = self.trajet, self.cond.conduite
        if self.phase != "trajet" or self.cible is None or tr is None or c.etat(self.cible[0]) != "en_route":
            return
        i = c.segment()
        if self._en_approche() and self.plan and self.plan.get("P") is not None:
            P, Q = self.plan["P"], self.plan["Q"]
            self.recul = {"Q": Q, "u": _unitaire(vers_robot(P, Q[0], Q[1])), "excl": list(tr["excl_a"]), "libre": False}
        elif i < tr["n_recul"]:
            l = c.reste(pose)
            self.recul = {"Q": l[min(tr["n_recul"] - i, len(l) - 1)], "u": tr["u_recul"], "excl": list(tr["excl_r"]),
                          "libre": bool(tr.get("libre_r"))}

    # ------------------------------------------- quelle action maintenant ?
    def _decider(self, t, pose):
        c = self.cond.conduite
        with self.verrou:
            if self.etat != "en_cours" or self.phase != "calcul":
                return
            m = self.monde.copie()
            dep = self._depart(t, pose)
            if dep is None:
                return
        if self.mode == "clic":
            if not self._essayer(t, dep, m, self.a):
                with self.verrou:
                    if self.etat == "en_cours" and self.mode == "clic":
                        self._fin_clic("aucun chemin possible")
            return
        if self.plan_seul and not self.nominal:
            if self.fin_plan == "retour":
                # Vraie partie de ramassage : le plan est fait, rentrer dans la salle du trône (10 points).
                if self._chez_soi(pose):
                    with self.verrou:
                        if self.etat == "en_cours" and self.phase == "calcul":
                            self._finir(t, pose, "plan fini, de retour dans la salle du trône")
                    return
                if t - self.t_retour > 1.0:
                    self.t_retour = t
                    if self._essayer(t, dep, m, _retour()):
                        return
                with self.verrou:
                    if self.etat == "en_cours" and self.phase == "calcul":
                        self.statut = "plan fini : pas encore de chemin pour rentrer, nouvel essai"
                        self.phase, self.t_action = "attente", t + REESSAI_S
                return
            # Essai : le plan est fait. Retour au point de départ (avec ce que le robot tient), puis arrêt.
            if self.depart_essai is not None:
                but, self.depart_essai = tuple(self.depart_essai), None
                if self._essayer(t, dep, m, Action("aller", titre="Essai : retour au point de départ", pose=[but])):
                    return
                self.note("essai : pas de chemin pour revenir au point de départ", t)
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "calcul":
                    self._finir(t, pose, "essai fini")
            return
        adv = m.adversaire
        D, immobile = dep["pose"], len(dep["prefixe"]) == 1
        sig = (None if adv is None else adv.cle(), m.signature(), round(D[0] / 20), round(D[1] / 20), round(D[2] / 5))
        if (immobile or (dep["recul"] and self.cible is None)) and self.echec is not None \
                and self.echec[0] == sig and t < self.echec[1]:
            self.phase, self.t_action = "attente", t + REESSAI_S     # rien n'a bougé : inutile de recalculer
            return
        chez_soi = immobile and self._chez_soi(pose)
        if adv is not None and immobile and self._degager(t, pose, m):
            return
        t_r = self.t_ret = self._temps_retour(D, t)
        if self.reste(t) <= t_r or self.deleste:                    # il est temps de rentrer (10 points)
            porte = self._porte_avant_retour(t, D, m)
            if porte is not None:
                self.a_plan = porte
                if self._essayer(t, dep, m, porte):
                    self.t_rien = None
                    return
            if chez_soi and self.reste(t) <= 12.0:
                with self.verrou:
                    if self.etat == "en_cours":
                        self._finir(t, pose, "de retour dans la salle du trône")
                return
            if not chez_soi and t - self.t_retour > 1.0:
                self.t_retour = t
                if self._essayer(t, dep, m, _retour()):
                    return
        # Bientôt l'heure, et le robot chargé ne passerait pas : il pose par terre ce qui l'empêche de rentrer
        # (ces pierres ne rapporteraient plus rien d'ici la fin ; le retour vaut 10 points).
        if (not chez_soi and (immobile or dep["recul"]) and m.portees()
                and (self.deleste or self.reste(t) <= t_r + FENETRE_DELESTER_S) and t - self.t_deleste > 1.0):
            self.t_deleste = t
            if self._delester(t, dep, m, sig):
                return
        if chez_soi and self.deleste:                               # rentré après avoir posé par terre : il ne ressort plus
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "calcul":
                    self.statut = "Rentré : j'attends la fin du match"
                    self.phase, self.t_action = "attente", t + REESSAI_S
            return
        # Le plan prévu d'abord, sauf s'il fait perdre des points (une pile posée peut condamner
        # une zone) ; sinon la meilleure autre action. Celles qui coûtent : après 5 s sans rien d'autre.
        # Le plan reste entier : on y prend la première action faisable maintenant. Une action pas encore
        # possible (le quart de tour tant qu'une pile avant est à bord) attend son tour, elle n'est pas oubliée.
        ia = next((i for i, b in enumerate(self.nominal) if self._faisable(m, b)), -1)
        a = self.nominal[ia] if ia >= 0 else None
        prio = self._porte_dabord(t, D, m)
        if prio is not None:
            a, ia = prio, next(i for i, b in enumerate(self.nominal) if b is prio)
        self.a_plan = a
        if a is not None and a.type == "basculer" and self._basculer_en_roulant(t, pose, dep, m, ia):
            self.t_rien, self.devie = None, False
            return
        att = self._attendu(t)
        # Bloqué : depuis 7 s rien de vrai n'est possible (se rapprocher ou rentrer attendre ne comptent pas).
        # La patience reste la même (5 s, 12 s) : bloqué, le robot a seulement en plus le droit de lâcher.
        bloque = adv is not None and self.t_rien is not None and t - self.t_rien > T_BLOQUE_S
        patient, tres_patient = att > PATIENCE_S, att > PATIENCE_PERTE_S
        calcule = {}

        def tous():
            """Toutes les actions possibles, la plus rentable d'abord. Calculé
            seulement si on en a besoin : c'est long, et le plan prévu passe
            le plus souvent du premier coup."""
            if "tous" not in calcule:
                calcule["tous"] = self._choix(t, D, m)
            return calcule["tous"]

        # Les actions du plan passent avant les autres, dans l'ordre du plan : chaque pile garde la zone prévue
        # pour elle (les piles avant des côtés d'abord, sans quoi la came ne pourrait plus faire son quart de tour).
        # (La pierre du linteau prise dans une autre carrière que celle du plan garde le rang de la prise prévue :
        # elle passe avant le quart de tour et les poses qui la suivent. Seulement quand la came porte déjà les
        # piliers : avant, le robot a mieux à faire que ce détour.)
        came_p = m.portees("avant")
        piliers_a_bord = len(came_p) == 3 and (not came_p[0].debout or (
            pierre_came(came_p, "gauche") is not None and pierre_came(came_p, "droite") is not None))

        def rang(x):
            i = next((i for i, b in enumerate(self.nominal) if b.meme(x["a"])), -1)
            if i >= 0:
                return i
            if piliers_a_bord and x["a"].type == "prendre" and x["a"].emplacement == "arriere":
                j = next((j for j, b in enumerate(self.nominal) if b.type == "prendre" and b.emplacement == "arriere"), -1)
                if j >= 0:
                    return j + 0.5
            return 10 ** 9

        def liste():
            if "liste" not in calcule:
                rentables = [x for x in tous() if x["gain"] > x["perte"]]
                calcule["liste"] = [x for _, _, x in sorted(((rang(x), i, x) for i, x in enumerate(rentables)),
                                                            key=lambda e: e[:2])][:12]
            return calcule["liste"]

        # Tant que le robot n'a jamais quitté le plan prévu, son ordre est le bon : inutile de le vérifier.
        # (Les piliers sans la pierre du linteau à bord : toujours vérifié, ils ferment la porte pour 2 points.)
        # (De même une pierre des bouts de la came sur une tour, la pierre du linteau étant à bord : elle est
        # pour la porte.)
        bout = (a is not None and a.type == "poser" and a.emplacement == "avant" and a.cible != "P"
                and a.pierre in ("gauche", "droite") and not m.emplacement_vide("arriere"))
        verifier = a is not None and a.type == "poser" and a is not prio and (
            self.deja_devie or bout or (a.pierre == "piliers" and m.emplacement_vide("arriere")))
        temps = a is None or a.type != "prendre" or self.reste(t) > T_GESTE + T_POSE * (len(m.portees()) / 3 + 1)

        # Ce qu'une pose coûterait : ce que _choix a vu (une zone condamnée pour ce qui est à bord), et ce
        # que la suite du plan y perdrait (pl : calculé seulement pour les poses que le robot veut essayer).
        def pl(x):
            if "pl" not in x:
                x["pl"] = self._perte_plan(x, D, t, m) if x["a"].type == "poser" else 0
            return x["pl"]

        def pp(x):
            return max(x["perte"], pl(x))

        def prevu(sans_perte):
            if a is None or not temps:
                return False
            if verifier:
                nom = next((x for x in tous() if a.meme(x["a"])), None)
                if nom is None or not (pp(nom) == 0 if sans_perte else nom["gain"] > pp(nom)):
                    return False
            return self._essayer(t, dep, m, a)

        # Avant de repartir chercher des pierres : poser la pile de côté que le plan ne prévoit plus nulle
        # part (sa zone est prise). Chargé d'elle, le robot ne passerait plus la porte du château.
        if a is not None and a.type == "prendre":
            orph = self._orphelines(m, self.nominal)
            for x in (liste() if orph else ()):
                if x["a"].type == "poser" and x["a"].emplacement in orph and pp(x) == 0 \
                        and self._essayer(t, dep, m, x["a"]):
                    self.t_rien, self.devie, self.deja_devie = None, True, True
                    return
        if prevu(True):
            self.t_rien, self.devie = None, False
            return
        for x in liste():
            if pp(x) == 0 and self._essayer(t, dep, m, x["a"]):
                if a is not None and not self.devie:
                    self.note(f"« {a.titre} » ne passe pas maintenant : je fais autre chose", t)
                self.t_rien, self.devie, self.deja_devie = None, True, True
                return
        if patient:
            if prevu(False):
                self.t_rien, self.devie = None, False
                return
            for x in liste():
                if pp(x) > 0 and x["gain"] > pp(x) and self._essayer(t, dep, m, x["a"]):
                    self.t_rien, self.devie, self.deja_devie = None, True, True
                    return
            # Toujours rien : poser quand même ce qui peut l'être, même si cela condamne une autre zone ou si
            # l'adversaire, garé devant notre porte, empêcherait ensuite de rentrer. Des points sûrs valent
            # mieux que rester figé à l'attendre.
            self.ose = True
            try:
                autres = sorted((x for x in tous() if x["gain"] > 0 and not any(x is y for y in liste())),
                                key=lambda x: -(x["gain"] - x["perte"]))
                # Une pose qui ferait perdre à la suite du plan plus qu'elle ne rapporte (une tour du fond
                # condamnée, c'est aussi la porte perdue) : seulement après 12 s, la moins chère d'abord.
                toutes = [x for x in liste() + autres[:6] if x["a"].type == "poser"]

                def dure():
                    return [x for _, _, x in sorted(((-(x["gain"] - pl(x)), i, x) for i, x in enumerate(toutes)),
                                                    key=lambda e: e[:2])]

                poses = dure() if tres_patient else [x for x in toutes if x["gain"] >= pl(x)]
                # Bloqué depuis 7 s : avant de poser « quand même », voir si poser une pile par terre laisserait
                # plus de points à marquer (une pose qui enferme le robot dans la cour avec ses autres piles
                # vaut moins). Seulement quand l'adversaire est garé : s'il roule, le passage peut se rouvrir.
                # La pose comparée est la première possible, y compris celle qui coûte au plan et que le robot
                # ne ferait qu'après 12 s : vu au banc, une pile de mur lâchée à 7 s alors qu'elle se posait à 12 s.
                if bloque and immobile and self.adv_fixe and not self.deleste and self.lache_vu != sig:
                    v_p = -1
                    self.blanc = True
                    try:
                        vues = poses if tres_patient else poses + [x for x in dure() if not any(x is y for y in poses)]
                        x = next((x for x in vues if self._essayer(t, dep, m, x["a"])), None)
                        if x is not None:
                            v_p = x["gain"] + x.get("apres", 0)
                    finally:
                        self.blanc = False
                    if self._lacher_pour_avancer(t, dep, m, sig, v_p):
                        return
                for x in poses:
                    if self._essayer(t, dep, m, x["a"]):
                        self.note("rien d'autre à faire : je pose quand même ce que je peux", t)
                        self.t_rien, self.devie, self.deja_devie = None, True, True
                        return
            finally:
                self.ose = False
        # Plus rien à porter ni à prendre (ou, sans limite de temps, plus rien de possible) : rentrer et finir.
        if a is None and not m.portees() and (not self.duree_match or not tous()):
            if chez_soi:
                with self.verrou:
                    if self.etat == "en_cours":
                        self._finir(t, pose, "de retour dans la salle du trône")
                return
            if self._essayer(t, dep, m, _retour()):
                return
        # Rien n'est possible pour l'instant : aller se placer au plus près de la prochaine action (l'adversaire
        # finira par bouger). Sur place seulement s'il n'y a nulle part où avancer ; à la maison après 8 s.
        if self.t_rien is None:
            self.t_rien = t
        if self.a is not None and self.a.rapproche and self.cible is not None and c.etat(self.cible[0]) == "en_route":
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "calcul":
                    c.retablir()                         # il continue le chemin qu'il suivait
                    self.phase = "trajet"
            return
        # Une fois rentré attendre, le robot ne repart se rapprocher que si l'adversaire a bougé depuis
        # (sinon il ferait la navette entre la maison et l'adversaire jusqu'à la fin).
        r = self.adv_ref
        rentre = adv is not None and r is not None and self.maison == r[3]
        # Dans les dernières secondes, il ne reste plus le temps d'attendre dehors que l'adversaire bouge :
        # à la maison tout de suite.
        presse = self.reste(t) < FIN_PROCHE_S
        if adv is not None and not rentre and not presse and self._se_rapprocher(
                t, dep, m, [x for x in [a] + [y["a"] for y in liste()] if x is not None]):
            return
        if not chez_soi and (presse or t - self.t_rien > 8.0) and t - self.t_retour > 1.0:
            self.t_retour = t
            if self._essayer(t, dep, m, _retour("Rien de possible : j'attends dans la salle du trône")):
                self.maison = None if self.adv_ref is None else self.adv_ref[3]
                return
        with self.verrou:
            if self.etat != "en_cours" or self.phase != "calcul":
                return
            if not immobile:                             # finir le recul, ou s'arrêter au point prévu
                # L'adversaire barre ce bout de chemin : le robot s'arrête où il est, et ne recalcule rien
                # tant que rien ne change.
                if adv is not None and self._barre(m, dep["prefixe"]):
                    if dep["recul"] and self.recul is None:
                        self.recul = {"Q": D, "u": dep["u"], "excl": list(dep["excl"]), "libre": bool(dep["libre"])}
                    self.cond.arreter_match()
                    self.cible = None
                    if c.vitesse() >= 30.0:
                        self.phase = "freinage"
                        return
                    # Pile entière prise : rien n'oblige à finir ce recul. On y repense tout de suite, d'ici,
                    # dans une autre direction.
                    if dep["libre"] and dep["direct"] is None:
                        return
                    # Il est collé au robot (venu contre lui pendant un geste) : s'écarter, sans rien
                    # toucher, plutôt que d'attendre qu'il parte. Vu au banc : un adversaire resté là
                    # 89 s, et 0 point.
                    if self._degager(t, pose, m, m.marges["arret_adversaire"] + 3.0):
                        return
                    if not self.attente_notee:
                        self.attente_notee = True
                        self.note("l'adversaire barre mon recul : j'attends qu'il bouge", t)
                    self.statut = "L'adversaire barre mon recul : j'attends qu'il bouge"
                    self.echec = (sig, self._revoir(t))
                    self.phase, self.t_action = "attente", t + REESSAI_S
                    return
                self.t_repli = t
                self._lancer(Action("attendre", titre="Recul" if dep["recul"] else "Rien de possible d'ici : je m'arrête"))
                self.plan, self.marge_adv_plan = {"type": "attendre"}, None
                self._partir(t, dep, [D], None, (), m)
                return
            if not self.attente_notee:
                self.attente_notee = True
                self.note("aucune action possible : j'attends que l'adversaire bouge", t)
            self.statut = "Aucune action possible : j'attends que l'adversaire bouge"
            self.echec = (sig, self._revoir(t))
            self.phase, self.t_action = "attente", t + REESSAI_S

    def _revoir(self, t):
        """Rien n'est possible : quand y repenser si rien ne change ? Dans 5 s,
        ou dès que la patience permet autre chose. Aussi à l'heure de rentrer,
        un peu avant (le robot chargé cherche alors quoi poser par terre pour
        pouvoir passer), et à l'instant où il devra lâcher s'il a trouvé quoi."""
        t0 = t - self._attendu(t)
        fin = t + self.reste(t) - self.t_ret
        instants = [x + 0.1 for x in (t0 + PATIENCE_S, t0 + PATIENCE_PERTE_S, fin - FENETRE_DELESTER_S, fin)]
        instants = [x for x in instants if x > t + 0.4]
        if self.deleste_a is not None and self.deleste_a > t:
            instants.append(max(self.deleste_a, t + 0.4) + 0.1)
        if self.t_rien is not None and self.t_rien + T_BLOQUE_S + 0.1 > t + 0.4:
            instants.append(self.t_rien + T_BLOQUE_S + 0.1)
        return min([t + 5.0] + instants)

    def _attendu(self, t):
        """Depuis combien de temps rien ne bouge : depuis que le robot n'a plus
        rien à faire, ou depuis que l'adversaire est immobile si c'est plus
        ancien. Un adversaire arrêté depuis longtemps (en panne, garé) ne
        repartira sans doute pas : inutile de l'attendre encore. Sans
        adversaire : 0 tant que le robot a quelque chose à faire."""
        r = self.adv_ref if self.monde.adversaire is not None else None
        if self.t_rien is None:
            return t - r[3] if r is not None else 0.0
        return t - (min(self.t_rien, r[3]) if r is not None else self.t_rien)

    def _barre(self, m, l):
        """L'adversaire (là où il est, ou là où il sera dans 0,5 s) touche-t-il ce bout de chemin ?
        S'il est déjà plus près que la marge (immobile, venu se coller au robot), seul un mouvement
        qui en rapproche est barré : s'en éloigner, ou longer son côté à 1 cm au moins, libère le
        robot. La garde suit la même règle. Sans cela le robot attendait qu'il parte : jusqu'à 40 s
        perdues dans un match du banc."""
        mg = m.marges["arret_adversaire"] + 3.0
        bruts = [r for r in (m.adversaire, m.adversaire_prevu) if r is not None]
        advs = [r.gonfle(mg) for r in bruts]
        parts = m.empreinte_robot()

        def ecart(x):
            return min(distance_rects(r.place(x), a) for a in bruts for r in parts)

        d0 = ecart(l[0]) if bruts else INF
        colle = d0 < mg and m.adversaire_prevu is None
        for i, (p, q) in enumerate(zip(l, l[1:])):
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            n = max(1, math.ceil(L / 25.0), math.ceil(abs(ecart_cap(q[2], p[2])) / 3.0))
            for k in range(n + 1):
                x = interpoler(p, q, k / n)
                if not any(chevauchent(r.place(x), z) for z in advs for r in parts):
                    continue
                if not colle:
                    return True
                if i + k > 0 and ecart(x) < (d0 - 0.5 if d0 >= 10.0 else d0 + 0.5):
                    return True
        return False

    def _degager(self, t, pose, m, seuil=None):
        """L'adversaire est à moins de la marge d'arrêt : s'en écarter sans rien
        toucher, de 16 cm si possible, sinon de 11, 7 ou 4 cm (coincé entre lui
        et des pierres, un petit pas de côté suffit souvent), dans la direction
        qui s'en éloigne le mieux. Sans cela, aucun chemin ne peut partir d'ici."""
        adv = m.adversaire

        def ecart(q):
            return min(distance_rects(r, adv) for r in m.empreinte(q))

        d = ecart(pose)
        if d >= (m.marges["arret_adversaire"] if seuil is None else seuil):
            return False
        base = math.degrees(math.atan2(pose[1] - adv.cy, pose[0] - adv.cx))
        self._lire(m)
        for L in ECARTS_MM:
            for da in (0, 30, -30, 60, -60, 90, -90, 15, -15, 45, -45, 75, -75):
                if L == ECARTS_MM[0] and abs(da) % 30:
                    continue                             # à 16 cm, les 7 directions d'origine
                ang = math.radians(base + da)
                q = (pose[0] + L * math.cos(ang), pose[1] + L * math.sin(ang), pose[2])
                if not (BORD_CENTRE_MM <= q[0] <= T.TABLE_X - BORD_CENTRE_MM
                        and BORD_CENTRE_MM <= q[1] <= T.TABLE_Y - BORD_CENTRE_MM) or ecart(q) < d + 30.0:
                    continue
                if not self.planif.troncon(pose, q, MARGE_ETROITE, (), None,
                                           (0.0, None, 30.0, self.planif.bord_depart(pose))):
                    continue
                with self.verrou:
                    if self.etat != "en_cours" or self.phase != "calcul":
                        return True
                    self._lancer(Action("degager", titre="Je m'écarte de l'adversaire"))
                    self.plan, self.marge_adv_plan = {"P": q, "Q": q, "ids": [], "ex": (), "type": "degager"}, None
                    self.note("l'adversaire est collé à moi : je m'écarte", t)
                    self._partir(t, _depart(pose, [pose], self.libre_a), [pose, q], None, (), m)
                return True
        return False

    # ------------------------------------ poser par terre pour pouvoir rentrer

    def _delester(self, t, dep, m, sig):
        """Chargé, le robot ne peut pas rentrer dans la salle du trône
        (l'adversaire tient la porte, ou ses piles ne passent plus entre les
        murs) : que poser par terre, là où il est, pour que le reste passe ? Le
        moins possible : d'abord ce qui fait lâcher le moins de pierres (un
        côté, la came ou la face linteau), puis deux choses, trois, tout.
        Chaque chose est lâchée robot arrêté, puis le robot s'en écarte comme
        après une pose. Il ne le fait qu'au dernier moment : quand il reste
        juste le temps de lâcher puis de rentrer (durée comptée comme
        _temps_retour, plus MARGE_DELESTER_S). D'ici là, l'adversaire peut
        encore bouger. Faux s'il peut déjà rentrer tel quel, si même vide il ne
        passerait pas, ou s'il est trop tôt (deleste_a : l'instant où il faudra
        lâcher). Rien de possible : on ne recalcule pas tant que rien n'a
        changé (sig)."""
        D = dep["pose"]

        def fin(r):
            self._lire(m)
            return r

        self.deleste_a = None
        if self.deleste_vu == sig:
            return False
        if self._rentrerait(m, D) is not None:
            return fin(False)
        vide = m.copie()
        for p in vide.pierres:
            if p.etat == "portee":
                p.etat = "ailleurs"
        vide.change()
        if self._rentrerait(vide, D) is None:
            self.deleste_vu = sig
            return fin(False)
        G = [g for g in ([e for e in g0 if not m.emplacement_vide(e)] for g0 in GROUPES) if g]
        suites = []

        def ajouter(s, reste):
            if s:
                suites.append(s)
            for g in reste:
                ajouter(s + [g], [x for x in reste if x is not g])

        ajouter([], G)

        def combien(s):
            return sum(len(m.portees(e)) for g in s for e in g)

        ordre = [x[3] for x in sorted(((combien(s), len(s), i, s) for i, s in enumerate(suites)), key=lambda x: x[:3])]
        v = max(50.0, 0.5 * self._vmax())
        for s in ordre:
            w, pos, premier = m, D, None
            for g in s:
                r = self._ou_lacher(w, pos, g, False)
                if r is None:
                    premier = None
                    break
                if premier is None:
                    premier = r
                w, pos = r["w"], r["Q"]
            chemin = self._rentrerait(w, pos) if premier is not None else None
            if chemin is None:
                continue
            duree = 3.0 + T_LACHER_S * len(s) + sum(
                math.hypot(b[0] - a[0], b[1] - a[1]) / v + abs(math.radians(ecart_cap(b[2], a[2]))) + 0.5
                for a, b in zip(chemin, chemin[1:]))
            if not self.deleste and self.reste(t) > duree + MARGE_DELESTER_S:
                self.deleste_a = t + self.reste(t) - duree - MARGE_DELESTER_S     # pas encore : on y revient à cet instant
                return fin(False)
            quoi, n = " et ".join(NOM_EMPLACEMENT[e] for e in s[0]), len(premier["ids"])
            self._lire(m)
            with self.verrou:
                if self.etat != "en_cours" or self.phase != "calcul":
                    return True
                self._lancer(Action("delester", titre=f"Par terre : {quoi}"))
                self.plan = {"type": "delester", "empls": list(s[0]), "u": premier["u"], "d": premier["d"]}
                self.marge_adv_plan, self.t_retour = None, -9.0
                self.note(f"chargé, je ne peux pas rentrer : je pose par terre {quoi} ({n} pierre{'s' if n > 1 else ''})", t)
                self._partir(t, dep, [D], None if premier["P"] is D else premier["P"], (), m)
            return True
        self.deleste_vu = sig
        return fin(False)

    def _lacher_pour_avancer(self, t, dep, m, sig, mieux_que=-1):
        """Bloqué depuis 7 s : le plus petit lot de pierres à poser par terre
        pour qu'une pose redevienne possible (tout de suite, ou après une prise
        ou un quart de tour). Le robot ne lâche rien si cela ne débloque rien,
        ni si la pose encore possible (`mieux_que` : ses points et ce qui
        resterait à marquer après) vaut autant. Un emplacement à la fois :
        après le premier, la question est reposée."""
        D = dep["pose"]
        if self.lache_vu == sig:
            return False
        G = [g for g in LACHERS if not m.emplacement_vide(g[0])]
        lots, ose = [], not self._rentre_vide(m, D)

        def ajouter(s, reste):
            if s:
                lots.append(s)
            for i, g in enumerate(reste):
                ajouter(s + [g], reste[i + 1:])

        ajouter([], G)

        def combien(s):
            return sum(len(m.portees(e)) for g in s for e in g)

        ordre = [x[3] for x in sorted(((combien(s), len(s), i, s) for i, s in enumerate(lots)), key=lambda x: x[:3])]
        for s in ordre:
            w, pos, premier = m, D, None
            for g in s:
                r = self._ou_lacher(w, pos, g)
                if r is None:
                    premier = None
                    break
                if premier is None:
                    premier = r
                w, pos = r["w"], r["Q"]
            # Ce lâcher doit laisser plus à marquer que la pose encore possible, et permettre vraiment une pose ensuite.
            if premier is None or (mieux_que >= 0 and self._potentiel(w) <= mieux_que) \
                    or not self._avancerait(t + T_LACHER_S * len(s), w, pos, SUITE_BLOQUE, m, ose):
                continue
            quoi, n = " et ".join(NOM_EMPLACEMENT[e] for e in s[0]), len(premier["ids"])
            self._lire(m)
            with self.verrou:
                if self.etat != "en_cours" or self.phase != "calcul":
                    return True
                self._lancer(Action("delester", titre=f"Bloqué : je pose par terre {quoi}"))
                self.plan = {"type": "delester", "empls": list(s[0]), "u": premier["u"], "d": premier["d"], "avance": True}
                self.marge_adv_plan = None
                self.note(f"bloqué depuis {T_BLOQUE_S:.0f} s : je pose par terre {quoi} ({n} pierre{'s' if n > 1 else ''}) "
                          f"pour pouvoir avancer", t)
                self._partir(t, dep, [D], None if premier["P"] is D else premier["P"], (), m)
            return True
        self._lire(m)
        self.lache_vu = sig
        return False

    def _rentre_vide(self, m, pos):
        """Vide, le robot pourrait-il rentrer d'ici ? Comme _pourra_rentrer :
        la question ne se pose que quand l'adversaire est garé à moins de
        900 mm de notre porte. Si oui, il ne lâche rien pour une pose qui
        l'enfermerait dehors (vu au banc : 8 points de mur gagnés, les 10 du
        retour perdus). Si non, il n'a plus rien à perdre de ce côté."""
        adv, porte = m.adversaire, T.murs(m.couleur)["P"]
        if (adv is None or not self.adv_fixe or math.hypot(adv.cx - porte.cx, adv.cy - porte.cy) > 900.0
                or self._chez_soi(pos)):
            return True
        m2 = m.copie()
        for q in m2.portees():
            q.etat = "ailleurs"
        m2.change()
        buts = [x["Q"] for x in self._poses(m2, _retour())]
        return bool(buts) and self._planifier(m2, pos, buts, m.marges["arret_adversaire"] + 2.0) is not None

    def _ou_lacher(self, m, pos, g, avance=True):
        """Où lâcher ce groupe : sur place, sinon après une glissade en ligne
        droite de 10 à 30 cm, sans tourner. Dict w, P, u, d, Q, ids : le monde
        après le lâcher, l'endroit du lâcher, l'écart ensuite. None si nulle
        part."""
        arret = m.marges["arret_adversaire"] if m.adversaire is not None else None
        for dx, dy in GLISSADES:
            P = pos
            if dx or dy:
                x, y = vers_table(pos, dx, dy)
                P = (x, y, pos[2])
                self._lire(m)
                if m.collisions(P, MARGE_ETROITE, (), None) or not self.planif.troncon(pos, P, MARGE_ETROITE, (), arret):
                    continue
            w = m.copie()
            r = self._lacher(w, P, g, avance)
            if r is not None:
                return dict(r, w=w, P=P)
        return None

    def _avancerait(self, t, w, pos, n, m0, ose):
        """Dans ce monde imaginé, de là, le robot pourrait-il poser quelque
        chose (l'adversaire restant où il est) ? Tout de suite, ou après au
        plus `n` actions sans point (une prise, un quart de tour de la came).
        C'est la vraie décision qui est rejouée à blanc : mêmes places, mêmes
        marges, mêmes vérifications. (`m0` : le monde à relire ensuite ;
        `ose` : une pose après laquelle il ne pourrait plus rentrer compte
        aussi.)"""
        garde = (self.a_plan, self.ose, self.blanc)
        self.a_plan, self.ose, self.blanc = None, ose, True
        try:
            if not self._poses(w, _retour()):            # des pierres lâchées qui boucheraient la salle du trône
                return False
            dep = {"pose": pos, "prefixe": [pos], "excl": []}
            tous = [x for x in self._choix(t, pos, w) if x["gain"] > 0]
            for x in tous:
                if x["a"].type == "poser" and self._essayer(t, dep, w, x["a"]):
                    return True
            if n <= 0:
                return False
            k = 0
            for x in tous:
                if x["a"].type == "poser":
                    continue
                k += 1
                if k > 3:
                    break
                o = self._essayer(t, dep, w, x["a"])
                if not o:
                    continue
                w2, ici, tourne = w.copie(), o.get("R") or o["Q"], x["a"].type == "basculer"
                if tourne:
                    w2.basculer(x["a"].emplacement)
                else:
                    w2.prendre(x["a"].emplacement, o["ids"], o["P"])
                d = math.hypot(ici[0] - pos[0], ici[1] - pos[1]) / (0.55 * self._vmax()) + (T_BASCULE_S if tourne else T_GESTE)
                if self._avancerait(t + d, w2, ici, n - 1, w, ose):
                    return True
            return False
        finally:
            self.a_plan, self.ose, self.blanc = garde
            self._lire(m0)

    def _lacher(self, w, pos, g, avance=False):
        """Dans ce monde, le robot en `pos` lâche ces emplacements puis s'en
        écarte (de côté pour une pile de mur, en arrière pour la came) : dict
        u, d, Q, ids. None si une pierre lâchée ferait baisser le score (tombée
        dans une zone déjà construite, elle peut défaire une porte), ou s'il ne
        peut pas s'écarter. `avance` (lâcher pour avancer, pas pour rentrer) :
        les pierres ne doivent prendre aucune zone encore libre (la porte, une
        tour), ni tomber dans la salle du trône (le robot ne pourrait plus y
        rentrer en entier)."""
        s0, ids = w.score(None), []
        for e in g:
            ids.extend(w.poser(e, pos))
        s1 = w.score(None)
        if s1["construction"] < s0["construction"]:
            return None
        if avance:
            if any(z not in s0["occupees"] for z in s1["occupees"]):
                return None
            x0, y0, x1, y1 = T.salle_du_trone(w.couleur)
            sa = Rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0)
            if any(p.id in ids and chevauchent(p.rect(), sa, 0.0) for p in w.pierres):
                return None
        ux, uy = w.emplacements[g[0]]["degagement"]
        d0 = w.marges["approche_face"] if ux != 0 else w.marges["approche"]
        arret = w.marges["arret_adversaire"] if w.adversaire is not None else None
        self._lire(w)
        for f in ((1.0, 0.75, 0.5, 0.25) if ux != 0 or avance else (1.0, 0.75, 0.5)):
            x, y = vers_table(pos, ux * d0 * f, uy * d0 * f)
            Q = (x, y, pos[2])
            if not w.collisions(Q, MARGE_ETROITE, (), None) and self.planif.troncon(pos, Q, 0.0, ids, arret):
                return {"u": (ux, uy), "d": d0 * f, "Q": Q, "ids": ids}
        return None

    def _rentrerait(self, w, pos):
        """De là, chargé comme il l'est dans ce monde, le robot peut-il rejoindre
        la salle du trône ? Le chemin, ou None."""
        buts = [o["Q"] for o in self._poses(w, _retour())]
        if not buts:
            return None
        marge_adv = w.marges["arret_adversaire"] + 2.0 if w.adversaire is not None else None
        chemin = self._planifier(w, pos, buts, marge_adv)
        if chemin is None:
            chemin = self._planifier(w, pos, buts, marge_adv, marge=MARGE_ETROITE)
        return chemin

    def _choix(self, t, pose, m):
        """Actions possibles, la plus rentable d'abord : points gagnés par
        seconde, moins les points qu'elle ferait perdre (une pile posée peut
        fermer l'accès à une autre zone). Liste de {a, gain, perte, taux}.
        Essai (plan seul) : aucune, le robot ne fait que le plan."""
        if self.plan_seul:
            return []
        reste, v, out = self.reste(t), 0.55 * self._vmax(), []
        murs_l, tours_l = self._zones_libres(m)
        avant = self._potentiel(m)
        candidats = []                 # poses possibles : (ligne de `out`, monde après la pose, durée, pierres posées)

        def trajet(poses):
            return min(math.hypot(o["P"][0] - pose[0], o["P"][1] - pose[1]) / v
                       + abs(math.radians(ecart_cap(o["P"][2], pose[2]))) for o in poses)

        def plafond(x):
            return 8 * max(0, math.floor(x / T_POSE))

        def poser(a, points):
            poses = self._poses(m, a)
            if not poses:
                return
            duree = trajet(poses) + T_GESTE
            if duree > reste + 2:
                return
            m2 = m.copie()
            ids = m2.poser(a.emplacement, poses[0]["P"], poses[0]["ids"])
            m2.poses_portees(pose)
            out.append({"a": a, "gain": points, "perte": 0, "taux": 0.0, "T": duree})   # perte et taux : calculés plus bas
            candidats.append((out[-1], m2, duree, set(ids)))

        for e in ("avant",) + COTES:
            portees = m.portees(e)
            if not portees:
                continue
            if not portees[0].debout:
                for z in murs_l:
                    poser(Action("poser", e, z, titre=f"Mur {z} ({NOM_EMPLACEMENT[e]})"), len(portees) + 5)
            else:
                for c in COTES_CAME:
                    if pierre_came(portees, c) is not None:
                        for z in tours_l:
                            poser(Action("poser", e, z, pierre=c, titre=f"Tour {z}"), 6)
        # La porte : les 2 pierres des bouts de la came sur la zone de la porte, puis la pierre de la face
        # linteau dessus (+20).
        porte, linteau_a_bord = porte_a_faire(m, "P"), not m.emplacement_vide("arriere")
        if porte == "piliers":
            poser(Action("poser", "avant", "P", pierre="piliers", titre="Piliers de la porte (les 2 pierres des bouts)"),
                  23 if linteau_a_bord else 2)
        if porte == "linteau" and linteau_a_bord:
            poser(Action("poser", "arriere", "P", pierre="linteau", titre="Linteau : la porte est finie"), 21)
        came = m.portees("avant")
        couchee = bool(came) and not came[0].debout
        piles = sum(1 for e in COTES if not m.emplacement_vide(e))
        t_poses = T_POSE * (piles + (3 if couchee else sum(1 for p in came if p.debout)))
        if couchee and m.peut_basculer() and tours_l:
            a = Action("basculer", "avant", titre="Quart de tour de la came")
            poses = self._poses(m, a)
            duree = (0.0 if bascule_possible(m, pose) else (trajet(poses) if poses else 1e9)) + 1
            if duree + T_POSE < reste:
                out.append({"a": a, "gain": 6, "perte": 0, "taux": 6 / (duree + T_GESTE)})
        zones_mur, zones_tour = T.murs(m.couleur), T.tours(m.couleur)

        def prendre(e, gain, t_apres, lieux, t_autres=None):
            for c, (x, y, _) in T.CARRIERES.items():
                a = Action("prendre", e, c, titre=f"Prendre {c.replace('_', ' ')} ({NOM_EMPLACEMENT[e]})")
                poses = self._poses(m, a)
                if not poses:
                    continue
                duree = trajet(poses) + T_GESTE + min(math.hypot(lx - x, ly - y) for lx, ly in lieux) / v + t_apres
                if duree + (t_poses if t_autres is None else t_autres) < reste:
                    out.append({"a": a, "gain": gain, "perte": 0, "taux": gain / duree})

        murs_sans_porte = [z for z in murs_l if z != "P"]
        if len(murs_sans_porte) > piles:
            for e in COTES:
                if m.emplacement_vide(e):
                    prendre(e, 8, T_GESTE, [(zones_mur[z].cx, zones_mur[z].cy) for z in murs_sans_porte])
        # Carrières que le plan prévu compte encore prendre : on n'y touche pas pour autre chose.
        # (La prise que le plan prévoit lui-même, au même emplacement, reste proposée : quand le robot est bloqué
        # avant la fin du 1er voyage, il peut commencer le 2e par là.)
        reservees = {a.cible for a in self.nominal if a.type == "prendre"}

        def reservee(x):
            return x.cible in reservees and not any(
                b.type == "prendre" and b.emplacement == x.emplacement and b.cible == x.cible for b in self.nominal)

        def sauf(faire):
            n0 = len(out)
            faire()
            out[n0:] = [x for x in out[n0:] if not reservee(x["a"])]

        centre_porte = (zones_mur["P"].cx, zones_mur["P"].cy)
        # Came vide : une pile pour les tours libres, et pour les piliers si la porte reste à faire.
        n, p_porte = min(1 if porte == "piliers" else 3, len(tours_l)), 23 if porte == "piliers" else 0
        if not came and (n or p_porte):
            sauf(lambda: prendre("avant", 6 * n + p_porte, 1 + (n + (2 if p_porte else 0)) * T_POSE,
                                 [zones_tour[z] for z in tours_l] + [centre_porte]))
        # Face linteau vide : la pierre du haut d'une carrière, si la porte reste à faire.
        # Temps compté : aller la prendre, revenir à la porte, piliers puis linteau (T_PORTE), rentrer (D_RETOUR) ;
        # avant les piliers, les piles de côté doivent être parties (une pose chacune ; la pierre du milieu de la
        # came peut rester à bord) ; came vide, il faut encore la charger. Si la came n'a plus ses 2 pierres des
        # bouts, la porte demandera un autre chargement : ancien compte, large.
        linteau_possible = False
        if not linteau_a_bord and porte:
            bouts = not came or (len(came) == 3 if couchee else (
                pierre_came(came, "gauche") is not None and pierre_came(came, "droite") is not None))
            t_av = T_POSE * piles + (1 if couchee else 0) + (0 if came else T_GESTE + 2) + D_RETOUR
            n0 = len(out)
            if bouts:
                prendre("arriere", 10, T_PORTE_LOIN, [centre_porte], t_av)
            else:
                prendre("arriere", 10, 2 * T_POSE, [centre_porte])
            linteau_possible = len(out) > n0
            out[n0:] = [x for x in out[n0:] if not reservee(x["a"])]
        # Ce que chaque pose ferait perdre. Après cette pose : si plus rien de ce qui reste à bord ne peut être
        # posé, c'est une impasse.
        table = _ApresPose(self, m, [(m2, x["a"].emplacement, ids) for x, m2, _, ids in candidats]) if candidats else None
        for k, (x, m2, duree, _) in enumerate(candidats):
            apres = 0 if self._impasse(m2) else self._potentiel(m2, table, k)
            x["apres"] = min(apres, plafond(reste - duree))
            x["perte"] = max(0, min(avant, plafond(reste)) - x["gain"] - x["apres"])
            x["taux"] = (x["gain"] - x["perte"]) / duree
        # Avec la pierre du linteau à bord, les 2 pierres des bouts de la came sont les piliers : en poser une
        # sur une tour (6 points), c'est perdre la porte (23). Vu chez Jean : le linteau pris, puis 2 tours, et
        # plus de porte.
        if (porte == "piliers" and linteau_a_bord and pierre_came(came, "gauche") is not None
                and pierre_came(came, "droite") is not None):
            for x in out:
                if (x["a"].type == "poser" and x["a"].emplacement == "avant" and x["a"].cible != "P"
                        and x["a"].pierre in ("gauche", "droite") and x["perte"] < 21):
                    x["taux"] -= (21 - x["perte"]) / x["T"]
                    x["perte"] = 21
        # Les piliers sans la pierre du linteau ferment le château pour 2 points : tant qu'il reste le temps
        # d'aller la chercher (dans n'importe quelle carrière, celle du plan comprise), ils coûtent les 21 points
        # du linteau.
        if linteau_possible:
            for x in out:
                if x["a"].pierre == "piliers" and x["perte"] < 21:
                    x["taux"] -= (21 - x["perte"]) / x["T"]
                    x["perte"] = 21
        return sorted(out, key=lambda x: -x["taux"])

    def _empeche(self, m, parts, o):
        """L'adversaire, garé (immobile depuis 2 s), empêche-t-il ce geste ?
        `parts` : la hitbox du robot (repère du robot)."""
        if not self.adv_fixe or m.adversaire is None:
            return False
        adv = m.adversaire.gonfle(m.marges["arret_adversaire"])
        P, Q = o["P"], o["Q"]
        n = max(1, math.ceil(math.hypot(P[0] - Q[0], P[1] - Q[1]) / 20.0))
        for i in range(n + 1):
            q = interpoler(Q, P, i / n)
            if any(chevauchent(r.place(q), adv) for r in parts):
                return True
        return False

    def _impasse(self, m):
        """Vrai si le robot porte encore quelque chose et ne peut rien en poser
        tout de suite, tel qu'il est chargé (la came couchée compte si elle
        peut tourner). 8 mm de jeu exigés : une pierre posée à 5 mm près ne
        doit pas suffire à tout bloquer."""
        murs_l, tours_l = self._zones_libres(m)
        parts, came = m.empreinte_robot(), m.portees("avant")

        def tout(a):
            for o in self._poses(m, a):
                if self._empeche(m, parts, o):
                    continue
                self._lire(m)
                if self.planif.pose_libre(o["P"], MARGE_POSE):
                    return True
            return False

        charge = False
        for e in COTES:
            if not m.emplacement_vide(e):
                charge = True
                if any(tout(Action("poser", e, z)) for z in murs_l):
                    return False
        if came:
            charge = True
            if not came[0].debout:
                if m.peut_basculer() or any(tout(Action("poser", "avant", z)) for z in murs_l):
                    return False
            else:
                for c in COTES_CAME:
                    if pierre_came(came, c) is not None and any(tout(Action("poser", "avant", z, pierre=c)) for z in tours_l):
                        return False
        return charge

    def _potentiel(self, m, table=None, k=None, came=True, adv=True):
        """Points que le robot peut encore marquer avec ce qu'il porte, une seule
        chose par zone : chaque pile de côté dans une zone de mur (pas la
        porte, réservée à la fin), chaque pierre de la came sur une tour, à
        condition que les piles avant puissent partir (sinon la came ne peut
        pas tourner). Chaque chose est regardée seule : c'est un maximum.
        table, k : `m` est le monde après la pose candidate numéro k de cette
        table (_ApresPose), qui donne la réponse sans tout recalculer.
        came, adv : faux pour ne compter ni la came, ni l'adversaire garé."""
        cle = ("potentiel", m.signature(), None if not self.adv_fixe or m.adversaire is None else m.adversaire.cle(),
               came, adv)
        if cle in self.memo:
            return self.memo[cle]
        murs_l, tours_l = self._zones_libres(m)
        piles, devant, pierres = [], [], []
        seuls = {}

        def seul(e):
            if table is not None and table.emplacements[k] != e:
                return table.seul(e)[0]            # même chargement que dans le monde d'avant la pose
            if e not in seuls:
                seuls[e] = self._seul(m, e)
            return seuls[e]

        def ok(e, a):
            if table is not None and table.emplacements[k] != e:
                r = table.possible(e, a, k)
                if r is not None:
                    return r
            if e not in seuls:
                seuls[e] = self._seul(m, e)
            parts = seuls[e].empreinte_robot()
            return any(not adv or not self._empeche(seuls[e], parts, o) for o in self._poses(seuls[e], a))

        for e in COTES:
            if m.emplacement_vide(e):
                continue
            zones = [z for z in murs_l if z != "P" and ok(e, Action("poser", e, z))]
            piles.append(zones)
            if e.endswith("avant"):
                devant.append(zones)
        if came and m.portees("avant") and couplage(devant) == len(devant):
            debout = seul("avant").portees("avant")
            for c in COTES_CAME:
                if pierre_came(debout, c) is not None:
                    pierres.append([z for z in tours_l if ok("avant", Action("poser", "avant", z, pierre=c))])
        self.memo[cle] = 8 * couplage(piles) + 6 * couplage(pierres)
        return self.memo[cle]

    def _orphelines(self, m, plan):
        """Piles de côté à bord que le plan ne prévoit plus de poser nulle part (leur zone est prise)."""
        libres = self._zones_libres(m)[0]
        return [e for e in COTES if not m.emplacement_vide(e)
                and not any(b.type == "poser" and b.emplacement == e and b.cible in libres for b in plan)]

    def _lieu_bascule(self, w, pos):
        """Où tourner la came, vu de là : sur place si le robot est dans la cour ;
        sinon à l'un des endroits prévus, ceux de l'intérieur seulement s'il y
        est déjà (chargé, il ne passe pas la porte du château)."""
        if bascule_possible(w, pos):
            return pos
        dedans = interieur(w.couleur, pos)
        return next((o["P"] for o in self._poses(w, Action("basculer", "avant"))
                     if dedans or not interieur(w.couleur, o["P"])), None)

    @staticmethod
    def _proche(poses, pos):
        """Parmi ces poses, celle dont le point d'approche est le plus près de là
        (celle que le planificateur choisit le plus souvent) ; la première en
        cas d'égalité."""
        o, d = None, INF
        for x in poses:
            dx = math.hypot(x["Q"][0] - pos[0], x["Q"][1] - pos[1])
            if dx < d - 1e-6:
                o, d = x, dx
        return o

    @staticmethod
    def _deposer(w, a, o):
        """Pose dans ce monde (la pierre du linteau sort d'abord de sa glissière)."""
        if a.pierre == "linteau":
            for p in w.portees(a.emplacement):
                p.rel = (p.rel[0] - SORTIE_LINTEAU_MM, p.rel[1], p.rel[2])
            w.change()
        w.poser(a.emplacement, o["P"], o["ids"])

    def _suite(self, m, plan, pose):
        """Le robot déroule dans sa tête la suite du plan, sans adversaire, comme
        le fait _decider : à chaque fois la première action du plan faisable ;
        une pile que le plan ne prévoit plus nulle part est posée avant de
        repartir chercher des pierres ; une pierre restée sur la came va, en
        dernier recours, sur une tour libre. Renvoie (temps écoulé, points
        gagnés) après chaque action.
        C'est ce qui montre qu'un changement d'ordre coûte plus tard : une tour
        du fond ne se pose plus quand ses deux murs voisins sont là, et la came
        qui garde une pierre ne se recharge pas (plus de porte)."""
        cle = (m.signature(), interieur(m.couleur, pose), tuple((a.type, a.emplacement, a.cible, a.pierre) for a in plan))
        f = self.memo_suite.get(cle)
        if f is not None:
            return f
        w, s0, f = m.copie(), m.score(None)["construction"], []
        e = {"L": plan, "pos": pose, "T": 0.0}

        def fait(a, d):
            e["T"] += d
            f.append((e["T"], w.score(None)["construction"] - s0))
            e["L"] = plan_apres(e["L"], a)

        def poser(a, o):
            self._deposer(w, a, o)
            e["pos"] = o.get("R") or o["Q"]
            fait(a, D_POSER)

        def pose1(a):
            return self._proche(self._poses(w, a), e["pos"])

        for _ in range(60):
            L, i, o, lieu = e["L"], -1, None, None
            for j, a in enumerate(L):
                if not self._faisable(w, a):
                    continue
                if a.type == "basculer":
                    lieu = self._lieu_bascule(w, e["pos"])
                    if lieu is not None:
                        i = j
                else:
                    o = pose1(a)
                    if o is not None:
                        i = j
                if i >= 0:
                    break
            if i < 0 or L[i].type == "prendre":          # une pile que le plan ne prévoit plus : d'abord
                libres, x = [z for z in self._zones_libres(w)[0] if z != "P"], None
                for cote in self._orphelines(w, L):
                    for z in libres:
                        b = Action("poser", cote, z)
                        y = pose1(b)
                        if y is not None:
                            x = (b, y)
                            break
                    if x is not None:
                        break
                if x is not None:
                    poser(*x)
                    continue
            if i < 0:                                    # dernier recours : une pierre restée debout sur la came
                debout, libres, x = w.portees("avant"), self._zones_libres(w)[1], None
                if debout and debout[0].debout:
                    for c in COTES_CAME:
                        if pierre_came(debout, c) is None:
                            continue
                        for z in libres:
                            b = Action("poser", "avant", z, pierre=c)
                            y = pose1(b)
                            if y is not None:
                                x = (b, y)
                                break
                        if x is not None:
                            break
                if x is None:
                    break
                poser(*x)
                continue
            a = L[i]
            if a.type == "basculer":
                d = D_BASCULE if lieu is e["pos"] else D_BASCULE_AILLEURS
                w.basculer(a.emplacement)
                e["pos"] = lieu
                fait(a, d)
            elif a.type == "prendre":
                w.prendre(a.emplacement, o["ids"], o["P"])
                e["pos"] = o["Q"]
                fait(a, D_PRENDRE)
            else:
                poser(a, o)
        # Les piles de côté encore à bord : une par mur libre où elle peut aller.
        n, pts = self._potentiel(w, came=False, adv=False) // 8, w.score(None)["construction"] - s0
        for j in range(1, n + 1):
            f.append((e["T"] + j * D_POSER, pts + 8 * j))
        if len(self.memo_suite) > 3000:
            self.memo_suite.clear()
        self.memo_suite[cle] = f
        return f

    def _perte_plan(self, x, pose, t, m):
        """Points que cette pose ferait perdre à la suite du plan : ce que la
        suite rapporterait d'ici, moins ce que rapportent cette pose puis la
        suite déroulée après elle. Seul compte ce qui tient dans le temps restant."""
        a = x["a"]
        o = self._proche(self._poses(m, a), pose)
        if o is None:
            return 0
        budget, m2 = self.reste(t) - D_RETOUR, m.copie()
        self._deposer(m2, a, o)

        def v(f, b):
            pts = 0
            for duree, p in f:
                if duree > b:
                    break
                pts = p
            return pts

        g = m2.score(None)["construction"] - m.score(None)["construction"]
        return max(0, v(self._suite(m, self.nominal, pose), budget) - g
                   - v(self._suite(m2, plan_apres(self.nominal, a), o.get("R") or o["Q"]), budget - D_POSER))

    @staticmethod
    def _seul(m, e):
        """Le même monde où le robot ne porterait que cet emplacement (came : pierres debout)."""
        s = m.copie()
        for p in s.pierres:
            if p.etat == "portee" and p.emplacement != e:
                p.etat = "ailleurs"
        s.change()
        if e == "avant" and not s.portees(e)[0].debout:
            s.basculer(e)
        return s

    def _poses(self, m, a):
        """Poses possibles pour cette action dans ce monde, sans compter
        l'adversaire : liste de {P, Q, ids, ex} (P : pose du geste, Q : début
        de la dernière ligne droite, ex : pierres qu'on a le droit de frôler).
        Ne dépend pas de l'endroit où est le robot : gardé en mémoire."""
        cle = (m.signature(), a.type, a.emplacement, a.cible, a.pierre,
               tuple(a.pose) if a.type == "aller" else None)
        poses = self.memo.get(cle)
        if poses is None:
            poses = []
            if len(self.memo) > 20000:
                self.memo.clear()
            for P, ids in poses_action(m, a):
                ex = self._ignorees(m, a, ids)
                Q = self._valable(m, a, P, ids, ex)
                if Q is None:
                    continue
                poses.append({"P": P, "Q": Q, "ids": list(ids), "ex": ex})
                if a.pierre == "piliers":             # la même pose, abordée de dehors (R : où reculer ensuite)
                    x, y = vers_table(P, ENTREE_PORTE, 0.0)
                    E = (x, y, P[2])
                    self._lire(m)
                    if self.planif.pose_libre(E, m.marges["planification"]) and \
                            self.planif.troncon(E, P, MARGE_PORTE, ex):
                        poses.append({"P": P, "Q": E, "R": Q, "ids": list(ids), "ex": ex})
            self.memo[cle] = poses
        return poses

    @staticmethod
    def _ignorees(m, a, ids):
        """Pierres que le robot a le droit de frôler dans la dernière ligne
        droite : la pile qu'il prend ; pour le linteau, les piliers (la pierre
        passe au-dessus)."""
        if a.type == "prendre":
            return tuple(ids)
        return tuple(p.id for p in piliers(m, a.cible)) if a.pierre == "linteau" else ()

    def _valable(self, m, a, P, ids, ex):
        """Cette pose est-elle possible (sans compter l'adversaire) ? Renvoie son point d'approche."""
        b = BORD_CENTRE_MM
        if not (b <= P[0] <= T.TABLE_X - b and b <= P[1] <= T.TABLE_Y - b):
            return None
        # La zone de la porte ferme le château : on n'y pose que de l'intérieur, pour pouvoir rentrer,
        # et seulement en dernier : une fois la porte fermée, le robot ne sort plus avec une pile.
        # (La pierre du linteau, à l'arrière, peut rester à bord pendant qu'on pose les piliers.)
        # Pour les piliers et le linteau, la pierre du milieu de la came peut rester à bord aussi : quand le
        # temps manque, la porte (23 points) passe avant la tour (6), et cette pierre ira sur sa tour ensuite
        # s'il en reste.
        if a.type == "poser" and a.cible == "P" and (
                (P[0] if m.couleur == "jaune" else T.TABLE_X - P[0]) > 850.0
                or any(p.id not in ids and not (p.emplacement == "arriere" and a.emplacement != "arriere")
                       and not (a.pierre and p.emplacement == "avant" and p.debout) for p in m.portees())):
            return None
        self._lire(m)
        if not self.planif.pose_libre(P, 0.0, ex):
            return None
        if a.type == "basculer" and not balayage_libre(m, P):
            return None
        return self._approche(m, a, P, ex)

    def _autre_approche(self, m, a, o):
        """La même place, abordée d'un autre point d'approche dont la dernière
        ligne droite ne frôle pas l'adversaire. None s'il n'y en a pas. (Pas
        pour les piliers abordés de dehors : leur entrée est fixe.)"""
        if a.type not in ("prendre", "poser") or o.get("R") is not None or o["Q"] == o["P"]:
            return None
        Q = self._approche(m, a, o["P"], o["ex"], m.marges["arret_adversaire"])
        return None if Q is None else dict(o, Q=Q)

    def _approche(self, m, a, P, ex, arret=None):
        """Début de la dernière ligne droite. De côté (piles de mur) : 100 mm
        suffisent. De face (came, linteau) : 200 mm, car les pierres voisines
        de la came glissent le long de celle qu'on pose (110 mm de profondeur).
        `arret` : la ligne droite doit aussi rester à cette distance de
        l'adversaire."""
        if a.type not in ("prendre", "poser"):
            return P
        ux, uy = m.emplacements[a.emplacement]["degagement"]
        face = ux != 0 and not (a.type == "prendre" and a.emplacement == "avant")
        d = m.marges["approche_face"] if face else m.marges["approche"]
        facteurs = (0.4, 0.5, 0.75, 1.0) if a.pierre == "linteau" else (1.0, 0.75, 0.65) if face else (1.0, 1.5, 2.0, 0.75, 0.5)
        for f in facteurs:
            x, y = vers_table(P, ux * d * f, uy * d * f)
            Q = (x, y, P[2])
            # Pour poser : la pile qu'il pose peut toucher ses voisines (les zones se touchent), mais le
            # corps du robot garde 10 mm avec les pierres déjà sur la table : sa position n'est connue
            # qu'à 5 ou 10 mm près.
            if not self.planif.pose_libre(Q, m.marges["planification"]):
                continue
            if arret is not None and not self.planif.troncon(Q, P, 0.0, ex, arret):
                continue
            if self.planif.troncon(Q, P, 0.0, ex) and (a.type != "poser" or m.corps_libre(Q, P, MARGE_ETROITE, ex)):
                return Q
        return None

    def _faisable(self, m, a):
        """L'action a-t-elle de quoi se faire (sans compter les chemins) ?"""
        if a.type == "prendre":
            return bool(m.carriere(a.cible)) and m.emplacement_vide(a.emplacement)
        if a.type == "poser":
            portees = m.portees(a.emplacement)
            murs_l, tours_l = self._zones_libres(m)
            if a.pierre == "linteau":
                return bool(portees) and porte_a_faire(m, a.cible) == "linteau"
            if a.cible not in murs_l and a.cible not in tours_l:
                return False
            if a.pierre == "piliers":
                return pierre_came(portees, "gauche") is not None and pierre_came(portees, "droite") is not None
            if a.pierre is not None:
                return pierre_came(portees, a.pierre) is not None
            return bool(portees) and not any(p.debout for p in portees)
        if a.type == "basculer":
            return m.peut_basculer() and any(not p.debout for p in m.portees(a.emplacement))
        return True

    def _se_rapprocher(self, t, dep, m, actions):
        """Se placer au plus près d'une action que l'adversaire empêche pour
        l'instant : le chemin est calculé sans lui, et suivi jusqu'à 250 mm de
        l'endroit où il gêne. Faux s'il n'y a pas au moins 200 mm à gagner."""
        ma, parts = m.marges, m.empreinte_robot()
        if t - self.t_rapproche < 1.5:
            return False
        advs = [r.gonfle(ma["adversaire"] + 20.0) for r in (m.adversaire, m.adversaire_prevu) if r is not None]
        for a in actions[:4]:
            poses = [] if a.type == "basculer" else self._poses(m, a)
            if not poses:
                continue
            ch = self._planifier(m, dep["pose"], [o["Q"] for o in poses], None)
            if ch is None:
                continue
            # Distance, le long du chemin, du premier endroit où l'adversaire gêne.
            d, bloc = 0.0, INF
            for p, q in zip(ch, ch[1:]):
                if bloc != INF:
                    break
                L = math.hypot(q[0] - p[0], q[1] - p[1])
                n = max(1, math.ceil(L / 25.0), math.ceil(abs(ecart_cap(q[2], p[2])) / 5.0))
                for k in range(n + 1):
                    x = interpoler(p, q, k / n)
                    if any(chevauchent(r.place(x), z) for z in advs for r in parts):
                        bloc = d + L * k / n
                        break
                d += L
            arret = min(bloc, d) - 250.0
            if bloc == INF or arret < 200.0:
                continue
            coupe, fait = [ch[0]], 0.0                   # le chemin, coupé à cette distance
            for p, q in zip(ch, ch[1:]):
                L = math.hypot(q[0] - p[0], q[1] - p[1])
                if fait + L >= arret and L > 1e-6:
                    coupe.append(interpoler(p, q, (arret - fait) / L))
                    break
                coupe.append(q)
                fait += L
            with self.verrou:
                if self.etat != "en_cours" or self.phase != "calcul":
                    return True
                self._lancer(Action("attendre", titre=f"Je me rapproche ({a.titre})", rapproche=True))
                self.plan, self.marge_adv_plan, self.t_rapproche = {"type": "attendre"}, ma["adversaire"], t
                self.note(f"l'adversaire gêne « {a.titre} » : je me rapproche en attendant", t)
                self._partir(t, dep, coupe, None, (), m)
            return True
        return False

    def _basculer_en_roulant(self, t, pose, dep, m, ia):
        """Quart de tour de la came sans s'arrêter : le robot part tout de suite
        vers l'action suivante et la came tourne en route, à partir du premier
        endroit du chemin (à 200 mm d'ici au plus : après le recul, par
        exemple) d'où la pile reste au-dessus de la cour, sans rien toucher,
        pendant toute la seconde que dure le quart de tour. Sinon le robot
        fera le quart de tour à l'arrêt."""
        c = self.cond.conduite
        v0, trouve = c.vitesse(), {}
        m2 = m.copie()
        m2.basculer("avant")
        # L'action suivante du plan, une fois la came tournée : une pierre de la came à poser.
        suivante = self._porte_dabord(t, dep["pose"], m2) or next(
            (b for b in self.nominal[ia + 1:] if self._faisable(m2, b)), None)
        if suivante is None or suivante.type != "poser" or suivante.emplacement != "avant":
            return False

        def verif(ch):
            pts, d = [], 0.0                             # un point tous les 20 mm (ou 5°) : (distance, possible ?)
            for i in range(len(ch) - 1):
                if d >= 1000.0:
                    break
                p, q = ch[i], ch[i + 1]
                L = math.hypot(q[0] - p[0], q[1] - p[1])
                n = max(1, math.ceil(L / 20.0), math.ceil(abs(ecart_cap(q[2], p[2])) / 5.0))
                for k in range(1 if i else 0, n + 1):
                    pts.append((d + L * k / n, bascule_possible(m2, interpoler(p, q, k / n))))
                d += L
            for debut in (0, 25, 50, 75, 100, 125, 150, 175, 200):
                # En 1 s, le robot fait au plus (sa vitesse à cet endroit) + 200 mm, et 50 mm de sécurité.
                fin = debut + v0 + math.sqrt(2 * c.acceleration() * debut) + 250.0
                if debut <= d and all(x < debut - 1 or x > fin or ok for x, ok in pts):
                    trouve["d0"] = debut
                    return True
            return False

        def apres():
            self.monde.basculer("avant")
            self.nominal.pop(ia)
            self.bascule, self.bascule_fin = {"d0": trouve["d0"], "L": _longueur(c.reste(pose))}, INF
            self.note("Quart de tour de la came, en roulant", t)

        prevue, self.a_plan = self.a_plan, suivante
        if self._essayer(t, dep, m2, suivante, verif, apres) and self.bascule is not None:
            return True
        self.a_plan = prevue
        return False

    def _essayer(self, t, dep, m, a, verif=None, apres=None):
        """Cherche un chemin vers cette action et la lance. Faux si c'est impossible maintenant."""
        ma, adv, pose = m.marges, m.adversaire, dep["pose"]
        # Quart de tour de la came : sur place si le robot est (ou sera, après son recul) dans la cour.
        if a.type == "basculer" and bascule_possible(m, pose):
            ok = [{"P": pose, "Q": pose, "ids": [], "ex": ()}]
        else:
            ok = self._poses(m, a)
        if not ok:
            return False
        # Écart à l'adversaire sur le chemin : la marge prévue si ça passe, sinon la marge d'arrêt + 2 mm.
        ici = min(distance_rects(r, adv) for r in m.empreinte(pose)) if adv is not None else 0.0
        # Tant que le robot suit le plan prévu, ses poses sont les bonnes : inutile de vérifier qu'il en ressort.
        sortie, refus = a.type == "poser" and (self.deja_devie or self.a_plan is not a), []
        # Le point d'approche a été choisi sans regarder l'adversaire. S'il passe trop près de lui, la même
        # place s'aborde peut-être d'un peu plus près ou d'un peu plus loin (vu chez Jean : un recul de 10 cm
        # qui passait à 2 cm de l'adversaire garé, et le mur jamais posé ; à 7,5 cm il passait).
        # (Seulement quand il est garé : s'il roule encore, s'approcher de lui par un autre côté finit en contact.)
        ok_adv = ok
        if adv is not None:
            self._lire(m)
            ok_adv = []
            for o in ok:
                if not self.planif.troncon(o["Q"], o["P"], 0.0, o["ex"], ma["arret_adversaire"]):
                    o = self._autre_approche(m, a, o) if self.adv_fixe else None
                if o is not None:
                    ok_adv.append(o)
        for g in ((ma["adversaire"], ma["arret_adversaire"] + 2.0) if adv is not None else (None,)):
            marge = None if g is None else min(g, max(ma["arret_adversaire"], ici - 10.0))
            self._lire(m)
            # Le geste lui-même (dernière ligne droite) ne doit pas frôler l'adversaire.
            bons = ok if marge is None else [
                o for o in ok_adv if not (a.type == "prendre" and self._pile_genee(m, o["ids"]))]
            bons = [o for o in bons if not any(o is x for x in refus)]
            while bons and len(refus) < 3:
                chemin, etroit, d = None, False, dep
                buts = [o["Q"] for o in bons]
                if dep.get("direct"):                    # d'abord sans reculer
                    chemin = self._planifier(m, dep["direct"]["pose"], buts, marge, fluide=True)
                    if chemin is not None:
                        d = dep["direct"]
                if chemin is None:
                    chemin = self._planifier(m, pose, buts, marge, fluide=True)
                    if chemin is None:
                        chemin = self._planifier(m, pose, buts, marge, fluide=True, marge=MARGE_ETROITE)
                        etroit = chemin is not None
                if chemin is None:
                    break
                methode, o = self.planif.dernier_calcul.get("methode"), bons[chemin.indice]
                toujours = self.a_plan is not a or (self.deja_devie and a.emplacement not in COTES)
                if a.type == "prendre" and not self._pourra_deposer(m, a, o, toujours=toujours):
                    return False
                # Une pose où le robot s'enfermerait : la même zone se pose peut-être par un autre côté.
                if a.type == "poser" and ((sortie and not self._pourra_sortir(m, a, o))
                                          or (not self.ose and not self._pourra_rentrer(m, a, o))):
                    refus.append(o)
                    bons = [x for x in bons if x is not o]
                    self._lire(m)
                    continue
                if verif is not None and not verif(list(d["prefixe"]) + list(chemin) + [o["P"]]):
                    return False
                if self.blanc:
                    return o                             # décision rejouée à blanc : rien n'est lancé
                with self.verrou:
                    if self.etat != "en_cours" or self.phase != "calcul":
                        return True                      # pause ou STOP pendant le calcul : on ne lance rien
                    self._lancer(a)
                    self.marge_adv_plan = marge
                    self.marge_pierres = MARGE_ETROITE if etroit else None
                    self.plan = dict(o, type=a.type)
                    self._partir(t, d, chemin, None if o["P"] == o["Q"] else o["P"], o["ex"], m)
                    self.note(f"{a.titre} ({methode}{', passage étroit' if etroit else ''}, {chemin.longueur():.0f} mm)", t)
                    if apres is not None:
                        apres()
                return True
        return False

    def _partir(self, t, dep, chemin, P, excl_a, m):
        """Donne au pilote le chemin entier : le début déjà engagé (recul, ou
        reste du chemin actuel jusqu'au point de départ), le chemin trouvé,
        puis la dernière ligne droite jusqu'à P. (Avec `verrou`.)"""
        if self.bascule is not None:
            self.bascule, self.bascule_fin = None, t + T_BASCULE_S
            self._actionner("basculer", "avant")
        tout = []

        def pousser(p):
            if not tout or math.hypot(p[0] - tout[-1][0], p[1] - tout[-1][1]) > 0.5 \
                    or abs(ecart_cap(p[2], tout[-1][2])) > 0.01:
                tout.append((p[0], p[1], p[2]))

        for p in dep["prefixe"]:
            pousser(p)
        n_recul = len(tout) - 1 if dep["recul"] else 0
        for p in chemin:
            pousser(p)
        n0 = len(tout)
        if P is not None:
            pousser(P)
        self.trajet = {"n": len(tout) - 1, "n_recul": n_recul, "u_recul": dep["u"] if dep["recul"] else None,
                       "approche": len(tout) > n0 and len(tout) > 1, "excl_r": list(dep["excl"]),
                       "excl_a": list(excl_a or ()), "libre_r": bool(dep["recul"] and dep["libre"])}
        a = self.a
        tol = TOL_ACTION if P is not None else \
            TOL_PASSAGE if a is not None and a.type in ("attendre", "degager") else TOL_ARRIVEE
        self._lire(m)
        ecarts = self.planif.virages(tout, m.marges["planification"] if self.marge_pierres is None else self.marge_pierres,
                                     m.marges["arret_adversaire"] if m.adversaire is not None else None)
        # Virage précis avant une dernière ligne droite où rien ne doit dépasser.
        if self.trajet["approche"] and ((self.plan and self.plan.get("R") is not None)
                                        or not self.planif.troncon(tout[-2], P, 15.0, tuple(excl_a or ()))):
            ecarts[len(tout) - 2] = min(ecarts[len(tout) - 2], 2.0)
        # Le recul se fait tout droit, sans correction en travers : les pierres encore à bord glissent
        # le long de celle qu'on vient de lâcher.
        n = self.cond.conduite.suivre(tout, tol, dep["debut"] or 0.0, ecarts, n_recul)
        self.cible = (n, tout[-1])
        self.recul, self.bloque_a, self.phase = None, INF, "trajet"
        self._maj_exclusions()

    def _adv_chez_nous(self, m):
        adv, porte = m.adversaire, T.murs(m.couleur)["P"]
        return adv is not None and math.hypot(adv.cx - porte.cx, adv.cy - porte.cy) < 900.0

    def _pourra_deposer(self, m, a, o, toujours=False):
        """Avant de prendre une pile : le robot, plus encombrant ensuite,
        pourra-t-il encore aller poser quelque chose (et rentrer après) ?
        Pour une pile du plan prévu, seulement si l'adversaire est garé ou
        près de notre porte ; toujours pour une pile que le robot choisit
        lui-même (château déjà fermé, par exemple), et pour la came et la face
        linteau dès que le robot a quitté l'ordre prévu (une came qu'il ne
        pourrait plus tourner, le château étant fermé, le laisserait dehors
        avec ses pierres)."""
        arret = m.marges["arret_adversaire"]
        if not toujours and (m.adversaire is None or not (self.adv_fixe or self._adv_chez_nous(m))):
            return True
        m2 = m.copie()
        m2.prendre(a.emplacement, o["ids"], o["P"])
        murs_l, tours_l = self._zones_libres(m2)
        buts, quoi = [], []

        def ajouter(b):
            for q in self._poses(m2, b):
                self._lire(m2)
                if self.planif.troncon(q["Q"], q["P"], 0.0, q["ex"], arret):
                    buts.append(q["Q"])
                    quoi.append((b, q))

        for e in COTES:
            if not m2.emplacement_vide(e):
                for z in murs_l:
                    ajouter(Action("poser", e, z))
        came = m2.portees("avant")
        if came and not came[0].debout:
            if m2.peut_basculer():
                ajouter(Action("basculer", "avant"))
            for z in murs_l:
                ajouter(Action("poser", "avant", z))
        for c in COTES_CAME:
            if pierre_came(came, c) is not None:
                for z in tours_l:
                    ajouter(Action("poser", "avant", z, pierre=c))
        # La porte aussi : les 2 pierres des bouts de la came en font les piliers (avant, seules les tours
        # comptaient, et la pierre du linteau n'était jamais prise une fois la dernière tour posée).
        if (porte_a_faire(m2, "P") == "piliers" and pierre_came(came, "gauche") is not None
                and pierre_came(came, "droite") is not None):
            ajouter(Action("poser", "avant", "P", pierre="piliers"))
        for _ in range(4):
            if not buts:
                break
            ch = self._planifier(m2, o["Q"], buts, None if m2.adversaire is None else arret + 2.0)
            if ch is None:
                return False
            b, x = quoi[ch.indice]
            if b.type != "poser" or self._pourra_rentrer(m2, b, x):
                return True
            del buts[ch.indice], quoi[ch.indice]
        return False

    def _pourra_rentrer(self, m, a, o):
        """Avant de poser : une fois cette pile posée, le robot pourra-t-il
        encore rentrer dans la salle du trône ? (Seulement quand l'adversaire
        est garé à moins de 900 mm de notre porte : c'est là qu'il peut nous
        enfermer dehors.)"""
        adv, porte = m.adversaire, T.murs(m.couleur)["P"]
        if adv is None or not self.adv_fixe or math.hypot(adv.cx - porte.cx, adv.cy - porte.cy) > 900.0:
            return True
        # Le robot rentrera vide (ou peu importe ce qu'il porte encore) : on regarde si son corps seul passe.
        R = o.get("R") or o["Q"]
        m2 = m.copie()
        m2.poser(a.emplacement, o["P"], o["ids"])
        for q in m2.portees():
            q.etat = "ailleurs"
        m2.change()
        if self._chez_soi(R):
            return True
        buts = [x["Q"] for x in self._poses(m2, _retour())]
        return bool(buts) and self._planifier(m2, R, buts, m.marges["arret_adversaire"] + 2.0) is not None

    def _pourra_sortir(self, m, a, o):
        """Après cette pose, le robot ne doit pas s'être enfermé lui-même : de
        son point de recul, avec ce qui lui reste à bord, il doit pouvoir
        rejoindre la salle du trône, ou l'endroit d'une des poses qui restent
        au plan. L'adversaire ne compte pas ici : lui finira par bouger, nos
        pierres non. (Vu en simulation : une tour du fond posée depuis le coin
        de la table, et la pierre encore sur la came ne passait plus à côté
        d'elle. Le robot restait là jusqu'à la fin.)"""
        R = o.get("R") or o["Q"]
        m2 = m.copie()
        self._deposer(m2, a, o)
        if self._chez_soi(R):
            return True
        buts = [x["Q"] for x in self._poses(m2, _retour())]
        for b in plan_apres(self.nominal, a):
            if b.type == "poser" and self._faisable(m2, b):
                buts.extend(x["Q"] for x in self._poses(m2, b))
        if not buts:
            return True
        return self._planifier(m2, R, buts, None) is not None \
            or self._planifier(m2, R, buts, None, marge=MARGE_ETROITE) is not None

    def _actionner(self, geste, emplacement):
        """Les vrais actionneurs (si le pilote en a) : la came de la face avant.
        Une erreur de l'actionneur est notée, la partie continue."""
        f = getattr(self.cond, "actionner", None)
        if f is None:
            return
        try:
            f(geste, emplacement)
        except Exception as e:
            self.note(f"actionneur ({geste}) : {e!r}")

    def _duree_geste(self, a, reelle=False):
        """Durée d'une prise ou d'une pose : celle des vrais actionneurs s'il y en a, sinon T_ACTION_S.
        reelle : None quand ce n'est pas un vrai actionneur."""
        f = getattr(self.cond, "duree_geste", None)
        d = f(a.type, a.emplacement) if f is not None else None
        return d if reelle or d is not None else T_ACTION_S

    def _lancer(self, a):
        if a.type == "prendre":
            self._actionner("preparer", a.emplacement)      # la came se met en position de prise en route
        self.a, self.statut = a, a.titre
        self.echec, self.attente_notee = None, False
        self.exclusions, self.t_garde, self.garde_info = set(), None, None
        self.marge_pierres, self.t_geste, self.t_pile = None, None, None

    @staticmethod
    def _pile_genee(m, ids):
        """L'adversaire est-il à moins de la marge d'arrêt des pierres de cette
        pile ? Y mettre la pince, ce serait le toucher : la pile, une fois
        prise, fait partie du robot."""
        adv = m.adversaire
        if adv is None:
            return False
        return any(any(i in ids for i in ids_o) and distance_rects(r, adv) < m.marges["arret_adversaire"]
                   for r, ids_o in m.obstacles())

    # ------------------------------------------------------- exécution
    def _suivre(self, t, pose):
        """Le robot suit son chemin : faut-il en changer ? est-il arrivé ?"""
        c = self.cond.conduite
        verifier = False
        with self.verrou:
            if self.etat != "en_cours" or self.phase != "trajet":
                return
            if self.cible is None:
                self.phase = "calcul"
                return
            if self.bascule is not None and self.bascule["L"] - _longueur(c.reste(pose)) >= self.bascule["d0"] - 1.0:
                self.bascule, self.bascule_fin = None, t + T_BASCULE_S
                self._actionner("basculer", "avant")      # la came tourne maintenant, en roulant
            e, a, approche, adv = c.etat(self.cible[0]), self.a, self._en_approche(), self.monde.adversaire
            if e == "annule":
                if self.mode == "clic":
                    self._fin_clic("annulé")
                else:
                    self.cible = None
                    self.etat, self.statut = "pause", "pause (STOP)"
                    self.note("STOP : partie en pause")
                return
            if e == "en_route" and adv is not None and a.type != "degager" and not approche:
                d = self._chemin_bloque(pose)
                if d < INF and t - self.t_coupe >= 0.15 and not (a.type == "attendre" and not a.rapproche
                                                                 and t - self.t_repli < 0.3):
                    if t - self.t_coupe > 2.0:
                        self.note("l'adversaire coupe mon chemin : je cherche un autre passage", t)
                    self.t_coupe, self.bloque_a, self.phase = t, d, "calcul"
                    return
                if a.type == "prendre" and self.adv_fixe and t - self.t_verif >= 1.0:
                    # L'adversaire s'est garé : prendre cette pile est-il toujours une bonne idée ?
                    self.t_verif, verifier = t, True
                    m, plan = self.monde.copie(), self.plan
        if verifier and not self._pourra_deposer(m, a, plan):
            with self.verrou:
                if self.etat == "en_cours" and self.phase == "trajet" and self.a is a:
                    self.note(f"je renonce à « {a.titre} » : je ne pourrais plus rien poser ensuite", t)
                    self.phase = "calcul"
            return
        with self.verrou:
            if self.etat != "en_cours" or self.phase != "trajet" or self.cible is None or self.a is not a:
                return
            if a.rapproche and e == "en_route" and t - self.t_rapproche > 1.0 and t - self.t_revue > 1.0:
                self.t_revue, self.phase = t, "calcul"
                return
            if self.garde_info and e == "en_route":
                self.statut = f"{a.titre} : évitement ({self.garde_info})"
                if self.t_garde is None:
                    self.t_garde = t
                if t - self.t_garde > 1.0:
                    # Arrêté par la garde depuis 1 s : faire autre chose (en reculant d'abord si le geste était commencé).
                    self._retenir_recul(pose)
                    self.cond.arreter_match()
                    self.cible, self.t_garde, self.garde_info, self.phase = None, None, None, "freinage"
                    return
            else:
                self.t_garde = None
                if e == "en_route":
                    self.statut = a.titre
            if (e == "en_route" and approche and self.t_geste is None and a.type in ("prendre", "poser")
                    and t >= self.bascule_fin
                    and math.hypot(pose[0] - self.cible[1][0], pose[1] - self.cible[1][1]) < GESTE_A_MM
                    and c.vitesse() < GESTE_V):
                self.t_geste = t                         # le geste commence pendant la fin de l'approche
                if a.type == "prendre":
                    self._actionner("aspirer", a.emplacement)
            if e != "arrive":
                return
            if t < self.bascule_fin:
                return                                   # le quart de tour de la came n'est pas fini
            if a.type == "basculer":
                self.monde.basculer(a.emplacement)
                self._actionner("basculer", a.emplacement)
                self.note(a.titre, t)
                self.phase, self.t_action, self.plan = "action", t + T_BASCULE_S, {"type": "basculer"}
                return
            if a.type == "delester":                     # posé par terre, là où il est ; puis il s'en écarte
                if c.vitesse() > GESTE_ARRET:
                    return
                vraie, lachees = self._pose_vraie() or pose, []
                for empl in self.plan["empls"]:
                    lachees.extend(self.monde.poser(empl, vraie))
                    self._actionner("lacher", empl)
                self.exclusions = set(lachees)
                (ux, uy), d = self.plan["u"], self.plan["d"]
                qx, qy = vers_table(pose, ux * d, uy * d)
                self.recul = {"Q": (qx, qy, pose[2]), "u": (ux, uy), "excl": sorted(self.exclusions), "libre": False}
                if self.plan.get("avance"):
                    self.lache_vu = None                 # posé pour avancer : la partie continue
                else:
                    self.deleste = True
                self.phase, self.t_action = "action", t + T_ACTION_S
                return
            # Arrivé à sa place mais pas encore arrêté (position vue en avance sur la vraie : il freine
            # encore) : les pierres ne sont prises ou lâchées que robot arrêté, sinon il pousserait
            # celles qu'il vient de lâcher.
            if a.type in ("prendre", "poser") and c.vitesse() > GESTE_ARRET:
                return
            if a.type == "prendre" and self._pile_genee(self.monde, self.plan["ids"]):
                # L'adversaire est venu contre la pile pendant l'approche : pas de geste tant qu'il est là ;
                # après 1 s, autre chose.
                if self.t_geste is not None:
                    self._actionner("lacher", a.emplacement)   # pompes allumées pour rien
                self.statut, self.t_geste = f"{a.titre} : l'adversaire est contre cette pile", None
                if self.t_pile is None:
                    self.t_pile = t
                if t - self.t_pile > 1.0:
                    self.note(f"l'adversaire est contre la pile de « {a.titre} » : je fais autre chose", t)
                    if self.plan["Q"] != self.plan["P"]:
                        P, Q = self.plan["P"], self.plan["Q"]
                        self.recul = {"Q": Q, "u": _unitaire(vers_robot(P, Q[0], Q[1])),
                                      "excl": list(self.trajet["excl_a"]), "libre": False}
                    self.cible, self.t_pile, self.phase = None, None, "calcul"
                return
            if a.type in ("prendre", "poser"):
                self.t_pile = None
                self.phase = "action"
                self.t_action = max(t + T_CONTACT_S, (t if self.t_geste is None else self.t_geste) + self._duree_geste(a))
                if a.type == "poser" and self._duree_geste(a, reelle=True) is not None:
                    # Vrai actionneur : le lâcher part maintenant, robot arrêté (la came redescend, puis les
                    # pompes s'éteignent) ; le robot ne repart pas avant qu'il soit fini.
                    self.t_action = max(self.t_action, t + self._duree_geste(a))
                if a.type == "prendre":
                    if self.t_geste is None:
                        self._actionner("aspirer", a.emplacement)
                    self.annonce_pris = (a.emplacement, self.t_action)   # la came se range à la fin du geste
                    self.monde.prendre(a.emplacement, self.plan["ids"], pose)
                    # Pierre du haut prise par la face linteau : elle est encore au-dessus du reste de la
                    # pile pendant le recul.
                    self.exclusions = {p.id for p in self.monde.carriere(a.cible)} if a.emplacement == "arriere" else set()
                else:
                    if a.pierre == "linteau":            # la glissière sort : la pierre est lâchée 12 cm plus loin
                        for p in self.monde.portees(a.emplacement):
                            p.rel = (p.rel[0] - SORTIE_LINTEAU_MM, p.rel[1], p.rel[2])
                        self.monde.change()
                    self.exclusions = set(self.monde.poser(a.emplacement, self._pose_vraie() or pose, self.plan["ids"]))
                    self._actionner("lacher", a.emplacement)
                if self.plan["Q"] != self.plan["P"]:
                    # Recul dans l'axe du robot, d'où il est vraiment arrivé (pas vers le point prévu).
                    R = self.plan.get("R") or self.plan["Q"]
                    rx, ry = vers_robot(self.plan["P"], R[0], R[1])
                    qx, qy = vers_table(pose, rx, ry)
                    self.recul = {"Q": (qx, qy, pose[2]), "u": _unitaire((rx, ry)), "excl": sorted(self.exclusions),
                                  "libre": a.type == "prendre" and not self.exclusions}
                n = len(self.plan["ids"])
                self.note(f"{a.titre} : {'pris' if a.type == 'prendre' else 'posé'} ({n} pierre{'s' if n > 1 else ''})", t)
                return
            self._finie(t, pose)

    def _finie(self, t, pose):
        """L'action est finie (pour un geste : 0,3 s avant sa fin, le temps de
        préparer la suite). (Avec `verrou`.)"""
        a = self.a
        if self.mode == "clic":
            self._fin_clic("arrivé")
            return
        # Rentré : c'est fini s'il reste peu de temps ou plus rien à faire ; sinon il attend là une occasion.
        if a is not None and a.type == "retour" and (
                self.reste(t) <= 12.0 or (not self.monde.portees() and (not self.duree_match or not any(
                    x["gain"] > x["perte"] for x in self._choix(t, pose, self.monde.copie()))))):
            self._finir(t, pose, "de retour dans la salle du trône")
            return
        # L'action faite quitte le plan, qu'elle ait été lancée par le plan ou choisie à sa place.
        if a is not None and a.type in ("prendre", "poser", "basculer"):
            self.nominal = plan_apres(self.nominal, a)
        self.libre_a = self.t_action if self.phase == "action" else 0.0     # le robot ne repart pas avant la fin du geste
        self.plan, self.cible, self.a, self.phase = None, None, None, "calcul"

    def _fin_clic(self, raison):
        if raison != "arrivé":
            self.cond.arreter_match()
        self.statut = f"clic : {raison}"
        self.etat = self.etat_avant_clic or "pret"
        self.mode = "match" if self.etat in ("pause", "finie") and self.t0 is not None else None
        self.phase = "calcul" if self.etat == "pause" else None
        self.cible, self.plan, self.trajet, self.recul, self.exclusions, self.a = None, None, None, None, set(), None
        self.libre_a, self.bloque_a = 0.0, INF

    def _finir(self, t, pose, raison):
        self.cond.arreter_match()
        self._actionner("fin_essai" if self.plan_seul and self.fin_plan == "depart" else "fin", None)
        self.etat, self.phase, self.cible = "finie", None, None
        self.t_fin = t
        self.score_final = self.monde.score(pose)
        self.statut = f"partie finie ({raison}) : {self.score_final['total']} points"
        self.note(self.statut, t)

    def _chemin_bloque(self, pose):
        """Distance, le long du chemin qui reste, du premier endroit où
        l'adversaire gêne (inf : nulle part). Là où il est, et à moins de
        900 mm d'ici, là où il sera dans 0,5 s."""
        m, adv = self.monde, self.monde.adversaire
        if adv is None:
            return INF
        mg = m.marges["arret_adversaire"] + 3.0
        if self.marge_adv_plan is not None:
            mg = min(mg, self.marge_adv_plan - 2.0)
        a0 = adv.gonfle(mg)
        a1 = m.adversaire_prevu.gonfle(mg) if m.adversaire_prevu is not None else None
        reste, parts = self.cond.conduite.reste(pose), m.empreinte_robot()
        rayon = max(r.rayon() + math.hypot(r.cx, r.cy) for r in parts)
        d = 0.0
        for p, q in zip(reste, reste[1:]):
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            advs = [a0, a1] if a1 is not None and d < 900.0 else [a0]
            # loin de ce tronçon : inutile de regarder en détail
            if any(_distance_point_segment(z.cx, z.cy, p, q) <= rayon + z.rayon() for z in advs):
                n = max(1, int(L / 25.0), int(abs(ecart_cap(q[2], p[2])) / 3.0))
                for k in range(n + 1):
                    x, ici = interpoler(p, q, k / n), d + L * k / n
                    if any(chevauchent(r.place(x), z) for z in (advs if ici < 900.0 else [a0]) for r in parts):
                        return ici
            d += L
        return INF

    def bilan(self):
        """Ce qui s'est passé (écrit dans donnees/pilotage/partie.json)."""
        with self.verrou:
            pose = self.cond.pose_actuelle()
            return {"couleur": self.monde.couleur, "etat": self.etat, "statut": self.statut,
                    "score": self.score_final or self.monde.score(pose),
                    "evenements": list(self.historique), "calcul_max_ms": round(self.calcul_max_ms),
                    "pierres": self.monde.instantane()["pierres"]}

    # ======================================================= pour la page
    def instantane(self, t=None):
        t = time.monotonic() if t is None else t
        with self.verrou:
            pose = self.cond.pose_actuelle()
            m = self.monde.instantane()
            # Le retour dans la salle du trône ne compte qu'à la fin.
            score = dict(self.score_final or self.monde.score(None))
            score.pop("zones_de", None)
            ecoule = None if self.t0 is None else ((self.t_fin or t) - self.t0)
            a = self.a if self.etat == "en_cours" else None
            chemin = []
            if self.etat == "en_cours" and pose is not None:
                chemin = [list(p[:2]) for p in self.cond.conduite.reste(pose)]
            m.update({
                "etat": self.etat, "mode": self.mode, "phase": self.phase, "statut": self.statut,
                "action": None if a is None else a.titre,
                "plan_prevu": not self.devie,
                "temps_s": ecoule, "duree_match_s": self.duree_match,
                "score": score, "chemin": chemin,
                "cible_action": None if not self.plan or "P" not in self.plan else list(self.plan["P"]),
                "hitbox": [] if pose is None else [[r.cx, r.cy, r.long, r.larg, r.cap] for r in self.monde.empreinte(pose)],
                "evenements": list(self.evenements), "garde": self.garde_info,
                "calcul_ms": round(self.calcul_ms), "calcul_max_ms": round(self.calcul_max_ms),
            })
            return m


class _ApresPose:
    """Pour Partie._choix : ce que chaque pile candidate, une fois posée,
    empêcherait de poser ensuite. Les poses possibles de chaque autre pile
    (le robot ne portant qu'elle) sont calculées une fois, dans le monde
    d'avant ; pour chaque candidate, on regarde seulement si les pierres
    qu'elle ajoute gênent ces poses-là (un seul calcul pour toutes les
    candidates). Même résultat que de tout recalculer dans chaque monde
    d'après, en beaucoup moins de temps."""

    def __init__(self, partie, m, candidats):
        """candidats : liste de (monde après la pose, emplacement vidé, identifiants posés)."""
        self.partie, self.m = partie, m
        self.emplacements = [e for _, e, _ in candidats]
        self.rects, self.debuts = [], []          # pierres ajoutées par chaque candidate, comme le planificateur les voit
        for m2, _, ids in candidats:
            self.debuts.append(len(self.rects))
            self.rects += [r for r, qui in m2.obstacles() if ids.intersection(qui)]
        self.complet = all(b > a for a, b in zip(self.debuts, self.debuts[1:] + [len(self.rects)]))
        self.seuls, self.etats = {}, {}

    def seul(self, e):
        """(monde d'avant où le robot ne porte que e, sa hitbox en tableau)."""
        if e not in self.seuls:
            s = self.partie._seul(self.m, e)
            self.seuls[e] = (s, self.partie.planif.tableau_parts(s.empreinte_robot()))
        return self.seuls[e]

    def possible(self, e, a, k):
        """Le robot, ne portant que e, peut-il faire `a` après la pose
        candidate k ? Vrai, faux, ou None : à recalculer en entier (la pile
        ajoutée gêne l'approche, une autre approche est peut-être possible)."""
        if not self.complet:
            return None
        seul, parts = self.seul(e)
        cle = (e, a.cible, a.pierre)
        if cle not in self.etats:
            self.etats[cle] = self._etats(seul, parts, a)
        poses, etats = self.etats[cle]
        hitbox, incertain = seul.empreinte_robot(), False
        for o, ligne in zip(poses, etats):
            if ligne[k] == 0:
                if not self.partie._empeche(seul, hitbox, o):
                    return True
            elif ligne[k] == 2:
                incertain = True
        return None if incertain else False

    def _etats(self, seul, parts, a):
        """Pour chaque pose possible de `a` dans le monde d'avant, et chaque
        candidate : 0, la pose reste possible telle quelle ; 1, la pile ajoutée
        est à l'endroit même de la pose : impossible ; 2, elle gêne la dernière
        ligne droite : à recalculer."""
        p = self.partie
        poses = p._poses(seul, a)
        if not poses:
            return poses, []
        planif, lignes, fins = p.planif, [], []
        for o in poses:                                   # les poses que le planificateur vérifie de Q à P, puis P
            lignes.append(planif.echantillons(o["Q"], o["P"])[2])
            lignes.append(np.array([o["P"]], float))
            fins.append(sum(len(x) for x in lignes))
        debuts = [0] + fins[:-1]
        par_pile = lambda t: np.logical_or.reduceat(t, self.debuts, axis=1)          # (poses, candidates)
        A = par_pile(planif.conflits(np.vstack(lignes), parts, self.rects, 0.0))
        B = par_pile(planif.conflits([o["Q"] for o in poses], parts, self.rects, self.m.marges["planification"]))
        sur_place = A[[f - 1 for f in fins]]
        approche = np.logical_or.reduceat(A, debuts, axis=0) | B
        return poses, np.where(sur_place, 1, np.where(approche, 2, 0))


class ConducteurSimule:
    """Le robot sans les caméras, pour les essais : le régulateur de
    scripts/piloter.py (ConduiteChemin), les rampes de l'Arduino (RobotSimule)
    et la garde à chaque consigne. Même déroulement que le robot du simulateur
    en ligne (moteur.js, Match.pas) : `avancer` après chaque `Partie.tick`.
    `bruit` : erreur de position (mm) qui évolue lentement (0,5 s), comme
    celle de la localisation ; les pierres sont lâchées là où le robot est
    vraiment. Même tirage au hasard que moteur.js pour une même `graine`."""

    def __init__(self, pose, vitesse=600.0, garde=None, t=0.0, bruit=0.0, graine=1, dt=0.02):
        self.v = vitesse
        self.conduite = ConduiteChemin(v_max=vitesse)
        self.robot = RobotSimule(pose, glissement=(0.0, 0.0, 0.0), bruit=0.0)
        self.robot.t = t
        self.pose = tuple(pose)
        self.garde, self.evitements = garde, 0
        self.bruit, self.erreur = bruit, [0.0, 0.0, 0.0]
        self._alea = graine % 2147483647 or 1
        self.trace = [self.pose]
        self._mesurer(dt)

    def pose_actuelle(self):
        return self.pose

    def pose_vraie(self):
        return self.robot.pose_vraie

    def vitesse_max(self):
        return self.v

    def arreter_match(self):
        self.conduite.annuler()
        self.robot.arreter()

    def _hasard(self):
        self._alea = self._alea * 16807 % 2147483647
        return self._alea / 2147483647

    def _gauss(self):
        a = math.sqrt(-2 * math.log(1 - self._hasard()))
        return a * math.cos(2 * math.pi * self._hasard())

    def _mesurer(self, dt):
        """La pose que la partie verra au prochain tick."""
        vraie = self.robot.pose_vraie
        if not self.bruit:
            self.pose = vraie
            return
        k = math.exp(-dt / 0.5)
        q, e = math.sqrt(1 - k * k), self.erreur
        self.erreur = [e[0] * k + q * self.bruit * self._gauss(), e[1] * k + q * self.bruit * self._gauss(),
                       e[2] * k + q * self.bruit * 0.06 * self._gauss()]
        self.pose = (vraie[0] + self.erreur[0], vraie[1] + self.erreur[1], vraie[2] + self.erreur[2])

    def avancer(self, dt, t=None, juge=None):
        """Un pas de la boucle de commande. `juge(avant, apres)` : vrai si le
        robot bute contre quelque chose (il reste alors où il était)."""
        t = self.robot.t + dt if t is None else t
        commande, etat = self.conduite.consigne(self.pose, dt, t)
        if etat == "en_route":
            if self.garde is not None and not self.garde(self.pose, commande, t)[0]:
                self.evitements += 1
                self.conduite.freiner()
                commande = (0.0, 0.0, 0.0)
            self.robot.envoyer(*commande)
        elif etat is not None:
            self.robot.envoyer(0.0, 0.0, 0.0)
        avant = self.robot.pose_vraie
        self.robot.avancer(t, dt)
        if juge is not None and juge(avant, self.robot.pose_vraie):
            self.robot.pose_vraie, self.robot.vitesse = avant, (0.0, 0.0, 0.0)
        self.conduite.vitesse_mm_s = math.hypot(self.robot.vitesse[0], self.robot.vitesse[1])
        self._mesurer(dt)
        self.trace.append(self.robot.pose_vraie)
