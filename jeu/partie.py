"""
Déroulement d'une partie simulée : enchaîne les actions de la stratégie,
calcule les chemins, envoie les cibles une à une au pilote, prend et pose
les pierres virtuelles, évite le robot adverse virtuel.

Le pilote (scripts/piloter.py, ou ConducteurIdeal pour les essais) doit
offrir :
  pose_actuelle() -> (x, y, cap) ou None
  aller(x, y, cap, tol_mm, tol_deg) -> numéro de la cible
  etat_cible(numero) -> "en_route" | "arrive" | "annule"
  arreter_match()

Chaque action se fait en 4 temps :
  trajet   : chemin calculé jusqu'à la pose d'approche (Q), à `marge` des pierres ;
  approche : ligne droite de Q à la pose de l'action (P), au contact des
             pierres visées (les ignorer est permis, en toucher d'autres non) ;
  action   : prendre / poser / basculer (0,6 s, le temps des ventouses) ;
  recul    : retour en ligne droite à Q.

La garde (mouvement_autorise), appelée 50 fois par seconde par le pilote
avant chaque consigne, arrête le robot si, en continuant ainsi, il
toucherait une pierre ou s'approcherait trop de l'adversaire (évitement
obligatoire au règlement).
"""

import math
import threading
import time

from tapis.pilotage import AllerAuPoint, RobotSimule, integrer

from . import table2027 as T
from .geometrie import chevauchent, distance_rects
from .monde import Monde, charger_config
from .planificateur import Planificateur, ecart_cap, interpoler
from .strategie import (Action, distance_table, pose_approche, poses_poser, poses_prendre, poses_retour,
                        strategie)

DUREE_MATCH_S = 100.0          # règlement : tout s'arrête ; 0 = sans limite (essais seulement)
TEMPS_ACTION_S = 0.6           # ventouses qui aspirent ou relâchent
TEMPS_BASCULE_S = 1.0          # quart de tour de la came
REESSAI_S = 0.5                # bloqué : nouvel essai de chemin
ABANDON_S = 30.0               # bloqué plus longtemps : action abandonnée
TOL_PASSAGE = (15.0, 3.0)      # mm, degrés : coins du chemin
TOL_ARRIVEE = (8.0, 2.0)       # pose d'approche
TOL_ACTION = (5.0, 2.0)        # pose où l'on prend / pose


class Partie:
    def __init__(self, conducteur, couleur="jaune", config=None, duree_match=DUREE_MATCH_S, actions=None,
                 journal=None):
        self.cond = conducteur
        self.verrou = threading.RLock()
        self.config = config or charger_config()
        self.monde = Monde(self.config, couleur)
        self.planif = Planificateur(self.monde.copie())
        self.actions_modele = actions
        self.duree_match = float(duree_match or 0.0)
        self.ecrire = journal or (lambda texte: print(texte, flush=True))
        self.en_marche = True
        self._reinitialiser_etat()

    # =========================================================== état
    def _reinitialiser_etat(self):
        self.etat = "pret"                 # pret | en_cours | pause | finie
        self.mode = None                   # match | clic
        self.actions, self.i_action = [], 0
        self.phase = None                  # calcul | trajet | approche | action | recul | attente
        self.plan = None                   # dict : P, Q, ids, chemin
        self.waypoints = []                # coins restants du chemin
        self.cible = None                  # cible envoyée au pilote : (numero, pose)
        self.exclusions = set()            # pierres que la garde ignore (approche, recul)
        self.t0 = None
        self.t_fin = None
        self.t_action = 0.0
        self.t_bloque = None
        self.retour_force = False
        self.etat_avant_clic = None
        self.evenements = []
        self.historique = []
        self.statut = "partie prête : place le robot dans la salle du trône puis « Démarrer »"
        self.garde_info = None
        self.score_final = None
        self.echec = None                  # (signature, instant) : dernier chemin impossible
        self.bloquees = {}                 # action -> position de l'adversaire qui la bloquait
        self.marge_adv_plan = None         # écart à l'adversaire gardé par le chemin en cours
        self.t_garde = None                # depuis quand la garde retient le robot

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
            self.actions = strategie(self.monde.couleur, self.actions_modele)
            self.etat, self.phase, self.t0 = "en_cours", "calcul", t
            self.note(f"début de la partie ({self.monde.couleur})", t)
        return True

    def pause(self):
        with self.verrou:
            if self.etat == "en_cours":
                self.cond.arreter_match()
                self.etat = "pause"
                self.statut = "pause"
                self.note("pause")

    def reprendre(self):
        with self.verrou:
            if self.etat == "pause":
                self.etat = "en_cours"
                if self.phase in ("trajet", "attente"):
                    self.phase = "calcul"       # recalculer depuis là où le robot est
                elif self.phase in ("approche", "recul") and self.cible:
                    self._envoyer(self.cible[1], TOL_ACTION if self.phase == "approche" else TOL_ARRIVEE)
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
            self.actions = [Action("aller", titre="Aller au point cliqué",
                                   pose=(float(x), float(y), None if cap is None else float(cap)))]
            self.i_action, self.etat, self.phase = 0, "en_cours", "calcul"
            self.exclusions = set()
        return True

    def arret_demande(self):
        """Bouton STOP de la page : le match se met en pause, un clic s'annule."""
        with self.verrou:
            if self.etat == "en_cours" and self.mode == "clic":
                self._fin_clic("annulé (STOP)")
            else:
                self.pause()

    # ===================================================== la garde
    def temps_ecoule(self, t=None):
        """Vrai dès que les 100 s du match sont passées."""
        t = time.monotonic() if t is None else t
        return (self.etat == "en_cours" and self.mode == "match" and self.duree_match > 0
                and self.t0 is not None and t - self.t0 >= self.duree_match)

    def mouvement_autorise(self, pose, commande, t=None):
        """Faux (et la raison) si le match est fini, ou si cette consigne amène
        le robot sur une pierre ou trop près de l'adversaire dans le temps
        qu'il lui faut pour freiner. Appelée à chaque consigne : le robot
        s'arrête donc à 100 s même si un calcul de chemin est en cours."""
        if self.temps_ecoule(t):
            return False, "fin du match"
        if pose is None:
            return True, None
        vx, vy, w = commande
        v = math.hypot(vx, vy)
        if v < 1.0 and abs(w) < 0.01:
            return True, None
        horizon = max(0.25, v / 800.0 + 0.15)             # freinage à 400 mm/s² + 150 ms de réaction
        with self.verrou:
            cible = self.cible[1] if self.cible and self.etat == "en_cours" else None
        if cible is not None:                             # pas au-delà de la cible : il s'y arrête
            if v > 1.0:
                horizon = min(horizon, (distance_table(pose, cible) + 10.0) / v)
            if abs(w) > 0.01 and v <= 1.0:
                horizon = min(horizon, (math.radians(abs(ecart_cap(cible[2], pose[2])) + 2.0)) / abs(w))
        with self.verrou:
            m = self.monde
            marge_adv = m.marges["arret_adversaire"]
            exclus = set(self.exclusions)
            apres = []
            for k in (0.34, 0.67, 1.0):
                apres = m.collisions(integrer(pose, vx, vy, w, horizon * k), 0.0, exclus, marge_adv, bords=False)
                if apres:
                    break
            if not apres:
                self.garde_info = None
                return True, None
            avant = m.collisions(pose, 0.0, exclus, marge_adv, bords=False)
        nouveaux = [c for c in apres if c not in avant]
        if not nouveaux:
            return True, None                            # déjà au contact : on le laisse se dégager
        raison = "adversaire trop près" if "adversaire" in nouveaux else "une pierre est sur le chemin"
        self.garde_info = raison
        return False, raison

    # ===================================================== la boucle
    def boucle(self, periode=0.05):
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

    def tick(self, t):
        pose = self.cond.pose_actuelle()
        if pose is None:
            return
        with self.verrou:
            self.monde.poses_portees(pose)
            if self.etat != "en_cours":
                return
            if self.mode == "match" and self.duree_match:
                if t - self.t0 >= self.duree_match:
                    self._finir(t, pose, f"fin des {self.duree_match:.0f} s")
                    return
                if not self.retour_force and t - self.t0 >= self.duree_match - self._temps_retour(pose):
                    self._forcer_retour(t)
            phase = self.phase
        if phase == "calcul":
            self._preparer(t, pose)
        elif phase in ("trajet", "approche", "recul"):
            self._suivre(t, pose)
        elif phase == "action" and t >= self.t_action:
            self._apres_action(t, pose)
        elif phase == "attente" and t >= self.t_action:
            self.phase = "calcul"

    # ------------------------------------------------------------ actions
    def _action(self):
        return self.actions[self.i_action] if self.i_action < len(self.actions) else None

    def _preparer(self, t, pose):
        """Choisit la pose de l'action et calcule le chemin jusqu'à son approche."""
        a = self._action()
        if a is None:
            if self.mode == "clic":
                self._fin_clic("arrivé")
            else:
                self._finir(t, pose, "stratégie terminée")
            return
        with self.verrou:
            if a.type == "basculer":
                if not self.monde.peut_basculer():
                    self._reporter_ou_abandonner(t, a, "quart de tour impossible : une pile avant de côté est encore là")
                    return
                self.monde.basculer(a.emplacement)
                self.statut = a.titre
                self.note(a.titre, t)
                self.phase, self.t_action = "action", t + TEMPS_BASCULE_S
                self.plan = {"type": "basculer"}
                return
            copie = self.monde.copie()
        adv = copie.adversaire
        signature = (id(a), None if adv is None else adv.cle(), round(pose[0] / 20), round(pose[1] / 20),
                     round(pose[2] / 5))
        if self.echec is not None and self.echec[0] == signature and t < self.echec[1]:
            self.phase, self.t_action = "attente", t + REESSAI_S       # rien n'a bougé : pas la peine de recalculer
            return
        self.statut = f"{a.titre} : je calcule le chemin"
        self.planif.monde = copie
        marges = copie.marges
        candidats = self._candidats(copie, a, pose)
        if not candidats:
            self._reporter_ou_abandonner(t, a, f"{a.titre} : rien à prendre ou à poser pour l'instant")
            return
        valides = []
        for _, P, ids in sorted(candidats, key=lambda c: c[0]):
            exclus = ids if a.type == "prendre" else ()
            if copie.collisions(P, 0.0, exclus, None):
                continue
            Q = self._approche_valable(copie, a, P, exclus)
            if Q is not None:
                valides.append((P, Q, ids))
        if not valides:
            self._abandonner(t, f"{a.titre} : impossible, la place est prise")
            return
        buts = [Q for _, Q, _ in valides]
        # Écart à garder avec l'adversaire : 150 mm, sauf s'il est déjà plus
        # près (il est venu vers nous) : alors ne pas s'en approcher davantage,
        # sinon le robot ne pourrait même pas s'éloigner de lui.
        marge_adv = marges["adversaire"]
        if adv is not None:
            ecart = min(distance_rects(r, adv) for r in copie.empreinte(pose))
            marge_adv = min(marge_adv, max(marges["arret_adversaire"], ecart - 10.0))
        chemin = self.planif.planifier(pose, buts, marge_adversaire=marge_adv)
        methode = self.planif.dernier_calcul.get("methode")
        if chemin is None:
            if adv is not None and self.planif.planifier(pose, buts) is not None:
                self.echec = (signature, t + 5.0)
                self._bloque_par_adversaire(t, a)
            else:
                self._abandonner(t, f"{a.titre} : aucun chemin possible ({methode})")
            return
        P, Q, ids = valides[chemin.indice]
        with self.verrou:
            if self.etat != "en_cours":
                return
            self.t_bloque, self.echec = None, None
            self.marge_adv_plan = marge_adv
            self.bloquees.pop(id(a), None)
            self.plan = {"P": P, "Q": Q, "ids": list(ids), "chemin": chemin, "type": a.type}
            self.waypoints = list(chemin[1:])
            self.phase = "trajet"
            self.statut = a.titre
            self.note(f"{a.titre} ({methode}, {chemin.longueur():.0f} mm)", t)
            self._envoyer_suivant()

    # ------------------------------------------- ordre des actions
    def _faisable(self, a):
        """L'action peut-elle se faire maintenant (sans compter l'adversaire) ?"""
        m = self.monde
        if a.type == "prendre":
            return bool(m.carriere(a.cible)) and m.emplacement_vide(a.emplacement)
        if a.type == "poser":
            portees = m.portees(a.emplacement)
            if a.pierre is not None:
                from .strategie import _pierre_came
                return _pierre_came(portees, a.pierre) is not None
            return bool(portees) and not any(p.debout for p in portees)
        if a.type == "basculer":
            return m.peut_basculer() and any(not p.debout for p in m.portees(a.emplacement))
        return False

    def _bloque_par_adversaire(self, t, a):
        """L'adversaire bloque cette action : faire d'abord la suivante qui est
        possible et pas déjà bloquée par l'adversaire là où il est (au plus 3
        fois pour une même action), sinon attendre."""
        adv = self.monde.adversaire
        cle_adv = None if adv is None else adv.cle()
        self.bloquees[id(a)] = cle_adv
        for j in range(self.i_action + 1, len(self.actions)):
            b = self.actions[j]
            # La came prend sa pile avant les côtés : une fois les côtés chargés,
            # leurs piles passeraient à 10 mm de la carrière du centre.
            came_dabord = a.type == "prendre" and a.emplacement == "avant" and b.type == "prendre"
            if (self._faisable(b) and a.reports < 3 and not came_dabord
                    and self.bloquees.get(id(b), "jamais") != cle_adv):
                a.reports += 1
                self.actions.pop(self.i_action)
                self.actions.insert(j, a)
                self.note(f"l'adversaire bloque « {a.titre} » : je fais d'abord « {b.titre} »", t)
                self.phase, self.echec = "calcul", None
                return
        self._attendre(t, f"{a.titre} : l'adversaire bloque le passage, j'attends qu'il bouge")

    def _reporter_ou_abandonner(self, t, a, raison):
        """L'action n'a pas encore de quoi se faire (pile pas encore prise,
        came pas encore basculée, côtés avant pas encore vidés) : la placer
        après l'action qui la rendra possible ; sinon l'abandonner."""
        dependances = []
        for j in range(self.i_action + 1, len(self.actions)):
            b = self.actions[j]
            if a.type == "poser" and b.type == "prendre" and b.emplacement == a.emplacement:
                dependances.append(j)
            if a.type == "poser" and a.pierre is not None and b.type == "basculer":
                dependances.append(j)
            if a.type == "basculer" and b.type == "poser" and b.emplacement in ("gauche_avant", "droite_avant"):
                dependances.append(j)
        if dependances and a.reports < 6:
            a.reports += 1
            j = max(dependances)
            self.actions.pop(self.i_action)
            self.actions.insert(j, a)
            self.note(f"« {a.titre} » attendra « {self.actions[j - 1].titre} »", t)
            self.phase = "calcul"
            return
        self._abandonner(t, raison)

    def _candidats(self, monde, a, pose):
        """(coût minimal estimé, pose P de l'action, pierres concernées)."""
        if a.type == "prendre":
            liste = poses_prendre(monde, a.emplacement, a.cible)
        elif a.type == "poser":
            liste = poses_poser(monde, a.emplacement, a.cible, a.pierre)
        elif a.type == "retour":
            liste = poses_retour(monde)
        elif a.type == "aller":
            x, y, cap = a.pose
            caps = [pose[2] if cap is None else cap] + ([k * 45.0 for k in range(8)] if cap is None else [])
            liste = [((x, y, c % 360.0), []) for c in caps]
        else:
            liste = []
        return [(distance_table(pose, P) + abs(math.radians(ecart_cap(P[2], pose[2]))) * 200.0, P, ids)
                for P, ids in liste]

    def _approche_valable(self, monde, a, P, exclus):
        if a.type not in ("prendre", "poser"):
            return P
        d0 = monde.marges["approche"]
        for d in (d0, 0.75 * d0, 0.5 * d0):
            Q = pose_approche(monde, P, a.emplacement, d)
            if monde.collisions(Q, monde.marges["planification"], (), None):
                continue
            if self.planif.troncon_libre(Q, P, 0.0, exclus, None):
                return Q
        return None

    def _envoyer(self, pose, tol):
        n = self.cond.aller(pose[0], pose[1], pose[2], tol[0], tol[1])
        self.cible = (n, pose)

    def _envoyer_suivant(self):
        p = self.waypoints.pop(0)
        dernier = not self.waypoints
        self._envoyer(p, TOL_ARRIVEE if dernier else TOL_PASSAGE)

    def _suivre(self, t, pose):
        with self.verrou:
            if self.cible is None:
                self.phase = "calcul"
                return
            etat = self.cond.etat_cible(self.cible[0])
            if etat == "annule":
                if self.mode == "clic":
                    self._fin_clic("annulé")
                else:
                    self.etat, self.statut = "pause", "pause (STOP)"
                    self.note("STOP : partie en pause")
                return
            if self.phase == "trajet" and self._chemin_bloque(pose):
                self.cond.arreter_match()
                self.note("l'adversaire coupe mon chemin : je cherche un autre passage", t)
                self.phase = "calcul"
                return
            if self.garde_info and etat == "en_route":
                self.statut = f"{self._action().titre} : évitement ({self.garde_info})"
                self.t_garde = self.t_garde or t
                if self.phase == "trajet" and t - self.t_garde > 1.5:
                    # La garde le retient depuis un moment : chercher un autre chemin.
                    self.cond.arreter_match()
                    self.t_garde, self.garde_info = None, None
                    self.phase = "calcul"
                    return
            else:
                self.t_garde = None
            if etat != "arrive":
                return
            if self.phase == "trajet":
                if self.waypoints:
                    self._envoyer_suivant()
                    return
                if self.plan["Q"] == self.plan["P"]:
                    self._action_finie(t, pose)
                    return
                self.phase = "approche"
                self.exclusions = set(self.plan["ids"]) if self.plan["type"] == "prendre" else set()
                self._envoyer(self.plan["P"], TOL_ACTION)
            elif self.phase == "approche":
                self.phase, self.t_action = "action", t + TEMPS_ACTION_S
                a = self._action()
                if a.type == "prendre":
                    self.monde.prendre(a.emplacement, self.plan["ids"], pose)
                    self.exclusions = set()
                else:
                    self.exclusions = set(self.monde.poser(a.emplacement, pose, self.plan["ids"]))
                self.note(f"{a.titre} : {'pris' if a.type == 'prendre' else 'posé'} "
                          f"({len(self.plan['ids'])} pierre{'s' if len(self.plan['ids']) > 1 else ''})", t)
            elif self.phase == "recul":
                self.exclusions = set()
                self._action_finie(t, pose)

    def _apres_action(self, t, pose):
        with self.verrou:
            if self.plan and self.plan.get("type") == "basculer":
                self._action_finie(t, pose)
                return
            self.phase = "recul"
            self._envoyer(self.plan["Q"], TOL_ARRIVEE)

    def _action_finie(self, t, pose):
        a = self._action()
        if a is not None and a.type == "retour":
            self._finir(t, pose, "de retour dans la salle du trône")
            return
        if self.mode == "clic":
            self._fin_clic("arrivé")
            return
        self.i_action += 1
        self.plan, self.cible, self.phase = None, None, "calcul"

    def _abandonner(self, t, raison):
        self.note(f"abandon : {raison}", t)
        if self.mode == "clic":
            self._fin_clic(raison)
            return
        self.i_action += 1
        self.plan, self.cible, self.phase, self.t_bloque = None, None, "calcul", None

    def _attendre(self, t, raison):
        if self.t_bloque is None:
            self.t_bloque = t
            self.note(raison, t)
        if t - self.t_bloque > ABANDON_S:
            self._abandonner(t, f"bloqué depuis {ABANDON_S:.0f} s")
            return
        self.statut = raison
        self.phase, self.t_action = "attente", t + REESSAI_S

    def _fin_clic(self, raison):
        self.cond.arreter_match() if raison != "arrivé" else None
        self.statut = f"clic : {raison}"
        self.etat = self.etat_avant_clic or "pret"
        self.mode = "match" if self.etat in ("pause", "finie") and self.t0 is not None else None
        self.phase = "calcul" if self.etat == "pause" else None
        self.actions_clic = None
        if self.mode == "match":
            self.actions = strategie(self.monde.couleur, self.actions_modele)
        self.cible, self.plan, self.waypoints, self.exclusions = None, None, [], set()

    def _finir(self, t, pose, raison):
        self.cond.arreter_match()
        self.etat, self.phase, self.cible = "finie", None, None
        self.t_fin = t
        self.score_final = self.monde.score(pose)
        self.statut = f"partie finie ({raison}) : {self.score_final['total']} points"
        self.note(self.statut, t)

    def _temps_retour(self, pose):
        """Temps estimé pour rentrer (10 points) : la moitié de la vitesse max
        en moyenne, plus 5 s (demi-tour, accélérations, calcul)."""
        x0, y0, x1, y1 = T.salle_du_trone(self.monde.couleur)
        d = math.hypot((x0 + x1) / 2 - pose[0], (y0 + y1) / 2 - pose[1])
        v = self.cond.vitesse_max() if hasattr(self.cond, "vitesse_max") else 400.0
        return d / max(50.0, 0.5 * v) + 5.0

    def _forcer_retour(self, t):
        self.retour_force = True
        self.cond.arreter_match()
        self.actions = self.actions[:self.i_action] + [Action("retour", titre="Retour dans la salle du trône")]
        self.plan, self.cible, self.phase = None, None, "calcul"
        self.note("plus beaucoup de temps : retour dans la salle du trône", t)

    def _chemin_bloque(self, pose):
        """Vrai si l'adversaire s'est mis sur ce qui reste du chemin."""
        adv = self.monde.adversaire
        if adv is None:
            return False
        marge = (self.monde.marges["adversaire"] + self.monde.marges["arret_adversaire"]) / 2
        if self.marge_adv_plan is not None:
            marge = min(marge, self.marge_adv_plan - 15.0)
        a = adv.gonfle(marge)
        reste = [pose] + ([self.cible[1]] if self.cible else []) + self.waypoints
        rayon = max(r.rayon() + math.hypot(r.cx, r.cy) for r in self.monde.empreinte_robot())
        for p0, p1 in zip(reste, reste[1:]):
            d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            # loin de ce tronçon : inutile de regarder en détail
            if _distance_point_segment(adv.cx, adv.cy, p0, p1) > rayon + a.rayon():
                continue
            n = max(1, int(d / 25.0), int(abs(ecart_cap(p1[2], p0[2])) / 3.0))
            for i in range(n + 1):
                q = interpoler(p0, p1, i / n)
                if any(chevauchent(r, a) for r in self.monde.empreinte(q)):
                    return True
        return False

    def bilan(self):
        """Ce qui s'est passé (écrit dans donnees/pilotage/partie.json)."""
        with self.verrou:
            pose = self.cond.pose_actuelle()
            return {"couleur": self.monde.couleur, "etat": self.etat, "statut": self.statut,
                    "score": self.score_final or self.monde.score(pose),
                    "evenements": list(self.historique),
                    "pierres": self.monde.instantane()["pierres"]}

    # ======================================================= pour la page
    def instantane(self, t=None):
        t = time.monotonic() if t is None else t
        with self.verrou:
            pose = self.cond.pose_actuelle()
            m = self.monde.instantane()
            # Le retour dans la salle du trône ne compte qu'à la fin.
            score = self.score_final or self.monde.score(None)
            ecoule = None if self.t0 is None else ((self.t_fin or t) - self.t0)
            a = self._action() if self.etat == "en_cours" else None
            chemin = []
            if self.etat == "en_cours" and pose is not None:
                chemin = [list(pose[:2])] + ([list(self.cible[1][:2])] if self.cible else []) + \
                         [list(p[:2]) for p in self.waypoints]
            m.update({
                "etat": self.etat, "mode": self.mode, "phase": self.phase, "statut": self.statut,
                "action": None if a is None else a.titre,
                "numero_action": self.i_action + 1 if self.mode == "match" else None,
                "nombre_actions": len(self.actions) if self.mode == "match" else None,
                "temps_s": ecoule, "duree_match_s": self.duree_match,
                "score": score, "chemin": chemin,
                "cible_action": None if not self.plan or "P" not in self.plan else list(self.plan["P"]),
                "hitbox": [] if pose is None else [[r.cx, r.cy, r.long, r.larg, r.cap] for r in self.monde.empreinte(pose)],
                "evenements": list(self.evenements), "garde": self.garde_info,
            })
            return m


def _distance_point_segment(x, y, p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    n = dx * dx + dy * dy
    k = 0.0 if n < 1e-9 else max(0.0, min(1.0, ((x - p0[0]) * dx + (y - p0[1]) * dy) / n))
    return math.hypot(x - (p0[0] + k * dx), y - (p0[1] + k * dy))


class ConducteurIdeal:
    """Pilote parfait, pour les essais : le robot va droit sur la cible à
    vitesse constante (translation puis rotation, comme le vrai quand le
    chemin ne mélange pas les deux) et arrive exactement."""

    def __init__(self, pose, vitesse=600.0, vitesse_rot=2.0):
        self.pose = tuple(pose)
        self.v, self.w = vitesse, vitesse_rot
        self.numero, self.arrive, self.annule = 0, 0, 0
        self.cible = None
        self.trace = [self.pose]

    def pose_actuelle(self):
        return self.pose

    def vitesse_max(self):
        return self.v

    def aller(self, x, y, cap, tol_mm=5.0, tol_deg=2.0):
        self.numero += 1
        self.cible = (x, y, cap)
        return self.numero

    def etat_cible(self, numero):
        if self.annule >= numero:
            return "annule"
        return "arrive" if self.arrive >= numero else "en_route"

    def arreter_match(self):
        self.cible = None
        self.annule = self.numero

    def avancer(self, dt):
        if self.cible is None:
            return
        x, y, cap = self.pose
        cx, cy, ccap = self.cible
        d = math.hypot(cx - x, cy - y)
        pas = self.v * dt
        if d > 1e-6:
            k = min(1.0, pas / d)
            x, y = x + k * (cx - x), y + k * (cy - y)
        e = ecart_cap(ccap, cap)
        r = math.degrees(self.w * dt)
        cap = (cap + max(-r, min(r, e))) % 360.0
        self.pose = (x, y, cap)
        self.trace.append(self.pose)
        if math.hypot(cx - x, cy - y) < 1e-6 and abs(ecart_cap(ccap, cap)) < 1e-6:
            self.pose = (cx, cy, ccap % 360.0)
            self.arrive = self.numero
            self.cible = None


class ConducteurRealiste(ConducteurIdeal):
    """Comme le vrai robot, sans les caméras : le régulateur de piloter.py
    (AllerAuPoint), les rampes de l'Arduino (RobotSimule) et la garde à
    chaque consigne. Il accélère, freine et s'arrête à chaque coin."""

    def __init__(self, pose, vitesse=600.0, garde=None, t=0.0):
        super().__init__(pose, vitesse)
        self.regulateur = AllerAuPoint(v_max=vitesse)
        self.robot = RobotSimule(pose, glissement=(0.0, 0.0, 0.0), bruit=0.0)
        self.robot.t = t
        self.garde, self.evitements = garde, 0

    def aller(self, x, y, cap, tol_mm=5.0, tol_deg=2.0):
        self.regulateur.tol_mm, self.regulateur.tol_deg = tol_mm, tol_deg
        self.regulateur.reinitialiser()
        return super().aller(x, y, cap)

    def arreter_match(self):
        super().arreter_match()
        self.regulateur.reinitialiser()
        self.robot.arreter()

    def avancer(self, dt, t=None):
        t = self.robot.t + dt if t is None else t
        if self.cible is not None:
            commande, arrive = self.regulateur.consigne(self.pose, self.cible, dt)
            if arrive:
                self.arrive, self.cible = self.numero, None
                self.regulateur.reinitialiser()
                self.robot.arreter()
            else:
                if self.garde is not None and not self.garde(self.pose, commande, t)[0]:
                    self.evitements += 1
                    self.regulateur.reinitialiser()
                    commande = (0.0, 0.0, 0.0)
                self.robot.envoyer(*commande)
        self.robot.avancer(t)
        self.pose = self.robot.pose_vraie
        self.trace.append(self.pose)
