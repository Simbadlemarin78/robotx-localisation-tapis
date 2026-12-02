"""
Déroulement d'une partie simulée : choisit les actions, calcule les chemins,
envoie les cibles une à une au pilote, prend et pose les pierres virtuelles,
évite le robot adverse virtuel.

Le pilote (scripts/piloter.py, ou ConducteurIdeal / ConducteurRealiste pour
les essais) doit offrir :
  pose_actuelle() -> (x, y, cap) ou None
  aller(x, y, cap, tol_mm, tol_deg) -> numéro de la cible
  etat_cible(numero) -> "en_route" | "arrive" | "annule"
  arreter_match()
  vitesse_max() -> mm/s (facultatif)

Chaque action se fait en 4 temps :
  trajet   : chemin calculé jusqu'à la pose d'approche (Q), à `marge` des pierres ;
  approche : ligne droite de Q à la pose de l'action (P), au contact des
             pierres visées (les ignorer est permis, en toucher d'autres non) ;
  action   : prendre / poser / basculer (0,6 s, le temps des ventouses) ;
  recul    : retour en ligne droite à Q.

Quelle action ? (_decider, corrigé le 02/12/2026 après les matchs de Jean au
simulateur.) Le plan prévu (jeu/strategie.py) d'abord. S'il ne passe pas
maintenant, le robot choisit lui-même la meilleure action possible : points
gagnés par seconde, moins les points que l'action ferait perdre (une pile
posée peut condamner une zone voisine). Avant de prendre une pile, il
vérifie qu'il pourra encore la poser ; avant de poser, qu'il pourra encore
rentrer. Un adversaire immobile depuis 2 s est traité comme un obstacle
durable, un adversaire qui bouge comme un gêneur de passage. À 100 s tout
s'arrête ; le robot rentre juste avant (10 points), en comptant le vrai chemin.

La garde (mouvement_autorise), appelée 50 fois par seconde par le pilote
avant chaque consigne, arrête le robot si, en continuant ainsi, il
toucherait une pierre ou s'approcherait trop de l'adversaire (évitement
obligatoire au règlement).

simulateur/moteur.js est la traduction de ce fichier pour la page en ligne :
tout changement ici doit y être reporté (python -m simulateur.verifier).
"""

import math
import threading
import time

from tapis.pilotage import AllerAuPoint, RobotSimule, integrer

from . import table2027 as T
from .geometrie import chevauchent, dans_rectangle_axes, distance_rects, vers_table
from .monde import Monde, charger_config
from .planificateur import BORD_CENTRE_MM, Planificateur, ecart_cap, interpoler
from .strategie import (COTES, NOM_EMPLACEMENT, Action, _pierre_came, couplage, dans_cour, distance_table,
                        pose_approche, poses_action, strategie, zones_libres)

DUREE_MATCH_S = 100.0          # règlement : tout s'arrête ; 0 = sans limite (essais seulement)
TEMPS_ACTION_S = 0.6           # ventouses qui aspirent ou relâchent
TEMPS_BASCULE_S = 1.0          # quart de tour de la came
REESSAI_S = 0.5                # rien de possible : nouvel essai
TOL_PASSAGE = (15.0, 3.0)      # mm, degrés : coins du chemin
TOL_ARRIVEE = (8.0, 2.0)       # pose d'approche
TOL_ACTION = (5.0, 2.0)        # pose où l'on prend / pose
T_GESTE, T_POSE = 5.0, 9.0     # s : approche + prendre ou poser + recul ; une pose, trajet compris
MARGE_POSE = 8.0               # mm de jeu exigés pour dire qu'une pose reste possible (impasses)
ADV_FIXE_S = 2.0               # adversaire immobile depuis ce temps : obstacle durable
PATIENCE_S = 8.0               # sans rien d'autre de possible : accepter une action qui fait perdre des points
COTES_CAME = ("gauche", "centre", "droite")


def _retour(titre="Retour dans la salle du trône"):
    return Action("retour", titre=titre)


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
        self.memo = {}                     # poses possibles déjà calculées (par état des pierres)
        self._reinitialiser_etat()

    # =========================================================== état
    def _reinitialiser_etat(self):
        self.etat = "pret"                 # pret | en_cours | pause | finie
        self.mode = None                   # match | clic
        self.nominal = []                  # le plan prévu : actions qui restent
        self.a = None                      # action en cours
        self.devie = False                 # l'action en cours n'est pas celle du plan prévu
        self.deja_devie = False            # le robot a quitté le plan prévu au moins une fois
        self.phase = None                  # calcul | trajet | approche | action | recul | attente
        self.plan = None                   # dict : P, Q, ids, chemin
        self.waypoints = []                # coins restants du chemin
        self.cible = None                  # cible envoyée au pilote : (numero, pose)
        self.exclusions = set()            # pierres que la garde ignore (approche, recul)
        self.t0 = None
        self.t_fin = None
        self.t_action = 0.0
        self.t_retour = -9.0               # dernier essai de retour
        self.t_chemin = -9.0               # dernier calcul du vrai chemin de retour
        self.detour = 0.0                  # s de plus que la ligne droite pour rentrer
        self.t_rien = None                 # depuis quand rien n'est possible
        self.t_verif = -9.0
        self.attente_notee = False
        self.adv_ref = None                # (x, y, cap, t) : où l'adversaire s'est arrêté
        self.adv_fixe = False              # immobile depuis ADV_FIXE_S
        self.etat_avant_clic = None
        self.evenements = []
        self.historique = []
        self.statut = "partie prête : place le robot dans la salle du trône puis « Démarrer »"
        self.garde_info = None
        self.score_final = None
        self.echec = None                  # (signature, instant) : rien n'était possible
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
            # Le retour n'est pas dans la liste : il se décide à l'horloge.
            self.nominal = [a for a in strategie(self.monde.couleur, self.actions_modele) if a.type != "retour"]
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
            caps = [float(cap)] if cap is not None else [pose[2]] + [k * 45.0 for k in range(8)]
            self.a = Action("aller", titre="Aller au point cliqué",
                            pose=[(float(x), float(y), c % 360.0) for c in caps])
            self.etat, self.phase = "en_cours", "calcul"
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

    def reste(self, t):
        """Secondes avant la fin du match (très grand s'il n'y a pas de limite)."""
        return self.duree_match - (t - self.t0) if self.duree_match and self.mode == "match" else 1e9

    def tick(self, t):
        pose = self.cond.pose_actuelle()
        if pose is None:
            return
        with self.verrou:
            self.monde.poses_portees(pose)
            if self.etat != "en_cours":
                return
            if self.reste(t) <= 0:
                self._finir(t, pose, f"fin des {self.duree_match:.0f} s")
                return
            adv, r = self.monde.adversaire, self.adv_ref
            if adv is None:
                self.adv_ref, self.adv_fixe = None, False
            else:
                if r is None or math.hypot(adv.cx - r[0], adv.cy - r[1]) > 40.0 or abs(ecart_cap(adv.cap, r[2])) > 8.0:
                    self.adv_ref = (adv.cx, adv.cy, adv.cap, t)
                self.adv_fixe = t - self.adv_ref[3] >= ADV_FIXE_S
            phase = self.phase
        # Il faut rentrer : on interrompt un trajet ou un recul, jamais une prise ou une pose en cours.
        if (self.mode == "match" and phase in ("trajet", "recul") and self.a.type != "retour"
                and self.reste(t) <= self._temps_retour(pose, t) and t - self.t_retour > 1.0):
            with self.verrou:
                if phase == "recul" and self.nominal and self.nominal[0] is self.a:
                    self.nominal.pop(0)          # le geste est fait : seul le recul est écourté
                phase = self.phase = "calcul"
        if phase == "calcul":
            self._decider(t, pose)
        elif phase in ("trajet", "approche", "recul"):
            self._suivre(t, pose)
        elif phase == "action" and t >= self.t_action:
            self._apres_action(t, pose)
        elif phase == "attente" and t >= self.t_action:
            self.phase = "calcul"

    # ================================================ outils de décision
    def _vmax(self):
        return self.cond.vitesse_max() if hasattr(self.cond, "vitesse_max") else 400.0

    def _planifier(self, m, depart, buts, marge_adversaire):
        self.planif.monde = m
        return self.planif.planifier(depart, buts, marge_adversaire=marge_adversaire)

    def _lire(self, m):
        """Prépare les vérifications rapides du planificateur pour ce monde."""
        self.planif.lire(m, (m.signature(), None if m.adversaire is None else m.adversaire.cle()))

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
        droit = math.hypot((x0 + x1) / 2 - pose[0], (y0 + y1) / 2 - pose[1]) / v + 5.0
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

    # ------------------------------------------- quelle action maintenant ?
    def _decider(self, t, pose):
        with self.verrou:
            m = self.monde.copie()
            if self.cible is not None and self.cond.etat_cible(self.cible[0]) == "en_route":
                self.cond.arreter_match()
            self.cible = None
        if self.mode == "clic":
            if not self._essayer(t, pose, m, self.a):
                with self.verrou:
                    self._fin_clic("aucun chemin possible")
            return
        adv = m.adversaire
        sig = (None if adv is None else adv.cle(), m.signature(), round(pose[0] / 20), round(pose[1] / 20),
               round(pose[2] / 5))
        if self.echec is not None and self.echec[0] == sig and t < self.echec[1]:
            self.phase, self.t_action = "attente", t + REESSAI_S     # rien n'a bougé : inutile de recalculer
            return
        chez_soi = self._chez_soi(pose)
        if adv is not None and self._degager(t, pose, m):
            return
        if self.reste(t) <= self._temps_retour(pose, t):            # il est temps de rentrer (10 points)
            if chez_soi and self.reste(t) <= 12.0:
                self._finir(t, pose, "de retour dans la salle du trône")
                return
            if not chez_soi and t - self.t_retour > 1.0:
                self.t_retour = t
                if self._essayer(t, pose, m, _retour()):
                    return
        # Le plan prévu d'abord, sauf s'il fait perdre des points (une pile posée peut condamner
        # une zone) ; sinon la meilleure autre action. Celles qui coûtent : après 8 s sans rien d'autre.
        while self.nominal and not self._faisable(m, self.nominal[0]):
            self.nominal.pop(0)
        a = self.nominal[0] if self.nominal else None
        patient = self.t_rien is not None and t - self.t_rien > PATIENCE_S
        # Ce que vaut l'action prévue, si c'est une pose (les autres ne font rien perdre). Tant que
        # le robot n'a jamais quitté le plan prévu, son ordre est le bon : inutile de le vérifier.
        verifier = a is not None and a.type == "poser" and self.deja_devie
        nom = self._evaluer_pose(t, pose, m, a, len(m.portees(a.emplacement)) + 5 if a.pierre is None else 6) \
            if verifier else None
        temps = a is None or a.type != "prendre" or self.reste(t) > T_GESTE + T_POSE * (len(m.portees()) / 3 + 1)

        def prevu(sans_perte):
            if a is None or not temps:
                return False
            if verifier and (nom is None or (nom["perte"] != 0 if sans_perte else nom["gain"] <= nom["perte"])):
                return False
            return self._essayer(t, pose, m, a)

        if prevu(True):
            self.t_rien, self.devie = None, False
            return
        tous = self._choix(t, pose, m)
        liste = [c for c in tous if c["gain"] > c["perte"]][:12]
        for c in liste:
            if c["perte"] == 0 and self._essayer(t, pose, m, c["a"]):
                if a is not None and not self.devie:
                    self.note(f"« {a.titre} » ne passe pas maintenant : je fais autre chose", t)
                self.t_rien, self.devie, self.deja_devie = None, True, True
                return
        if patient:
            if prevu(False):
                self.t_rien, self.devie = None, False
                return
            for c in liste:
                if c["perte"] > 0 and self._essayer(t, pose, m, c["a"]):
                    self.t_rien, self.devie, self.deja_devie = None, True, True
                    return
        # Plus rien à porter ni à prendre (ou, sans limite de temps, plus rien de possible) : rentrer et finir.
        if a is None and not m.portees() and (not tous or not self.duree_match):
            if chez_soi:
                self._finir(t, pose, "de retour dans la salle du trône")
                return
            if self._essayer(t, pose, m, _retour()):
                return
        # Rien n'est possible pour l'instant : attendre 4 s sur place, puis aller attendre à la maison.
        if self.t_rien is None:
            self.t_rien = t
        if not chez_soi and t - self.t_rien > 4.0 and t - self.t_retour > 1.0:
            self.t_retour = t
            if self._essayer(t, pose, m, _retour("Rien de possible : j'attends dans la salle du trône")):
                return
        if not self.attente_notee:
            self.attente_notee = True
            self.note("aucune action possible : j'attends que l'adversaire bouge", t)
        self.statut = "Aucune action possible : j'attends que l'adversaire bouge"
        self.echec = (sig, t + 5.0)
        self.phase, self.t_action = "attente", t + REESSAI_S

    def _degager(self, t, pose, m):
        """L'adversaire est à moins de 5 cm : reculer de 16 cm dans la direction
        qui s'en éloigne le mieux sans rien toucher. Sans cela, aucun chemin
        ne peut partir d'ici."""
        adv = m.adversaire

        def ecart(q):
            return min(distance_rects(r, adv) for r in m.empreinte(q))

        d = ecart(pose)
        if d >= m.marges["arret_adversaire"]:
            return False
        base = math.degrees(math.atan2(pose[1] - adv.cy, pose[0] - adv.cx))
        self._lire(m)
        for da in (0, 30, -30, 60, -60, 90, -90):
            ang = math.radians(base + da)
            q = (pose[0] + 160.0 * math.cos(ang), pose[1] + 160.0 * math.sin(ang), pose[2])
            if not (BORD_CENTRE_MM <= q[0] <= T.TABLE_X - BORD_CENTRE_MM
                    and BORD_CENTRE_MM <= q[1] <= T.TABLE_Y - BORD_CENTRE_MM) or ecart(q) < d + 30.0:
                continue
            if not self.planif.troncon(pose, q, 0.0):
                continue
            with self.verrou:
                if self.etat != "en_cours":
                    return True
                self._lancer(Action("degager", titre="Je m'écarte de l'adversaire"))
                self.plan = {"P": q, "Q": q, "ids": [], "type": "degager", "chemin": [pose, q]}
                self.waypoints, self.marge_adv_plan, self.phase = [q], None, "trajet"
                self.note("l'adversaire est collé à moi : je m'écarte", t)
                self._envoyer_suivant()
            return True
        return False

    def _choix(self, t, pose, m):
        """Actions possibles, la plus rentable d'abord : points gagnés par
        seconde, moins les points qu'elle ferait perdre (une pile posée peut
        fermer l'accès à une autre zone). Liste de {a, gain, perte, taux}."""
        reste, v, out = self.reste(t), 0.55 * self._vmax(), []
        murs_l, tours_l = self._zones_libres(m)

        def trajet(poses):
            return self._trajet(poses, pose, v)

        def poser(a, points):
            c = self._evaluer_pose(t, pose, m, a, points)
            if c is not None:
                out.append(c)

        for e in ("avant",) + COTES:
            portees = m.portees(e)
            if not portees:
                continue
            if not portees[0].debout:
                for z in murs_l:
                    poser(Action("poser", e, z, titre=f"Mur {z} ({NOM_EMPLACEMENT[e]})"), len(portees) + 5)
            else:
                for c in COTES_CAME:
                    if _pierre_came(portees, c) is not None:
                        for z in tours_l:
                            poser(Action("poser", e, z, pierre=c, titre=f"Tour {z}"), 6)
        came = m.portees("avant")
        couchee = bool(came) and not came[0].debout
        piles = sum(1 for e in COTES if not m.emplacement_vide(e))
        t_poses = T_POSE * (piles + (3 if couchee else sum(1 for p in came if p.debout)))
        if couchee and m.peut_basculer() and tours_l:
            a = Action("basculer", "avant", titre="Quart de tour de la came")
            poses = self._poses(m, a)
            duree = (0.0 if dans_cour(m, pose) else (trajet(poses) if poses else 1e9)) + 1
            if duree + T_POSE < reste:
                out.append({"a": a, "gain": 6, "perte": 0, "taux": 6 / (duree + T_GESTE)})
        zones_mur, zones_tour = T.murs(m.couleur), T.tours(m.couleur)

        def prendre(e, gain, t_apres, lieux):
            for c, (x, y, _) in T.CARRIERES.items():
                a = Action("prendre", e, c, titre=f"Prendre {c.replace('_', ' ')} ({NOM_EMPLACEMENT[e]})")
                poses = self._poses(m, a)
                if not poses:
                    continue
                duree = trajet(poses) + T_GESTE + min(math.hypot(lx - x, ly - y) for lx, ly in lieux) / v + t_apres
                if duree + t_poses < reste:
                    out.append({"a": a, "gain": gain, "perte": 0, "taux": gain / duree})

        murs_sans_porte = [z for z in murs_l if z != "P"]
        if len(murs_sans_porte) > piles:
            for e in COTES:
                if m.emplacement_vide(e):
                    prendre(e, 8, T_GESTE, [(zones_mur[z].cx, zones_mur[z].cy) for z in murs_sans_porte])
        n = min(3, len(tours_l))
        if not came and n:
            prendre("avant", 6 * n, 1 + n * T_POSE, [zones_tour[z] for z in tours_l])
        return sorted(out, key=lambda c: -c["taux"])

    @staticmethod
    def _trajet(poses, pose, v):
        """Temps (s) pour rejoindre la plus proche de ces poses, à vol d'oiseau."""
        return min(math.hypot(o["P"][0] - pose[0], o["P"][1] - pose[1]) / v
                   + abs(math.radians(ecart_cap(o["P"][2], pose[2]))) for o in poses)

    def _evaluer_pose(self, t, pose, m, a, points):
        """Ce que vaut cette pose : {a, gain, perte, taux}, ou None si elle est impossible."""
        reste = self.reste(t)
        poses = self._poses(m, a)
        if not poses:
            return None
        duree = self._trajet(poses, pose, 0.55 * self._vmax()) + T_GESTE
        if duree > reste + 2:
            return None

        def plafond(x):
            return 8 * max(0, math.floor(x / T_POSE))

        m2 = m.copie()
        m2.poser(a.emplacement, poses[0]["P"], poses[0]["ids"])
        m2.poses_portees(pose)
        # Après cette pose : si plus rien de ce qui reste à bord ne peut être posé, c'est une impasse.
        apres = 0 if self._impasse(m2) else self._potentiel(m2)
        perte = max(0, min(self._potentiel(m), plafond(reste)) - points - min(apres, plafond(reste - duree)))
        return {"a": a, "gain": points, "perte": perte, "taux": (points - perte) / duree}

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
                    if _pierre_came(came, c) is not None and any(tout(Action("poser", "avant", z, pierre=c)) for z in tours_l):
                        return False
        return charge

    def _potentiel(self, m):
        """Points que le robot peut encore marquer avec ce qu'il porte, une seule
        chose par zone : chaque pile de côté dans une zone de mur (pas la
        porte, réservée à la fin), chaque pierre de la came sur une tour, à
        condition que les piles avant puissent partir (sinon la came ne peut
        pas tourner). Chaque chose est regardée seule : c'est un maximum."""
        cle = ("potentiel", m.signature(), None if not self.adv_fixe or m.adversaire is None else m.adversaire.cle())
        if cle in self.memo:
            return self.memo[cle]
        murs_l, tours_l = self._zones_libres(m)
        piles, devant, pierres = [], [], []

        def ok(seul, a):
            parts = seul.empreinte_robot()
            return any(not self._empeche(seul, parts, o) for o in self._poses(seul, a))

        for e in COTES:
            if m.emplacement_vide(e):
                continue
            seul = self._seul(m, e)
            zones = [z for z in murs_l if z != "P" and ok(seul, Action("poser", e, z))]
            piles.append(zones)
            if e.endswith("avant"):
                devant.append(zones)
        if m.portees("avant") and couplage(devant) == len(devant):
            seul = self._seul(m, "avant")
            for c in COTES_CAME:
                if _pierre_came(seul.portees("avant"), c) is not None:
                    pierres.append([z for z in tours_l if ok(seul, Action("poser", "avant", z, pierre=c))])
        self.memo[cle] = 8 * couplage(piles) + 6 * couplage(pierres)
        return self.memo[cle]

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
        l'adversaire : liste de {P, Q, ids}. Ne dépend pas de l'endroit où est
        le robot : gardé en mémoire."""
        cle = (m.signature(), a.type, a.emplacement, a.cible, a.pierre,
               tuple(a.pose) if a.type == "aller" else None)
        poses = self.memo.get(cle)
        if poses is None:
            poses = []
            if len(self.memo) > 20000:
                self.memo.clear()
            for P, ids in poses_action(m, a):
                Q = self._valable(m, a, P, ids)
                if Q is not None:
                    poses.append({"P": P, "Q": Q, "ids": list(ids)})
            self.memo[cle] = poses
        return poses

    def _valable(self, m, a, P, ids):
        """Cette pose est-elle possible (sans compter l'adversaire) ? Renvoie son point d'approche."""
        b = BORD_CENTRE_MM
        if not (b <= P[0] <= T.TABLE_X - b and b <= P[1] <= T.TABLE_Y - b):
            return None
        # La zone de la porte ferme le château : on n'y pose que de l'intérieur, pour pouvoir rentrer,
        # et seulement en dernier : une fois la porte fermée, le robot ne sort plus avec une pile.
        if a.type == "poser" and a.cible == "P" and ((P[0] if m.couleur == "jaune" else T.TABLE_X - P[0]) > 850.0
                                                     or len(m.portees()) > len(ids)):
            return None
        exclus = tuple(ids) if a.type == "prendre" else ()
        self._lire(m)
        if not self.planif.pose_libre(P, 0.0, exclus):
            return None
        if a.type not in ("prendre", "poser"):
            return P
        d0 = m.marges["approche"]
        for d in (d0, 0.75 * d0, 0.5 * d0):
            Q = pose_approche(m, P, a.emplacement, d)
            if self.planif.pose_libre(Q, m.marges["planification"]) and self.planif.troncon(Q, P, 0.0, exclus):
                return Q
        return None

    def _faisable(self, m, a):
        """L'action a-t-elle de quoi se faire (sans compter les chemins) ?"""
        if a.type == "prendre":
            return bool(m.carriere(a.cible)) and m.emplacement_vide(a.emplacement)
        if a.type == "poser":
            portees = m.portees(a.emplacement)
            murs_l, tours_l = self._zones_libres(m)
            if a.cible not in murs_l and a.cible not in tours_l:
                return False
            if a.pierre is not None:
                return _pierre_came(portees, a.pierre) is not None
            return bool(portees) and not any(p.debout for p in portees)
        if a.type == "basculer":
            return m.peut_basculer() and any(not p.debout for p in m.portees(a.emplacement))
        return True

    def _essayer(self, t, pose, m, a):
        """Cherche un chemin vers cette action et la lance. Faux si c'est impossible maintenant."""
        ma, adv = m.marges, m.adversaire
        if a.type == "basculer" and dans_cour(m, pose):
            with self.verrou:
                if self.etat != "en_cours":
                    return True
                self.monde.basculer(a.emplacement)
                self._lancer(a)
                self.note(a.titre, t)
                self.phase, self.t_action, self.plan = "action", t + TEMPS_BASCULE_S, {"type": "basculer"}
            return True
        ok = self._poses(m, a)
        if not ok:
            return False
        # Écart à l'adversaire : 70 mm si ça passe, sinon 52 mm (la garde freine à 50).
        ici = min(distance_rects(r, adv) for r in m.empreinte(pose)) if adv is not None else 0.0
        for g in ((ma["adversaire"], ma["arret_adversaire"] + 2.0) if adv is not None else (None,)):
            marge = None if g is None else min(g, max(ma["arret_adversaire"], ici - 10.0))
            self._lire(m)
            # Le geste lui-même (dernière ligne droite) ne doit pas frôler l'adversaire.
            bons = ok if marge is None else [
                o for o in ok if self.planif.troncon(o["Q"], o["P"], 0.0, tuple(o["ids"]) if a.type == "prendre" else (),
                                                     ma["arret_adversaire"])]
            chemin = self._planifier(m, pose, [o["Q"] for o in bons], marge) if bons else None
            if chemin is None:
                continue
            methode, o = self.planif.dernier_calcul.get("methode"), bons[chemin.indice]
            prevue = bool(self.nominal) and self.nominal[0] is a
            if a.type == "prendre" and not self._pourra_deposer(m, a, o, toujours=not prevue):
                return False
            if a.type == "poser" and not self._pourra_rentrer(m, a, o):
                return False
            with self.verrou:
                if self.etat != "en_cours":
                    return True
                self._lancer(a)
                self.marge_adv_plan = marge
                self.plan = {"P": o["P"], "Q": o["Q"], "ids": list(o["ids"]), "chemin": chemin, "type": a.type}
                self.waypoints, self.phase = list(chemin[1:]), "trajet"
                self.note(f"{a.titre} ({methode}, {chemin.longueur():.0f} mm)", t)
                self._envoyer_suivant()
            return True
        return False

    def _pourra_deposer(self, m, a, o, toujours=False):
        """Avant de prendre une pile : le robot, plus encombrant ensuite,
        pourra-t-il encore aller poser quelque chose ? Vérifié pour une pile
        du plan prévu seulement si l'adversaire est garé (sinon le plan est
        bon) ; toujours pour une pile que le robot choisit lui-même (château
        déjà fermé : il n'y entrerait plus avec une pile)."""
        if not toujours and (m.adversaire is None or not self.adv_fixe):
            return True
        arret = m.marges["arret_adversaire"]
        m2 = m.copie()
        m2.prendre(a.emplacement, o["ids"], o["P"])
        murs_l, tours_l = self._zones_libres(m2)
        buts = []

        def ajouter(b):
            for q in self._poses(m2, b):
                self._lire(m2)
                if self.planif.troncon(q["Q"], q["P"], 0.0, (), arret):
                    buts.append(q["Q"])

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
            if _pierre_came(came, c) is not None:
                for z in tours_l:
                    ajouter(Action("poser", "avant", z, pierre=c))
        return bool(buts) and self._planifier(m2, o["Q"], buts, None if m2.adversaire is None else arret + 2.0) is not None

    def _pourra_rentrer(self, m, a, o):
        """Avant de poser : une fois cette pile posée, le robot pourra-t-il
        encore rentrer dans la salle du trône ? (Seulement quand l'adversaire
        est garé à moins de 900 mm de notre porte : c'est là qu'il peut nous
        enfermer dehors.)"""
        adv, porte = m.adversaire, T.murs(m.couleur)["P"]
        if adv is None or not self.adv_fixe or math.hypot(adv.cx - porte.cx, adv.cy - porte.cy) > 900.0:
            return True
        m2 = m.copie()
        m2.poser(a.emplacement, o["P"], o["ids"])
        m2.poses_portees(o["Q"])
        if self._chez_soi(o["Q"]):
            return True
        buts = [q["Q"] for q in self._poses(m2, _retour())]
        return bool(buts) and self._planifier(m2, o["Q"], buts, m.marges["arret_adversaire"] + 2.0) is not None

    def _lancer(self, a):
        self.a, self.statut = a, a.titre
        self.echec, self.attente_notee = None, False
        self.exclusions, self.t_garde, self.garde_info = set(), None, None

    # ------------------------------------------------------- exécution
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
            etat, a = self.cond.etat_cible(self.cible[0]), self.a
            if etat == "annule":
                if self.mode == "clic":
                    self._fin_clic("annulé")
                else:
                    self.etat, self.statut = "pause", "pause (STOP)"
                    self.note("STOP : partie en pause")
                return
            if self.phase == "trajet" and a.type != "degager" and self._chemin_bloque(pose):
                self.cond.arreter_match()
                self.cible = None
                self.note("l'adversaire coupe mon chemin : je cherche un autre passage", t)
                self.phase = "calcul"
                return
            verifier = (self.phase == "trajet" and a.type == "prendre" and self.monde.adversaire is not None
                        and self.adv_fixe and t - self.t_verif >= 1.0)
            if verifier:
                self.t_verif = t
                m = self.monde.copie()
        if verifier and not self._pourra_deposer(m, a, self.plan):
            # L'adversaire s'est garé : prendre cette pile n'est plus une bonne idée.
            self.note(f"je renonce à « {a.titre} » : je ne pourrais plus rien poser ensuite", t)
            self.phase = "calcul"
            return
        with self.verrou:
            if self.garde_info and etat == "en_route":
                self.statut = f"{a.titre} : évitement ({self.garde_info})"
                if self.t_garde is None:
                    self.t_garde = t
                if self.phase == "trajet" and t - self.t_garde > 1.5:
                    # La garde le retient depuis un moment : chercher un autre chemin.
                    self.cond.arreter_match()
                    self.cible, self.t_garde, self.garde_info = None, None, None
                    self.phase = "calcul"
                    return
            else:
                self.t_garde = None
                if etat == "en_route":
                    self.statut = a.titre
            if etat != "arrive":
                return
            if self.phase == "trajet":
                if self.waypoints:
                    self._envoyer_suivant()
                    return
                if a.type == "basculer":
                    self.monde.basculer(a.emplacement)
                    self.note(a.titre, t)
                    self.phase, self.t_action, self.plan = "action", t + TEMPS_BASCULE_S, {"type": "basculer"}
                    return
                if self.plan["Q"] == self.plan["P"]:
                    self._action_finie(t, pose)
                    return
                self.phase = "approche"
                self.exclusions = set(self.plan["ids"]) if self.plan["type"] == "prendre" else set()
                self._envoyer(self.plan["P"], TOL_ACTION)
            elif self.phase == "approche":
                self.phase, self.t_action = "action", t + TEMPS_ACTION_S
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
        a = self.a
        if self.mode == "clic":
            self._fin_clic("arrivé")
            return
        # Rentré : c'est fini s'il reste peu de temps ou plus rien à faire ; sinon il attend là une occasion.
        if a is not None and a.type == "retour" and (
                self.reste(t) <= 12.0 or (not self.monde.portees() and (not self.duree_match or not any(
                    c["gain"] > c["perte"] for c in self._choix(t, pose, self.monde.copie()))))):
            self._finir(t, pose, "de retour dans la salle du trône")
            return
        if self.nominal and self.nominal[0] is a:
            self.nominal.pop(0)
        self.plan, self.cible, self.a, self.phase = None, None, None, "calcul"

    def _fin_clic(self, raison):
        if raison != "arrivé":
            self.cond.arreter_match()
        self.statut = f"clic : {raison}"
        self.etat = self.etat_avant_clic or "pret"
        self.mode = "match" if self.etat in ("pause", "finie") and self.t0 is not None else None
        self.phase = "calcul" if self.etat == "pause" else None
        self.cible, self.plan, self.waypoints, self.exclusions, self.a = None, None, [], set(), None

    def _finir(self, t, pose, raison):
        self.cond.arreter_match()
        self.etat, self.phase, self.cible = "finie", None, None
        self.t_fin = t
        self.score_final = self.monde.score(pose)
        self.statut = f"partie finie ({raison}) : {self.score_final['total']} points"
        self.note(self.statut, t)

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
            a = self.a if self.etat == "en_cours" else None
            chemin = []
            if self.etat == "en_cours" and pose is not None:
                chemin = [list(pose[:2])] + ([list(self.cible[1][:2])] if self.cible else []) + \
                         [list(p[:2]) for p in self.waypoints]
            m.update({
                "etat": self.etat, "mode": self.mode, "phase": self.phase, "statut": self.statut,
                "action": None if a is None else a.titre,
                "plan_prevu": not self.devie,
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
