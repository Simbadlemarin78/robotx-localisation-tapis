"""
Flux d'images de la caméra : rpicam-vid envoie les images brutes (YUV420)
dans un tuyau, un fil d'exécution les lit sans arrêt et ne garde que la plus
récente (pas de retard qui s'accumule). Partagé par la localisation en
direct, le pilotage et l'enregistrement de la calibration.

Heure de chaque image : celle de la PRISE DE VUE, donnée par le capteur
(SensorTimestamp de libcamera), et plus l'heure de réception par Python.
rpicam-vid écrit les métadonnées de chaque image (--metadata) dans un
second tuyau, juste après l'image ; on y lit SensorTimestamp. L'image n et
le bloc de métadonnées n vont ensemble (appariement par numéro : une
métadonnée en retard ne décale jamais les suivantes).
Pourquoi : l'image arrive 20 à 100 ms après la prise de vue (lecture du
capteur, traitement, transfert de 1,1 Mo dans le tuyau), et ce délai varie
avec la charge du processeur : quand les deux localisations tournent, le fil
qui lit le tuyau attend son tour (verrou global de Python). Datée à la
réception, une image prise pendant que le robot roule à 300 mm/s le place
jusqu'à 30 mm en arrière de là où on croit qu'il était.

Contrôles automatiques (rien à régler) :
  - l'horloge du capteur est comparée à time.monotonic() à la première image
    (CLOCK_MONOTONIC ou CLOCK_BOOTTIME selon les versions) ; une heure qui ne
    tombe pas 0 à 0,5 s avant la réception est refusée ;
  - si rpicam-vid refuse l'option --metadata (vieille version), il est
    relancé sans ;
  - sans heure du capteur, l'image est datée de sa réception moins
    retard_reception_s (20 ms).
L'attribut `horodatage` dit ce qui est utilisé : « capteur » ou « réception ».
"""

import os
import subprocess
import sys
import threading
import time
from collections import deque

import numpy as np

# Écart plausible entre la prise de vue et la réception par Python.
RETARD_PLAUSIBLE_S = (0.0, 0.5)
# Si l'heure du capteur manque, on garde l'heure de réception moins ce
# délai (essai 3 du 01/12/2026 : caméra en retard de ~0–20 ms sur l'odométrie
# à faible charge ; plus quand le processeur est occupé).
RETARD_RECEPTION_DEFAUT_S = 0.02
ATTENTE_METADONNEES_S = 0.05
PREVENIR_APRES = 5          # images sans heure du capteur avant de le dire


def horloges():
    """Pour chaque horloge possible du capteur : ce qu'il faut ajouter à une
    de ses heures pour la ramener à time.monotonic()."""
    m = time.monotonic()
    sortie = {}
    for nom in ("CLOCK_MONOTONIC", "CLOCK_BOOTTIME"):
        if hasattr(time, nom):
            sortie[nom] = m - time.clock_gettime(getattr(time, nom))
    return sortie or {"monotonic": 0.0}


def heures_metadonnees(f):
    """Lit les métadonnées texte de rpicam-vid (--metadata-format txt : des
    lignes « Nom=valeur », une ligne vide après chaque image) et donne, pour
    chaque image, SensorTimestamp en secondes (None s'il manque)."""
    heure, bloc = None, False
    for ligne in f:
        ligne = ligne.strip()
        if not ligne:
            if bloc:
                yield heure
            heure, bloc = None, False
            continue
        bloc = True
        if ligne.startswith(b"SensorTimestamp="):
            try:
                heure = int(ligne.split(b"=", 1)[1]) * 1e-9
            except ValueError:
                heure = None


class HorlogeCapteur:
    """Ramène les heures du capteur à time.monotonic(). L'horloge est choisie
    à la première image : celle qui place la prise de vue 0 à 0,5 s avant la
    réception."""

    def __init__(self, candidates=None):
        self.candidates = candidates        # {nom: décalage} ; None = horloges() à la première image
        self.decalage, self.nom = None, None

    def convertir(self, brut, t_reception):
        """Heure de prise de vue en time.monotonic(), ou None si pas plausible."""
        if brut is None:
            return None
        if self.decalage is None:
            for nom, d in (self.candidates or horloges()).items():
                if RETARD_PLAUSIBLE_S[0] <= t_reception - (brut + d) <= RETARD_PLAUSIBLE_S[1]:
                    self.decalage, self.nom = d, nom
                    break
            else:
                return None
        t = brut + self.decalage
        return t if RETARD_PLAUSIBLE_S[0] - 0.01 <= t_reception - t <= RETARD_PLAUSIBLE_S[1] else None


class Flux(threading.Thread):
    """Lit en continu les images YUV420 envoyées par une commande (rpicam-vid
    ou ffmpeg) et garde la plus récente. Seul le plan Y (niveaux de gris)
    est conservé. La largeur doit être un multiple de 64 avec rpicam-vid
    (sinon les lignes peuvent être complétées par des octets de remplissage).

    metadonnees : lire l'heure du capteur (None = oui si la commande est
    rpicam-vid, sous Linux) ; on ajoute alors --metadata à la commande."""

    def __init__(self, commande, largeur, hauteur, metadonnees=None, retard_reception_s=RETARD_RECEPTION_DEFAUT_S):
        super().__init__(daemon=True)
        self.largeur, self.hauteur = largeur, hauteur
        self.taille = largeur * hauteur * 3 // 2
        self.commande = list(commande)
        if metadonnees is None:
            metadonnees = bool(self.commande) and os.path.basename(self.commande[0]).startswith(
                ("rpicam-vid", "libcamera-vid"))
        self.metadonnees = bool(metadonnees) and sys.platform.startswith("linux")
        self.retard_reception_s = float(retard_reception_s)
        self.cond = threading.Condition()
        self.image, self.t, self.numero = None, 0.0, 0
        self.t_reception = 0.0
        self.fini = False
        self.horodatage = "réception"
        self.retards = deque(maxlen=200)      # réception − prise de vue (s), pour le diagnostic
        self.horloge = HorlogeCapteur()
        self._meta, self._n_meta = {}, 0      # numéro d'image -> heure capteur brute
        self._cond_meta = threading.Condition()
        self._lancer()

    # ------------------------------------------------------------ processus
    def _lancer(self):
        if self.metadonnees:
            r, w = os.pipe()
            cmd = self.commande + ["--metadata", f"/dev/fd/{w}", "--metadata-format", "txt"]
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, bufsize=0, pass_fds=(w,))
            os.close(w)
            threading.Thread(target=self._lire_meta, args=(os.fdopen(r, "rb"),), daemon=True).start()
        else:
            self.proc = subprocess.Popen(self.commande, stdout=subprocess.PIPE, bufsize=0)

    def _lire_meta(self, f):
        with f:
            for heure in heures_metadonnees(f):
                with self._cond_meta:
                    self._n_meta += 1
                    self._meta[self._n_meta] = heure
                    self._cond_meta.notify_all()

    def _heure_capteur(self, numero, t_reception):
        """Heure de prise de vue de l'image n° numero (comptée depuis 1), en
        time.monotonic(), ou None. Ses métadonnées sont écrites juste après
        elle : on les attend un court instant."""
        with self._cond_meta:
            self._cond_meta.wait_for(lambda: self._n_meta >= numero, timeout=ATTENTE_METADONNEES_S)
            brut = self._meta.pop(numero, None)
            for k in [k for k in self._meta if k < numero]:
                del self._meta[k]
        return self.horloge.convertir(brut, t_reception)

    # -------------------------------------------------------------- lecture
    def run(self):
        tampon = bytearray(self.taille)
        vue = memoryview(tampon)
        relance, sans_heure, lues = False, 0, 0
        try:
            while True:
                lu = 0
                while lu < self.taille:
                    n = self.proc.stdout.readinto(vue[lu:])
                    if not n:
                        break
                    lu += n
                if lu < self.taille:
                    # Fin du flux. Si rpicam-vid a refusé --metadata dès le départ : on relance sans.
                    if self.metadonnees and lues == 0 and not relance:
                        self.proc.wait()
                        print("rpicam-vid refuse --metadata : images datées à la réception "
                              f"(moins {self.retard_reception_s * 1000:.0f} ms).", file=sys.stderr, flush=True)
                        self.metadonnees, relance = False, True
                        self._lancer()
                        continue
                    return
                t_reception = time.monotonic()
                lues += 1
                t = self._heure_capteur(lues, t_reception) if self.metadonnees else None
                if t is None:
                    if self.metadonnees:
                        sans_heure += 1
                        if sans_heure == PREVENIR_APRES:
                            print(f"Caméra : {sans_heure} images sans heure du capteur valable, datées à "
                                  "la réception.", file=sys.stderr, flush=True)
                    t = t_reception - self.retard_reception_s
                    self.horodatage = "réception"
                else:
                    self.horodatage = "capteur"
                    self.retards.append(t_reception - t)
                y = np.frombuffer(tampon, np.uint8, self.largeur * self.hauteur)
                y = y.reshape(self.hauteur, self.largeur).copy()
                with self.cond:
                    self.image, self.t, self.numero = y, t, self.numero + 1
                    self.t_reception = t_reception
                    self.cond.notify_all()
        finally:
            with self.cond:
                self.fini = True
                self.cond.notify_all()

    def suivante(self, numero_vu, delai=2.0):
        """Attend une image plus récente que numero_vu ; None si le flux
        s'arrête. Renvoie (image, heure de prise de vue, numéro)."""
        with self.cond:
            self.cond.wait_for(lambda: self.numero > numero_vu or self.fini, timeout=delai)
            if self.numero > numero_vu:
                return self.image, self.t, self.numero
            return None

    def retard_median_s(self):
        """Réception − prise de vue, médiane des 200 dernières images (None sans heure capteur)."""
        r = sorted(self.retards)
        return r[len(r) // 2] if r else None

    def arreter(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def commande_rpicam(largeur, hauteur, images_par_seconde=30, mise_au_point=1.4, exposition_us=4000, camera=0):
    """Commande rpicam-vid : mise au point et temps de pose fixes, images brutes sur la sortie.
    camera : connecteur du Pi 5 (0 = CAM/DISP 0, 1 = CAM/DISP 1) ; `rpicam-hello --list-cameras` les liste.
    Flux y ajoute lui-même --metadata pour lire l'heure de prise de vue."""
    return ["rpicam-vid", "-n", "-t", "0", "--verbose", "0",     # pas une ligne par image dans le terminal
            "--camera", str(camera),
            "--mode", "2304:1296:10:P",             # pleine image, binning 2x2 (champ complet)
            "--width", str(largeur), "--height", str(hauteur),
            "--framerate", str(images_par_seconde),
            "--autofocus-mode", "manual", "--lens-position", str(mise_au_point),
            "--shutter", str(exposition_us),
            "--codec", "yuv420", "--flush", "-o", "-"]
