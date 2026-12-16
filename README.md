# Localisation par caméra sur le tapis — Robot'X, Eurobot 2027

Pose absolue du robot à chaque image : une caméra inclinée filme le tapis, on redresse l'image en vue de dessus et on apparie ses points caractéristiques avec ceux de l'image officielle du tapis.

**Origine de l'approche :** Ludovic (équipes Robotronik et Bidulab), présentée sur le Discord Eurobot en septembre–octobre 2026. Son dépôt n'a pas de licence : rien n'en est copié, tout est réimplémenté à partir de sa description et de ses mesures, citées dans `tapis/parametres.py`.

## Installation

- Raspberry Pi OS : `sudo apt install python3-opencv python3-numpy python3-pytest python3-serial poppler-utils`
- PC : `pip install -r requirements.txt` ; `poppler-utils` (pour `pdftoppm`) seulement pour refaire les cartes depuis le PDF ou utiliser `--pdf` (les cartes sont fournies dans `donnees/`)

AKAZE est dans `cv2` avec OpenCV 4, dans `cv2.xfeatures2d` avec OpenCV 5 (paquet contrib). Le code gère les deux.

## Conventions (à lire avant de toucher au code)

Tout est en mm et en degrés. Repère table du règlement (lu sur la grille officielle cachée dans `table.svg`) : origine en bas à gauche, côté jaune ; x vers la droite (0–3000) ; y vers le haut (0–2000) ; cap 0° vers +x, 90° vers +y, sens trigonométrique. Repère robot : X vers l'avant, Y vers la gauche. Le détail, y compris le demi-pixel, est dans `tapis/reperes.py`, et `tests/test_reperes.py` le vérifie sur des poses connues.

## Commandes de l'étape 1

Lancer toutes les commandes depuis ce dossier.

```bash
# 1a. Carte de référence depuis le PDF officiel (playmat.zip d'eurobot.org)
python -m scripts.etape1_preparer_carte --pdf chemin/vers/table_FINALE_1.0.pdf

# Tests des conventions (poses connues) : doit afficher « 36 passed »
python -m pytest -q tests

# 1b. 300 vues simulées propres, vraie pose dans le nom de fichier (~2 min)
python -m scripts.etape1_generer_vues --n 300

# 1c. Évaluation (estimation de départ bruitée ±100 mm / ±10°, 1 thread)
python -m scripts.etape1_evaluer
#     variantes : --seuil 0.001  --grille 2  --marge 0  --ajustement similitude
```

Les résultats sont écrits dans `donnees/resultats/etape1_<etiquette>.json` : le résumé et le détail image par image.

## Vidéo : calibrer la caméra sur le tapis, puis suivre le robot

```bash
# Le tapis sert de mire : focale, hauteur, inclinaison, roulis (2 à 4 tours)
python -m scripts.calibrer_sur_tapis --video sim.mkv --champ-vertical 48.8 --hauteur 350 --inclinaison 35 --tours 4

# Pose image par image -> suivi.mp4 (caméra + carte), poses.csv, trajectoire.png, resume.json
python -m scripts.localiser_video --video sim.mkv --champ-vertical 40.3 --hauteur 350 --inclinaison 30 \
    --pdf chemin/vers/table_FINALE_1.0.pdf --sortie donnees/suivi_video
```

Comparaison avec la vérité exportée par Blender (`frame,x,y,z,rot_x,rot_y,rot_z`, mètres, origine au centre de la table, frame 1 = image 0) :

```bash
python -m scripts.comparer_verite --poses donnees/suivi_video/poses.csv --verite camera_blender.csv \
    --carte donnees/suivi_video/trajectoire.png --sortie donnees/suivi_video
```

Export au format Blender (`frame,x,y,z,rot_x,rot_y,rot_z`), avec en option un trou comblé par un modèle de mouvement ajusté sur les mesures :

```bash
python -m scripts.localiser_video --video sim.mkv --champ-vertical 40.134 --hauteur 350 --inclinaison 30 --grille 2 --sortie donnees/suivi_2mm
python -m scripts.combler_trou_modele --poses donnees/suivi_2mm/poses.csv --debut-segment 0 --trou 82 108 --sortie donnees/suivi_2mm/poses_comblees.csv
python -m scripts.exporter_blender --poses donnees/suivi_2mm/poses_comblees.csv --hauteur 350 --inclinaison 30 --derniere-frame 98 --sortie solution.csv
```

Sans odométrie, la vidéo seule sert d'estimation de départ : la dernière pose est prolongée à vitesse constante. Après 0,5 s sans pose, on cherche dans toute la carte.

## Localisation en direct sur le Pi (caméra Raspberry Pi Camera Module 3)

```bash
hostname -I        # adresse du Pi, pour ouvrir la page web depuis un autre appareil
python3 -m scripts.localiser_direct --hauteur 350 --inclinaison 30 --pdf ../table_FINALE_1.0.pdf
```

Ouvrir `http://<adresse-du-pi>:8000` depuis un ordinateur ou un téléphone connecté au même réseau. La page montre l'image caméra avec les points reconnus, et la carte avec le robot et sa trajectoire. Le terminal affiche la pose deux fois par seconde. Ctrl+C arrête le script et écrit `donnees/direct/poses_direct.csv` et `resume_direct.json` (fréquence, temps de calcul, part de poses mesurées).

Options utiles :
- `--camera donnees/camera_calibree.json` : caméra calibrée au lieu des valeurs de la fiche ;
- `--depart X Y CAP` : pose de départ connue au lieu d'une recherche sur toute la carte ;
- `--taille 2304x1296` : images plus grandes (plus lent) ;
- `--exposition-us 4000 --mise-au-point 1.4` : temps de pose et mise au point fixes ;
- `--commande "ffmpeg -v error -re -i video.mp4 -f rawvideo -pix_fmt yuv420p -"` : test sans caméra, avec une vidéo jouée en temps réel (donner alors `--taille` de la vidéo).

## Mesurer le montage réel avec les tags ArUco du tapis

```bash
python -m scripts.mesurer_tags --video tapis1.mp4 --retourner --sortie donnees/tags.json
```

Donne la hauteur, l'inclinaison et le roulis réels de la caméra (médiane sur les images où un tag est bien visible), et une pose de référence pour chaque image avec un tag. `--retourner` : caméra montée à l'envers (image tournée de 180°), option aussi disponible dans `localiser_video` et `localiser_direct`.

## Piloter le robot depuis une page web (clic sur la carte → le robot y va)

Les caméras du robot sont décrites dans `config/cameras.json` : une caméra avant (connecteur 0, 120 mm devant le centre, regard vers l'avant) et une caméra arrière (connecteur 1, 120 mm derrière, regard vers l'arrière), toutes deux à 350 mm et 30°. Mets-y tes vraies mesures (`mesurer_tags`, caméra par caméra). `config/camera_avant_seule.json` : la même chose avec la seule caméra avant.

Sans matériel, sur ton ordinateur Windows (robot et caméras simulés, vraie localisation dans la boucle) :

```bash
python -m scripts.piloter --simulation --depart 300 1000 0
python -m scripts.piloter --simulation --depart 300 1000 0 --cameras config/camera_avant_seule.json --localisabilite donnees/localisabilite_avant/localisabilite.csv
```

puis ouvrir http://localhost:8000.

Sur le robot (Pi 5 + Arduino Uno + CNC Shield, `base_pilotee.ino` téléversé), avec `python3` :

```bash
rpicam-hello --list-cameras                              # les deux caméras doivent apparaître (0 et 1)
python3 -m scripts.tester_base --port /dev/ttyACM0       # d'abord : sens des roues, roues en l'air
python3 -m scripts.piloter --port /dev/ttyACM0 --depart 1500 1000 0 --vmax 150
```

puis ouvrir http://<adresse-du-pi>:8000 depuis l'ordinateur (même Wi-Fi).

Les cartes (`donnees/carte_*.png`) et les cartes de localisabilité pour `config/cameras.json` (`donnees/localisabilite/`) et pour la caméra avant seule (`donnees/localisabilite_avant/`) sont fournies. Si tes caméras sont montées autrement : modifie `config/cameras.json`, puis `python -m scripts.carte_localisabilite` (~2 min sur PC) et copie `donnees/localisabilite/` sur le Pi.

- Clic : le robot y va en ligne droite, dans n'importe quelle direction (en avant, en crabe, en diagonale), en tournant en même temps vers son cap d'arrivée. Il choisit le cap d'arrivée le plus proche de son cap actuel pour lequel au moins une caméra se localise.
- Clic glissé : il y va avec le cap du glissement (alerte orange si aucune caméra ne verra le tapis à ce cap).
- STOP : arrêt avec freinage (78 mm parcourus depuis 300 mm/s en simulation). « Couper les moteurs » : roues libres.
- Si aucune caméra ne donne de pose, le robot roule à l'estime (150 mm/s max, 400 mm et 90° au plus), puis tourne sur place pour qu'une caméra regarde le centre de la table.
- Si le programme du Pi s'arrête, l'Arduino freine seul au bout de 200 ms (135 mm parcourus depuis 300 mm/s) et coupe les moteurs au bout de 2 s.
- Chaque lancement écrit dans un dossier neuf, jamais écrasé : `donnees/pilotage/<date_heure>_<bleu|jaune|cibles>/` (par exemple `2026-12-07_09h12m05_bleu`, `--nom essai3` ajoute `_essai3`). Dès le départ : `infos.json` (options, version du code, calibration des caméras et des roues). À l'arrêt (Ctrl+C, fin de partie, terminal fermé ou SSH coupé) : `journal_pilotage.csv` (pose estimée, cible, consigne, état, 50 lignes/s), `journal_cameras.csv` (par tour de localisation : réussite et points de chaque caméra, pose fusionnée, écart entre caméras, temps de calcul), `arrivees.json`, `partie.json` (en partie) et en dernier `resume.json` (chiffres à relever). `--sortie DOSSIER` choisit le dossier ; s'il contient déjà un essai, les journaux vont dans `DOSSIER_<date_heure>` à côté.

Résultats en simulation (27/11/2026, 8 cibles enchaînées, même scénario) :

| | caméra avant seule | avant + arrière |
|---|---|---|
| tours de localisation avec une pose | 81 % | 100 % |
| temps perdu / à l'estime | 2,1 s / 5,2 s | 0 s / 0 s |
| écart estimation – vraie pose (médian / p95 / max) | 1,3 / 37 / 42 mm | 1,0 / 2,2 / 3,9 mm |
| arrivées (tolérance 5 mm) | 7 à 4,5–5,2 mm, 1 à 18,7 mm (cap aveugle) | 8 à 4,5–5,1 mm |
| calcul par tour (PC 2 cœurs, médiane) | 14 ms | 18 ms (caméras en parallèle) |

Carte de localisabilité (1824 poses) : caméra avant seule 60 % ; avant + arrière 94 %, 100 % à plus de 600 mm des bords ; les échecs restants sont des caps en diagonale (±45°, ±135°) dans les zones de départ. Fusion : avec un montage parfait, position 0,10 mm et cap 0,004° (médianes) contre 0,33 mm et 0,019° pour une caméra ; si une caméra est inclinée de 1° de plus que prévu, elle seule se trompe de 39 mm (médiane), la fusion de 13 mm, et l'« écart entre caméras » affiché sur la page monte à ~40 mm : c'est le signe qu'un montage est mal mesuré.

Mouvement en diagonale : le régulateur suit la ligne droite départ → cible (point visé 150 mm devant sur la ligne) ; écart maximal à la ligne sur les 8 trajets : 18,6 mm sans ce suivi, 6,2 mm avec (glissement simulé 4 % en avant, 10 % en crabe). L'Arduino plafonne la norme de la vitesse (600 mm/s, aussi en diagonale) et fait ses rampes sur le vecteur vitesse : un freinage depuis (500, 150) mm/s reste sur sa ligne au lieu de finir 50 mm à côté.

### Heure des images et filtre de Kalman (01/12/2026)

Symptôme sur le vrai robot : il dépassait sa cible puis reculait. Sur l'essai du 01/12 à 14h57, à 600 mm/s, il a dépassé 18 cibles sur 28, de 30 mm en moyenne, et a reculé jusqu'à 86 mm. Trois causes, corrigées ensemble :

1. **Images datées à leur réception.** Une image arrive 20 à 100 ms après sa prise de vue, et ce délai varie avec la charge du processeur. Datée à l'arrivée, elle place le robot en arrière de là où il était (30 mm à 300 mm/s). `tapis/flux.py` lit maintenant l'heure du capteur (SensorTimestamp, via `rpicam-vid --metadata`). Si rpicam-vid ne la donne pas, l'image est datée à la réception moins 20 ms et la page affiche « réception » en orange.
2. **Chaque pose caméra écrasait l'estimation.** En roulant, les caméras tremblent : ±0,5 mm à l'arrêt, mais ±4 à 7 mm à 100 mm/s sur l'essai 3 (vibrations). `tapis/kalman.py` est un filtre de Kalman étendu. Il pondère odométrie et caméras selon leur confiance : en roulant, on fait davantage confiance à l'odométrie, et à l'arrêt aux caméras. Il revient à l'instant de la prise de vue pour appliquer la correction, puis rejoue les vitesses reçues depuis. Il apprend aussi le glissement des roues (avance, crabe, rotation). Une mesure aberrante compte moins. Si les mesures aberrantes se suivent, le filtre suit les caméras (robot poussé).

3. **Rotation trop rapide en roulant vite.** Pour garder une vitesse fixe sur la table pendant qu'il tourne, le robot doit faire tourner sa vitesse dans son propre repère. Ça demande à l'Arduino une accélération de |v| × |w| (900 mm/s² à 600 mm/s et 1,5 rad/s), en plus du freinage, alors que sa rampe plafonne à 500 mm/s² : le robot ne freine plus à temps. `AllerAuPoint` limite maintenant |v| × |w| à 250 mm/s² : il tourne moins vite quand il roule vite et finit de tourner en ralentissant.

**Robot perdu (ajouté après l'essai réel de 16h41).** Si les caméras ne voient rien pendant 2 s à 500 mm/s en tournant, l'estimation peut s'éloigner de 300 mm et 50°. Toutes les poses caméra étaient alors refusées (saut de plus de 150 mm ou 20°), pour toujours : c'était déjà le cas avant le filtre. Désormais :
- après 1 s sans pose acceptée, chaque caméra cherche dans toute la carte ;
- deux poses refusées de suite qui s'accordent entre elles (le déplacement mesuré par les roues entre les deux est pris en compte) recalent l'estimation, si aucune pose n'a été acceptée depuis 0,5 s. Le terminal affiche « Recalé sur les caméras », et `resume.json` compte les recalages.

Le filtre redonne aussi la main aux caméras quand elles contredisent les roues plusieurs fois de suite (robot bloqué, moteurs sans courant). Il borne les facteurs de glissement : 0,8–1,25 en avance et en rotation, 0,6–1,25 en crabe, car le vrai robot a montré ~0,75 en crabe.

Banc d'essai, robot décalé de 300 mm et 50° en cours de route : avant, il ne retrouve plus 28 cibles sur 40 ; avec le recalage, il les atteint toutes (erreur finale médiane 5 mm).

**Perdu près d'un bord (essai réel de 17h33).** Arrivé à 160 mm du bord bas, près d'un coin, le robot a vu ses deux caméras ne presque plus rien reconnaître. Il s'est tourné vers le centre, puis a attendu indéfiniment. Désormais :
- après s'être tourné vers le centre, il y avance à 100 mm/s, à l'estime, sur 300 mm au plus, puis il attend ;
- tant qu'il est perdu, il cherche un tour sur deux autour de l'estimation (6 points suffisent) et l'autre tour dans toute la carte (20 exigés). À 17h33, la caméra arrière trouvait 10 à 13 points, que la recherche globale seule refusait.

`--sim-aveugle DEBUT FIN` rend les caméras simulées aveugles un moment, pour éprouver ce comportement : le robot perdu près du bord s'est rapproché de 300 mm du centre, puis a repris sa route dès que les caméras ont revu le tapis.

**Freinage prévu avec de la marge (après l'essai réel de 16h58).** Avec le filtre, à 375 mm/s, aucune cible n'est dépassée ; à 600 mm/s, 8 sur 11 le sont, jusqu'à 64 mm. En fin de trajet, la caméra révèle que le robot est 20 à 40 mm plus loin que ne le disent les roues, car le glissement change d'un trajet à l'autre. `AllerAuPoint` prévoit maintenant son freinage à 300 mm/s², alors que la consigne peut ralentir à 400 : la différence sert de réserve. Au banc, à 600 mm/s avec un glissement qui change à chaque trajet (`glissement_variable`), les cibles dépassées passent de 15 % (63 mm au plus) à 2 % (5 mm), pour des trajets 11 % plus longs, encore 9 % plus courts qu'avec l'ancien code.

`piloter` utilise le filtre par défaut. `--estimateur simple` revient à l'ancien estimateur. La page affiche l'heure utilisée pour chaque caméra (« capteur (45 ms) » = délai entre la prise de vue et la réception) et l'incertitude de la pose. `journal_cameras.csv` gagne des colonnes : écart entre mesure et prédiction, âge des images, heure utilisée, incertitude, facteurs de glissement appris.

Simulation réaliste, valeurs par défaut de `piloter --simulation` : images vieilles de 50 ms (`--sim-retard`), tours de 60 ms comme sur le Pi (`--sim-periode`), tremblement en roulant (`--sim-bruit`). `--sim-horodatage reception --estimateur simple` reproduit l'ancien comportement.

Banc d'essai sans images (`python -m scripts.banc_kalman`, 6 × 10 cibles, ~15 s). Conditions « dures » : retard 80 ms + jusqu'à 80 ms de plus quand le processeur est chargé, caméras en désaccord de 20 mm, ±3 mm à l'arrêt, 40 % d'échecs.

| | dépassement moyen / max | cibles dépassées de plus de 5 mm | recul max | erreur d'estimation en roulant (médiane / max) |
|---|---|---|---|---|
| ancien, 200 mm/s | 7,8 / 22 mm | 63 % | 18 mm | 20 / 99 mm |
| **nouveau, 200 mm/s** | **0,2 / 4,3 mm** | **0 %** | **0** | **3,4 / 18 mm** |
| ancien, 300 mm/s | 32 / 60 mm | 100 % | 58 mm | 20 / 100 mm |
| **nouveau, 300 mm/s** | **0,3 / 6,1 mm** | **2 %** | **0** | **4,6 / 29 mm** |

Aux vitesses de l'essai réel (600 mm/s), avec le retard mesuré sur le Pi (22 ms, + jusqu'à 50 ms sous charge), des caméras en désaccord de 15 mm et 45 % d'échecs : l'ancien dépasse toutes les cibles, de 64 mm en moyenne (218 au plus), et recule jusqu'à 290 mm. Le nouveau en dépasse 7 %, de 0,9 mm en moyenne (12 au plus), recule de 16 mm au plus, et ses trajets sont 24 % plus courts.

Il faut toutes les corrections. L'heure du capteur seule laisse des demi-tours devant la cible (0,9 par cible). Le filtre seul, avec l'heure de réception, dépasse encore (8,6 mm en moyenne). Sans apprentissage du glissement, le filtre s'arrête 12 mm trop court. Simulation complète avec images (10 cibles, retard de 100 ms) : l'ancien dépasse 4 cibles sur 10 (12 mm au plus) et fait 4 demi-tours ; le nouveau, aucun. L'erreur d'estimation en roulant passe de 18 à 2,5 mm (médiane).

Retard réel d'une caméra : `python -m scripts.mesurer_retard --essai donnees/calibration/essaiN --cameras config/cameras.json`. La méthode compare la trajectoire vue par la caméra à l'odométrie décalée (`tapis/retard.py`). Sur l'essai 3, enregistré avec l'heure de réception : rotation, caméra arrière, retard sur l'odométrie de 0 ± 20 ms. En translation, le résultat est illisible à cause des vibrations. Sur le Pi, robot immobile : 21 à 23 ms entre la prise de vue et la réception, pour les deux caméras (horloge CLOCK_MONOTONIC).

Analyser un essai (simulation ou vrai robot) : `python -m scripts.analyser_pilotage` (le dernier essai de `donnees/pilotage/`, ou `--dossier donnees/pilotage/<essai>`) donne, par cible, le dépassement, le recul, les demi-tours, l'erreur et la durée.

### Journaux des essais réels : rapatriement et tableau (07/12/2026)

Sur le PC (dossier `localisation_tapis`, PC sur le partage iPhone) :

```
python -m scripts.rapatrier_pi --surveiller
```

(ou double-clic sur `rapatrier_journaux.bat`). Toutes les 20 s, si le Pi répond, chaque essai terminé de `~/localisation_tapis/donnees/pilotage/` est copié dans `CodePi/retours_pi/<nom de l'essai>/` (un essai en cours attend sa fin ; un journal déjà sur le PC n'est pas recopié ; les rapports de calibration vont dans `retours_pi/calibrations/`). Puis le tableau est refait :

```
python -m scripts.tableau_essais
```

écrit `CodePi/retours_pi/tableau_essais.xlsx` (et `.csv`) : feuille « Essais », une ligne par essai (score, cibles atteintes, erreur à l'arrivée vue par les caméras robot arrêté, dépassements et reculs, durée des 50 derniers mm, vitesses et accélérations demandées, reconnaissance de chaque caméra, écart entre caméras, temps perdu et à l'estime, recalages, sauts de position, plus long trou sans pose, version du code et calibration) ; feuille « Versions », chaque version (code + calibration) comparée à la précédente du même type d'essai, « mieux » ou « moins bien » seulement si l'écart dépasse 2 fois son incertitude ; feuille « Arrivées », une ligne par cible ; feuille « Explications ». La version et la calibration des essais d'avant le 07/12 sont dans `CodePi/retours_pi/notes_essais.json`.

**Page des progrès** : `CodePi/retours_pi/progres_robot.html` (double-clic, aucun serveur ni internet), refaite avec le tableau, donc après chaque essai rapatrié. Un bouton par caractéristique (dépassement, erreur à l'arrivée, accélération max, reconnaissance des caméras, temps perdu...) affiche sa courbe, un point par essai dans l'ordre des dates, matchs et séries de cibles séparés (filtre Tous / Matchs / Cibles). Les versions (code + calibration) sont en bandes V1, V2... avec la valeur de chaque version et sa bande de ± 2 incertitudes, et au-dessus le verdict de la dernière version comparée à la précédente (même règle que la feuille « Versions »). La page se recharge seule toutes les 30 s : la laisser ouverte pendant une séance d'essais. Elle est écrite par `scripts/page_progres.py`.

La version du code vient de `~/localisation_tapis/VERSION.json` sur le Pi, écrit par `scripts/installer_sur_pi.py` à chaque installation (qui part maintenant de ce commit : plus besoin de `--base`).

## Partie simulée sur le vrai robot (02/12/2026)

La stratégie (quelles actions, dans quel ordre, pourquoi) : [jeu/README.md](jeu/README.md).
Jouer contre notre robot en ligne : [simulateur/README.md](simulateur/README.md).
À 100 s, le robot s'arrête là où il est.

Le vrai robot roule sur le vrai tapis ; les **30 pierres** et le **robot
adverse** sont **virtuels** : ils n'existent que dans le programme et sur la
carte de la page de pilotage, comme dans un simulateur. Le robot part de sa
salle du trône, va se placer devant les carrières, « prend » les piles (elles
se collent à lui sur la carte) et les transporte jusqu'au château, comme dans
la vidéo « Camelot, came et canon ». Seul sur la table, il construit tout le
château en deux voyages (4 murs, 4 tours, la porte : 79 points) et rentre
(10 points) : 89 points en 89,7 s en simulation.

Règles :
- une pierre est un obstacle infranchissable ; une pierre portée fait partie
  du robot (sa hitbox s'ajoute à la sienne) et ne traverse aucune autre pierre ;
- le robot adverse (violet) est infranchissable aussi ; on le déplace à la
  souris sur la carte (molette ou boutons ↺ ↻ pour le tourner) ;
- hitbox de notre robot : rectangle 230 x 340 mm (robot v2 « en H »), piles
  tenues aux emplacements du robot v2 (`config/jeu.json`, `jeu/monde.py`).

Comment le robot s'y prend : pour chaque action, il calcule les poses
possibles (souvent 2, ou 8 pour une tour), garde celles où rien ne se touche,
cherche le chemin le plus court (A* en x, y, cap), le suit en entier sans
s'arrêter dans les coins (il tourne en roulant), arrive en ligne droite sur les
100 ou 200 derniers mm, prend ou pose, et repart. Une **garde** vérifie chaque
consigne 50 fois par seconde avant de l'envoyer à l'Arduino : si le robot
allait toucher une pierre ou s'approcher à moins de 30 mm de l'adversaire, il
freine (évitement). Si l'adversaire coupe le chemin, le robot en cherche un
autre ; s'il bloque l'action, le robot fait une autre action de son plan ;
si rien n'est possible, il se rapproche, puis rentre attendre dans sa salle du
trône. Le détail des règles : [jeu/README.md](jeu/README.md).

[PC] Sans robot (caméras et robot simulés), puis http://localhost:8000 :
```
python -m scripts.piloter --simulation --depart 250 1000 0 --jeu jaune --vmax 600
```
Une seule simulation à la fois (une seconde sur le même port s'arrête avec un message), PC branché et au calme. Le PC, qui dessine aussi les images des caméras, ne localise que 3 fois par seconde (15 sur le Pi) : depuis le 09/12/2026, le robot simulé ne se croit « à l'estime » (150 mm/s au plus) que si les poses manquent depuis aussi longtemps que sur le Pi, le décalage est affiché au lancement et noté dans `resume.json` (`decalage_sim_s`). Avant, il roulait à l'estime 66 s par match, quelles que soient la vitesse et l'accélération réglées (même match jaune à 1 000 mm/s² : 60 points rentré à 96 s avant, 89 points rentré à 81 s après).

[PC] Partie en accéléré, sans caméra (vérifie qu'aucune pierre ne se touche, dessine `donnees/jeu/partie_jaune.png`) :
```
python -m scripts.simuler_partie
python -m scripts.simuler_partie --couleur bleu --adversaire 1150 1000 0
```
[Pi] Sur le vrai robot (**LE ROBOT BOUGE** : main sur l'interrupteur des moteurs),
robot posé au centre de la salle du trône jaune, face au côté bleu, puis
http://172.20.10.7:8000 et bouton « Démarrer » :
```
python3 -m scripts.piloter --port /dev/ttyACM0 --depart 250 1000 0 --jeu jaune --vmax 200
```
Sur la page : « Démarrer », « Pause » (ou STOP), « Remettre les pierres »,
couleur, case « Robot adverse sur la table ». Hors match, un clic
sur la carte envoie le robot en contournant les pierres. À la fin,
`partie.json`, dans le dossier daté de l'essai (`donnees/pilotage/<date_heure>_jaune/`), contient les événements et le score.

**Robot immobile en plein match (essais réels du 03/12, corrigé).** À 600 mm/s,
deux matchs sur trois se sont figés au même endroit : après le mur D2, le robot
recule de 10 cm en crabe, puis doit tourner sur place vers la carrière du centre.
En vrai, il avançait aussi un peu en reculant (25 à 38 mm de dérive). Le suivi de
chemin n'enchaînait sur la rotation qu'à moins de 15 mm du bout du recul ; or
au-delà du bout la vitesse le long de la ligne est nulle, et pendant un recul
rien ne corrige l'écart en travers : consigne nulle, chemin « en route », robot
arrêté jusqu'à la fin. Désormais, le bout du recul dépassé suffit : la rotation
ramène le robot sur son point (`SuiviChemin.consigne`, et le même changement dans
`simulateur/moteur.js`). `tests/test_suivi_chemin.py` rejoue ce recul avec la
même dérive.

| Fichier | Rôle |
|---|---|
| `jeu/geometrie.py` | rectangles orientés, chevauchement (axes séparateurs) |
| `jeu/table2027.py` | plan de la table 2027 : carrières, zones de construction, salles du trône |
| `jeu/monde.py` | pierres, hitbox du robot et de ses piles, adversaire, score |
| `jeu/planificateur.py` | chemins sans collision du robot chargé (A* en x, y, cap) |
| `jeu/strategie.py` | le plan du match (château complet en 2 voyages), poses de prise et de pose |
| `jeu/partie.py` | déroulement du match, choix de l'action suivante, évitement, garde ; pilote simulé pour les essais |
| `scripts/simuler_partie.py` | partie en accéléré sans caméra, image du résultat |
| `config/jeu.json` | dimensions du robot et de l'adversaire, marges |

## Came à ventouses : première prise en autonome (15/12/2026)

La came (le « retournator » de la Team Pickup : un servo qui tourne la came,
des pompes à vide sur les ventouses) est commandée par **une petite carte à
part** (Arduino Uno ou Nano, programme `arduino/came/came.ino`), branchée en
USB sur le Pi à côté de l'Arduino de la base. `base_pilotee.ino` n'est pas
touché : son interruption de pas occupe le Timer1, dont le servo a besoin
aussi. Aucune bibliothèque Arduino à installer (l'impulsion du servo est faite
par le Timer1 de la carte de la came, sur la broche 9).

Protocole (115200 bauds, une ligne par commande) : `P 1` / `P 0` pompes,
`A <angle>` came à cet angle (à la vitesse `M <deg/s>`), `L` lâcher (pompes
éteintes, vanne ouverte s'il y en a une), `O` tout couper, `?` état. La carte
répond `PRET came ...` au démarrage puis `E <pompes> <angle> <visé> <vanne>
<millis>` 10 fois par seconde. Sans nouvelles du Pi pendant 1 s, elle éteint
les pompes et relâche le servo (le Pi envoie un signe de vie toutes les 0,25 s).

**Vrais degrés (15/12/2026).** Pour la carte, `A` est la place du servo sur sa
course : 0 = impulsion de 500 µs, 180 = 2500 µs. Le servo de Jean (DS3240MG) est
la version 270° : 70 tapés faisaient environ 100° en vrai. `course_servo_deg`
(`config/came.json`, 270 ici, 180 par défaut) dit combien de vrais degrés fait
cette course ; `tapis/came.py` (LiaisonCame) convertit les angles, la vitesse et
l'état. Partout ailleurs (réglage, `config/came.json`, page de pilotage) les
angles sont de vrais degrés, de 0 à `course_servo_deg`. Rien à téléverser quand
on change cette valeur. Si un angle tapé ne donne pas le bon angle réel :
nouvelle course = course actuelle × angle vu / angle tapé.

```
# [Pi] la came seule, sur la table (la base ne bouge pas) — MAINS LOIN DE LA CAME
python3 -m scripts.tester_came --lister      # quelle carte sur quel port ?
python3 -m scripts.tester_came               # test guidé : servo, pompes, une pierre tenue à la main
python3 -m scripts.tester_came --regler      # angles transport / prise / bascule -> config/came.json
python3 -m scripts.tester_came --clavier     # une touche = une action : z 225°, s 140°, a pompes, q sans pompes, Ctrl+S arrêter
# [Pi] essai autonome : ROBOT BOUGE (bouton « Démarrer » de la page)
python3 -m scripts.piloter --port /dev/ttyACM0 --came --essai-prise centre_bas --depart X Y CAP --vmax 150
# [PC] la même chose sans matériel
python -m scripts.piloter --simulation --came --essai-prise centre_bas --depart 1000 1000 0
```

`--essai-prise <carrière>` : la partie ne fait que cette prise (plan seul) :
le robot va à la carrière, la came se met en position de prise en route, les
pompes s'allument 15 mm avant le contact, la pile est tenue au bout de
`temps_vide_s`, la came se range (position transport), le robot revient à son
point de départ avec la pile et s'arrête en la gardant (Ctrl+C : pompes
éteintes). Sans `--essai-prise`, `--came` fait aussi agir la vraie came pendant
un match (`--jeu`) : seule la face avant existe en vrai, les autres
emplacements restent virtuels. Les gestes sont notés dans `resume.json`
(`gestes_came`) et l'état de la came s'affiche sur la page.

| Fichier | Rôle |
|---|---|
| `arduino/came/came.ino` | carte de la came : servo (déplacement à vitesse réglée), pompes, vanne, chien de garde |
| `tapis/came.py` | liaison série, came simulée, gestes (`preparer`, `aspirer`, `pris`, `lacher`, `basculer`, `fin`), réglages |
| `config/came.json` | course du servo (180 ou 270°), angles des positions, touches du mode clavier, vitesse du servo, temps de prise et de lâcher |
| `scripts/tester_came.py` | test de la came sur la table, réglage des angles |
| `arduino/came/cablage_came.png` (`.svg`) | schéma de câblage des premiers essais : 3 pompes, sans protections |
| `arduino/came/cablage_came_complet.png` (`.svg`) | schéma complet pour le PCB : fusible, diode, résistances de grille |

Câblage complet (schéma : `arduino/came/cablage_came_complet.png`), carte = Arduino Nano
alimenté par son seul câble USB (rien sur VIN ni 5V) :

| Point | Fils qui s'y rejoignent |
|---|---|
| 24 V | + pris APRÈS le BAU, sur le fil qui va du BAU au bornier bleu des moteurs (le WAGO « + » de la base est avant le BAU) ; − sur le WAGO « − » ; vers l'entrée du convertisseur 24 → 12 V |
| +12 V | sortie + du convertisseur, + de toutes les pompes, entrée + de l'abaisseur du servo, diode 1N4007 côté bague |
| masse | sortie − du convertisseur, entrée − de l'abaisseur, source du MOSFET (patte de droite), GND du Nano, 10 kΩ |
| − des pompes | − de toutes les pompes, drain du MOSFET (patte du milieu), diode côté sans bague |
| D5 du Nano | 220 Ω puis grille du MOSFET IRFZ44N (patte de gauche) ; 10 kΩ entre la grille et la masse |
| D9 du Nano | fil signal (blanc) du servo |
| abaisseur réglé à 6,0 V | sortie + sur le fil rouge du servo, sortie − sur le fil noir |

L'IRFZ44N n'est pas un MOSFET « niveau logique » : commandé en 5 V, il suffit
pour 1 à 1,5 A de pompes, à vérifier (moins de 0,5 V entre drain et source,
pompes en marche ; sinon un deuxième en parallèle).

Premiers essais (15/12/2026) : Jean câble sans fusible, sans diode et sans
résistances (D5 directement sur la grille). Tant que la 10 kΩ manque, la
grille flotte quand le Nano n'est pas alimenté : brancher l'USB du Nano avant
d'allumer le 12 V, et couper le 12 V avant de le débrancher. Les protections
sont à remettre sur le PCB.

## Vraie partie de ramassage : de vraies pierres dans nos murs (15/12/2026)

Une **option** de `scripts/piloter.py`, à la place d'un match (le match normal
ne change pas) : `--ramassage` fait prendre au vrai robot de vraies piles de
pierres avec la came, et les poser dans les zones de mur de notre château, dans
l'ordre donné, puis il rentre dans la salle du trône. Les 100 s du match
comptent : s'il n'a plus le temps, il rentre avec les murs déjà faits.

On choisit les pierres et les zones dans la commande, par paires
« carrière zone » (noms du jaune ; pour le bleu, les carrières sont retournées
par symétrie et les zones sont celles du château bleu) :

```
# [Pi] ROBOT BOUGE (bouton « Démarrer » de la page), main sur le BAU
python3 -m scripts.piloter --jeu jaune --depart 250 1000 0 --came --ramassage bord_bas_750 B1 --vmax 250 --accel 400
python3 -m scripts.piloter --jeu jaune --depart 250 1000 0 --came --ramassage --vmax 250 --accel 400    # le plan de config/ramassage.json
# [PC] la même chose sans matériel, ou en accéléré
python -m scripts.piloter --simulation --jeu jaune --depart 250 1000 0 --came --ramassage bord_bas_750 B1 --vmax 250
python -m scripts.simuler_partie --ramassage bord_bas_750 B1 bord_haut_750 B2 --vitesse 250
```

Carrières : `bord_bas_750`, `bord_bas_1250`, `bord_bas_1750`, `bord_bas_2250`,
`bord_haut_750` … `bord_haut_2250`, `centre_bas`, `centre_haut`. Zones de mur :
`B1`, `B2` (murs du fond), `D1`, `D2` (en diagonale), `P` (porte). La pile
entière (3 pierres couchées) posée dans une zone de mur fait un mur : 8 points.
Plan par défaut : B1 et B2 avec les carrières du bord à 750, D1 et D2 avec les
carrières du centre (16/12/2026 : avec la came 82 mm en arrière du centre du
robot, `bord_haut_1250` en jaune et `bord_bas_1250` en bleu heurteraient la pile
du centre voisine), 42 points avec le retour, 48 à 52 s en simulation à 250 mm/s.

Ce que fait le robot, pour chaque pile : la came va en position de prise
(225°, ventouses verticales) en route ; le robot arrive en crabe, flanc de la
came contre la pile ; les pompes s'allument 15 mm avant le contact ; la pile
tenue, il la porte jusqu'à la zone, s'arrête, les pompes s'éteignent, et il
s'écarte. C'est le moteur de partie (`jeu/partie.py`) en « plan seul » : il
évite les 30 pierres de la table (à leurs places du règlement) et l'adversaire
virtuel, et ne fait aucune autre action.

Réglages (`config/ramassage.json`) : où est la came (`cote` : gauche, droite
ou avant ; flanc gauche pour les essais), `face_ventouses_mm` (du centre du
robot au bout des ventouses, came en prise), `decalage_mm` (milieu des
ventouses devant ou derrière le centre), `enfoncement_mm` (les ventouses
s'écrasent de ça contre la pile), l'encombrement du robot et le plan par
défaut. `--face-ventouses MM` et `--decalage-came MM` les remplacent depuis la
commande. Une came qui soulève la pile en transport : mettre l'angle où elle
redescend avant de lâcher dans `config/came.json` (`angles_deg.pose`). Après
la première installation, `config/ramassage.json` n'est plus remplacé sur le
Pi : le modifier aussi là-bas.

Déblocage (16/12/2026, `tapis/deblocage.py`, toujours actif avec
`--ramassage`, `--deblocage` pour un match, `--sans-deblocage` pour l'enlever) :
le matin du 16/12, le robot restait coincé 20 à 40 s dans les mouvements où
deux roues seulement tournent (crabe + rotation qui le fait pivoter autour de
son avant : les deux roues arrière seules ; diagonale avant droite : avant
gauche et arrière droite seules), la roue arrière droite touchant à peine le
tapis. Si les caméras le voient faire moins du quart de ce que la consigne
demande pendant une seconde, il ne garde qu'une composante de la consigne
(tourner sur place, avancer, ou crabe : les quatre roues travaillent) pendant
1,5 s au plus ou jusqu'à ce qu'il ait bougé de 3 cm ou tourné de 10°, puis le
suivi de chemin reprend ; si ça n'a rien donné, le déblocage suivant essaie
une autre composante. Rien à moins de 8 cm du bout du chemin (ventouses contre
la pile). Le terminal et `partie.json` notent chaque déblocage, `resume.json`
les compte. Rejoué sur les journaux : détecté 1,5 s après le début du blocage
à 12h16, aucun déclenchement quand le robot roule bien.

## Calibrer un nouveau robot en une commande

Robot posé au centre de la table (1500, 1000), avant vers le côté bleu, à 10 cm et 10° près, 60 cm libres devant et 50 cm libres sur sa gauche, main sur l'interrupteur des moteurs. Sur le Pi :

```bash
python3 -m scripts.calibrer_robot --port /dev/ttyACM0
```

Le robot roule seul ~40 s (séquence ci-dessous ; depuis le 03/12/2026 elle finit par 40 cm en crabe vers la gauche du robot, puis retour), puis tout se fait sans rien renseigner :

1. montage de chaque caméra, amorcé par les tags ArUco (connecteur, image à l'envers, hauteur, inclinaison, direction, position sur le robot, focale), et facteurs des roues (ligne droite, rotation, crabe) ;
2. contrôles : séquence complète ; au moins 25 images reconnues et 25 % des images par caméra ; mesures stables (dispersion p5–p95 ≤ 12 mm en hauteur, ≤ 1,5° en inclinaison et roulis, ≤ 3° en lacet, ≤ 20 mm en x et y ; résidu ≤ 2,5 px ; montage qui ne bouge plus d'une passe à l'autre) ; montage plausible ; les deux caméras d'accord sur la position du robot (centre de rotation à ≤ 10 mm, robot à l'arrêt à ≤ 15 mm et 1,5°) ; roues plausibles (distance × 0,8–1,25, rotation × 0,7–1,4, dans le bon sens, aller et retour cohérents) ; crabe mesuré (× 0,5–1,25, dans le bon sens, mesures à moins de 0,10 les unes des autres). Ce dernier contrôle ne bloque rien : s'il échoue, il est marqué « À REVOIR », le reste est installé, et le facteur de crabe déjà en place est gardé ;
3. si tout est bon : carte de localisabilité recalculée pour ce montage (~2 min sur PC, plus sur le Pi), puis installation de `config/cameras.json`, `config/camera_<nom>_calibree.json`, `config/roues.json` et `donnees/localisabilite/`. L'ancienne configuration est copiée dans `config/historique/<date>/`. Sinon rien n'est remplacé et le rapport dit quoi faire pour chaque contrôle en échec.

Rapport : `donnees/calibration/<date>/rapport_calibration.txt` (et `.json`). Après chaque nouveau roulage, seuls les 3 plus récents sont gardés dans `donnees/calibration/` (~100 Mo chacun avec leurs images ; celui de la configuration installée n'est jamais effacé) : `--garder-roulages N` pour en garder plus, `0` pour ne rien effacer. Autres usages :

```bash
python3 -m scripts.calibrer_robot --essai donnees/calibration/2026-12-01_14h05     # refaire le calcul, le robot ne bouge pas
python3 -m scripts.calibrer_robot --restaurer config/historique/2026-12-01_14h07  # revenir en arrière
python -m scripts.calibrer_robot --simulation --cameras-vraies config/simulation_cameras_vraies.json   # PC, sans matériel
```

En simulation, l'installation se fait dans un bac à sable (`donnees/bac_a_sable/`) : la vraie configuration n'est jamais touchée ; la commande de pilotage simulé avec ce résultat est écrite à la fin du rapport.

**Roues : plus rien à recopier dans `base_pilotee.ino`.** `config/roues.json` contient les facteurs mesurés (distance vraie / distance crue par l'Arduino, idem en rotation et en crabe) ; `scripts.piloter` les applique : consignes envoyées divisées par ces facteurs, vitesses renvoyées par l'Arduino multipliées (`tapis/roues.py`). Le fichier note les `DIAMETRE_MM` et `L_MM` de `arduino/base_pilotee/base_pilotee.ino` au moment de la mesure (garde ce fichier identique au programme téléversé) ; si on les change ensuite, la correction n'est plus appliquée et `piloter` demande de refaire la calibration. `--roues aucun` désactive la correction.

**Crabe : un facteur à part (étape 15, 03/12/2026).** Les rouleaux des roues mecanum glissent bien plus sur le côté qu'en ligne droite. Sur les 4 premiers matchs du vrai robot (03/12), il ne faisait que 79 % du crabe demandé (0,77 à 0,79 selon le match, 0,78 vers la gauche comme vers la droite, 0,78 à 0,83 à vitesse stable de 75 à 600 mm/s), contre 98 à 104 % en avant et en arrière. La calibration ne le mesurait pas et `tapis/roues.py` appliquait au crabe le facteur de la ligne droite : à chaque déplacement en crabe le robot arrivait court, puis rattrapait l'écart avec les caméras. Le filtre de Kalman apprenait bien ce glissement, mais seulement pour estimer la pose (pas pour corriger la consigne), et il repartait de 1 à chaque lancement.

Depuis l'étape 15 :
- la séquence de calibration finit par un aller-retour en crabe : 400 mm vers la gauche du robot à 150 mm/s, arrêt, retour, arrêt (le vrai robot fera environ 32 cm) ;
- `calibrer_en_roulant` mesure le déplacement du centre du robot entre ces arrêts, une mesure par caméra et par sens, et le divise par ce que l'Arduino croit avoir fait : c'est `facteur_crabe`. Les images de l'aller-retour ne servent qu'à cela : l'optique et le montage des caméras se calculent sur les 7 premières phases, exactement comme avant ;
- `config/roues.json` reçoit `facteur_crabe`, et `piloter` envoie `vy / facteur_crabe` à l'Arduino et multiplie par `facteur_crabe` la vitesse de crabe qu'il renvoie ;
- sans `facteur_crabe` dans le fichier (calibration d'avant l'étape 15), rien ne change : le crabe prend le facteur de la ligne droite, et `piloter` le dit au démarrage ;
- si la mesure du crabe n'est pas sûre (arrêts pas vus, valeur hors de 0,5–1,25, mesures qui diffèrent de plus de 0,10), le reste de la calibration est installé quand même, et le facteur de crabe déjà en place est gardé (`origine_crabe` dans le fichier dit d'où il vient). Sans facteur en place, le crabe n'est pas corrigé et le rapport le dit.

Limite : l'Arduino plafonne la vitesse à 600 mm/s dans ses unités. Avec un facteur de 0,79, un crabe pur ne dépasse donc pas 474 mm/s en vrai (la direction est gardée, le robot arrive juste un peu plus tard que prévu).

`--sim-glissement AVANT CRABE ROTATION` (dans `calibrer_robot`, `enregistrer_calibration` et `piloter`, en simulation seulement) règle le glissement du robot simulé ; `0 0.21 0` imite le vrai robot du 03/12.

Mesures de l'étape 15 : des simulations, et un vrai enregistrement recalculé. Le vrai robot n'a pas encore roulé avec cette version.

- **Partie simulée sans caméras** (`jeu/partie.py`, position connue exactement), robot qui ne fait que 79 % du crabe demandé. Mêmes chiffres en bleu et en jaune :

| Robot | 4e pile prise | B1 posé | D2 posé | Fin | Points |
|---|---|---|---|---|---|
| sans glissement | 18,2 s | 24,5 s | 55,8 s | 89,3 s | 89 |
| crabe à 79 %, sans correction | 20,9 s | 28,2 s | 62,3 s | 96,6 s | 89 |
| crabe à 79 %, corrigé | 18,5 s | 24,8 s | 56,1 s | 89,6 s | 89 |

- **Pilotage simulé complet** (caméras simulées et filtre de Kalman, `piloter --simulation --demarrer-partie --vmax 600 --sim-glissement 0 0.21 0`, départ `--depart 2750 1000 180` en bleu et `250 1000 0` en jaune). Un seul match par ligne, PC au calme :

| Match | 4e pile prise | B1 posé | D2 posé | Fin | Points |
|---|---|---|---|---|---|
| bleu, sans correction | 21,8 s | 29,2 s | 64,1 s | 94,9 s | 83 |
| bleu, corrigé | 19,4 s | 25,6 s | 57,6 s | 91,8 s | 89 |
| jaune, sans correction | 22,2 s | 29,6 s | 65,2 s | 96,1 s | 83 |
| jaune, corrigé | 19,6 s | 26,0 s | 58,0 s | 91,9 s | 89 |
| **vrai match bleu du 03/12** (pas corrigé) | 24,2 s | 36,8 s | 70,3 s | 99,5 s | 62 |

  La correction fait gagner 6,5 s sur D2 en bleu et 7,2 s en jaune. Elle laisse le temps de poser la tour T4 : 89 points au lieu de 83.
  Le vrai match reste plus lent que la simulation sans correction. Une partie de l'écart est connue : le vrai robot a mis 12,6 s entre la 4e pile et B1, contre 7,4 s en simulation, parce que ses caméras ne voyaient plus le tapis.
  Sur ce PC, la simulation ne traite que 5 images par seconde (19 sur le Pi).
- **Arrivées** (`scripts.analyser_pilotage` sur ces 4 matchs) : distance entre le robot simulé et sa cible, 2 à 11 mm sans correction, 3 à 10 mm avec. La correction ne dégrade pas la précision.
- **Calibration simulée** (`python -m scripts.calibrer_robot --simulation --cameras-vraies config/simulation_cameras_vraies.json --sim-glissement 0 0.21 0`) : crabe mesuré 0,7904 pour 0,7900 réglé (4 mesures, de 0,788 à 0,792). Ligne droite 0,9970 et rotation 0,9997 pour 1 réglé. Montage des caméras retrouvé à 0,1 mm et 0,03° près, tous les contrôles bons, localisabilité 94 %
- **Vraie calibration du 01/12** (`essai3`, enregistrée sans aller-retour en crabe), recalculée avec le code d'avant et avec celui-ci : mêmes caméras, mêmes roues (distance × 0,9964, rotation × 1,0100) et mêmes contrôles, valeur par valeur. Le nouveau code ajoute seulement une ligne : crabe pas mesuré, ancienne séquence
- `python -m pytest -q` : 147 tests réussis, 2 sautés.

Essais du 01/12/2026 :
- simulation, caméras montées autrement que `config/cameras.json` : tous les contrôles OK, montage retrouvé à 0,3 mm et 0,05° près, roues 0,957 et 0,940 pour un glissement réglé à 4 % et 6 %, localisabilité 94 % ; pilotage simulé de 5 cibles avec ce résultat : écart estimation – vraie pose médian 1,6 mm (p95 4,5 mm) avec la correction des roues, 3,3 mm (p95 6,9 mm) sans ;
- vrai robot, `essai3` recalculé sur le PC : tous les contrôles OK (63 et 129 images reconnues sur 175, centres de rotation à 1,9 mm l'un de l'autre, robot à l'arrêt vu par les deux caméras à 2,3 mm et 0,7° près) ; le même essai avec la caméra avant masquée est refusé et rien n'est remplacé.

## Calibrer les caméras et les roues en roulant sur le tapis

Le tapis sert de mire : pas de damier, pas de mètre. Le robot fait seul une séquence de ~40 s (arrêt, avance de 500 mm, arrêt, tour complet sur place, arrêt, recul de 500 mm, arrêt, puis depuis le 03/12/2026 crabe de 400 mm vers la gauche, arrêt, crabe de 400 mm vers la droite, arrêt) en enregistrant ses caméras, puis le calcul donne, pour chaque caméra, la hauteur, l'inclinaison, le roulis, la focale et la distorsion (position 3D de la caméra au-dessus du tapis, image par image), le lacet (en ligne droite : direction regardée − direction du déplacement) et la position x, y sur le robot (pendant le tour : cercle décrit autour du centre du robot), et pour les roues les corrections de `DIAMETRE_MM` et `L_MM`, et le facteur de crabe (déplacement du centre du robot entre les arrêts de l'aller-retour en crabe, divisé par ce que l'Arduino croit avoir fait). Un essai enregistré avant le 03/12/2026 n'a pas d'aller-retour en crabe : il se calcule comme avant, sans facteur de crabe.

**Rien à renseigner sur les caméras (01/12/2026).** Le calcul commence par un amorçage avec les 4 tags ArUco du tapis (`tapis/amorcage.py`) : dans chaque image où un tag est vu, sa position 3D donne celle de la caméra, sans rien supposer du montage. On en tire la hauteur, l'inclinaison, le roulis, si l'image est à l'envers, la direction regardée et la position approximative sur le robot ; la calibration en roulant affine ensuite tout. Les noms « avant » / « arriere » de `config/cameras.json` ne sont que des étiquettes : le connecteur de chaque caméra suffit. L'enregistrement garde les images brutes du capteur (`"images_brutes": true` dans `sequence.json`) ; les anciens essais, où les images étaient déjà tournées, restent lisibles. Seules conditions : poser le robot à sa pose de départ (centre, cap 0 vers le côté bleu, à 10 cm et 10° près) et que chaque caméra voie au moins un tag pendant la séquence (le tour sur place les fait défiler). Si le robot a tourné dans le mauvais sens, le calcul le signale (signe de `PIVOT_G` à changer dans l'Arduino).

Essai réel du 01/12/2026 (robot de Jean, caméras à 155 mm, connecteurs inversés et images à l'envers par rapport à la configuration par défaut) : l'ancien calcul ne reconnaissait aucune image ; avec l'amorçage, 49 et 52 images sur 89 reconnues, hauteur 155 mm, inclinaisons 27,7° et 23,0°, centres de rotation vus par les deux caméras à 1,7 mm l'un de l'autre. La même situation en simulation : montage retrouvé à 0,7 mm et 0,03° près.

Sur le Pi, robot posé au centre de la table, avant vers le côté bleu (1500, 1000, 0), 60 cm libres devant et 50 cm libres sur sa gauche :

```bash
python3 -m scripts.enregistrer_calibration --port /dev/ttyACM0 --sortie donnees/calibration/essai1
python3 -m scripts.calibrer_en_roulant --essai donnees/calibration/essai1 --diametre 65 --l 150
cp config/cameras_calibrees.json config/cameras.json      # après avoir vérifié les chiffres
```

puis recopier les `DIAMETRE_MM` et `L_MM` proposés dans `base_pilotee.ino`, téléverser, et refaire la séquence : les facteurs des roues doivent valoir 1,00. (Avec `calibrer_robot`, ce n'est plus nécessaire : le Pi corrige seul. `L_MM` proposé vaut maintenant `L_MM × facteur_distance / facteur_rotation` : changer `DIAMETRE_MM` change aussi la vitesse des roues en rotation ; l'ancienne formule `L_MM / facteur_rotation` laissait une erreur de rotation égale à l'erreur de distance.) Le calcul peut aussi se faire sur l'ordinateur (copier le dossier `donnees/calibration/essai1`). Si le montage a beaucoup changé, recalculer la carte de localisabilité.

Essai complet sans matériel (caméras « vraies » de `config/simulation_cameras_vraies.json`, montées autrement que ce que dit `config/cameras.json` : 8 mm, 1,3°, 1,5° de lacet, focale 2 % différente, distorsion) :

```bash
python -m scripts.enregistrer_calibration --simulation --cameras-vraies config/simulation_cameras_vraies.json
python -m scripts.calibrer_en_roulant --essai donnees/calibration/essai --diametre 65 --l 150 --sortie config/cameras_calibrees_simulation.json
python -m scripts.piloter --simulation --cameras config/cameras_calibrees_simulation.json --cameras-vraies config/simulation_cameras_vraies.json --depart 300 1000 0
```

Résultats en simulation (27/11/2026, 354 images, 13 s de calcul sur PC) :

| | focale estimée (`--focale libre`, par défaut) | focale de la fiche (`--focale fiche`) |
|---|---|---|
| hauteur | ±0,2 mm | −7,8 / +4,1 mm |
| inclinaison | ≤ 0,003° | 0,06–0,08° |
| roulis / lacet | ≤ 0,005° / ≤ 0,024° | ≤ 0,07° / ≤ 0,3° |
| x, y sur le robot | ≤ 0,3 mm | jusqu'à 14 mm |
| focale | ≤ 0,03 % | erreur de la fiche (1–2 %) |

Roues : facteurs mesurés 0,957 (distance) et 0,940 (rotation) pour un glissement simulé de 4 % et 6 %.

Pilotage sur ce robot simulé, 5 cibles : montage non calibré (config/cameras.json) : 0 % des tours avec une pose depuis la zone de départ, 14 % depuis le centre, arrivées à 35–55 mm, écart entre caméras 24 mm ; après calibration (focale estimée) : 100 %, arrivées à 4,4–5,9 mm (tolérance 5 mm), écart estimation – vraie pose p95 2,3 mm, écart entre caméras 0,4 mm ; avec la focale de la fiche : 100 %, arrivées à 2,7–9,5 mm, p95 8,1 mm.

Correction au passage : le roulis calculé par `mesurer_tags` et `calibrer_sur_tapis` était trop petit d'un facteur cos(inclinaison) (0,68° lu pour 0,80° à 31° d'inclinaison) ; corrigé et vérifié par `tests/test_calibration.py`.

## Organisation

| Fichier | Rôle |
|---|---|
| `tapis/parametres.py` | tous les paramètres en mm, avec leur source (Ludovic ou nos mesures) |
| `tapis/reperes.py` | conventions et conversions table / robot / pixels |
| `tapis/camera.py` | modèle de caméra, montage, pixel ↔ sol |
| `tapis/redressement.py` | vue de dessus (table de correspondance calculée une fois) |
| `tapis/carte.py` | rastérisation du PDF, carte sur la grille, points de la carte en cache |
| `tapis/features.py` | AKAZE binaire, appariement (ratio dans les deux sens + mutuel) |
| `tapis/localisation.py` | fenêtre, RANSAC, 3 rejets, pose |
| `tapis/simulation.py` | vue caméra simulée (homographie inverse + anti-repliement) |
| `tapis/evaluation.py` | nom ↔ pose, bruit de départ reproductible, statistiques |
| `scripts/calibrer_sur_tapis.py` | calibration de la caméra avec le tapis comme mire |
| `tapis/suivi.py` | enchaînement des localisations (recherche globale, fenêtre, sauts refusés) |
| `tapis/affichage.py` | dessin de la carte, de la trajectoire et des textes |
| `scripts/localiser_video.py` | suivi d'une vidéo et vue « carte » image par image |
| `scripts/localiser_direct.py` | localisation en direct sur le Pi, page web, journal |
| `tapis/flux.py` | lecture de rpicam-vid dans un fil, dernière image seulement, datée de sa prise de vue (heure du capteur) |
| `tapis/pilotage.py` | ancien estimateur de pose (`--estimateur simple`), régulateur aller-au-point, liaison Arduino, robot simulé |
| `tapis/kalman.py` | filtre de Kalman : odométrie + caméras pondérées, retard compensé, glissement des roues appris |
| `tapis/retard.py`, `scripts/mesurer_retard.py` | retard d'une caméra mesuré sur un essai de calibration |
| `scripts/banc_kalman.py` | banc d'essai rapide de l'estimation (sans images), ancien contre nouveau |
| `scripts/analyser_pilotage.py` | dépassements, reculs et demi-tours par cible, d'après les journaux de `piloter` |
| `tapis/essais.py` | un dossier daté par essai, version du code (VERSION.json ou git) et calibration notées dans `infos.json` |
| `scripts/rapatrier_pi.py`, `rapatrier_journaux.bat` | copie sur le PC les essais du Pi dès qu'il est joignable, puis refait le tableau |
| `scripts/tableau_essais.py` | tableau cumulatif des essais réels (`CodePi/retours_pi/tableau_essais.xlsx`), versions comparées |
| `scripts/page_progres.py` | page des progrès (`CodePi/retours_pi/progres_robot.html`) : une courbe par caractéristique, essai après essai |
| `tapis/localisabilite.py` | carte « où et dans quelle direction la caméra se localise » |
| `tapis/interface_pilotage.html` | page web de pilotage (carte cliquable, STOP, vitesse, image caméra) |
| `scripts/piloter.py` | pilotage : localisation (1 ou 2 caméras) + commande 50 Hz + page web, réel ou `--simulation` |
| `scripts/tester_base.py` | base seule : sens des roues (8 mouvements dont 2 diagonales), étalonnage du diamètre des roues et de L |
| `config/cameras.json` | caméras du robot : connecteur, position, direction, hauteur, inclinaison |
| `tapis/config_cameras.py` | lecture de ce fichier |
| `tapis/fusion.py` | une pose à partir de plusieurs caméras (ajustement commun, décalage temporel compensé, désaccord détecté) |
| `scripts/enregistrer_calibration.py` | séquence de calibration : le robot roule seul et enregistre ses caméras |
| `scripts/calibrer_en_roulant.py` | montage complet de chaque caméra + corrections des roues, depuis cette séquence (`calibrer()`) |
| `scripts/calibrer_robot.py` | une commande : enregistrement, calcul, contrôles, installation avec historique, restauration |
| `tapis/roues.py` | corrections des roues appliquées par le Pi (`config/roues.json`) |
| `config/roues.json`, `config/historique/` | écrits par `calibrer_robot` : facteurs des roues ; anciennes configurations |
| `tapis/calibration.py` | position 3D de la caméra au-dessus du tapis (solvePnP), cercle, angles |
| `scripts/carte_localisabilite.py` | calcule la carte de localisabilité pour un montage de caméra |
| `arduino/came/came.ino`, `tapis/came.py`, `scripts/tester_came.py` | came à ventouses (voir « Came à ventouses ») |
| `arduino/base_pilotee/base_pilotee.ino` | Arduino Uno + CNC Shield : vitesses (vx, vy, w) → 4 moteurs pas à pas, rampes, chien de garde |
| `scripts/mesurer_tags.py` | pose de la caméra par les 4 tags ArUco du tapis (montage réel, référence) |
| `tapis/tags.py` | positions des tags ArUco, pose 3D de la caméra par un tag, image à l'envers ou non |
| `tapis/amorcage.py` | premier montage de chaque caméra par les tags, pour la calibration en roulant |
| `scripts/comparer_verite.py` | erreur par rapport à la vérité Blender (biais + erreur aléatoire) |
| `scripts/exporter_blender.py` | poses au format de l'export caméra Blender |
| `scripts/combler_trou_modele.py` | trou du suivi comblé par un modèle de mouvement (hors ligne) |

## Résultats de l'étape 1 (23/11/2026)

Montage de Ludovic (230 mm, 45°, champ vertical 70°, 1280×720), 300 poses tirées au hasard sur la table (centre du robot à plus de 250 mm du bord), vues sans bruit. Temps mesurés sur un cœur de Xeon 2,3 GHz, à remesurer sur le Pi 5 à l'étape 5.

| Réglage | Bonnes poses | Fausses poses | Erreur moy. / max | Cap max | Temps |
|---|---|---|---|---|---|
| Réglages de Ludovic (seuil 0,001, similitude) | 231/300 | 0 | 0,53 / 3,8 mm | 0,34° | 17 ms |
| **Retenu (seuil 0,0002, pose rigide)** | **240/300** | **0** | **0,27 / 2,2 mm** | **0,21°** | **24 ms** |
| Grille 2 mm/px, seuil 0,0002 | 273/300 | 0 | 0,19 / 1,0 mm | 0,11° | 146 ms |

Réussite selon la part de l'image qui voit le tapis : 100 % au-delà de 90 %, 70 % entre 50 et 90 %, 0 % sous 50 %. Tous les échecs viennent de vues qui regardent hors de la table.

## Limites connues (traitées aux étapes suivantes)

- Vues parfaites : pas de bruit, de flou, d'ombres ni d'éléments de jeu (étape 2).
- Hors du tapis, le simulateur dessine un gris uni, pas la bordure de 70 mm ni la salle.
- L'anti-repliement du simulateur est isotrope : un peu trop flou en travers, un peu trop net en profondeur.
- Montage de la face linteau (hauteur, position) encore provisoire : `Montage()` dans `tapis/camera.py`.
