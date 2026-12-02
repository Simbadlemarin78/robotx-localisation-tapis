# Simulateur de match en ligne

Page privée : https://claude.ai/artifact/S6o3NBCb53NPeGn2YtN7g7

Notre robot (rouge) joue seul. Tu diriges l'adversaire (violet) : clic pour
l'envoyer à un point, clic glissé pour choisir aussi sa direction.

Quand le robot fait une bêtise : écris-la, « Noter ce moment », puis « Copier
pour Claude » et colle le texte dans la conversation. Le texte contient tes
ordres, donc le match peut être rejoué à l'identique :

```
node simulateur/jouer.cjs rejouer rapport.json
```

| Fichier | Rôle |
|---|---|
| `moteur.js` | traduction en JavaScript de `jeu/` (planification, stratégie, garde) et du régulateur |
| `page.html`, `construire.py` | la page ; `python -m simulateur.construire` l'assemble |
| `jouer.cjs` | joue ou rejoue un match sans page |
| `verifier.py` | compare `moteur.js` au code du robot |
| `banc.cjs` | joue 100 matchs et donne la moyenne des points par sorte d'adversaire |
| `retours/` | les matchs de Jean (rejouables), pour vérifier qu'une faille corrigée le reste |

**À chaque changement de `jeu/`, reporter le changement dans `moteur.js`** puis
lancer `python -m simulateur.verifier` (20 minutes). Le 02/12/2026, après la
correction de la stratégie : mêmes gestes dans 27 matchs sur 31, dont les 3
matchs de Jean. Les 4 autres sont des passages serrés, où la carte des cases
libres diffère un peu (0,13 % des cases).

Différences avec le vrai robot : pas de caméras (seulement une erreur de
position de ± 5 mm), pas de glissement des roues, calculs instantanés, et notre
robot connaît toujours la position exacte de l'adversaire.
