"""
Assemble la page du simulateur en un seul fichier : page.html + moteur.js + carte.

[PC] (depuis le dossier localisation_tapis) :
  python -m simulateur.construire        # écrit simulateur/index.html
"""

import base64
import os

import cv2

ICI = os.path.dirname(__file__)


def main():
    carte = cv2.imread(os.path.join(ICI, "..", "donnees", "carte_couleur_1500.png"))
    jpg = cv2.imencode(".jpg", carte, [cv2.IMWRITE_JPEG_QUALITY, 72])[1].tobytes()
    with open(os.path.join(ICI, "page.html"), encoding="utf-8") as f:
        page = f.read()
    with open(os.path.join(ICI, "moteur.js"), encoding="utf-8") as f:
        page = page.replace("/*MOTEUR*/", f.read())
    page = page.replace("/*CARTE*/", "data:image/jpeg;base64," + base64.b64encode(jpg).decode())
    sortie = os.path.join(ICI, "index.html")
    with open(sortie, "w", encoding="utf-8", newline="\n") as f:
        f.write(page)
    print(f"{os.path.abspath(sortie)} : {len(page) // 1024} Ko")


if __name__ == "__main__":
    main()
