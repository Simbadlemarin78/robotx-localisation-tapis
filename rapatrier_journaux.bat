@echo off
rem Copie les journaux des essais du Pi dans CodePi\retours_pi des que le Pi est joignable,
rem et tient a jour le tableau des essais (CodePi\retours_pi\tableau_essais.xlsx).
rem Double-clic pour lancer ; fermer la fenetre pour arreter.
cd /d "%~dp0"
python -X utf8 -m scripts.rapatrier_pi --surveiller
pause
