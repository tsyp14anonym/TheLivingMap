@echo off
chcp 65001 >nul
title The Living Map - Outside Network Area (PC)
cd /d "%~dp0outside_network_area"
set PY=
where py >nul 2>&1 && set PY=py -3
if not defined PY where python >nul 2>&1 && set PY=python
if not defined PY (
  echo Python n'est pas installe sur ce PC.
  echo Installe-le depuis https://www.python.org/downloads/ ^(coche "Add python.exe to PATH"^), puis relance ce fichier.
  pause
  exit /b 1
)
echo Ouverture de la page du PC dans le navigateur (utilise Chrome ou Edge pour la liaison USB/LoRa)...
start "" cmd /c "timeout /t 2 >nul & start "" http://localhost:8090/"
%PY% serveur_poste.py
pause
