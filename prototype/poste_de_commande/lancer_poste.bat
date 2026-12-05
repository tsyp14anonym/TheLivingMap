@echo off
REM Poste de commandement - The Living Map (vrai materiel)
REM Port auto ; sinon :  lancer_poste.bat COM5
cd /d "%~dp0"
set PORT=%1
if "%PORT%"=="" set PORT=auto
set PY=python
where py >nul 2>nul && set PY=py
REM chemin exact du python (evite que la 1re ligne du script lance un autre python)
for /f "delims=" %%i in ('%PY% -c "import sys;print(sys.executable)"') do set PYEXE=%%i
echo Python utilise : %PYEXE%
"%PYEXE%" -m pip install --disable-pip-version-check -q pyserial
"%PYEXE%" poste_commande.py --port %PORT%
pause
