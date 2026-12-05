@echo off
REM Poste de commandement en simulation (sans robots) - pour verifier la page
cd /d "%~dp0"
where py >nul 2>nul && (set PY=py) || (set PY=python)
for /f "delims=" %%i in ('%PY% -c "import sys;print(sys.executable)"') do set PYEXE=%%i
"%PYEXE%" poste_commande.py --demo
pause
