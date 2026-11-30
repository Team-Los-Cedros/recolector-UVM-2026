@echo off
cd /d "%~dp0"
python herramientas\mapa_pista.py
if errorlevel 1 pause
