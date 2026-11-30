@echo off
cd /d "%~dp0"
python herramientas\pista.py ronda %*
set "estado=%errorlevel%"
if not "%estado%"=="0" echo La ronda termino con avisos. Revisa los mensajes anteriores.
pause
exit /b %estado%
