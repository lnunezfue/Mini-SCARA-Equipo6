@echo off
REM Abre el panel en http://localhost:8765 (hace falta Python instalado y Chrome o Edge).
cd /d "%~dp0"
start "" http://localhost:8765/panel_scara_local.html
python -m http.server 8765
