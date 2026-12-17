#!/bin/sh
# Abre el panel en http://localhost:8765 (hace falta Python 3 y Chrome o Edge).
cd "$(dirname "$0")"
( sleep 1; (xdg-open http://localhost:8765/panel_scara_local.html || open http://localhost:8765/panel_scara_local.html) >/dev/null 2>&1 ) &
python3 -m http.server 8765
