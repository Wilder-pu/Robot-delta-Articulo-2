#!/bin/bash
# Muestra la red Wi-Fi de la Raspberry y la dirección que va en la tableta (Fully Kiosk -> Start URL).   ./direccion.sh
# Para ver más (si el punto de acceso está activo, tablets conectadas, estado del servicio):   ./punto_acceso.sh estado
AQUI="$(cd "$(dirname "$0")/.." && pwd)"
PUERTO="${DELTA_PUERTO:-8765}"
TOKEN="$(cat "$AQUI/datos/token.txt" 2>/dev/null)"
if [ -z "$TOKEN" ]; then echo "Todavía no hay clave (datos/token.txt): el servidor no ha arrancado nunca. Prueba:  sudo systemctl start delta-rpi5"; exit 1; fi
if [ -f "$AQUI/datos/wifi.txt" ]; then cat "$AQUI/datos/wifi.txt"; echo; fi
echo "Direcciones de esta Raspberry (la de la red del robot es la del punto de acceso, normalmente 10.42.0.1):"
ip -4 -o addr show scope global 2>/dev/null | awk -v p="$PUERTO" -v t="$TOKEN" '{split($4,a,"/"); printf "    http://%s:%s/?t=%s      (interfaz %s)\n", a[1], p, t, $2}'
