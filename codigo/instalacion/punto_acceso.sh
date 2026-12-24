#!/bin/bash
# Punto de acceso Wi-Fi propio de la Raspberry (la tableta se conecta a ÉL; no hace falta router).  Raspberry Pi OS Bookworm (NetworkManager).
#
#   ./punto_acceso.sh crear [--ssid DELTA-ROBOT] [--clave CLAVE] [--pais CO] [--canal 6] [--ip 10.42.0.1/24] [--ahora]
#   ./punto_acceso.sh estado        perfil, si está activo, IP, tablets conectadas, servicio y dirección que se abre en la tableta
#   ./punto_acceso.sh quitar        borra el perfil (el Wi-Fi vuelve a ser cliente de tu red al reiniciar)
#   (cualquier orden admite --simular: muestra lo que haría sin cambiar nada)
#
# El perfil queda con arranque automático y prioridad alta: cada vez que se enciende la Raspberry, el Wi-Fi se convierte en el punto de acceso.
# Sin --ahora NO se activa en este momento (si estás conectado por SSH a través del Wi-Fi, se cortaría la sesión): se activa al reiniciar.
# La clave de la red se guarda en  datos/wifi.txt  (junto con la dirección que se abre en la tableta).
# OJO: con el Wi-Fi hecho punto de acceso, la Raspberry ya NO es cliente de tu Wi-Fi: para internet / SSH usa el cable Ethernet.
set -u
AQUI="$(cd "$(dirname "$0")/.." && pwd)"
PUERTO="${DELTA_PUERTO:-8765}"
PERFIL="delta-ap"
CMD="${1:-estado}"; [ $# -gt 0 ] && shift
SSID="DELTA-ROBOT"; CLAVE=""; PAIS="CO"; CANAL="6"; IPCIDR="10.42.0.1/24"; AHORA=0; SIMULAR=0; IFWIFI=""

while [ $# -gt 0 ]; do
  case "$1" in
    --ssid) shift; SSID="${1:-$SSID}";;
    --clave) shift; CLAVE="${1:-}";;
    --pais) shift; PAIS="${1:-$PAIS}";;
    --canal) shift; CANAL="${1:-$CANAL}";;
    --ip) shift; IPCIDR="${1:-$IPCIDR}";;
    --interfaz) shift; IFWIFI="${1:-}";;
    --ahora) AHORA=1;;
    --simular) SIMULAR=1;;
    -h|--help) awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 {exit}' "$0"; exit 0;;
    *) echo "Opción desconocida: $1  (usa --help)"; exit 2;;
  esac
  shift
done

SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
hacer() { if [ "$SIMULAR" -eq 1 ]; then echo "   [simulado] $*"; return 0; fi; "$@"; }
IP="${IPCIDR%%/*}"

necesita_nmcli() {
  command -v nmcli >/dev/null 2>&1 && return 0
  echo "No encuentro «nmcli» (NetworkManager). Esto es para Raspberry Pi OS Bookworm o más nuevo (la Raspberry Pi 5 ya lo trae)."; exit 1
}
interfaz_wifi() {
  [ -n "$IFWIFI" ] && { echo "$IFWIFI"; return; }
  local d; d="$(nmcli -t -f DEVICE,TYPE device 2>/dev/null | awk -F: '$2=="wifi"{print $1; exit}')"
  echo "${d:-wlan0}"
}
existe_perfil() { nmcli -t -f NAME connection show 2>/dev/null | grep -qx "$PERFIL"; }
activo() { nmcli -t -f NAME connection show --active 2>/dev/null | grep -qx "$PERFIL"; }
clave_actual() { $SUDO nmcli -s -g 802-11-wireless-security.psk connection show "$PERFIL" 2>/dev/null; }
token() { cat "$AQUI/datos/token.txt" 2>/dev/null; }
clave_nueva() { LC_ALL=C tr -dc 'abcdefghjkmnpqrstuvwxyz23456789' < /dev/urandom 2>/dev/null | head -c 10; }
sesion_por_wifi() {             # ¿estoy conectado por SSH a través del Wi-Fi? (activar el punto de acceso cortaría la sesión)
  [ -z "${SSH_CONNECTION:-}" ] && return 1
  local cli dev; cli="$(echo "$SSH_CONNECTION" | awk '{print $1}')"
  dev="$(ip -o route get "$cli" 2>/dev/null | sed -n 's/.* dev \([^ ]*\).*/\1/p' | head -n1)"
  [ -n "$dev" ] && [ "$dev" = "$(interfaz_wifi)" ]
}

# ------------------------------------------------------------------------------------------------------------------------- crear
if [ "$CMD" = "crear" ]; then
  [ "$SIMULAR" -eq 1 ] || necesita_nmcli
  [ "${#SSID}" -ge 1 ] && [ "${#SSID}" -le 32 ] || { echo "El nombre de la red (SSID) debe tener de 1 a 32 caracteres."; exit 2; }
  case "$CANAL" in ''|*[!0-9]*) echo "El canal debe ser un número (1-11)."; exit 2;; esac
  IFWIFI="$( [ "$SIMULAR" -eq 1 ] && echo "${IFWIFI:-wlan0}" || interfaz_wifi )"
  if [ -z "$CLAVE" ]; then
    if [ "$SIMULAR" -eq 0 ] && existe_perfil && [ -n "$(clave_actual)" ]; then CLAVE="$(clave_actual)"; echo "   se conserva la clave Wi-Fi que ya tenía el punto de acceso."
    else CLAVE="$(clave_nueva)"; [ -z "$CLAVE" ] && CLAVE="delta$(date +%s | tail -c 7)"; echo "   clave Wi-Fi generada al azar (se guarda en datos/wifi.txt)."; fi
  fi
  if [ "${#CLAVE}" -lt 8 ] || [ "${#CLAVE}" -gt 63 ]; then echo "La clave Wi-Fi (WPA2) debe tener entre 8 y 63 caracteres."; exit 2; fi

  echo "   Wi-Fi: país $PAIS (sin país configurado el Wi-Fi de la Raspberry queda bloqueado), desbloqueo de rfkill"
  if command -v raspi-config >/dev/null 2>&1; then hacer $SUDO raspi-config nonint do_wifi_country "$PAIS" || true
  elif command -v iw >/dev/null 2>&1; then hacer $SUDO iw reg set "$PAIS" || true; fi
  command -v rfkill >/dev/null 2>&1 && { hacer $SUDO rfkill unblock wifi || true; }

  echo "   perfil «$PERFIL»: red «$SSID» en $IFWIFI, 2.4 GHz canal $CANAL, WPA2, dirección $IPCIDR, arranque automático con prioridad alta"
  if [ "$SIMULAR" -eq 1 ] || existe_perfil; then hacer $SUDO nmcli connection delete "$PERFIL" >/dev/null 2>&1 || true; fi
  hacer $SUDO nmcli connection add type wifi ifname "$IFWIFI" con-name "$PERFIL" ssid "$SSID" || { echo "No se pudo crear el perfil con nmcli."; exit 1; }
  hacer $SUDO nmcli connection modify "$PERFIL" \
        802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel "$CANAL" 802-11-wireless.powersave 2 \
        wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.psk "$CLAVE" \
        ipv4.method shared ipv4.addresses "$IPCIDR" ipv6.method ignore \
        connection.autoconnect yes connection.autoconnect-priority 100 connection.autoconnect-retries 0 \
        || { echo "No se pudo configurar el perfil con nmcli."; exit 1; }

  if [ "$SIMULAR" -eq 0 ]; then
    mkdir -p "$AQUI/datos"
    T="$(token)"
    { echo "Punto de acceso Wi-Fi de la Raspberry (lo crea instalacion/punto_acceso.sh)"
      echo "  red (SSID): $SSID"
      echo "  clave Wi-Fi: $CLAVE"
      echo "  en la tableta (Fully Kiosk -> Start URL):  http://$IP:$PUERTO/?t=${T:-LA-CLAVE-DE-datos/token.txt}"
    } > "$AQUI/datos/wifi.txt"
    chmod 600 "$AQUI/datos/wifi.txt" 2>/dev/null || true
  fi

  if [ "$AHORA" -eq 1 ]; then
    echo "   activando el punto de acceso AHORA (el Wi-Fi deja de ser cliente de tu red) ..."
    hacer $SUDO nmcli connection up "$PERFIL" || echo "   (no se pudo activar ahora; se intentará al reiniciar)"
  elif sesion_por_wifi; then
    echo "   NO lo activo ahora: tu sesión SSH va por el Wi-Fi y se cortaría. Se activará al reiniciar:  sudo reboot"
  else
    echo "   queda listo: se activa solo cada vez que se enciende la Raspberry (o ahora con  ./punto_acceso.sh crear --ahora )."
  fi
  echo
  echo "   RED Wi-Fi para la tableta:   $SSID      clave: $CLAVE"
  TT="$(token)"; echo "   Start URL de Fully Kiosk:    http://$IP:$PUERTO/?t=${TT:-LA-CLAVE-DE-datos/token.txt}"
  exit 0
fi

# ------------------------------------------------------------------------------------------------------------------------- quitar
if [ "$CMD" = "quitar" ]; then
  [ "$SIMULAR" -eq 1 ] || necesita_nmcli
  if [ "$SIMULAR" -eq 1 ] || existe_perfil; then
    hacer $SUDO nmcli connection delete "$PERFIL" && echo "Perfil «$PERFIL» borrado. Al reiniciar, el Wi-Fi vuelve a conectarse a las redes que tengas guardadas."
  else echo "No hay perfil «$PERFIL»: nada que quitar."; fi
  hacer rm -f "$AQUI/datos/wifi.txt"
  exit 0
fi

# ------------------------------------------------------------------------------------------------------------------------- estado
if [ "$CMD" = "estado" ]; then
  necesita_nmcli
  IFWIFI="$(interfaz_wifi)"
  echo "== Punto de acceso Wi-Fi =="
  if ! existe_perfil; then echo "   NO existe el perfil «$PERFIL». Créalo con:  ./instalacion/punto_acceso.sh crear"; else
    echo "   perfil «$PERFIL»: red «$(nmcli -g 802-11-wireless.ssid connection show "$PERFIL" 2>/dev/null)»  arranque automático: $(nmcli -g connection.autoconnect connection show "$PERFIL" 2>/dev/null)  prioridad: $(nmcli -g connection.autoconnect-priority connection show "$PERFIL" 2>/dev/null)"
    if activo; then echo "   ACTIVO ahora en $IFWIFI"; else
      echo "   no está activo ahora. Estado del Wi-Fi:"; nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device 2>/dev/null | grep -i wifi | sed 's/^/      /'
      command -v rfkill >/dev/null 2>&1 && rfkill list wifi 2>/dev/null | grep -qi "blocked: yes" && echo "   !! el Wi-Fi está BLOQUEADO (rfkill): falta el país →  sudo raspi-config nonint do_wifi_country $PAIS && sudo rfkill unblock wifi"
      echo "   para activarlo ahora:  sudo nmcli connection up $PERFIL        (últimos mensajes de NetworkManager:)"
      journalctl -u NetworkManager -n 8 --no-pager 2>/dev/null | sed 's/^/      /'
    fi
  fi
  echo "   dirección de la Raspberry en $IFWIFI: $(ip -4 -o addr show dev "$IFWIFI" 2>/dev/null | awk '{print $4}' | tr '\n' ' ')"
  echo -n "   tablets / equipos conectados: "
  if command -v iw >/dev/null 2>&1; then n="$(iw dev "$IFWIFI" station dump 2>/dev/null | grep -c '^Station')"; echo "$n"; else echo "(instala «iw» para verlos)"; fi
  echo
  echo "== Servicio del robot =="
  echo "   delta-rpi5: $(systemctl is-active delta-rpi5 2>/dev/null)   (habilitado al arranque: $(systemctl is-enabled delta-rpi5 2>/dev/null))"
  c="$(curl -s -m 3 -o /dev/null -w '%{http_code}' "http://127.0.0.1:$PUERTO/salud" 2>/dev/null)"
  echo "   servidor web en el puerto $PUERTO: $( [ "$c" = "200" ] && echo 'RESPONDE' || echo "no responde (código ${c:-000}) → journalctl -u delta-rpi5 -n 30 --no-pager" )"
  echo
  echo "== Tableta =="
  [ -f "$AQUI/datos/wifi.txt" ] && sed 's/^/   /' "$AQUI/datos/wifi.txt" || echo "   (no hay datos/wifi.txt todavía)"
  echo "   Si no abre: la tableta debe estar conectada a la red «$(nmcli -g 802-11-wireless.ssid connection show "$PERFIL" 2>/dev/null)»; prueba primero  http://$IP:$PUERTO/salud  (sin clave)."
  exit 0
fi

echo "Orden desconocida: $CMD   (crear | estado | quitar; --help)"; exit 2
