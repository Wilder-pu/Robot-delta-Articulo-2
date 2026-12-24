#!/bin/bash
# Instalación del robot Delta en la Raspberry Pi 5 (Raspberry Pi OS 64 bits, Bookworm o más nuevo).
# Deja la Raspberry así: al encenderla crea SU PROPIO Wi-Fi (la tableta se conecta ahí) y arranca sola el programa del robot
# (servidor web + STM32 + pick & place desde la tableta).
#
#   ./instalacion/instalar.sh                          instala todo y deja el arranque automático; luego:  sudo reboot
#   ./instalacion/instalar.sh --ssid NOMBRE --clave-wifi CLAVE --pais CO
#                                                      red Wi-Fi de la Raspberry (def.: DELTA-ROBOT, clave al azar que se muestra al final, país CO)
#   ./instalacion/instalar.sh --ahora                  además activa el Wi-Fi y arranca el robot YA, sin reiniciar (el homing depende de robot_config.json)
#   ./instalacion/instalar.sh --sin-ap                 no crea el punto de acceso (usarás el Wi-Fi de tu casa)
#   ./instalacion/instalar.sh --sin-servicio           solo dependencias, regla udev y punto de acceso (arrancas a mano: python3 servidor.py --red)
#   ./instalacion/instalar.sh --solo-local             el servidor escucha solo en 127.0.0.1 (sin tableta por Wi-Fi)
#   ./instalacion/instalar.sh --vidpid 0483:5740       VID:PID de tu placa (si no, lo detecta con lsusb; por defecto 0483:5740)
#   ./instalacion/instalar.sh --sin-i2c                no toca el I2C (IMU BNO055 del efector): ni lo activa ni cambia /boot/firmware/config.txt
#   ./instalacion/instalar.sh --simular                muestra lo que haría SIN hacer nada
#   ./instalacion/instalar.sh --quitar                 desinstala servicio, regla udev y punto de acceso (no borra la carpeta ni tus datos)
#
# No hace falta ser root: pide sudo solo para lo que lo necesita (apt, udev, systemd, NetworkManager).
set -u
AQUI="$(cd "$(dirname "$0")/.." && pwd)"
USUARIO="${SUDO_USER:-$(id -un)}"
VIDPID=""; I2C=1; SERVICIO=1; RED=1; SIMULAR=0; QUITAR=0; AP=1; AHORA=0; PUERTO_WEB=8765; SERVIDOR_OK=0
SSID="DELTA-ROBOT"; CLAVEWIFI=""; PAIS="CO"

while [ $# -gt 0 ]; do
  case "$1" in
    --ssid) shift; SSID="${1:-$SSID}";;
    --clave-wifi) shift; CLAVEWIFI="${1:-}";;
    --pais) shift; PAIS="${1:-$PAIS}";;
    --ahora) AHORA=1;;
    --sin-ap) AP=0;;
    --sin-servicio) SERVICIO=0;;
    --solo-local) RED=0;;
    --sin-i2c) I2C=0;;
    --simular) SIMULAR=1;;
    --quitar) QUITAR=1;;
    --vidpid) shift; VIDPID="${1:-}";;
    --usuario) shift; USUARIO="${1:-$USUARIO}";;
    -h|--help) awk 'NR>1 && /^#/ {sub(/^# ?/,""); print; next} NR>1 {exit}' "$0"; exit 0;;
    *) echo "Opción desconocida: $1  (usa --help)"; exit 2;;
  esac
  shift
done

SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
[ "$USUARIO" = "root" ] && echo "AVISO: vas a instalar el servicio para el usuario root; es mejor ejecutar este script con tu usuario normal (por ejemplo pi), sin sudo."
hacer() {                       # ejecuta (o solo muestra con --simular)
  if [ "$SIMULAR" -eq 1 ]; then echo "   [simulado] $*"; return 0; fi
  "$@"
}
paso() { echo; echo "==> $*"; }

if [ "$(uname -s)" != "Linux" ]; then echo "Esto es para Linux (la Raspberry)."; exit 1; fi
[ "$SIMULAR" -eq 1 ] && echo "(modo --simular: no se cambia nada)"
SIM_OPC=""; [ "$SIMULAR" -eq 1 ] && SIM_OPC="--simular"

# ------------------------------------------------------------------ desinstalar
if [ "$QUITAR" -eq 1 ]; then
  paso "Desinstalando"
  hacer $SUDO systemctl disable --now delta-rpi5.service 2>/dev/null || true
  hacer $SUDO rm -f /etc/systemd/system/delta-rpi5.service /etc/udev/rules.d/99-delta-stm32.rules
  hacer $SUDO systemctl daemon-reload
  hacer $SUDO udevadm control --reload-rules
  if [ -x "$AQUI/instalacion/punto_acceso.sh" ]; then "$AQUI/instalacion/punto_acceso.sh" quitar $SIM_OPC || true; fi
  echo "Listo. La carpeta $AQUI y tus archivos (datos/) siguen ahí. Reinicia para que el Wi-Fi vuelva a ser cliente de tu red."
  exit 0
fi

# ------------------------------------------------------------------ 1. dependencias
paso "1/5  Dependencias (python3, numpy, pyserial, NetworkManager + dnsmasq para el punto de acceso)"
if command -v apt-get >/dev/null 2>&1; then
  hacer $SUDO apt-get update -qq
  hacer $SUDO apt-get install -y python3 python3-numpy python3-serial curl network-manager dnsmasq-base iw rfkill
else
  echo "No hay apt-get: instala a mano  numpy  y  pyserial  (pip install -r requirements.txt, mejor en un venv)."
fi

# ------------------------------------------------------------------ 2. permisos del puerto serie
paso "2/5  Permisos: puerto serie (grupo dialout) e I2C de la IMU BNO055 (grupo i2c) para el usuario «$USUARIO»"
if id -nG "$USUARIO" 2>/dev/null | tr ' ' '\n' | grep -qx dialout; then echo "   ya está en dialout"
else hacer $SUDO usermod -aG dialout "$USUARIO"; echo "   añadido (el servicio ya lo trae; para tu terminal hace falta reiniciar)."; fi
GRUPOS="dialout"
if [ "$I2C" -eq 1 ]; then
  if getent group i2c >/dev/null 2>&1; then
    GRUPOS="dialout i2c"
    if id -nG "$USUARIO" 2>/dev/null | tr ' ' '\n' | grep -qx i2c; then echo "   ya está en i2c"
    else hacer $SUDO usermod -aG i2c "$USUARIO"; echo "   añadido a i2c (el servicio ya lo trae; para tu terminal hace falta reiniciar)."; fi
  else echo "   no existe el grupo i2c en este sistema: el servicio solo usará dialout (revisa los permisos de /dev/i2c-1 si la IMU no responde)."; fi
  # activar el I2C y bajar su reloj a 50 kHz: el BNO055 estira el reloj (clock stretching) y el I2C de la Pi lo tolera mal a la velocidad normal
  CFG=""; for f in /boot/firmware/config.txt /boot/config.txt; do [ -f "$f" ] && { CFG="$f"; break; }; done
  if [ -z "$CFG" ]; then echo "   no encuentro /boot/firmware/config.txt (¿no es una Raspberry?): activa el I2C a mano (LEEME_ENCODERS_CASCADA.md, sección 2.2)."
  elif grep -q "^dtparam=i2c_arm=on,i2c_arm_baudrate=50000" "$CFG"; then echo "   I2C ya activado a 50 kHz en $CFG"
  elif [ "$SIMULAR" -eq 1 ]; then echo "   [simulado] copia de seguridad de $CFG y dtparam=i2c_arm=on,i2c_arm_baudrate=50000 (hace falta reiniciar)"
  else
    [ -f "$CFG.delta.bak" ] || $SUDO cp "$CFG" "$CFG.delta.bak"
    if grep -q "^dtparam=i2c_arm=" "$CFG"; then $SUDO sed -i 's|^dtparam=i2c_arm=.*|dtparam=i2c_arm=on,i2c_arm_baudrate=50000|' "$CFG"
    else echo "dtparam=i2c_arm=on,i2c_arm_baudrate=50000" | $SUDO tee -a "$CFG" >/dev/null; fi
    echo "   I2C activado a 50 kHz en $CFG (copia en $CFG.delta.bak); hace falta reiniciar."
  fi
else echo "   (--sin-i2c: no se toca el I2C)"; fi

# ------------------------------------------------------------------ 3. regla udev
paso "3/5  Regla udev (nombre fijo /dev/delta_stm32 y ModemManager fuera)"
if [ -z "$VIDPID" ]; then
  VIDPID="$(lsusb 2>/dev/null | grep -io '0483:[0-9a-f]\{4\}' | grep -vi '0483:df11' | head -n1)"
  [ -z "$VIDPID" ] && { VIDPID="0483:5740"; echo "   no veo la placa conectada: uso el VID:PID habitual de una STM32 con CDC ($VIDPID)"; } || echo "   placa detectada: $VIDPID"
fi
VID="${VIDPID%%:*}"; PID="${VIDPID##*:}"
if [ "$SIMULAR" -eq 1 ]; then echo "   [simulado] escribir /etc/udev/rules.d/99-delta-stm32.rules con idVendor=$VID idProduct=$PID"
else
  sed -e "s/@VID@/$VID/g" -e "s/@PID@/$PID/g" "$AQUI/instalacion/99-delta-stm32.rules" | $SUDO tee /etc/udev/rules.d/99-delta-stm32.rules >/dev/null
  $SUDO udevadm control --reload-rules && $SUDO udevadm trigger
fi

# ------------------------------------------------------------------ clave de acceso de la tableta (la misma en cada arranque)
if [ "$SIMULAR" -eq 0 ]; then
  mkdir -p "$AQUI/datos"
  if [ ! -s "$AQUI/datos/token.txt" ]; then
    python3 -c "import secrets; print(secrets.token_urlsafe(9))" > "$AQUI/datos/token.txt" && chmod 600 "$AQUI/datos/token.txt"
  fi
  [ "$(id -u)" -eq 0 ] && chown -R "$USUARIO": "$AQUI/datos" 2>/dev/null || true
fi

# ------------------------------------------------------------------ 4. punto de acceso Wi-Fi
if [ "$AP" -eq 1 ]; then
  paso "4/5  Punto de acceso Wi-Fi propio de la Raspberry (la tableta se conecta a él)"
  OPAP="--ssid $SSID --pais $PAIS"
  [ -n "$CLAVEWIFI" ] && OPAP="$OPAP --clave $CLAVEWIFI"
  [ "$AHORA" -eq 1 ] && OPAP="$OPAP --ahora"
  # shellcheck disable=SC2086
  "$AQUI/instalacion/punto_acceso.sh" crear $OPAP $SIM_OPC || echo "   !! No se pudo crear el punto de acceso: revisa el mensaje de arriba (lo puedes repetir con ./instalacion/punto_acceso.sh crear)."
else
  paso "4/5  (sin punto de acceso: usarás el Wi-Fi de tu casa; la dirección para la tableta sale al final)"
fi

# ------------------------------------------------------------------ 5. servicio
if [ "$SERVICIO" -eq 1 ]; then
  paso "5/5  Servicio de arranque automático (al encender: servidor + STM32 + homing)"
  OPC=""; [ "$RED" -eq 1 ] && OPC="--red"
  [ "$PUERTO_WEB" != "8765" ] && OPC="$OPC --web-puerto $PUERTO_WEB"
  if [ "$SIMULAR" -eq 1 ]; then echo "   [simulado] /etc/systemd/system/delta-rpi5.service  (usuario $USUARIO, carpeta $AQUI, opciones «$OPC»)"
  else
    # autoprueba SIN hardware (STM32 emulado, otro puerto y carpeta temporal): comprueba que python, numpy y el servidor web funcionan antes de habilitar nada
    TMPD="$(mktemp -d)"
    python3 "$AQUI/servidor.py" --puerto sim --web-puerto 18765 --datos "$TMPD" --sin-homing-auto > "$TMPD/log.txt" 2>&1 &
    PIDP=$!
    for i in $(seq 1 25); do
      [ "$(curl -s -m 2 -o /dev/null -w '%{http_code}' "http://127.0.0.1:18765/salud" 2>/dev/null)" = "200" ] && { SERVIDOR_OK=1; break; }
      kill -0 "$PIDP" 2>/dev/null || break
      sleep 1
    done
    kill "$PIDP" 2>/dev/null; wait "$PIDP" 2>/dev/null
    if [ "$SERVIDOR_OK" -eq 1 ]; then echo "   autoprueba (con la STM32 emulada): el servidor web responde."
    else echo "   !! La autoprueba del servidor FALLÓ. Salida:"; sed 's/^/      /' "$TMPD/log.txt" | tail -n 15; fi
    rm -rf "$TMPD"
    sed -e "s|@USUARIO@|$USUARIO|g" -e "s|@CARPETA@|$AQUI|g" -e "s|@OPCIONES@|$OPC|g" -e "s|@GRUPOS@|$GRUPOS|g" "$AQUI/instalacion/delta-rpi5.service" | $SUDO tee /etc/systemd/system/delta-rpi5.service >/dev/null
    $SUDO systemctl daemon-reload && $SUDO systemctl enable delta-rpi5.service
    echo "   servicio habilitado: arrancará solo cada vez que se encienda la Raspberry."
    if [ "$AHORA" -eq 1 ]; then $SUDO systemctl restart delta-rpi5.service && echo "   servicio arrancado ahora. El homing depende de robot_config.json."; fi
  fi
else
  paso "5/5  (sin servicio: arranca a mano con  python3 $AQUI/servidor.py --red )"
fi

# ------------------------------------------------------------------ resumen
echo
echo "=============================================================================="
echo " Instalación terminada."
if [ "$SERVICIO" -eq 1 ] && [ "$SIMULAR" -eq 0 ]; then
  if [ "$SERVIDOR_OK" -ne 1 ]; then echo " !! La autoprueba del servidor falló: arriba está el error. NO reinicies todavía."; fi
  echo
  [ -f "$AQUI/datos/wifi.txt" ] && sed 's/^/ /' "$AQUI/datos/wifi.txt"
  echo
  if [ "$AHORA" -eq 1 ]; then echo " Ya está en marcha. Conecta la tableta a la red Wi-Fi de arriba y abre la dirección."
  else echo " Ahora reinicia la Raspberry:   sudo reboot      (en el reinicio se crea el Wi-Fi y arranca el robot solo)"; fi
  echo
  echo " ORDEN al encender el robot (los DM556 NO arrancan habilitados: la STM32 los deja libres hasta que el programa los habilita):"
  echo "   1. Enciende la Raspberry con la STM32 por USB. 2. Energiza los DM556 tras comprobar la configuración."
  echo "   3. En la configuración de homing manual, habilita los motores y haz el homing desde la tableta."
fi
echo
echo " Para ver el estado (no mueve el robot):   ./instalacion/punto_acceso.sh estado"
echo " Diagnóstico de la STM32 (con el servicio parado, porque el puerto USB solo lo abre uno):   sudo systemctl stop delta-rpi5 ; python3 $AQUI/diagnostico.py --puerto auto"
echo " El PARO de la tableta NO sustituye a un paro de emergencia que corte la potencia de los drivers."
echo "=============================================================================="
