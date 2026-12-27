# Experimento final (empezado el 24/12/2026)
**Sesión 1 completa: S1_001–S1_192 (192/384)**. **Sesión 2, bloques 1 y 2 completos: S2_001–S2_096 (288/384)**. Sigue S2_097–S2_144.

Para seguir (corrida.py omite las completas), desde `codigo/`:

    python3 -u pruebas/corrida_art2.py --plan ../protocolo/plan_experimento_s2.csv --ids S2_097,...,S2_144 --salida ../01_controladores/experimento_final/sesion_2 --verificar-xy --nota "sesion 2, bloque 3"

Al terminar, dejar los motores sin par (enviar `E 0`). Descansar motores entre bloques.

Antes de correr:
- `sha256sum -c 00_base_comun/controlador_art2/huellas.sha256`
- detener `delta-rpi5` (se vuelve a iniciar al encender la Pi).
- si la STM32 aparece en DFU tras apagar: `dfu-util -a 0 -s 0x08000000:leave -U <archivo> -Z 1024` (solo sale del DFU, no graba).

Medias del bloque 1 (1 réplica, preliminar): error temporal RMS cascada 0,255 mm,
MPC sin IMU 0,651, MPC con IMU 0,636; contorno (encoders) 0,129 / 0,218 / 0,224.
MPC: cómputo máximo 21,5 ms (> periodo de 20 ms); declarar como limitación.

## Bloque 2 (25/12/2026)
48/48 completas, sin eventos, detección 100 %, sin huecos de cámara. Medias (1 réplica por bloque, preliminar), RMS temporal / contorno por encoders en mm:
cascada 0,229 / 0,126; MPC sin IMU 0,642 / 0,218; MPC con IMU 0,605 / 0,225.

El primer intento se detuvo en S1_049 porque la IMU marcaba calibración (0,0,0,0) tras el encendido (`bloque2_intento1.log`,
`verificacion_xy_S1_049_tramo1.json`); leída unos segundos después marcaba 3/3 y se relanzó. Antes de correr tras un encendido, comprobarla.

El bloque 1 tuvo una interrupción en S1_019 (KeyboardInterrupt), que se repitió. Verificación XY de S1_001–S1_018 en
`verificacion_xy_S1_001_tramo1.json` y de S1_019–S1_048 en `verificacion_xy_S1_001.json`.

## Bloque 3 (25/12/2026): a medias, S1_097–S1_108 completas (108/384)
S1_109 quedó incompleta ("el ciclo perdió el horizonte de envío"): cómputo del MPC p99 27 ms y máximo 32 ms (habitual 14,5 y 21 ms),
con Chromium abierto en la Pi desde las 10:30. No tener otros programas abiertos durante las corridas.
Para seguir: el mismo comando con S1_097...S1_144 (omite las completas y aparta la incompleta); antes renombrar
bloque3.log y verificacion_xy_S1_097.json con sufijo _tramo1.

### Bloque 3 terminado (25/12/2026)
Segundo tramo desde S1_109: 48/48 completas, sin eventos, detección 100 %. Medias (16 por controlador), temporal / contorno (mm) / vibración 4-35 Hz (m/s²):
cascada 0,248 / 0,128 / 1,975; MPC sin IMU 0,636 / 0,219 / 1,990; MPC con IMU 0,612 / 0,221 / 1,919.
Para revisar en el análisis: cómputo del MPC alto en S1_118 (máx. 27,5 ms) y S1_124 (máx. 34,4 ms), completas; Chromium estaba abierto.
La vibración media del bloque subió en los tres controladores respecto a los bloques 1-2 (causa sin determinar).

## Bloque 4 y cierre de la sesión 1 (25/12/2026)
48/48 completas, sin eventos, detección 100 %. Medias de la sesión 1 (64 por controlador), temporal / contorno (mm) / vibración 4-35 Hz (m/s²):
cascada 0,242 / 0,128 / 1,815; MPC sin IMU 0,644 / 0,218 / 1,886; MPC con IMU 0,622 / 0,224 / 1,831.
Picos de cómputo del MPC en el bloque 4 (corridas completas), revisar en el análisis: S1_153, 155, 156, 174, 176, 185, 186 (máx. 33 ms). Chromium seguía abierto.

## Sesión 2, bloque 1 (25/12/2026)
48/48 completas, sin eventos, detección mínima 100%. Temporal / contorno (mm) / vibración 4-35 Hz (m/s²): PD/PI 0.242 / 0.129 / 1.774; MPC+PD/PI 0.623 / 0.217 / 1.765; MPC+PD/PI+IMU 0.658 / 0.225 / 1.754.
Corridas con cómputo del MPC > 23 ms: S2_003, S2_038, S2_039, S2_040.

## Sesión 2, bloque 2 (25/12/2026)
48/48 completas, sin eventos. El primer intento se detuvo en S2_049 por una pérdida de lectura de la IMU (`bloque2_intento1.log`);
con el robot quieto leyó 60 s sin errores y al relanzar no se repitió. Si vuelve a pasar, revisar el cable de la IMU.

## Sesión 2, bloques 3 y 4 (26/12/2026): experimento completo, 384/384
96/96 completas, sin huecos, detección >= 99 %. Un ciclo del MPC > 23 ms (S2_155, 26,7 ms). Motores sin par al terminar.
La verificación XY dio un desfase mayor que en días anteriores: RMS 2,03 mm (bloque 3) y 2,51 mm (bloque 4) antes de corregir;
residuo tras corregir 0,60 y 0,58 mm (límite 0,7). Causa sin comprobar. Declararlo al reportar las medidas de cámara.
