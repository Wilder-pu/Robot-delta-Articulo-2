# Paso 0.6 — Ruido en reposo (17/12/2026)

Firmware original, homing correcto (cuentas justo antes del cero: [−1, −2, −1]), aproximación a (0, 0, −350) (FK: −0,13, 0,00, −350,07), drivers sujetando en lazo abierto, parado.
`ruido_01/`: 3 registros de 30 s con cámara (1080p, ~30 fps, exposición automática, detector del cuadrado de 10 mm) y encoders (~790 Hz) a la vez, el primero 5 s después de llegar.
`ruido_01b_solo_camara/`: 3 registros de 30 s solo con la cámara, el robot ya quieto en esa posición.

| Registro | Detección | RMS 2D cámara | máx. 2D | Encoders (std, pico a pico) |
|---|---|---|---|---|
| ruido_01 rep_1 | 81 % | 1,67 mm (contaminado) | 4,8 mm | M2 alternó −1382/−1383 (0,49 cuentas); M1, M3 constantes |
| ruido_01 rep_2 | 100 % | 0,12 mm (ráfaga de ~1,7 px a los 3–6 s; el resto 0,03 px) | 1,97 mm | 0 (constantes) |
| ruido_01 rep_3 | 100 % | 0,015 mm | 0,044 mm | 0 (constantes) |
| ruido_01b (×3) | 100 % | 0,016–0,017 mm | 0,04–0,05 mm | — |

- **Cámara en reposo limpio:** 0,05 px de desviación (≈0,010 mm por eje, 0,016 mm RMS en 2D, máx. 0,05 mm), 100 % de detección, 30,0 fps, jitter de dt 3,5–4,8 ms. El piso de ruido de la cámara es mucho menor que el «~1 mm RMS» que suponía el plan (ese valor era del detector anterior y de las trayectorias en movimiento).
- **Encoders con los drivers sujetando:** 0 cuentas de desviación en los 3 encoders en casi todos los registros; una sola alternancia de 1 cuenta (0,045°) en el M2. No hay deriva medible.
- **Registro 1 contaminado:** entre los 3 y los 30 s hubo ráfagas en que la detección cayó (42–73 %) y el marcador saltó hasta ~17 px (≈4 mm) mientras los encoders seguían constantes. La cámara sola, 90 s más tarde, no lo repite. Causa NO determinada: (a) oscilación del efector que los encoders (en el eje del motor) no ven, que amortiguaría en el registro 2 (compatible con la ráfaga de 3–6 s), o (b) perturbación externa (sombra, movimiento en la sala, exposición automática). Para el protocolo: esperar ≥30 s tras la aproximación antes de medir, y repetir este reposo con cuadros guardados si vuelve a ocurrir (el script guarda hasta 6 cuadros donde falla la detección).
