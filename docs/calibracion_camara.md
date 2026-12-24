# Calibración de la cámara (estado al 16/12/2026)

Cámara Trust USB fija sobre el robot, 1920×1080 a 30 fps (MJPG), exposición automática. A ~384 mm del plano de trabajo más bajo.

## 1. Planos del tablero a varias alturas (`00_base_comun/calibracion_camara/planos/altura_0N`)
Tablero de 14×9 cuadros de 23 mm (bloque de 13×8 esquinas), pegado a una cama que se subió en pasos. Para cada altura:
homing → motores desactivados → el efector baja a mano hasta tocar el papel → z del TCP por FK de los encoders → foto del tablero libre
(`pruebas/medir_altura_plano.py`, `pruebas/capturar_plano.py`).

| Altura | z del tablero (FK, mm) | Escala (mm/px) |
|---|---|---|
| 1 | −390,17 | 0,2551 |
| 3 | −326,24 | 0,2137 |
| 2 | −308,25 | 0,2024 |

Geometría del efector: TCP a 15 mm de la cara inferior y a 25 mm de la cara visible del marcador. Escala lineal en z
(`interfaz_articulo1/plano_camara.py`, `modelo_escala.json`): residuos ≤ 0,07 %; dejando una altura fuera se predice con 0,11–0,43 %.
Cámara (centro óptico efectivo) en z_FK ≈ +5,5 mm; medida con cinta: 384 mm al plano 1.
Pendiente: la diferencia del 4–5 % entre la subida de la cama medida a mano y la de los encoders (los datos de la cinta apoyan a la FK).

## 2. Calibración XY (`xy/xy_01`, `xy/modelo_xy.json`)
Rejilla de 5×5 puntos (40 mm) a z = −400, −350 y −300 mm (TCP). Homografía píxeles → mm (FK) por altura; entre alturas se interpola.
Residuo 0,8–1,0 mm RMS por altura (no baja con polinomios: no es distorsión suave). Hipótesis: inclinación del efector (marcador 25 mm sobre el TCP) o error de la FK.

## 3. Verificación con trayectorias (`xy/verificacion_01`)
Cuadrado, círculo y hexágono de 100 mm a 60 mm/s, z = −350. Lazo cerrado: cámara vs referencia 1,3–1,5 mm RMS (encoders 0,2). Lazo abierto: 2,9–3,6 mm.
La cámara no valida sub-milímetros; sí distingue el lazo abierto del cerrado.

## 4. Velocidad máxima que la cámara sigue (`xy/velocidad_maxima_05`)
Generador propio en lazo abierto, círculo de 100 mm a z = −350, aproximación en una sola recta a 60 mm/s.
La cámara sigue hasta **450 mm/s** (motor al 88 % de los 8000 pasos/s del firmware); a 475 mm/s hay 11,5 % de detecciones falsas.
Exposiciones cortas empeoran (poca luz). Visor en vivo: `pruebas/visor_vivo.py`.

## 5b. Recalibración XY `xy/xy_03` (17/12/2026, tras montar de nuevo el efector)
Misma rejilla que `xy_02` (125 puntos, 5 alturas); 2 puntos sin marcador y 4 descartados por jitter > 0,3 px entre cuadros (los de z = −325 y −300 en el centro: ±0,4–1,0 px frente a ~0,05 normal). RMS por altura (−400…−300): 0,37 / 0,33 / 0,26 / 0,23 / 0,19 mm. `ajustar_xy.py DIR 0.3` fija el umbral de jitter. Respaldo del modelo anterior: `xy/modelo_xy_respaldo_xy02.json`; `xy/modelo_xy.json` = xy_03.
Antes del cambio el desfase cámara − FK no era constante: dx +0,5 → +1,7 mm y dy −0,7 → +0,8 mm de z = −300 a −400. Validación independiente (mapa de la Fase 1, 28 puntos, no usados en el ajuste): xy_02 → sesgo (+1,1; −0,05) mm, RMS 1,43; xy_03 → sesgo (−0,05; −0,35) mm, RMS 0,73 mm (máx 1,34).
**Reserva:** con el modelo nuevo, los homings del paso 0.4 (tomados horas antes) dan cámara − FK = (−0,83; −1,63) mm en (0, 0, −350) (con xy_02: (+0,41; −1,14)). La relación cámara–robot cambió ~1,2–1,5 mm entre esa tanda y la calibración/Fase 1 (efector, marcador o cámara movidos). Antes de cada sesión de la Fase 3 hay que comprobar 3–5 puntos y, si se sale de ~0,5 mm, recalibrar.

## 5. Recalibración XY con el detector nuevo (`xy/xy_02`, 16/12/2026)
Detector del cuadrado negro de 10 mm (recentrado dos veces; descarta el cuadro si no lo ve). Rejilla 5×5 cada 40 mm en 5 alturas (TCP z = −400, −375, −350, −325, −300): 125/125 puntos detectados.
Residuo de la homografía por altura: 0,40 / 0,32 / 0,27 / 0,21 / 0,45 mm RMS (máx 0,69 / 0,53 / 0,46 / 0,44 / 1,62). La calibración anterior (`xy_01`) daba 0,8–1,0 mm: el sesgo era del detector, no de la FK ni del efector.
`xy/modelo_xy.json` es ahora el de `xy_02`. Piso de z: −437,1 mm medido a mano (`espacio_trabajo/z_minimo_01`).
