# Informe de sesión 15–16/12/2026 — para retomar

**Retomar:** leer este informe y `docs/PLAN_ARTICULO1.md` (plan por fases; la Fase 0 debe cerrarse antes de la 1). Repositorio nuevo: `~/Documents/articulo_de_investigacion` (git iniciado en `main`, **sin ningún commit todavía**).
La copia anterior sigue en `~/DELTA_CODEX/RESULTADOS_INFORME/Articulo_1` (con videos y las corridas viejas); aquí quedó `archivo_previo/` (ignorado por Git).

## Estado de la Fase 0
| Paso | Estado |
|---|---|
| 0.1 Recalibración XY con el detector del cuadrado de 10 mm | **Hecho**: `00_base_comun/calibracion_camara/xy/xy_02` (125 puntos, 5 alturas); RMS 0,21–0,45 mm (antes 0,8–1,0). `xy/modelo_xy.json` = xy_02 |
| 0.2 Sincronía cámara–STM32 (LED) | Pendiente; preguntar si hay LED. Retardo estimado hoy ≈0,18 s (sin incertidumbre) |
| 0.3 PPR del encoder (8000 cuentas/vuelta) | Pendiente |
| 0.4 Repetibilidad del homing (10 veces) | Pendiente; el homing sigue fallando a veces (`final_no_activado`, `aproximacion_rapida`), sale en el 2.º o 3.º intento |
| 0.5 Ficha de la plataforma | Pendiente (necesita datos del usuario: motor, corriente y microstepping del DM556, masas) |
| 0.6 Ruido en reposo | Pendiente |
| 0.7 IMU | Opcional |

## Resultados clave
- **Escala por planos** (tablero 14×9, 23 mm; bloque 13×8): lineal en z; altura 1 TCP −375,17 (0,2551 mm/px), 3 −311,24 (0,2137), 2 −293,25 (0,2024). Geometría: TCP a 15 mm de la cara inferior y 25 mm bajo el marcador. Diferencia 4–5 % entre la subida de cama medida a mano y la de los encoders, sin resolver.
- **Detector del marcador** (`vision.detectar`): ahora sigue el **cuadrado negro de 10 mm** (recentrado dos veces; `exigir_cuadrado=True` descarta el cuadro si no se ve). El detector anterior sesgaba hasta 2–3 px y era la causa del residuo de ~1 mm.
- **Velocidad máxima que la cámara sigue** (lazo abierto, sin controlador): círculo Ø100 a z=−350: hasta **450 mm/s**; a 475 hay 11,5 % de detecciones falsas. Los motores llegan a ~480 mm/s (7600 pasos/s = 95 % de los 8000 del firmware). Con exposición manual corta empeora (poca luz). Datos: `00_base_comun/calibracion_camara/xy/velocidad_maxima_05`.
- **Cuadrado 100 mm** (prueba preliminar de la cámara; sus datos se retiraron del repositorio por no usarse en el artículo): 100–350 mm/s de velocidad pico por lado (aceleración 2000 mm/s², techo ≈357 mm/s): la cámara siguió en todas (98,9–100 %, 0 % falsos). Este análisis se hizo con la calibración vieja (xy_01); conviene repetirlo con xy_02. Siguiente prueba propuesta: aceleración 4000 mm/s² (techo ≈500 mm/s), empezando en 400 mm/s (riesgo de perder pasos en esquinas).
- **Brecha del lazo abierto (el hallazgo del artículo):** el cuadrado queda corrido/deformado 2–3 mm; ya al inicio el motor 2 tiene −23 cuentas de error de seguimiento (M1 −6, M3 +1..5), que varía con la postura (−14…−26). No crece por vuelta (no es pérdida de pasos en la figura). Causas posibles (sin separar): aproximación desde el home, cero del homing, cuentas/paso de M2, holgura/carga. El usuario revisó el hardware y lo dio por correcto: es la brecha que el lazo cerrado debe corregir.
- **Qué mueve hoy al robot en estas pruebas:** solo cinemática inversa → pasos en lazo abierto (`pruebas/velocidad_maxima_camara.py`). Ningún controlador (ni H7). El controlador cerrado se diseña de cero (Fase 2); no usar ninguna ganancia anterior.
- **Piso de z:** `00_base_comun/espacio_trabajo/z_minimo_01/z_minimo.json`: z TCP mínimo −437,1 mm, medido a mano en (7,2; −24,6); cuentas (−2041, −2233, −2187). No está aplicado como tope en los scripts (pendiente decidir).
- Encoder M3: estaba muerto, el usuario lo arregló; verificado (316–318 cuentas por 1000 pasos, esperado 320).

## Herramientas (en `codigo/pruebas/` e `interfaz_articulo1/`)
`medir_altura_plano.py` (homing, soltar motores, marcar z a mano), `capturar_plano.py`, `calibracion_xy.py` + `ajustar_xy.py` (venv `~/.local/share/delta-analisis/venv/bin/python -I`; ojo: escribe también `xy/modelo_xy.json`, ejecutarlo al final sobre la corrida vigente), `verificar_trayectorias_camara.py`, `velocidad_maxima_camara.py` (`--figura circulo|cuadrado --lado --acel --vivo DIR`), `visor_vivo.py DIR` (imagen, trayectoria real vs cámara, botón PARAR), `plan_factorial.py` (genera `protocolo/plan_corridas.csv`: 144 corridas, orden aleatorio, semilla 20261216, con su sha256), `verificar_encoders_individual.py`, `bajar_a_la_cama.py` (nunca ejecutado con el robot real).

## Notas operativas
- El visor web `delta-rpi5` debe estar detenido (el usuario ejecuta `sudo systemctl stop delta-rpi5`; Claude no tiene sudo). Confirmar siempre zona despejada y paro a mano antes de mover el robot.
- No usar `pkill -f` con nombres de script (mata la propia shell); matar por PID.
- El cero de los encoders se pierde al cerrar el puerto: un homing por sesión de script.
- Python del sistema sin scipy/matplotlib: usar el venv de análisis.

## Pendientes
Fase 0 (0.2–0.7); repetir el análisis del cuadrado con xy_02; decidir el tope de z en el software; calibración intrínseca válida (tablero suelto; Prueba7 inválida); medir con regla el lado real de los cuadros (23 mm); primer commit y repositorio de GitHub (licencia por elegir); `corrida.py` y scripts de las fases 1–5.
