# Paso 0.4 — Repetibilidad del homing (17/12/2026)

`homing_01/` (script `codigo/pruebas/repetibilidad_homing.py`): 10 homings seguidos (el primero al abrir la sesión, los otros 9 con `rehoming` sobre la misma conexión). Tras cada uno: marcador de la cámara en la pose de homing,
aproximación a (0, 0, −350) con los encoders recién puestos a cero, 8 s de reposo y medición (30 cuadros de la cámara, FK y cuentas). Firmware original.

| Medida | Media | Desv. est. | Rango |
|---|---|---|---|
| Homings correctos | 10/10, 0 reintentos | | |
| Cuentas antes de fijar el cero (M1 / M2 / M3) | −1,9 / −1,5 / −1,5 | 0,32 / 0,53 / 0,53 | 1 / 1 / 1 cuenta (0,045°) |
| Duración del homing | 4,1 s (el primero 8,3 s) | | |
| Marcador en z = −350 [px] (u, v) | 974,66 / 552,16 | 0,41 / 0,42 | 1,44 / 1,31 |
| Marcador en z = −350 [mm, cámara] (x, y) | 0,35 / −1,24 | 0,086 / 0,092 | 0,29 / 0,31 |
| **Posición del efector, RMS 2D respecto a su media** | **0,12 mm** (máx. 0,19 mm) | | |
| FK en el punto (x, y, z) | −0,06 / −0,10 / −350,16 | 0,02 / 0,04 / 0,01 | ≤ 0,12 mm |
| Cuentas finales (M1 / M2 / M3) | −1382 / −1382,9 / −1382 | 0 / 0,32 / 0 | 0 / 1 / 0 |

- **Conclusión:** el homing es repetible: el cero de los encoders cae siempre dentro de ±1 cuenta (0,045°) y el efector vuelve al mismo punto físico con 0,12 mm RMS (el ruido de la cámara en reposo es 0,016 mm, así que ~0,1 mm es la variación real del homing). El homing **no** explica el error sistemático de 2–3 mm del M2 en lazo abierto: no es aleatorio entre homings. Queda como candidato el sesgo fijo (el mismo en cada homing) y la razón cuentas/paso del M2 (+1 %, paso 0.3): con ~1380 cuentas de recorrido, 1 % son ~14 cuentas, del orden de los −14…−26 cuentas de error del M2 que se observaban. Hipótesis sin probar; la separa la Fase 1 (mapa del error pasos–encoder y cámara).
- **El homing falló a veces en sesiones anteriores** (`final_no_activado`, `aproximacion_rapida`); en esta sesión no falló ninguna vez en 10 + 1 homings (los dos anteriores de hoy tampoco). Con el firmware actual cargado hoy es posible que el problema ya no aparezca, pero con 11 casos no se puede asegurar.
- **Aviso sobre la calibración XY (0.1):** la cámara ve el marcador en (0,35; −1,24) mm del punto que la FK da como (−0,06; −0,10), es decir un **desfase fijo de ≈1,2 mm** (mayor que el RMS 0,27 mm de la calibración en z = −350). Es constante entre los 10 homings, así que no es del homing. Probable causa: el efector se quitó y se volvió a montar hoy (prueba del celular) y el marcador quedó en otro lugar respecto al TCP. Hay que verificar/rehacer la calibración XY antes de las corridas de la Fase 3, o comprobar que el efector quedó como en `xy_02`.
