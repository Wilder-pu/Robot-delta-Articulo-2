# Fase 1 — Identificación en lazo abierto (ident_01, 18/12/2026 UTC)

Corrida real completa (homing → (0,0,−350) → escalones, histéresis, mapa, límite), efector montado, sin cargas extra.
Datos: `escalones_*.csv`, `histeresis.csv`, `mapa.csv`, `limite.csv`, `meta.json`, `corrida.log`. Análisis: `codigo/pruebas/analizar_identificacion.py` → `resultado.json`.

## Modelo por motor (lazo abierto)
| | M1 | M2 | M3 |
|---|---|---|---|
| Ganancia, tramos grandes (mapa, cuentas/paso) | 0,3203 | **0,3225** | 0,3191 |
| Ganancia, escalones de 400 pasos | 0,3175 ± 0,003 | 0,3180 ± 0,003 | 0,3184 ± 0,003 |
| Retardo paso→encoder | ≈ 2–3 ms | ≈ 2–4 ms | ≈ 2–4 ms |
| Constante de tiempo | < 1 ms (a ≥ 2000 pasos/s) | < 1 ms | < 1 ms |
| Zona muerta / histéresis (encoder) | ≈ 2 cuentas (0,09°) | ≈ 2 | ≈ 2 |
| Error de seguimiento máx. (límite, v=7000, a=4·10⁵) | 18 cuentas | **33** | 16 |
| Error pasos–encoder en el mapa (RMS / máx, cuentas) | 1,8 / 4,9 | **9,9 / 21,7** | 1,8 / 3,4 |

- **Dinámica:** el lazo paso→encoder es prácticamente ganancia + retardo de ~2–3 ms (resolución de muestreo ≈ 1,3 ms) con constante de tiempo < 1 ms; a 500 pasos/s el ajuste lo domina la cuantización (1 cuenta). Un escalón de 400 pasos (128 cuentas) se queda ~2 cuentas corto en ambos sentidos: es la zona muerta, no pérdida de pasos.
- **Histéresis:** el encoder repite exactamente (desviación 0 en las 6 repeticiones); llegar desde arriba da 1–2 cuentas menos que desde abajo en los tres motores.
- **M2:** en el mapa da +0,7 % y +1,1 % cuentas/paso respecto a M1 y M3 (confirma el +1 % del paso 0.3), y su error de seguimiento ya es ~17 cuentas a 500 pasos/s mientras M1/M3 tienen 2–8. Es la misma diferencia acumulada (≈1 % de ~1380 cuentas ≈ 14). Sigue sin saberse si está en el paso real (DIP/driver/mecánica) o en el encoder: lo que se vea en la ficha 0.5 (DIP de los DM556) es el siguiente dato.
- **Límite de pérdida de pasos NO encontrado:** ninguna de las 45 combinaciones (3000/5000/7000 pasos/s × 2·10⁴–4·10⁵ pasos/s², ±600 pasos × 5 ciclos) perdió más de 2 cuentas netas. El techo de 7000 pasos/s (≈100°/s) lo pone el firmware (MAX_SPS 8000) y el efecto de la aceleración es solo error de seguimiento (M1 6→18, M2 21→33, M3 6→16 cuentas). Para la Fase 4.3 hace falta subir MAX_SPS/TICK_HZ o cargar el efector.

## Cámara (advertencias)
- En la histéresis el marcador aparece en **tres posiciones discretas** (≈(0,9; −0,75), (−2,1; −2,0) y (3,7; −0,3) mm) con cuentas idénticas: son saltos de ~3–4 mm sin cambio en el encoder, como los de 0.6 (ruido_01). No se guardaron cuadros; causa sin determinar (¿detector, brillo, oscilación del efector que el encoder no ve?). **Hay que filtrarlos o guardar cuadros antes de la Fase 3.** La «histéresis de cámara» de este bloque no es válida por eso.
- Mapa: cámara − FK (con el H de cada z) media 1,44 mm, máx 3,8 (salto en el punto 5); dx medio +1,2 mm y varía con la altura (−1 mm en y a z=−300, +1 mm a z=−400). Consistente con el desfase ya visto en 0.4: **la calibración XY (0.1) hay que rehacerla/verificarla.**

## Qué falta
Cargas (0 y 200 g), prueba con efector retirado para separar holgura del efector, rejilla más fina o más amplia del mapa, y repetir M2 con el DIP revisado. La fricción como tal no se midió (no hay par).
