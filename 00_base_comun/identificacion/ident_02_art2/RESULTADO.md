# Identificación ident_02_art2 (23/12/2026), lazo abierto, desde cero

Homing, (0,0,-350), escalones, histéresis, mapa y límite. Exposición fija 6 ms. Posturas alcanzadas en lazo abierto (`codigo/pruebas/identificar_art2.py`).

| | M1 | M2 | M3 |
|---|---|---|---|
| Ganancia en tramos grandes (cuentas/paso; nominal 0,32) | 0,3203 | 0,3222 | 0,3193 |
| Error pasos-encoder en el mapa, RMS / máx (cuentas) | 2,2 / 5,9 | 9,1 / 20,7 | 1,2 / 2,4 |
| Histéresis (cuentas) | ≈1 | ≈1-2 | ≈1-1,5 |
| Pérdida neta hasta 7000 pasos/s y 4·10^5 pasos/s² (perfil trapezoidal) | 0 | ≤1 | 0 |

- **Retardo paso-encoder:** ajustes entre 0 y 4 ms; a baja velocidad domina la cuantización.
- **Resonancia (preliminar, no usar para diseñar):** 13-14 Hz, ζ ≈ 0,3, ajustada a colas de escalón de pocas cuentas (R² 0,72-0,85). Falta una excitación dedicada.
- **Corrimiento de M2:** en los escalones a 3500 y 5000 pasos/s el desfase pasó de -19 a -84 cuentas, siempre en el mismo sentido; `limite.csv` muestra por eso un error de 101 cuentas. **No se reprodujo** en `diagnostico_m2/` ni en dos secuencias completas en `diagnostico_m2_secuencia/` (desfase estable, -17 a -19). Causa sin determinar.
- **Cámara - cinemática directa:** media 1,6 mm, máx 4,2 mm con la calibración XY del artículo 1: recalibrar XY antes de medir.
- Motores liberados al final (`E 0`).
