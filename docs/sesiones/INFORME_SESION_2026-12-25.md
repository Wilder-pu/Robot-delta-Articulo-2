# Informe 25/12/2026: experimento final, 288 de 384 corridas

## Estado (cierre del día)
- Sesión 1 completa (S1_001–S1_192). Sesión 2: bloques 1 y 2 completos (S2_001–S2_096).
- Faltan 96 corridas: S2_097–S2_192 (2 bloques). Comando y precauciones: `01_controladores/experimento_final/LEEME.md`.
- Motores sin par (`E 0`). Al encender la Pi: detener `delta-rpi5`, sacar la STM32 de DFU si aparece así y comprobar la IMU.
- Análisis: `python3 analisis/analisis.py` -> `analisis/salida/RESULTADOS.md`.

## Resultados parciales (288 corridas)
| Métrica | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS (mm) | 0,242 | 0,636 | 0,630 |
| Contorno encoders (mm) | 0,128 | 0,218 | 0,225 |
| Contorno cámara (mm) | 0,405 | 0,471 | 0,486 |
| Vibración 8-45 Hz (m/s²) | 1,752 | 1,784 | 1,736 |

Tras Holm: significativas las diferencias de error temporal y contorno por encoders (PD/PI mejor); no las de cámara ni vibración.

## Decisiones
- La IMU se presenta como medida independiente de vibración (ver `docs/PLAN_ARTICULO2.md`); banda principal 8-45 Hz, decidida tras ver 96 corridas.
- Condiciones: PD/PI; MPC + PD/PI con encoders; MPC + PD/PI con encoders e IMU.
- Filtro de trayectoria a 19,5 Hz descartado (`analisis/espectro_imu.py`).

## Para revisar en el análisis
- Picos de cómputo del MPC (> 23 ms) en varias corridas completas, anotadas en el LEEME; Chromium estaba abierto (causa no comprobada).
- La vibración varía entre bloques.

## Pendiente
Terminar corridas, análisis final, punto a punto, robustez, bibliografía y redacción.

`01_controladores/demo_en_vivo/` es una demostración (`codigo/pruebas/demo_vivo.py` y `visor_demo.py`), no parte del experimento.

Un fallo aislado de lectura de la IMU en S2_049 (se repitió la corrida); si vuelve, revisar el cable.
