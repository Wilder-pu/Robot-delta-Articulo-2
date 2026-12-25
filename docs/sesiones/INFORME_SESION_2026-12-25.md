# Informe 25/12/2026: experimento final, 240 de 384 corridas

## Estado
- Sesión 1 completa (S1_001–S1_192). Sesión 2: bloque 1 completo (S2_001–S2_048).
- Faltan 144 corridas: S2_049–S2_192 (3 bloques). Comando y precauciones: `01_controladores/experimento_final/LEEME.md`.
- Motores sin par (`E 0`); `delta-rpi5` detenido (vuelve a arrancar al encender la Pi).

## Resultados preliminares (sin estadística)
| Bloques | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS, sesión 1 (mm) | 0,242 | 0,644 | 0,622 |
| Error temporal RMS, sesión 2 bloque 1 (mm) | 0,242 | 0,623 | 0,658 |
| Vibración 4-35 Hz, sesión 1 (m/s²) | 1,815 | 1,886 | 1,831 |
| Vibración 4-35 Hz, sesión 2 bloque 1 (m/s²) | 1,774 | 1,765 | 1,754 |

## Decisiones
- La IMU se presenta como medida independiente de vibración (ver `docs/PLAN_ARTICULO2.md`); banda principal 8-45 Hz, decidida tras ver 96 corridas.
- Condiciones: PD/PI; MPC + PD/PI con encoders; MPC + PD/PI con encoders e IMU.
- Filtro de trayectoria a 19,5 Hz descartado (`analisis/espectro_imu.py`).

## Para revisar en el análisis
- Picos de cómputo del MPC (> 23 ms) en varias corridas completas, anotadas en el LEEME; Chromium estaba abierto (causa no comprobada).
- La vibración varía entre bloques.
- Métricas de vibración en 8-45 Hz: falta calcularlas.

## Pendiente
Terminar corridas, análisis y estadística, punto a punto, robustez, bibliografía y redacción.

`01_controladores/demo_en_vivo/` es una demostración (`codigo/pruebas/demo_vivo.py` y `visor_demo.py`), no parte del experimento.
