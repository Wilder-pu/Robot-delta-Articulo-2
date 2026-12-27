# Informe 26/12/2026: experimento final completo (384/384)

## Hecho
- Sesión 2, bloques 3 y 4 (S2_097–S2_192). Análisis completo en `analisis/salida/RESULTADOS.md`.
- Motores sin par (`E 0`). El servicio `delta-rpi5` quedó detenido (vuelve al encender la Pi).

## Resultado
- MPC (con o sin IMU) frente a PD/PI: más error temporal (+0,39 mm) y de contorno por encoders (+0,09 mm), significativo tras Holm.
- Cámara y vibración: sin diferencias significativas.
- MPC con IMU frente a sin IMU: ninguna diferencia significativa tras Holm.

## Para declarar
- Desfase XY de la cámara mayor el 26/12 (ver LEEME del experimento).
- Cómputo del MPC: 41 de 256 corridas con algún ciclo > 20 ms (máximo 34,4 ms).

## Pendiente
- Estudiar qué se puede hacer con las estimaciones con IMU (pedido del usuario). No cambiar los controladores congelados del experimento.
- Punto a punto, robustez, bibliografía y redacción.
