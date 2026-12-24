# MPC del efector conectado al banco (23/12/2026)

- Modos `mpc_sin_imu` y `mpc_imu` en planes de `corrida_art2.py`; lazo interno = la cascada de `ganancias_art2.json`. Parámetros en `mpc_efector.json` (**sin sintonizar**). Salida extra por corrida: `mpc.csv` y `mpc_computo_ms` en `resumen.json`.
- Ejes de la IMU corregidos en `codigo/robot_config.json`: robot X = -Z sensor, Y = Y, Z = X (medido con las corridas de entrenamiento).
- `01_controladores/sesion_2026-12-23/2_mpc/prueba_mpc_01/`: sin IMU completo (contorno 0,18 mm, retraso +6 ms, cómputo 9 ms de media, 17 ms máx.). Con IMU abortado a 1,7 s: oscilación creciente en Z (margen de encoders). No volver a ejecutarlo sin medir fn, zeta y el ruido de la IMU.
