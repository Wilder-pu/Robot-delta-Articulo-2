# DEMO\_2\_mpc\_sin\_imu mpc\_sin\_imu estrella\_R50 100

- Controlador: MPC del efector sin IMU + cascada
- ID: `DEMO_2_mpc_sin_imu`
- Estado: completo
- Entorno: robot físico
- Trayectoria: estrella · 100 mm/s
- Identificador de trayectoria: `92007853068bbacd`
- Duración de referencia: 8.916 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.238 mm RMS, 0.712 mm pico y 0.389 mm P95.
- Vibración 4–35 Hz: 1.394 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
