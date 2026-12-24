# T\_022 mpc\_sin\_imu estrella\_R50 100

- Controlador: MPC del efector sin IMU + cascada
- ID: `T_022`
- Estado: completo
- Entorno: robot físico
- Trayectoria: estrella · 100 mm/s
- Identificador de trayectoria: `92007853068bbacd`
- Duración de referencia: 8.916 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 0.277 mm RMS, 0.586 mm pico y 0.454 mm P95.
- Vibración 4–35 Hz: 0.845 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
