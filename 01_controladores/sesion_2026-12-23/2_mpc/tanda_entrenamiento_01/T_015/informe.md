# T\_015 mpc\_imu hexagono\_100 300

- Controlador: MPC del efector con IMU + cascada
- ID: `T_015`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 300 mm/s
- Identificador de trayectoria: `8ade8ee8c6fea309`
- Duración de referencia: 2.165 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=8, kdp=0, kpv=0.027, kiv=0, alfa=0.8807, beta=0.0737, slew=60000, vmax=3500.
- Error temporal por cinemática directa: 0.874 mm RMS, 1.673 mm pico y 1.541 mm P95.
- Vibración 4–35 Hz: 2.396 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
