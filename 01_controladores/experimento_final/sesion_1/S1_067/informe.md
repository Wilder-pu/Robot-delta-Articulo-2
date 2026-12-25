# S1\_067 mpc\_sin\_imu hexagono\_100 100

- Controlador: MPC del efector sin IMU + cascada
- ID: `S1_067`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 100 mm/s
- Identificador de trayectoria: `42bcd7fcfbf4a6b5`
- Duración de referencia: 6.495 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.246 mm RMS, 0.522 mm pico y 0.421 mm P95.
- Vibración 4–35 Hz: 0.860 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
