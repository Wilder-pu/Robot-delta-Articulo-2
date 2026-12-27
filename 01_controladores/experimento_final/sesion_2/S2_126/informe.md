# S2\_126 mpc\_imu cuadrado\_100 100

- Controlador: MPC del efector con IMU + cascada
- ID: `S2_126`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 100 mm/s
- Identificador de trayectoria: `95283a1704ff62c5`
- Duración de referencia: 7.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.241 mm RMS, 0.559 mm pico y 0.407 mm P95.
- Vibración 4–35 Hz: 0.848 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
