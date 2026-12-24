# G\_006 cerrado cuadrado\_100 450

- Controlador: PD → PI en cascada
- ID: `G_006`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 450 mm/s
- Identificador de trayectoria: `996db821cc0b1b0c`
- Duración de referencia: 1.667 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.445 mm RMS, 0.852 mm pico y 0.727 mm P95.
- Vibración 4–35 Hz: 2.457 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
