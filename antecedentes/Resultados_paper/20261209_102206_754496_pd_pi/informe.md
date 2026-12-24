# S1-009

- Controlador: PD → PI en cascada
- ID: `20261209_102206_754496_pd_pi`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 300 mm/s
- Identificador de trayectoria: `9f30c00ef59320dd`
- Duración de referencia: 2.400 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.293 mm RMS, 0.549 mm pico y 0.464 mm P95.
- Vibración 4–35 Hz: 2.088 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
