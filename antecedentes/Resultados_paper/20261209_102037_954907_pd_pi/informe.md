# S1-007

- Controlador: PD → PI en cascada
- ID: `20261209_102037_954907_pd_pi`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 150 mm/s
- Identificador de trayectoria: `c4dc0dde51bda9a7`
- Duración de referencia: 4.330 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.228 mm RMS, 1.295 mm pico y 0.349 mm P95.
- Vibración 4–35 Hz: 1.474 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
