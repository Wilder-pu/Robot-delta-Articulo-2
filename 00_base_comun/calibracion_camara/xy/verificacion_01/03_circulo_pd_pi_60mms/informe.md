# 03\_circulo\_pd\_pi\_60mms

- Controlador: PD → PI en cascada
- ID: `03_circulo_pd_pi_60mms`
- Estado: completo
- Entorno: robot físico
- Trayectoria: circulo · 60 mm/s
- Identificador de trayectoria: `c1931413bacc395e`
- Duración de referencia: 9.817 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.240 mm RMS, 0.519 mm pico y 0.422 mm P95.
- Vibración 4–35 Hz: 9.609 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
