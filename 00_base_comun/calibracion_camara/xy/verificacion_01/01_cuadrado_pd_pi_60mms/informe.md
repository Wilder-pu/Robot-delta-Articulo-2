# 01\_cuadrado\_pd\_pi\_60mms

- Controlador: PD → PI en cascada
- ID: `01_cuadrado_pd_pi_60mms`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 60 mm/s
- Identificador de trayectoria: `e9e7bfe988f45813`
- Duración de referencia: 12.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.203 mm RMS, 0.517 mm pico y 0.392 mm P95.
- Vibración 4–35 Hz: 5.509 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
