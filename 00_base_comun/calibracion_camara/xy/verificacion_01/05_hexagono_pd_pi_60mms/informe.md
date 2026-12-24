# 05\_hexagono\_pd\_pi\_60mms

- Controlador: PD → PI en cascada
- ID: `05_hexagono_pd_pi_60mms`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 60 mm/s
- Identificador de trayectoria: `bb39ad6f5ba78682`
- Duración de referencia: 10.825 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.190 mm RMS, 0.627 mm pico y 0.346 mm P95.
- Vibración 4–35 Hz: 2.035 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
