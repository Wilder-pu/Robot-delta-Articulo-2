# G\_004 cerrado cuadrado\_100 100

- Controlador: PD → PI en cascada
- ID: `G_004`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 100 mm/s
- Identificador de trayectoria: `95283a1704ff62c5`
- Duración de referencia: 7.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.163 mm RMS, 0.378 mm pico y 0.275 mm P95.
- Vibración 4–35 Hz: 1.207 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
