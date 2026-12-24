# p00115 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00115`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=11, kdp=0.0242, kpv=0.0361, kiv=0, alfa=0.6589, beta=0.0278, slew=40140, vmax=3500.
- Error temporal por cinemática directa: 0.325 mm RMS, 0.704 mm pico y 0.572 mm P95.
- Vibración 4–35 Hz: 1.620 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
