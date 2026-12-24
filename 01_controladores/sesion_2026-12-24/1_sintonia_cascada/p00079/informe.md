# p00079 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00079`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=27.44, kdp=0.0275, kpv=0.0236, kiv=0.1426, alfa=0.9391, beta=0.1269, slew=46020, vmax=3500.
- Error temporal por cinemática directa: 0.287 mm RMS, 0.717 mm pico y 0.493 mm P95.
- Vibración 4–35 Hz: 2.001 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
