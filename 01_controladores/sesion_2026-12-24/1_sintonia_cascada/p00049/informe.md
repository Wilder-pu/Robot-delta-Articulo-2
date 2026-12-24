# p00049 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00049`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=9.584, kdp=0.0303, kpv=0.0302, kiv=0.0502, alfa=0.6894, beta=0.0227, slew=29630, vmax=3500.
- Error temporal por cinemática directa: 0.297 mm RMS, 0.655 mm pico y 0.477 mm P95.
- Vibración 4–35 Hz: 1.584 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
