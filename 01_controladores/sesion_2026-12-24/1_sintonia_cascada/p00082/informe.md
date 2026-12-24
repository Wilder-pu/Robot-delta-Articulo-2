# p00082 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00082`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=9.422, kdp=0.0289, kpv=0.023, kiv=0.1132, alfa=0.5038, beta=0.0318, slew=34680, vmax=3500.
- Error temporal por cinemática directa: 0.282 mm RMS, 0.589 mm pico y 0.471 mm P95.
- Vibración 4–35 Hz: 1.551 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
