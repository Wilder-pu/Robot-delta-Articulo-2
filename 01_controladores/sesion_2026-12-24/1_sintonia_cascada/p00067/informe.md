# p00067 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00067`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=24.51, kdp=0.0221, kpv=0.0244, kiv=0.1782, alfa=1, beta=0.151, slew=45430, vmax=3500.
- Error temporal por cinemática directa: 0.265 mm RMS, 0.543 mm pico y 0.473 mm P95.
- Vibración 4–35 Hz: 2.030 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
