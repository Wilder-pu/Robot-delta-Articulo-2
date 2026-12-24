# p00100 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00100`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=19.5, kdp=0.0019, kpv=0.0344, kiv=0.0919, alfa=0.9637, beta=0.1612, slew=45560, vmax=3500.
- Error temporal por cinemática directa: 0.241 mm RMS, 0.520 mm pico y 0.401 mm P95.
- Vibración 4–35 Hz: 1.778 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
