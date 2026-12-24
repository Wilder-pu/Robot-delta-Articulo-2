# p00022 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00022`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=9.678, kdp=0.0012, kpv=0.0313, kiv=0, alfa=0.6056, beta=0.0271, slew=39470, vmax=3500.
- Error temporal por cinemática directa: 0.341 mm RMS, 0.726 mm pico y 0.607 mm P95.
- Vibración 4–35 Hz: 1.458 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
