# p00112 cuadrado 300

- Controlador: PD → PI en cascada
- ID: `p00112`
- Estado: completo
- Entorno: robot físico
- Trayectoria: cuadrado · 300 mm/s
- Identificador de trayectoria: `b403e612042acff3`
- Duración de referencia: 2.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.48, kdp=0.0218, kpv=0.0348, kiv=0.0986, alfa=0.9255, beta=0.1548, slew=39070, vmax=3500.
- Error temporal por cinemática directa: 0.222 mm RMS, 0.504 mm pico y 0.362 mm P95.
- Vibración 4–35 Hz: 1.570 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
