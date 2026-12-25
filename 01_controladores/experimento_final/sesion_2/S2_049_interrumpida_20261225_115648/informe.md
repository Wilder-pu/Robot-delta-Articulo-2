# S2\_049 mpc\_imu cuadrado\_100 100

- Controlador: MPC del efector con IMU + cascada
- ID: `S2_049`
- Estado: incompleto
- Entorno: robot físico
- Trayectoria: cuadrado · 100 mm/s
- Identificador de trayectoria: `95283a1704ff62c5`
- Duración de referencia: 7.500 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.254 mm RMS, 0.550 mm pico y 0.435 mm P95.
- Vibración 4–35 Hz sin valor: cobertura insuficiente.
- La IMU reportó una pérdida de lectura durante la pasada.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
