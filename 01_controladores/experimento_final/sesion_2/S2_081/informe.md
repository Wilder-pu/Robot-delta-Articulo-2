# S2\_081 mpc\_imu hexagono\_100 200

- Controlador: MPC del efector con IMU + cascada
- ID: `S2_081`
- Estado: completo
- Entorno: robot físico
- Trayectoria: hexagono · 200 mm/s
- Identificador de trayectoria: `322d9bd826ceda5e`
- Duración de referencia: 3.248 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=17.79, kdp=0, kpv=0.0372, kiv=0.1354, alfa=0.9465, beta=0.1132, slew=48240, vmax=3500.
- Error temporal por cinemática directa: 0.462 mm RMS, 0.976 mm pico y 0.764 mm P95.
- Vibración 4–35 Hz: 1.313 m/s² RMS.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
