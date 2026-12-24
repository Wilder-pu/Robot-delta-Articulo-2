# hvl

- Controlador: PD → PI en cascada
- ID: `20261209_100006_981960_pd_pi`
- Estado: completo
- Entorno: simulación
- Trayectoria: cuadrado · 90 mm/s
- Identificador de trayectoria: `ab9551312bd363a9`
- Duración de referencia: 8.333 s
- Huecos de cola: 0
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Error temporal por cinemática directa: 0.089 mm RMS, 0.238 mm pico y 0.163 mm P95.
- Vibración 4–35 Hz sin valor: IMU simulada a la frecuencia de telemetría.

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
