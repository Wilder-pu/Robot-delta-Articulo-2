# S1-009

- Controlador: PD → PI en cascada
- ID: `20261209_102129_922375_pd_pi`
- Estado: incompleto
- Entorno: robot físico
- Trayectoria: hexagono · 300 mm/s
- Identificador de trayectoria: `9f30c00ef59320dd`
- Duración de referencia: 2.400 s
- Huecos de cola: sin medición
- Parámetros de la pasada: kpp=7, kdp=0.01, kpv=0.12, kiv=0.6, alfa=0.4, beta=0.06, slew=40000, vmax=2500.
- Vibración 4–35 Hz sin valor: sin cobertura.
- 'H' -> err final_no_activado

La posición se reconstruye con los encoders mediante cinemática directa.
La medición óptica, al procesarse, se guarda en optica.json y optica.csv.

[Referencia](referencia.csv) · [Seguimiento](seguimiento.csv) · [IMU](imu.csv) · [Resumen](resumen.json)
