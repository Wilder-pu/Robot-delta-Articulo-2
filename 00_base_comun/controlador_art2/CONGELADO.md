# Controladores congelados (24/12/2026)
Huellas en `huellas.sha256` (verificar: `sha256sum -c 00_base_comun/controlador_art2/huellas.sha256` desde la raíz).

- Cascada: {"kpp": 17.79, "kdp": 0.0, "kpv": 0.03715, "kiv": 0.1354, "alfa": 0.9465, "beta": 0.1132, "vmax": 3500.0, "slew": 48240.0}
- MPC (mismos pesos con y sin IMU): {"retardo": 2, "cola": 3, "desfase_ref": 5, "tau_i": 0.0224, "fn_hz": 19.5, "zeta": 0.15, "retardo_imu": 1, "vmax": 500.0, "N": 15, "wp": 0.8388, "wv": 0.02996, "wa": 0.1255, "wj": 0.0156, "wc": 0.1, "wN": 1.153, "amax": 5263.0, "jmax": 577100.0, "sigma_a": 3.833, "q_a": 1.322, "k_perp": 9.69}

Criterio común: J = error RMS por encoders + 0,15 vib_perp + 0,05 vib_par (vibración = IMU menos aceleración de referencia, 4–45 Hz).
Presupuesto: semillas + 30 variaciones + 4 finalistas x3, en el robot, con cuadrado 300, círculo 200 y hexágono 450.
Sintonía: cascada J 0,574 (v2: 0,620); MPC J 1,055. Semillas distintas: cascada de exploraciones previas, MPC del simulador.

## Experimento
3 controladores x 4 figuras x 100/200/300/450 mm/s x 4 réplicas x 2 sesiones = 384 corridas (`protocolo/plan_experimento_s1.csv`, `_s2.csv`),
bloques de 48 = una réplica completa, orden aleatorio (semilla 20261224), homing antes de cada corrida, exposición 6 ms. Sin carga.
