# Actuadores y geometría (ficha 0.5, parcial) — 20/12/2026

- **Motores:** 3 motores paso a paso NEMA 23 de dos fases, 4 cables (bipolares). Placa sin referencia legible. Datos: 200 pasos/vuelta (1,8°), corriente 4,2 A, resistencia 0,9 Ω por bobina, inductancia 3,8 mH, par de retención 2,8 N·m. El driver DM556 se ajustó a 4,3 A.
- **Drivers:** DM556 (3), configurados por el usuario a **25 000 pulsos por vuelta** (micropaso 125) y **4,3 A** de corriente.
- **Encoders:** GHST58-6G2000BMP526, 2000 pulsos por canal, x4 = 8000 cuentas/vuelta (0,045°), con índice Z; montados en el eje del motor, sin reducción.
- **Controlador:** STM32F407 (F4VE), firmware `delta_stm32f4ve.ino` (DELTA-FW 4, tick 20 kHz, MAX_SPS 8000). Host: Raspberry Pi 5.
- **Geometría:** la del CAD (Rb 86,5 mm, L1 137,746 mm, L2 340 mm, Re 25,786 mm), validada por el usuario (20/12/2026) como correcta. Una medición previa dio Rb = 87,502 mm (1 mm más) y no se adopta.
- **Ángulo de HOME:** el código usa 34,77° sobre la horizontal; el encoder dio 33,975° (M1) y el usuario ≈ 33,9°. Se conserva 34,77° (ver `angulo_home/RESULTADO.md`). El ángulo de HOME de los motores está establecido por la geometría del robot.
