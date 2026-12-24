# M2 quieto mientras vibran M1 y M3 a 12 Hz (23/12/2026)

M2 cedió 4 cuentas en los dos primeros bloques y después nada: el fallo grande (-65 en ident_02, -39 en vib_02) es intermitente.
Descartado: error de conteo del encoder (la cámara no vio el desplazamiento de ~5 mm que habría causado en vib_02) y el fallo de DIR (ya corregido; M2 no recibía pulsos).
Posible, sin confirmar: corriente del DM556 de M2 (DIP), borne de fase o de señal que falla con vibración, el driver mismo.
