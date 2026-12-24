"""Artículo 2 · identificación desde cero. Usa los bloques de identificar_motor.py sin ninguna ganancia heredada:
los desplazamientos entre posturas van en LAZO ABIERTO (un movimiento a velocidad constante y una corrección con los
encoders) en vez de la aproximación en lazo cerrado, y la cámara queda con exposición fija de 6 ms.
Mismos argumentos que identificar_motor.py."""
import numpy as np

import identificar_motor as I

V_APROX = 1500.0          # pasos/s
TRAMO_MS = 500
EXPOSICION = 60           # unidades de 100 µs


def aproximar_abierto(self, hw, objetivo):
    for _ in range(2):                                   # movimiento y una corrección
        hw.estado()
        if hw.activo or hw.paro_seg or hw.lazo or not hw.homed:
            raise RuntimeError("STM32 en movimiento, con alarma, en lazo cerrado o sin referencia.")
        p0 = hw.pos.astype(float)
        d = (np.asarray(objetivo, float) - hw.encoders()["c"]) / hw.cfg.cpp
        T = np.abs(d).max() / V_APROX
        if T < 0.005:
            return
        n = max(1, int(np.ceil(T * 1000 / TRAMO_MS)))
        ms = max(5, int(np.ceil(T * 1000 / n)))
        for i in range(1, n + 1):
            hw.mover_pasos(p0 + d * i / n, ms)
        fin = I.time.perf_counter() + T + 5
        while True:
            hw.encoders()
            hw.estado()
            if hw.paro_seg:
                raise RuntimeError("Alarma de seguimiento de la STM32 durante la aproximación.")
            if not hw.activo and hw.libres >= hw.qn - 1:
                break
            if I.time.perf_counter() > fin:
                raise RuntimeError("La aproximación no termina.")
        I.time.sleep(0.5)
    error = np.abs(np.asarray(objetivo, float) - hw.encoders()["c"]).max()
    if error > 60:
        raise RuntimeError(f"La aproximación quedó a {error:.0f} cuentas del objetivo.")


_exposicion = I.V.Camara.exposicion
I.V.Camara.exposicion = lambda self, auto, valor=100: _exposicion(self, False, EXPOSICION)
I.SesionRobot.aproximar = aproximar_abierto

if __name__ == "__main__":
    I.main()
