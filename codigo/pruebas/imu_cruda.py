"""Pone el BNO055 en modo SOLO ACELERÓMETRO (sin fusión): ±8 g, 125 Hz de ancho de banda, 200 lecturas/s, con la gravedad incluida
(el efector de un delta no se inclina: es una constante que el análisis quita). Importar ANTES de crear el banco."""
import imu_bno055 as B

ACC_DATA, ACC_CONFIG, MODO_ACC = 0x08, 0x08, 0x01


def iniciar(self, perfil=None):
    _original(self, perfil)                                   # reinicio, unidades y perfil de calibración
    self.bus.escribir(B.OPR_MODE, [B.MODO_CONFIG]); self._dormir(0.025)
    self.bus.escribir(B.PAGE_ID, [0x01])
    self.bus.escribir(ACC_CONFIG, [0b000_100_10])             # normal · 125 Hz · ±8 g
    self.bus.escribir(B.PAGE_ID, [0x00])
    self.bus.escribir(B.OPR_MODE, [MODO_ACC]); self._dormir(0.03)
    return True


def lectura(self):
    b = self.bus.leer(ACC_DATA, 6)
    return B.np.frombuffer(b, dtype="<i2").astype(float) * B.LSB_ACC


_original = B.BNO055.iniciar
B.BNO055.iniciar = iniciar
B.BNO055.lia = lectura
B.BNO055.calibracion = lambda self: (0, 3, 3, 0)              # sin fusión no hay estado de calibración
_init = B.ImuBNO055.__init__
B.ImuBNO055.__init__ = lambda self, *a, **k: (_init(self, *a, **k), setattr(self, "hz", 200.0))[0]
