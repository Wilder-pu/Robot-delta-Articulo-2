"""STM32 EMULADO con el firmware 4 (encoders + indice Z + lazos PD/PI): para probar y ver todo en la tableta SIN hardware (--puerto sim).

Es una réplica en Python de delta_stm32f4ve.ino (mismo protocolo: V H F L G ? S Z E B Y R + Q X N K W J M T C, mismos errores) con un reloj
virtual y una FÍSICA sencilla de cada motor + su encoder:
    pasos que da el driver -> (pasos perdidos al azar) -> holgura entre motor y brazo -> brazo -> encoder (cuentas, indice Z, signo, ruido)
Los lazos cerrados (observador alfa-beta, referencia Hermite cúbica, PD de posicion + PI de velocidad, antiwindup, limites suaves, paro por
error de seguimiento) son el MISMO algoritmo del firmware a 1 kHz.  pruebas/probar_emulador_vs_firmware.py compara este emulador contra el
.ino real compilado (necesita g++) y exige que las trazas coincidan.

Lo que NO imita: tiempos de la ISR, ruido electrico, el USB, la mecanica real.  La holgura / pasos perdidos son parametros para probar el lazo.
"""
import math
import numpy as np
import delta_fisico as fis


class Stm32Emulado(fis.ArduinoEmulado):
    TICK_HZ, MAX_SPS, QN = 20000, 8000, 24
    RQN, CTRL_HZ, CPR = 8, 1000, 8000

    def __init__(self, tiempo_real=False, frac=64, ena=True, ventosa=True, ena_arranque=False, z_dist=None, cpp_real=None,
                 esign=(1, 1, 1), slip=0.0, holgura=0.0, ruido=0.0, sw_jitter=0.0, semilla=1234, enc_off=(0.0, 0.0, 0.0), indice=True, pasos_rev=fis.PASOS_REV_PREDETERMINADOS):
        super().__init__(tiempo_real=tiempo_real, frac=frac, ena=ena, ventosa=ventosa, ena_arranque=ena_arranque)
        self.banner = "listo DELTA-FW 4 (emulado)"
        self.rng = np.random.default_rng(semilla)
        # ---- física (la "verdad" que el firmware no conoce)
        self.pasos_rev = int(pasos_rev)
        self.cpp = self.CPR / self.pasos_rev
        self.cpp_real = self.cpp if cpp_real is None else float(cpp_real)
        self.esign = np.array(esign, float)
        self.z_dist = np.array(z_dist, float) if z_dist is not None else np.array([200, 250, 300]) / self.cpp
        escala = self.pasos_rev / 3200
        self.enc_off = self.z_dist * self.cpp_real * self.esign + np.array(enc_off, float)      # el indice Z cae z_dist pasos por debajo del final de carrera
        self.slip = np.broadcast_to(np.asarray(slip, float), (3,)).copy(); self.holgura = float(holgura); self.ruido = float(ruido)
        self.sw_jitter = float(sw_jitter); self.tiene_indice = bool(indice)
        self.joint = np.full(3, -150.0 * escala); self.motor = self.joint.copy(); self.perdidos = np.zeros(3, np.int64); self.pulsos = np.zeros(3, np.int64)
        self.raw_init = np.array([self._raw(i) for i in range(3)]); self.raw_init = np.rint(self.raw_init)
        self.sw = np.zeros(3); self.tope = np.full(3, 3.0 * escala); self.bloqueo = np.full(3, -1e18)
        # ---- estado del firmware
        self.enc_sg = np.ones(3); self.enc_cero = np.zeros(3)
        self.z_visto = np.zeros(3, bool); self.z_cnt = np.zeros(3)
        self.idx_busca = 0; self.W = 200; self.W_para = True; self.paro_seg = False; self.paro_motor = 0; self.paro_valor = 0
        self.lazo = False; self.rq = []; self.rvacios = 0
        self.kpp, self.kdp, self.kpv, self.kiv, self.alfa, self.beta, self.slew, self.vmaxc = 20.0, 0.0, 0.4, 4.0, 0.4, 0.06, 40000.0, 2500.0
        self.eventos_fw = []                 # los "# ..." que mandaría el firmware (el enlace emulado los reparte)
        self._lazo_reset(); self._t_ctrl = 0.0; self._pf = np.zeros(3)
        self.ctrl_n = 0

    # ------------------------------------------------------------------ física
    def _raw(self, i): return self.joint[i] * self.cpp_real * self.esign[i] + self.enc_off[i]

    def _enc_ext_i(self, i, ruido=True):
        r = self._raw(i)
        if ruido and self.ruido > 0: r += (self.rng.random() * 2 - 1) * self.ruido
        return self.enc_sg[i] * (math.floor(r + 0.5) - self.raw_init[i])

    def enc_cuentas(self, i=None, ruido=True):
        """Cuentas que el firmware ve (con su signo y su cero)."""
        if i is None: return np.array([self._enc_ext_i(k, ruido) - self.enc_cero[k] for k in range(3)])
        return self._enc_ext_i(i, ruido) - self.enc_cero[i]

    def encoder_real(self): return np.array([self.enc_cuentas(k, False) for k in range(3)])

    def _fisica(self, dp):
        """dp: pasos que el firmware acaba de emitir (con signo). Aplica pasos perdidos, bloqueo y holgura."""
        for i in range(3):
            n = int(dp[i])
            if n == 0: continue
            self.pulsos[i] += n; d = 1 if n > 0 else -1
            for _ in range(abs(n)):
                if self.slip[i] > 0 and self.rng.random() < self.slip[i]: self.perdidos[i] += 1; continue
                nuevo = self.motor[i] + d
                if d < 0 and nuevo < self.bloqueo[i]: self.perdidos[i] += 1; continue
                self.motor[i] = nuevo
            h = self.holgura * 0.5
            if h > 0:
                if self.motor[i] - self.joint[i] > h: self.joint[i] = self.motor[i] - h
                elif self.motor[i] - self.joint[i] < -h: self.joint[i] = self.motor[i] + h
            else: self.joint[i] = self.motor[i]
            if self.joint[i] > self.tope[i]: self.joint[i] = self.tope[i]; self.motor[i] = self.tope[i] + h

    def girar_a_mano(self, i, pasos):
        """Para pruebas: el brazo i se mueve `pasos` (con signo) sin que el firmware dé pasos (como pasos perdidos de golpe)."""
        self.joint[i] += pasos; self.motor[i] += pasos

    def _fc(self, i): return self.joint[i] >= self.sw[i] - 1e-9

    # ------------------------------------------------------------------ lazo cerrado (mismo algoritmo que el firmware, a CTRL_HZ)
    def _lazo_reset(self):
        self.rp0 = np.zeros(3); self.rv0 = np.zeros(3); self.rp1 = np.zeros(3); self.rv1 = np.zeros(3); self.rT = 0.0; self.rD = 0.0; self.rAct = False
        self.pref = np.zeros(3); self.vref = np.zeros(3); self.qh = np.zeros(3); self.vh = np.zeros(3); self.iacc = np.zeros(3); self.vcmd = np.zeros(3)
        self.u_sps = np.zeros(3); self.rmoviendo = False

    def _lazo_iniciar(self):
        m = self.enc_cuentas(ruido=False)
        self._lazo_reset(); self.qh = m.astype(float).copy(); self.pref = self.qh.copy(); self.rp0 = self.qh.copy(); self.rp1 = self.qh.copy()
        self.rq = []; self.rvacios = 0; self._pf = self.pos.astype(float).copy()

    def _lazo_parar(self):
        self.vcmd[:] = 0; self.iacc[:] = 0; self.u_sps[:] = 0
        self.rp0 = self.rp1 = self.pref = self.qh.copy(); self.rp0 = self.qh.copy(); self.rp1 = self.qh.copy(); self.pref = self.qh.copy()
        self.rv0 = np.zeros(3); self.rv1 = np.zeros(3); self.vref = np.zeros(3); self.rq = []; self.rAct = False; self.rT = 0.0; self.rmoviendo = False

    def _lazo_falla(self, motor, e):
        self.vcmd[:] = 0; self.iacc[:] = 0; self.u_sps[:] = 0; self.rq = []; self.rAct = False; self.rmoviendo = False
        self.paro_motor = motor; self.paro_valor = int(e); self.paro_seg = True
        self._tras_paro()

    def _tras_paro(self):                        # lo que hace el loop() del firmware al ver paro_seg
        self.cola.clear(); self.act = None; self.moviendo = False
        self._pf = self.pos.astype(float); self.pq = self.pos.astype(float); self.ultimo = self.pos * self.frac
        self.lazo = False; self.homed = False; self.lim_ok = False
        self.eventos_fw.append(f"PARO por error de seguimiento en el motor {self.paro_motor + 1}: {self.paro_valor} cuentas. Rearma (R) y repite el homing")

    def _paso_lazo(self):
        dt = 1.0 / self.CTRL_HZ; self.ctrl_n += 1
        m = self.enc_cuentas().astype(float)
        qp = self.qh + self.vh * dt; r = m - qp
        self.qh = qp + self.alfa * r; self.vh = self.vh + (self.beta / dt) * r
        self.rT += dt
        while True:
            if self.rAct:
                if self.rT < self.rD: break
                self.rT -= self.rD; self.rAct = False
            if not self.rq: self.rT = 0.0; break
            p, v, dur = self.rq.pop(0)
            self.rp0 = self.rp1.copy(); self.rv0 = self.rv1.copy(); self.rp1 = p; self.rv1 = v; self.rD = dur; self.rAct = True; self.rmoviendo = True
        if self.rAct:
            u = self.rT / self.rD; u2 = u * u; u3 = u2 * u
            h00 = 2 * u3 - 3 * u2 + 1; h10 = u3 - 2 * u2 + u; h01 = -2 * u3 + 3 * u2; h11 = u3 - u2
            d00 = 6 * u2 - 6 * u; d10 = 3 * u2 - 4 * u + 1; d01 = -d00; d11 = 3 * u2 - 2 * u
            D = self.rD
            self.pref = h00 * self.rp0 + h10 * D * self.rv0 + h01 * self.rp1 + h11 * D * self.rv1
            self.vref = (d00 * self.rp0 + d10 * D * self.rv0 + d01 * self.rp1 + d11 * D * self.rv1) / D
        else:
            self.pref = self.rp1.copy(); self.vref = np.zeros(3)
            if self.rmoviendo: self.rvacios += 1; self.rmoviendo = False
        for i in range(3):
            e = self.pref[i] - self.qh[i]
            if abs(e) > self.W:
                if self.W_para: self._lazo_falla(i, e); return
                self.paro_motor = i; self.paro_valor = int(e)
            w = self.vref[i] + self.kpp * e + self.kdp * (self.vref[i] - self.vh[i])
            w = min(max(w, -self.vmaxc), self.vmaxc)
            ev = w - self.vh[i]
            vc = w + self.kpv * ev + self.iacc[i]
            dv = vc - self.vcmd[i]; dm = self.slew * dt
            dv = min(max(dv, -dm), dm)
            self.vcmd[i] += dv
            sps = self.vcmd[i] / self.cpp
            smax = 0.98 * self.MAX_SPS; sat = False
            if sps > smax: sps = smax; sat = True
            elif sps < -smax: sps = -smax; sat = True
            p_ = int(self.pos[i])
            if (sps > 0 and p_ >= self.hi[i]) or (sps < 0 and p_ <= self.lo[i]): sps = 0.0; self.vcmd[i] = 0.0; sat = True
            if not sat:
                self.iacc[i] += self.kiv * ev * dt
                lim = 0.25 * self.vmaxc
                self.iacc[i] = min(max(self.iacc[i], -lim), lim)
            self.u_sps[i] = sps
        # generador de pasos: acumulador de fase (igual que la ISR a 20 kHz con velocidad constante dentro de cada periodo del lazo)
        pos0 = self.pos.copy()
        self._pf = self._pf + self.u_sps * dt
        self.pos = np.floor(self._pf + 0.5).astype(np.int64)
        self._fisica(self.pos - pos0)
        self.t += dt

    def _avanzar_lazo(self, dt):
        self._t_ctrl += dt; n = int(self._t_ctrl * self.CTRL_HZ + 1e-9)
        for _ in range(n):
            if not self.lazo: break
            self._paso_lazo()
        self._t_ctrl -= n / self.CTRL_HZ
        if not self.lazo: self.t += max(0.0, self._t_ctrl); self._t_ctrl = 0.0

    def _avanzar_mov(self, dt):
        if self.lazo:
            self._avanzar_lazo(dt); return
        pos0 = self.pos.copy()
        super()._avanzar_mov(dt)
        self._fisica(self.pos - pos0)
        if self.homed and not self.paro_seg:                       # lazo abierto: encoder contra pasos mandados
            e = self.enc_cuentas(ruido=False) - self.cpp * self.pos
            i = int(np.argmax(np.abs(e)))
            if abs(e[i]) > self.W:
                self.paro_motor = i; self.paro_valor = int(e[i])
                if self.W_para: self.paro_seg = True; self._tras_paro()

    # ------------------------------------------------------------------ homing con indice Z
    def _homing(self):
        if self.paro_seg: return "err seguimiento"
        if self.lazo: return "err modo_lazo"
        if self.act or self.cola: return "err ocupado"
        if not self.ena_on: return "err deshabilitado"
        if not self.potencia: return "err aproximacion_rapida"
        if self.eventos_fw is not None: self.eventos_fw.append("fase 1: aproximacion rapida")
        sw = self.sw + (self.rng.random(3) * 2 - 1) * self.sw_jitter       # el final se dispara en un sitio algo distinto cada vez
        self.joint = sw.copy(); self.motor = sw.copy()
        self.pos[:] = 0; self.pq[:] = 0; self.ultimo[:] = 0; self._pf = np.zeros(3); self.lim_ok = False; self.homed = True
        self.z_visto[:] = False; self.vacios = 0; self.moviendo = False
        self.enc_cero = np.array([self._enc_ext_i(i, False) for i in range(3)], float)
        if self.idx_busca > 0 and self.tiene_indice:
            self.eventos_fw.append("fase 3: buscando el indice Z de los encoders (los brazos se alejan despacio) ...")
            for i in range(3):
                for n in range(0, self.idx_busca + 1):
                    raw0 = ((sw[i] - n) * self.cpp_real * self.esign[i] + self.enc_off[i]); raw = math.floor(raw0 + 0.5)
                    prev = ((sw[i] - n + 1) * self.cpp_real * self.esign[i] + self.enc_off[i]); prev = math.floor(prev + 0.5)
                    act = (raw % self.CPR) < 4; act_prev = act if n == 0 else (prev % self.CPR) < 4
                    if act and not act_prev:
                        self.z_visto[i] = True; self.z_cnt[i] = self.enc_sg[i] * (raw - self.raw_init[i]); break
                self.eventos_fw.append(f"M{i + 1}: indice Z " + (f"encontrado, a {int(self.z_cnt[i] - self.enc_cero[i])} cuentas del final" if self.z_visto[i] else "NO encontrado (se usa el final de carrera)"))
        self.eventos_fw.append("HOMING COMPLETADO (emulado)")
        return "ok"

    # ------------------------------------------------------------------ protocolo
    def _ref_libres(self): return self.RQN - 1 - len(self.rq)

    def io(self, linea, timeout=1.0):
        c = linea.strip()
        if not c: return "err comando"
        k = c[0]
        try:
            if c == "V":
                return (f"DELTA-FW 4 tick={self.TICK_HZ} maxsps={self.MAX_SPS} qn={self.QN} frac={self.frac} ena={int(self.tiene_ena)} vent={int(self.tiene_vent)}"
                        f" spr={self.pasos_rev} enc=1 cpr={self.CPR} idx={int(self.tiene_indice)} lazo=1")
            if k == "H": return self._homing()
            if k == "F": return "fc " + " ".join("1" if self._fc(i) else "0" for i in range(3))
            if k == "G":
                if self.paro_seg: return "err seguimiento"
                if self.lazo: return "err modo_lazo"
                return super().io(linea, timeout)
            if k == "?":
                p = self.pos; cu = self.enc_cuentas(ruido=False)
                return (f"st {p[0]} {p[1]} {p[2]} {self._libres()} {1 if self.act else 0} {1 if self.homed else 0} {self.vacios}"
                        f" {int(self.ena_on)} {int(self.bomba_on)} {int(self.valv_on)} {int(cu[0])} {int(cu[1])} {int(cu[2])} {int(self.paro_seg)} {int(self.lazo)} {self.rvacios}")
            if k == "S":
                super().io("S", timeout); self._lazo_parar() if self.lazo else None; self._pf = self.pos.astype(float); return "ok"
            if k == "E":
                r = super().io(linea, timeout)
                if r == "ok" and not self.ena_on:
                    self.lazo = False; self.paro_seg = False; self._lazo_reset(); self._pf = self.pos.astype(float); self.rq = []
                return r
            if k == "R":
                self.paro_seg = False; self.lazo = False; self.rq = []; return "ok"
            if k == "Q":
                m = self.enc_cuentas(ruido=False)
                e = (self.pref - self.qh) if self.lazo else (m - self.cpp * self.pos)
                v = self.vh if self.lazo else np.zeros(3); u = self.u_sps if self.lazo else np.zeros(3)
                return "enc " + " ".join(str(int(round(x))) for x in (*m, *e, *v, *u))
            if k == "X":
                return "idx " + " ".join(f"{int(self.z_visto[i])} {int(self.z_cnt[i] - self.enc_cero[i]) if self.z_visto[i] else 0}" for i in range(3))
            a = c[1:].split()
            if k == "N":
                if self.lazo: return "err ocupado"
                if len(a) not in (0, 3): return "err sintaxis"
                v = [int(x) for x in a] if a else [0, 0, 0]
                for i in range(3): self.enc_cero[i] = self._enc_ext_i(i, False) - v[i]
                return "ok"
            if k == "K":
                if self.lazo: return "err ocupado"
                v = [int(x) for x in a]
                if len(v) != 4: return "err sintaxis"
                if not (4096 <= v[0] <= 4194304) or any(s not in (1, -1) for s in v[1:]): return "err valor"
                for i in range(3):
                    if v[1 + i] != self.enc_sg[i]:
                        self.enc_cero[i] = -self.enc_cero[i]; self.z_cnt[i] = -self.z_cnt[i]; self.enc_sg[i] = v[1 + i]
                self.cpp = v[0] / 65536.0; return "ok"
            if k == "W":
                v = [int(x) for x in a]
                if len(v) != 2: return "err sintaxis"
                if not (1 <= v[0] <= 100000) or v[1] not in (0, 1): return "err valor"
                self.W = v[0]; self.W_para = bool(v[1]); return "ok"
            if k == "J":
                if len(a) != 1: return "err sintaxis"
                v = int(a[0])
                if not 0 <= v <= 6000: return "err valor"
                self.idx_busca = v; return "ok"
            if k == "M":
                v = int(a[0])
                if v == 0:
                    if self.lazo: self.lazo = False; self.cola.clear(); self.ultimo = self.pos * self.frac; self.pq = self.pos.astype(float); self.act = None
                    return "ok"
                if self.lazo: return "ok"
                for cond, err in ((self.paro_seg, "err seguimiento"), (not self.ena_on, "err deshabilitado"), (not self.homed, "err sinhoming"), (not self.lim_ok, "err sinlimites"),
                                  (bool(self.act or self.cola), "err ocupado")):
                    if cond: return err
                self._lazo_iniciar(); self.lazo = True; return "ok"
            if k == "T":
                if not a:
                    return "tun " + " ".join(f"{x:.4f}" for x in (self.kpp, self.kdp, self.kpv, self.kiv, self.alfa, self.beta)) + f" {self.slew:.1f} {self.vmaxc:.1f}"
                f = [float(x) for x in a]
                if len(f) != 8: return "err sintaxis"
                if not all(0.0 <= x < 1e7 for x in f) or f[4] <= 0 or f[4] > 1 or f[5] > 1 or f[6] <= 0 or f[7] <= 0: return "err valor"
                (self.kpp, self.kdp, self.kpv, self.kiv, self.alfa, self.beta, self.slew, self.vmaxc) = f; return "ok"
            if k == "C":
                if self.paro_seg: return "err seguimiento"
                if not self.lazo: return "err modo_abierto"
                if not self.ena_on: return "err deshabilitado"
                if not self.homed: return "err sinhoming"
                v = [int(x) for x in a]
                if len(v) != 7: return "err sintaxis"
                if v[6] < 5 or v[6] > 500: return "err tiempo"
                p = np.array(v[0:3], float) / 16.0; vel = np.array(v[3:6], float)
                pasos = p / self.cpp
                if np.any(pasos < self.lo - 20) or np.any(pasos > self.hi + 20): return "err limite"
                if np.any(np.abs(vel) > 1.05 * self.vmaxc): return "err vel"
                if len(self.rq) >= self.RQN - 1: return "busy"
                self.rq.append((p, vel, v[6] / 1000.0))
                m = self.enc_cuentas(ruido=False)
                return f"ok {self._ref_libres()} " + " ".join(str(int(x)) for x in m) + " " + " ".join(str(int(round(x))) for x in self.vh)
            if k == "L":
                r = super().io(linea, timeout)
                return r
        except (ValueError, IndexError):
            return "err sintaxis"
        return super().io(linea, timeout)

    def sacar_eventos(self):
        e = self.eventos_fw; self.eventos_fw = []; return e
