#!/usr/bin/env python3
"""Ficha 0.5 · Ángulo de HOME sobre la horizontal, con una página web temporal.

Flujo: homing → eliges UN motor → lo bajas con pasos pequeños (0,1° / 0,5° / 2° / 5°) hasta que el brazo quede horizontal
(con el inclinómetro del celular o un nivel apoyado en el brazo) → «Marcar horizontal». El ángulo de HOME sobre la horizontal es
    θ_home = |cuentas del encoder| · 360/8000  (+ lo que el celular aún marque por encima de la horizontal).
El código supone 34,77° (THETA0 de cinematica.py); aquí se mide.

Seguridad: el único movimiento es del motor elegido, hacia abajo hasta MAX_BAJAR_GRADOS desde HOME y nunca por encima de HOME;
≤ 15° por orden, ≤ 6 °/s. Los otros dos brazos se quedan sujetos en HOME. Botón PARO siempre disponible. NO se sueltan los drivers.
Hay un token en la URL (se imprime al arrancar).
Uso:  python3 angulo_home_web.py [--puerto /dev/delta_stm32 | sim] [--salida DIR] [--port 8765]
Antes (robot real): sudo systemctl stop delta-rpi5, zona despejada y paro a mano.
"""
import argparse, csv, json, secrets, sys, threading, time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path[:0] = [str(AQUI.parent / "interfaz_articulo1"), str(AQUI.parent), str(AQUI.parent / "PRUEBAS_CONTORLADORES")]
from robot import SesionRobot  # noqa: E402

PASOS_REV, CPR = 25000, 8000
PPG = PASOS_REV / 360.0                 # pasos por grado
GRADOS_POR_CUENTA = 360.0 / CPR
MAX_BAJAR_GRADOS = 60.0
MAX_ORDEN_GRADOS = 15.0
VEL_GRADOS_S = 6.0
HOME_SUPUESTO_DEG = 34.77
S = lambda u: u ** 3 * (10 + u * (-15 + 6 * u))


class Banco:
    def __init__(self, puerto, salida):
        self.salida = Path(salida); self.salida.mkdir(parents=True, exist_ok=True)
        self.puerto = puerto; self.ses = None
        self.lock = threading.Lock(); self.paro = threading.Event()
        self.motor = 0; self.acum = 0.0            # pasos desde HOME (≤ 0 = hacia abajo) del motor elegido
        self.mediciones = []; self.mensaje = "Sin conexión. Pulsa «Conectar y hacer homing»."; self.fase = "desconectado"; self.ocupado = False
        self.c_ultimas = [0.0, 0.0, 0.0]
        self.csv = self.salida / "mediciones.csv"
        if not self.csv.exists():
            self.csv.write_text("t_utc,motor,pasos_desde_home,grados_pasos,cuentas,grados_encoder,celular_sobre_horizontal_deg,theta_home_deg,nota\n")

    # ---- utilidades
    @property
    def hw(self): return self.ses.hw

    def leer_cuentas(self, n=20):
        q = [self.hw.encoders()["c"] for _ in range(n)]
        self.c_ultimas = list(np.median(q, axis=0)); return self.c_ultimas

    def estado(self):
        d = dict(fase=self.fase, mensaje=self.mensaje, ocupado=self.ocupado, motor=self.motor + 1, home_supuesto=HOME_SUPUESTO_DEG,
                 max_bajar=MAX_BAJAR_GRADOS, mediciones=self.mediciones, simulacion=(self.puerto == "sim"))
        if self.ses is not None and self.fase != "desconectado":
            c = self.c_ultimas
            d.update(pasos=round(self.acum), grados_pasos=round(self.acum / PPG, 3), cuentas=[round(x, 1) for x in c],
                     grados_encoder=round(abs(c[self.motor]) * GRADOS_POR_CUENTA, 3))
        return d

    # ---- acciones (siempre bajo self.lock salvo parar)
    def conectar(self):
        self.ses = SesionRobot(self.puerto, self.salida / "_banco", log=lambda m: print(m, flush=True))
        self.fase = "homing"; self.mensaje = "Haciendo homing… (puede tardar ~1 min)"
        self.ses.abrir()
        hw = self.hw
        lo = int(round(MAX_BAJAR_GRADOS * PPG))
        hw._cmd("L " + " ".join(f"{-lo} 0" for _ in range(3)))      # límites propios: [-60°, HOME]
        hw.estado(); hw.q = hw.pos.copy(); self.acum = 0.0
        self.leer_cuentas(); self.fase = "listo"
        self.mensaje = f"Homing hecho. Motor {self.motor + 1} elegido. Cuentas en HOME: {np.round(self.c_ultimas, 1).tolist()}."

    def mover(self, grados):
        if self.fase != "listo": raise ValueError("primero haz el homing")
        g = float(grados)
        if abs(g) > MAX_ORDEN_GRADOS: raise ValueError(f"orden de {g}° > {MAX_ORDEN_GRADOS}°")
        n = g * PPG * -1                      # g > 0 = BAJAR = pasos negativos
        nuevo = self.acum + n
        if nuevo > 0.5: nuevo = 0.0           # no pasa de HOME
        if nuevo < -MAX_BAJAR_GRADOS * PPG: raise ValueError(f"pasaría de {MAX_BAJAR_GRADOS}° bajo HOME")
        n = nuevo - self.acum
        if abs(n) >= 1:
            dur = max(0.4, abs(n) / PPG / VEL_GRADOS_S); k = max(1, int(dur / 0.02)); self.paro.clear(); m = self.motor
            for j in range(1, k + 1):
                if self.paro.is_set(): self.acum = self.hw.estado()[m]; raise RuntimeError("PARO: movimiento interrumpido")
                obj = np.zeros(3); obj[m] = self.acum + n * S(j / k)
                self.hw.mover_pasos(obj, 20)
            time.sleep(1.2)                   # asentar
        self.acum = nuevo; self.hw.estado(); self.leer_cuentas()
        self.mensaje = f"Motor {self.motor + 1}: {self.acum / PPG:.2f}° (pasos), encoder {abs(self.c_ultimas[self.motor]) * GRADOS_POR_CUENTA:.3f}°."

    def volver_home(self):
        k = max(1, int(np.ceil(abs(self.acum) / (MAX_ORDEN_GRADOS * PPG))))
        for i in range(k): self.mover((self.acum / PPG) / (k - i))      # acum<0 → g<0 → subir
        self.mensaje = "De vuelta en HOME."

    def elegir_motor(self, m):
        if abs(self.acum) > 1: raise ValueError("primero «Volver a HOME»")
        self.motor = int(m) - 1; self.mensaje = f"Motor {self.motor + 1} elegido."

    def marcar(self, celular, nota):
        c = self.leer_cuentas(30)[self.motor]
        ang_enc = abs(c) * GRADOS_POR_CUENTA
        cel = float(celular) if str(celular).strip() != "" else 0.0
        th = ang_enc + cel
        t = datetime.now(timezone.utc).isoformat()
        fila = dict(t=t, motor=self.motor + 1, pasos=round(self.acum), grados_pasos=round(self.acum / PPG, 3), cuentas=round(c, 1),
                    grados_encoder=round(ang_enc, 3), celular=cel, theta_home=round(th, 3), nota=nota)
        self.mediciones.append(fila)
        with self.csv.open("a") as f:
            f.write(f"{t},{fila['motor']},{fila['pasos']},{fila['grados_pasos']},{fila['cuentas']},{fila['grados_encoder']},{cel},{fila['theta_home']},\"{nota}\"\n")
        res = {}
        for m in (1, 2, 3):
            v = [x["theta_home"] for x in self.mediciones if x["motor"] == m]
            if v: res[f"M{m}"] = dict(n=len(v), media=round(float(np.mean(v)), 3), desv=round(float(np.std(v, ddof=1)), 3) if len(v) > 1 else None,
                                      valores=v, diferencia_con_supuesto=round(float(np.mean(v)) - HOME_SUPUESTO_DEG, 3))
        (self.salida / "resumen.json").write_text(json.dumps(dict(supuesto_deg=HOME_SUPUESTO_DEG, grados_por_cuenta=GRADOS_POR_CUENTA, resultado=res), indent=1))
        self.mensaje = f"Marcado: θ_home(M{self.motor + 1}) = {th:.3f}° ({c:.0f} cuentas). Supuesto {HOME_SUPUESTO_DEG}°."

    def cerrar(self):
        if self.ses is None: return
        if abs(self.acum) > 1: self.volver_home()
        self.ses.cerrar(); self.ses = None; self.fase = "desconectado"; self.mensaje = "Desconectado."

    def accion(self, d):
        a = d.get("accion")
        if a == "parar":
            self.paro.set()
            try:
                if self.ses is not None: self.hw.parar()
            except Exception as e: self.mensaje = f"PARO enviado ({e})"
            return
        if not self.lock.acquire(blocking=False): raise ValueError("el robot está ocupado con otra orden")
        self.ocupado = True
        try:
            if a == "conectar": self.conectar()
            elif a == "mover": self.mover(d["grados"])
            elif a == "home": self.volver_home()
            elif a == "motor": self.elegir_motor(d["motor"])
            elif a == "marcar": self.marcar(d.get("celular", ""), d.get("nota", ""))
            elif a == "leer": self.leer_cuentas(); self.mensaje = "Leído."
            elif a == "cerrar": self.cerrar()
            else: raise ValueError("acción desconocida")
        finally:
            self.ocupado = False; self.lock.release()


PAGINA = r"""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>Ángulo de HOME</title>
<style>body{font:16px system-ui;margin:12px;max-width:760px}button{font-size:18px;padding:12px 16px;margin:4px;border-radius:8px;border:1px solid #888;background:#f3f3f3}
button.p{background:#c0392b;color:#fff;font-weight:700;width:100%;font-size:24px}button.b{background:#1f6fb2;color:#fff}.g{font-size:44px;font-weight:700}
table{border-collapse:collapse}td,th{border:1px solid #ccc;padding:3px 8px}#msg{background:#eef;padding:8px;border-radius:6px;min-height:2em}input{font-size:18px;padding:6px;width:7em}</style>
<h2>Ángulo de HOME sobre la horizontal <small id=sim></small></h2>
<button class=p onclick="act({accion:'parar'})">PARO</button>
<div id=msg></div>
<p><button class=b onclick="act({accion:'conectar'})">1. Conectar y hacer homing</button>
Motor: <button onclick="act({accion:'motor',motor:1})">M1</button><button onclick="act({accion:'motor',motor:2})">M2</button><button onclick="act({accion:'motor',motor:3})">M3</button> <b id=mot></b></p>
<p>Encoder desde HOME (ángulo del brazo bajado): <span class=g id=ang>–</span>°  &nbsp; cuentas [M1 M2 M3]: <span id=cue></span> &nbsp; por pasos: <span id=gp></span>°</p>
<p><b>Bajar</b> (+) / <b>subir</b> (−) en grados:<br>
<button class=b onclick="mv(0.1)">▼ 0,1</button><button class=b onclick="mv(0.5)">▼ 0,5</button><button class=b onclick="mv(2)">▼ 2</button><button class=b onclick="mv(5)">▼ 5</button><br>
<button onclick="mv(-0.1)">▲ 0,1</button><button onclick="mv(-0.5)">▲ 0,5</button><button onclick="mv(-2)">▲ 2</button><button onclick="mv(-5)">▲ 5</button>
<button onclick="act({accion:'home'})">⟲ Volver a HOME</button></p>
<p>Celular: ángulo que aún marca <b>por encima</b> de la horizontal (° ; negativo si ya pasó) <input id=cel placeholder="0"> Nota <input id=nota style="width:12em">
<button class=b onclick="act({accion:'marcar',celular:cel.value,nota:nota.value})">✔ Marcar horizontal</button></p>
<p>θ_home = |cuentas|·0,045° + lectura del celular. Supuesto del código: <b id=sup></b>°.</p>
<table id=tab><tr><th>Motor<th>cuentas<th>encoder °<th>celular °<th>θ_home °<th>nota</table>
<p><button onclick="act({accion:'cerrar'})">Terminar (vuelve a HOME y desconecta)</button></p>
<script>
const T=new URLSearchParams(location.search).get('t');
async function act(d){try{const r=await fetch('/api/accion?t='+T,{method:'POST',body:JSON.stringify(d)});const j=await r.json();if(j.error)msg.textContent='⚠ '+j.error}catch(e){msg.textContent='⚠ '+e}ref()}
function mv(g){act({accion:'mover',grados:g})}
async function ref(){try{const j=await (await fetch('/api/estado?t='+T)).json();msg.textContent=(j.ocupado?'⏳ ':'')+j.mensaje;sim.textContent=j.simulacion?'(SIMULACIÓN)':'';
mot.textContent='Motor '+j.motor;sup.textContent=j.home_supuesto;if(j.cuentas){ang.textContent=j.grados_encoder.toFixed(3);cue.textContent=j.cuentas.join('  ');gp.textContent=(-j.grados_pasos).toFixed(2)}
tab.innerHTML='<tr><th>Motor<th>cuentas<th>encoder °<th>celular °<th>θ_home °<th>nota'+j.mediciones.map(m=>`<tr><td>M${m.motor}<td>${m.cuentas}<td>${m.grados_encoder}<td>${m.celular}<td><b>${m.theta_home}</b><td>${m.nota}`).join('')}catch(e){}}
setInterval(ref,800);ref();
</script>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", default="/dev/delta_stm32"); ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--salida", default=str(AQUI.parents[1] / "00_base_comun" / "ficha_plataforma" / "angulo_home" / datetime.now().strftime("%Y%m%d_%H%M%S")))
    a = ap.parse_args()
    banco = Banco(a.puerto, a.salida); token = secrets.token_urlsafe(8)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x): pass
        def _ok(self): return f"t={token}" in self.path
        def _json(self, d, code=200):
            b = json.dumps(d).encode(); self.send_response(code); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
        def do_GET(self):
            if not self._ok(): return self._json(dict(error="token"), 403)
            if self.path.startswith("/api/estado"): return self._json(banco.estado())
            b = PAGINA.encode(); self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
        def do_POST(self):
            if not self._ok(): return self._json(dict(error="token"), 403)
            d = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            try: banco.accion(d); self._json(dict(ok=True))
            except Exception as e:
                banco.mensaje = f"Error: {e}"; self._json(dict(error=str(e)))

    srv = ThreadingHTTPServer(("0.0.0.0", a.port), H)
    import subprocess; ip = (subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split() or ["IP-DE-LA-PI"])[0]
    print(f"\nAbre en el celular/portátil:  http://{ip}:{a.port}/?t={token}\n(en la Pi:  http://localhost:{a.port}/?t={token})\nSalida: {a.salida}\n", flush=True)
    try: srv.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        try: banco.cerrar()
        except Exception as e: print("AVISO al cerrar:", e)

if __name__ == "__main__": main()
