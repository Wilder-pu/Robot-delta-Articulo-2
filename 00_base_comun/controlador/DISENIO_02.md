# Fase 2 — Controlador, candidato 02 (18/12/2026) — sustituye al 01

## Historia (por qué hay un 02)
- **Candidato 01** (kpp 60, PI de velocidad en 0): salía del modelo de la Fase 1 «actuador de velocidad + retardo + zona muerta». En el robot (`lc_01/`) **oscilaba a 15,6 Hz** (error de seguimiento ±10–12 cuentas, seno 5,8–7,4 cuentas RMS en vez de 1,8). El modelo estaba incompleto: no incluía la **resonancia rotor‑brazo** que se ve en el ringing de los escalones de la Fase 1 (**≈17 Hz, ζ ≈ 0,09–0,12, igual en los tres motores**; amplitud 4–7 cuentas tras 5000 pasos/s). El ajuste de primer orden de la Fase 1 la había descartado como ruido.
- Con la resonancia añadida, el modelo **reproduce la oscilación real** (kpp = 60 → 15,7 Hz en simulación, 15,6 Hz medidos).

## Modelo
pulsos → retardo 1–3 ms → ωn² /(s²+2ζωn s+ωn²) (ωn = 107 rad/s, ζ = 0,1) → rotor (cuentas, ×0,32/paso; M2 +1 %) → zona muerta ±2 cuentas → cuantización. El sensor está **después** del resorte (no colocalizado): la realimentación de velocidad (kdp, kpv) no amortigua la resonancia, la desestabiliza (en el barrido, cualquier kdp ≥ 0,5 o kpv = 0,3 oscila).

## Criterio y resultado
Estabilidad (simulación temporal) en toda la incertidumbre ωn ±15 %, ζ 0,07–0,14, retardo 1–3 ms: **kpp ≤ 15 s⁻¹ es estable, kpp ≥ 20 no** (kpv > 0 tampoco). Se elige **kpp = 10** (mitad del límite estable de 15–20; margen de ganancia ≈ 37 dB).
| kpp | kdp | kpv | kiv | α | β | slew | vmax |
|---|---|---|---|---|---|---|---|
| **10 s⁻¹** | 0 | 0 | 0 | 0,4 | 0,1 | 40000 cuentas/s² | 2500 cuentas/s |
La precisión la da la **prealimentación de velocidad** (la referencia con velocidad del generador de trayectorias); la realimentación solo corrige lo que la prealimentación no ve (zona muerta, +1 % del M2, derivas).

## Resultado en el robot (`lc_02/`, un motor a la vez, los otros sujetos)
| | M1 | M2 | M3 |
|---|---|---|---|
| Escalón ±150/±50 cuentas: sobreimpulso | ≤ 2 cuentas | ≤ 2 | ≤ 2 |
| Error final | −1…0 | −1…0 | −1…0 |
| Error de seguimiento máx. en escalones | 3 | 3 | 3 |
| Seno 2 Hz, A = 100 (a = 15800 cuentas/s²): RMS / máx. de error | 1,49 / 4 | 2,01 / 5 | 1,47 / 5 |
(`lc_01`, kpp 60: seno 5,8 / 7,4 / 5,9 cuentas RMS, máx. 24–31.) Las simulaciones daban 4,65 RMS para este seno: el robot rinde mejor de lo previsto.
**Cómo leerlo:** «error» es el error de seguimiento de la STM32 (referencia − medida filtrada por el observador α‑β), no el error crudo contra el encoder; 1 cuenta ≈ 0,1 mm en el efector. Es una prueba articular de un motor a la vez: no incluye acoplamiento entre brazos, carga, ni el seguimiento real de una figura medido con cámara.

## Corridas de entrenamiento (figuras con cámara) — hechas
6 corridas (`01_figuras_abierto_vs_cerrado/entrenamiento_01/RESULTADO.md`, excluidas del análisis): cerrado con encoders 0,11–0,32 mm RMS de error de contorno (círculo, cuadrado y hexágono a 300 mm/s incluidos) y abierto 1,85–2,26 mm a 300 mm/s; ninguna alarma ni hueco de cola. La resonancia no es un problema con kpp = 10.

## Pendiente de la Fase 2
(1 hecho) Probar con las figuras (círculo R50, cuadrado 100, hexágono 100 a 90/180/300 mm/s) con la cámara — 6 corridas de entrenamiento excluidas del análisis — y ver si con kpp = 10 y la resonancia de 17 Hz excitada por las esquinas hace falta suavizar la referencia (el lazo abierto usaría el mismo generador).
2. Opcional: modelar/probar una realimentación integral lenta (kiv) para el sesgo del M2.
3. Congelar con fecha y hash (sha256 de este archivo y las ganancias) antes de la Fase 3.
Archivos: `codigo/pruebas/disenar_controlador.py`, `probar_lazo_cerrado.py`, `disenio_02/barrido_disenio.json`, `lc_01/`, `lc_02/`.

## Fase 2 cerrada (18/12/2026)
Comprobación a 450 mm/s con 4 figuras: `01_figuras_abierto_vs_cerrado/entrenamiento_02_450/RESULTADO.md`. Controlador **congelado**: `CONGELADO_fase2.md` y `huellas_fase2.sha256`.
