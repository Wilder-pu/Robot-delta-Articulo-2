# Informe de sesión 17/12/2026 — para retomar

**Retomar:** leer este informe, `INFORME_SESION_2026-12-16.md` y `docs/PLAN_ARTICULO1.md`. Repositorio: `~/Documents/articulo_de_investigacion` (git en `main`, **sin ningún commit todavía**).

## Estado de la Fase 0
| Paso | Estado |
|---|---|
| 0.1 Recalibración XY (cuadrado de 10 mm) | Hecho (16/12), RMS 0,21–0,45 mm. Verificado hoy: `xy/modelo_xy.json` es idéntico a `xy_02` (125 puntos, 5 alturas). Reservas: RMS calculado sobre los mismos puntos del ajuste (optimista); un punto descartado en z = −300; el análisis del cuadrado sigue hecho con `xy_01` |
| 0.2 Sincronía cámara–STM32 (LED) | **Pendiente: no hay LED.** Se dejó para el final. Retardo ≈0,18 s sin incertidumbre. Idea sin probar: la placa tiene un LED D2 (PA6) que se enciende con «robot con referencia» (homing hecho); solo cambia al hacer homing, así que no sirve como pulso repetible sin tocar el firmware |
| 0.3 PPR del encoder | **Hecho 17/12** (abajo) |
| 0.4 Homing ×10 | **Hecho 17/12** (abajo) |
| 0.5 Ficha de la plataforma | Pendiente (microstepping DM556 confirmado por el usuario: 25000 pasos/vuelta; el encoder está en el eje del motor, sin reducción) |
| 0.6 Ruido en reposo | **Hecho 17/12** (abajo) |
| 0.7 IMU | Opcional |
Orden acordado: 0.3 → 0.6 → 0.4 → 0.5 → 0.2 (el LED al final).

## Paso 0.6 — resultados (`00_base_comun/calibracion_camara/ruido_reposo/`, ver `RESULTADO.md`)
- Scripts: `codigo/pruebas/ruido_reposo.py` (homing → (0, 0, −350) → 3×30 s con cámara + encoders a ~790 Hz) y `analizar_ruido_reposo.py` (px, mm, p95, deriva, Allan).
- **Cámara en reposo limpio: 0,05 px = 0,016 mm RMS 2D (máx. 0,05 mm), 100 % de detección, 30,0 fps.** El «~1 mm de piso» del plan era del detector anterior y del seguimiento en movimiento; el piso estático es ~60 veces menor.
- **Encoders sujetando: 0 cuentas de ruido** (una alternancia de 1 cuenta en el M2). Sin deriva.
- **Homing de esta sesión:** cuentas justo antes de fijar el cero [−1, −2, −1] (un solo dato; el 0.4 lo medirá en serio).
- Registro 1 con ráfagas (detección 42–100 %, saltos de ~4 mm con los encoders quietos), no repetidas después. Causa sin determinar (oscilación del efector no vista por los encoders o perturbación externa). El script ahora guarda cuadros donde falla la detección. Protocolo: esperar ≥30 s tras llegar antes de medir.

## Paso 0.3 — resultados (`00_base_comun/encoder_ppr/ppr_02_motor/`, ver `RESULTADO.md`)
El brazo no puede dar una vuelta completa (200° como máximo, sin el efector), así que no se contó una vuelta. Se comparó el encoder con los pasos mandados (los 3 motores) y con el ángulo de un celular fijo al brazo (M1).
| Motor | Rango | Cuentas por paso (nominal 0,32) | Cuentas por 25000 pasos |
|---|---|---|---|
| M1 | 85° | 0,3204 ± 0,0004 | 8010 |
| M3 | 50° | 0,3203 | 8008 |
| **M2** | 50° | **0,3237** | 8093 |
- Celular (phyphox, «Acelerómetro con g», ángulo = atan2(x, y), brazo quieto en cada lectura, 10 puntos): 8116 ± 14 cuentas/vuelta (+1,4 %), residuo RMS 0,135°. El |g| medido varió entre 9,63 y 9,78 (no 9,81): error de ganancia del acelerómetro de ~1 %, que se toma como incertidumbre sistemática. El celular no necesita estar sobre el eje ni alineado: solo cuenta el cambio de ángulo con el eje horizontal.
- **Conclusión:** 8000 cuentas/vuelta y 25000 pasos/vuelta son consistentes entre sí (M1 y M3 al 0,1 %). No es una medida absoluta del PPR; se declara como límite.
- **Hallazgo:** el M2 da ~1 % más cuentas por paso que M1 y M3, estable en toda la serie (incrementos 0,3225–0,3254). Es el motor con el error sistemático de 2–3 mm en lazo abierto. Hipótesis **sin probar**: ~0,5° en 50° ≈ 1–2 mm en el efector; falta separar si el desvío está en el encoder o en el paso real del M2 (Fase 1; repetir con el celular calibrado en M2).
- Regreso al cero tras bajar: M1 +8 cuentas (0,36°, holgura/histéresis; entra a la ficha de la Fase 1), M2 0, M3 +1.
- La relación 316–318 cuentas por 1000 pasos del 16/12 **no se reprodujo** (hoy 320,4): atribuible al firmware viejo de la placa o a pasos perdidos entonces.
- La lectura de «encoders en 0» de la primera tentativa (`ppr_01`, inválida) se debió al firmware cargado en la placa en ese momento; tras recargar el firmware los encoders cuentan.

## Paso 0.4 — resultados (`00_base_comun/repetibilidad_homing/homing_01/`, ver `RESULTADO.md`)
- Script `codigo/pruebas/repetibilidad_homing.py`. **10/10 homings correctos, 0 reintentos**, cero de los encoders a ±1 cuenta (0,045°) en los tres motores, y el efector vuelve a (0, 0, −350) con **0,12 mm RMS (máx. 0,19 mm)** medido con la cámara (ruido de la cámara en reposo: 0,016 mm).
- El homing no explica el error sistemático del M2 (no es aleatorio entre homings). Candidato: razón cuentas/paso del M2 (+1 %): ~1380 cuentas de recorrido × 1 % ≈ 14 cuentas, del orden de los −14…−26 cuentas observados. Hipótesis sin probar.
- **Alerta:** desfase fijo de ≈1,2 mm entre el marcador visto por la cámara (calibración `xy_02`) y la FK en el centro. Constante entre homings. Probable causa: el efector se desmontó y montó de nuevo hoy. Verificar o rehacer la calibración XY antes de la Fase 3.

## Fase 1 — resultados (`00_base_comun/identificacion/ident_01/`, ver `RESULTADO.md`)
Corrida real de ~20 min con `codigo/pruebas/identificar_motor.py` (+ `analizar_identificacion.py`). Lazo paso→encoder ≈ ganancia 0,320 cuentas/paso + retardo 2–3 ms (τ < 1 ms); zona muerta ≈ 2 cuentas; **M2 +0,7–1,1 % y error de seguimiento ~2–3× mayor** (confirma el 0.3); ninguna combinación hasta 7000 pasos/s y 4·10⁵ pasos/s² perdió pasos (límite no hallado; lo limita el firmware). La cámara dio saltos discretos de 3–4 mm con encoders constantes (como en 0.6) y un desfase XY de ~1,2 mm: rehacer/verificar 0.1.

## 0.1 rehecho — `xy/xy_03`
El desfase cámara − FK dependía de z (no era constante), así que se recalibró (125 puntos, ~10 min). RMS 0,19–0,37 mm; en los 28 puntos independientes del mapa de la Fase 1: sesgo (−0,05; −0,35) mm, RMS 0,73 mm (con xy_02: sesgo (+1,1; −0,05), RMS 1,43). Reserva: los homings del 0.4 (horas antes) quedan a ~1,2–1,5 mm del modelo nuevo → la relación cámara–robot se mueve entre tandas; verificar 3–5 puntos al inicio de cada sesión de Fase 3. Detalle en `docs/calibracion_camara.md` §5b.

## Fase 2 — controlador (`00_base_comun/controlador/DISENIO_02.md`)
Candidato 01 (kpp 60, descartado) **oscilaba a 15,6 Hz** en el robot (`lc_01`): el modelo de la Fase 1 no tenía la resonancia rotor‑brazo de ≈17 Hz (ζ≈0,1, visible como ringing tras los escalones de la Fase 1). Con ella el modelo reproduce la oscilación y fija kpp ≤ 15 (kdp y PI de velocidad desestabilizan: sensor no colocalizado). **Candidato 02: kpp 10**, kdp/kpv/kiv 0, α 0,4/β 0,1, slew 40000, vmax 2500. Prueba articular `lc_02`: sobreimpulso ≤ 2 cuentas, error final −1…0, seno de 2 Hz 1,5–2,0 cuentas RMS (máx. 5). **Corridas de entrenamiento hechas** (`codigo/pruebas/corrida.py`, `01_figuras_abierto_vs_cerrado/entrenamiento_01/RESULTADO.md`): cerrado 0,11–0,32 mm RMS de contorno por encoders (cuadrado y hexágono a 300 mm/s: 0,2 mm), abierto 1,85–2,26 mm a 300 mm/s; la cámara ve 0,7–1,4 mm más; latencia cámara↔STM32 ≈ 0,18 s. 
**Ampliación pedida por el usuario:** velocidades 100–450 mm/s (paso 50) y una cuarta figura (estrella: pentagrama de un trazo). Comprobación a 450 mm/s (`entrenamiento_02_450`, 8 corridas): todas completas, cámara 95,8–100 %; cerrado 0,21–0,48 mm RMS por encoders, abierto 1,75–2,13 mm. Se corrigió `trayectoria.py` (tope de 300 → 500 mm/s y tramo mínimo 0,4 → 0,2 s: antes el hexágono no pasaba de ≈270 mm/s y E_004 «300» fue en realidad ≈270). **Plan nuevo: 512 corridas** (8 vel. × 4 figuras × 2 modos × 4 réplicas × 2 sesiones). **Fase 2 cerrada y controlador congelado** (`CONGELADO_fase2.md`, `huellas_fase2.sha256`). **Fase 3, sesión 1 preliminar (interrumpida en S1_035)** — `01_figuras_abierto_vs_cerrado/sesion_1_preliminar_interrumpida/NOTA.md`: la verificación XY con `xy_03` abortó (sesgo 1,25 mm) y se recalibró (`xy_04`); la sesión corrió 34 corridas y se detuvo por 41 cuentas de error en el M2 (umbral 40). Sin homing entre corridas el lazo abierto acumula un desfase (1,6 → 3,1 mm). Decisiones del usuario: la pérdida de pasos es resultado, homing antes de cada corrida, motores a ≈ 50 °C → se enfrían y la próxima sesión repite todo desde el principio con temperatura constante. No se hicieron más corridas. Lección: el ringing que descarté como «cuantización» en la Fase 1 era la resonancia.

## Firmware y herramientas nuevas
- Instalado en la Pi (sin sudo): `arduino-cli 1.6.1` en `~/.local/bin` y el núcleo `STMicroelectronics:stm32 3.1.0`. `dfu-util` y la regla udev `50-stm32-dfu.rules` (0483:df11, MODE 0666) los instaló el usuario.
- Compilación (la de la cabecera del `.ino`): `STMicroelectronics:stm32:GenF4:pnum=BLACK_F407VE,usb=CDCgen,upload_method=dfuMethod`. Carga: la placa en modo DFU (BOOT0 a 3,3 V + RESET) y `dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D archivo.bin`; luego BOOT0 a 0.
- Binarios en `codigo/firmware_prueba_sinhoming/build/`: `original_delta_stm32f4ve.bin` (sha256 `ebbaf1896aba07c6…`) y `prueba_sinhoming.bin` (`6aea8433ff7fcf48…`, con `REQUIRE_HOMING 0`, solo para la prueba).
- **Hoy se cargó el firmware actual del repositorio** (con el diagnóstico de homing añadido) dos veces: primero el de prueba y luego el **original, que es el que queda en la placa** (verificado: `Z` → `err usa_H`, firmware 4). Antes no se sabía qué `.ino` tenía la placa (solo respondía «DELTA-FW 4»).
- `codigo/pruebas/medir_ppr_celular.py`: captura manual con el celular (no se usó: la prueba final se hizo con el servidor).
- `codigo/pruebas/jog_motor.py`: servidor que mantiene un solo enlace y recibe órdenes por el archivo `CMD` (`sujetar`, `bajar G`, `subir G`, `mover N`, `volver`, `soltar`, `motor K`, `salir`); respuesta en `RESP.json`, registro en `jog.csv`. Necesita el firmware sin homing. Límite 90°, máx. 15° por orden; un error de una orden no cierra la sesión.

## Notas operativas nuevas
- El ENA de los tres drivers es común: `sujetar` energiza los tres brazos donde estén. Abrir o cerrar el puerto no cambia ENA (los brazos no caen), pero **`soltar` sí los deja caer**: sujetarlos antes.
- Con el firmware original no se puede mover sin homing (`G` → `err sinhoming`; `Z` → `err usa_H`).
- Los datos del celular llevan el signo de x e y: una lectura con y negativo que se anota sin el signo falsea el ángulo (pasó con el último punto del M1; el usuario confirmó −0,72).

## Pendientes
Fase 0: 0.5 (ficha, aplazada por el usuario) y 0.2 (LED); repetir el análisis del cuadrado con `xy_02`; decidir el tope de z en el software; calibración intrínseca válida; medir con regla el lado real de los cuadros (23 mm); primer commit y repositorio de GitHub (licencia por elegir); `corrida.py` y scripts de las fases 1–5.
Opcional del 0.3: calibrar el celular (4 posiciones planas) y repetir el M2 para ver si el +1 % está en el encoder o en el paso.
