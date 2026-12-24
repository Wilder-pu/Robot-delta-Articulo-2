# Plan de trabajo del Artículo 1 (16/12/2026)

**Pregunta:** ¿los encoders mejoran la precisión real del efector, y en qué condiciones?
**Brecha ya observada:** en lazo abierto el cuadrado queda corrido y deformado unos 2–3 mm (error sistemático del motor 2 de ~−23 cuentas ya al empezar,
que cambia con la postura). El lazo cerrado debe eliminarla. Es el hallazgo que el artículo cuantifica.

**Reglas:** (1) el controlador se diseña de cero: no se usa ninguna ganancia anterior (kpp, kdp, kpv, kiv, H7); (2) el plan se congela antes de medir
(`protocolo/`, con huellas SHA-256 del código); (3) todo se mide con la cámara (verdad externa) y con los encoders; (4) una carpeta por corrida, formato único.

## Fase 0 — Cerrar la base común (sin controlador)
| # | Qué | Salida | Estado |
|---|---|---|---|
| 0.1 | Recalibrar XY con el detector nuevo del cuadrado de 10 mm (el anterior sesgaba hasta ~0,5 mm) | `00_base_comun/calibracion_camara/xy/modelo_xy.json` (de `xy_02`) | **hecho 16/12**: RMS 0,2–0,45 mm (antes 0,8–1,0) | **Rehecho 17/12 (`xy_03`)**: RMS 0,19–0,37 mm; validación independiente RMS 0,73 mm; comprobar al inicio de cada sesión (ver `docs/calibracion_camara.md` §5b).
| 0.2 | Retardo cámara–STM32 y fps real | `calibracion_camara/sincronia/` | **cerrado 21/12**: retardo ≈ 0,173 s estimado por correlación con 36 corridas (`calibracion_camara/sincronia/RESULTADO_retardo.md`) |
| 0.3 | Confirmar PPR del encoder (¿2000 ppr = 8000 cuentas?). El brazo no da una vuelta: se compara el encoder con los pasos (50–85°, los 3 motores) y con un celular fijo al brazo (M1) | `encoder_ppr/ppr_02_motor/` | **hecho 17/12**: M1 0,3204 y M3 0,3203 cuentas/paso (nominal 0,32); **M2 0,3237 (+1 %)**. Consistente, no es medida absoluta (el celular da +1,4 % ± ~1 % sistemático) |
| 0.4 | Repetibilidad del homing: 10 homings con cámara y encoders | `repetibilidad_homing/homing_01/` | **hecho 17/12**: 10/10 correctos, cero a ±1 cuenta, efector 0,12 mm RMS. No explica el error del M2; desfase fijo cámara–FK de ≈1,2 mm (¿efector remontado?) |
| 0.5 | Ficha de la plataforma: geometría, masas, motor/driver, versión de firmware y hash | `ficha_plataforma/` | **hecha 21/12**: motor (4,2 A, 0,9 Ω, 3,8 mH, 2,8 N·m, 1,8°), driver, masas, geometría, firmware |
| 0.6 | Ruido en reposo de la cámara y de los encoders (marcador quieto, 30 s) | `calibracion_camara/ruido_reposo/` | **hecho 17/12**: cámara 0,016 mm RMS (0,05 px), encoders 0–1 cuenta; un registro contaminado por ráfagas de ~4 mm sin causa determinada |
Hecho: escala por planos (z), calibración XY previa, velocidad máxima que la cámara sigue (círculo 450 mm/s; cuadrado ≥350 mm/s pico).

## Fase 1 — Identificar el sistema (insumo del controlador nuevo)
**Hecha el 18/12/2026 (ident_01):** ganancia ≈ 0,320 (M2 +0,7–1,1 %), retardo ≈ 2–3 ms, τ < 1 ms, zona muerta ≈ 2 cuentas, sin pérdida de pasos hasta 7000 pasos/s y 4·10⁵ pasos/s²; ver `00_base_comun/identificacion/ident_01/RESULTADO.md`. **Cerrada el 21/12/2026:** las cargas se descartaron (decisión del 14/12: la carga no es un factor) y el límite real de pasos/s se probó con la prueba 03 (`MAX_SPS` 15 000): no hay pérdida de pasos hasta 13 800 pasos/s; el tope lo pone el firmware/driver. Sin pendientes.
Con los motores en lazo abierto y los encoders registrando, por cada motor:
1. Escalones y barrido de velocidad de pasos → respuesta real del lazo paso→encoder: retardo, constante de tiempo, ganancia cuentas/paso (confirma 0,32).
2. Holgura / histéresis: ir y volver al mismo punto desde ambos lados.
3. Mapa del error pasos–encoder (como el del motor 2) en una rejilla de posturas.
4. Límite de pasos/s y aceleración a los que cada motor empieza a perder pasos (alimenta también la Fase 4.3).
Salida: `00_base_comun/identificacion/` con el modelo por motor (ganancia, retardo, fricción, holgura) y su incertidumbre.

## Fase 2 — Diseñar el controlador de cero
**Candidato 02 (18/12/2026):** kpp 10, sin PI de velocidad, observador α 0,4/β 0,1. El candidato 01 (kpp 60) oscilaba a 15,6 Hz por una resonancia rotor‑brazo de 17 Hz (ζ≈0,1) que el modelo no tenía; con ella el modelo lo reproduce y kpp ≥ 20 es inestable. Prueba articular `lc_02`: sobreimpulso ≤ 2 cuentas, seno 1,5–2,0 cuentas RMS. Corridas de entrenamiento hechas (`entrenamiento_01`: cerrado 0,11–0,32 mm de contorno por encoders; abierto 1,85–2,26 mm a 300 mm/s). **Congelado el 18/12/2026** (`00_base_comun/controlador/CONGELADO_fase2.md`, `huellas_fase2.sha256`). **Fase 2 cerrada.** Ver `00_base_comun/controlador/DISENIO_02.md`.
Estructura (ya prevista en el firmware): lazo de posición por articulación que genera una referencia de velocidad, lazo de velocidad PI y prealimentación.
- Ganancias **calculadas desde el modelo identificado** (ancho de banda deseado, margen de fase), no heredadas. Se documenta el criterio y el presupuesto de ajuste.
- Se prueba primero en el emulador (`emu_fw4.py`) y después en el robot con escalones articulares, y luego con las figuras (6 corridas de entrenamiento, **excluidas** del análisis).
- Se congela con fecha y hash antes de la Fase 3. El lazo abierto usa el mismo generador de trayectorias y las mismas leyes de tiempo.

## Fase 3 — Experimento principal (carpeta `01_figuras_abierto_vs_cerrado/`)
Diseño: modo (abierto / cerrado) × velocidad (8) × figura (círculo R50, cuadrado 100, hexágono 100, estrella R50) × 4 réplicas × 2 sesiones = **512 corridas** (~13–28 s cada una; ~2,5 h de robot en 2 sesiones). Plan congelado: `protocolo/plan_corridas.csv` (el de 144 quedó archivado como `plan_corridas_v1_144_archivado.csv`).
- Velocidades: **100, 150, …, 450 mm/s (8 niveles)**; los 450 mm/s se comprobaron con las 4 figuras (`entrenamiento_02_450`). Altura z = −350. Figuras: círculo R50, cuadrado 100, hexágono 100 y **estrella** (pentagrama de un trazo en R = 50 mm).
- 2 × 3 × 3 × 4 × 2 = **144 corridas** (el plan anterior decía 72, pero 2×3×3×4×2 da 144: hay 18 celdas con 4 réplicas en cada una de las 2 sesiones). Si el tiempo apremia: 2 réplicas por sesión = 72.
- Orden aleatorio con semilla fija (`codigo/pruebas/plan_factorial.py` → `protocolo/plan_corridas.csv`); homing antes de cada sesión, no entre corridas.
- Sin cargas: el robot no está pensado para masas y la carga no es un factor (decisión del 14/12).
Por corrida se guarda: meta JSON (id, fecha, sesión, orden, modo, figura, v, z, carga, versión de firmware, observaciones, excluida y por qué), referencia (xyz, q),
pasos mandados, encoders, error de seguimiento de la STM32, cámara (t, x, y) y huecos de detección.

## Fase 4 — Pruebas complementarias
| Carpeta | Prueba | Métrica |
|---|---|---|
| `02_pasos_perdidos_y_deriva/` (**hecha**, 12 corridas) | 20 vueltas seguidas, abierto y cerrado | pasos mandados − cuentas, por vuelta y acumulado; deriva |
| `03_estres_velocidad/` (**hecha**, 54 corridas; no se perdieron pasos hasta 900 mm/s) | velocidad hasta perder pasos (abierto) y hasta saturar (cerrado) | umbral de pérdida; la cámara solo valida lo que alcanza a seguir |
| `04_iso9283_punto_a_punto/` (**hecha**, 24 corridas) | 5 puntos × 30 llegadas | exactitud AP y repetibilidad RP, abierto vs cerrado |

## Fase 5 — Análisis y figuras (`analisis/`)
Métricas por corrida: error de contorno y de posición contra la referencia (RMS, p95, máximo) con la cámara y con los encoders; **brecha = error real − error visto por el encoder**.
Figuras previstas:
1. Trayectorias superpuestas (referencia, encoders, cámara) por figura y velocidad, abierto frente a cerrado.
2. Error contra el tiempo y contra la posición sobre la figura (dónde se equivoca cada modo).
3. Error RMS/p95 contra la velocidad, con IC 95 %, por modo y figura.
4. Cajas por modo y sesión; réplicas.
5. Pasos perdidos acumulados contra vueltas.
6. ISO 9283: nubes de llegadas por punto con AP y RP.
7. Presupuesto de error: calibración estática + seguimiento dinámico + flexión/holgura + ruido de la cámara.
Estadística: ANOVA con modo, figura, velocidad e interacciones (sesión como bloque), pruebas pareadas (Wilcoxon), supuestos (Shapiro–Wilk, Brown–Forsythe).
Límite honesto: la cámara tiene 0,016 mm RMS de ruido en reposo, pero en movimiento (y tras la traslación entre sesiones) su incertidumbre efectiva es de décimas de milímetro; las diferencias sub-milimétricas del lazo cerrado se reportan con encoders y se declara la brecha cámara–encoders.

## Herramientas por construir (en este orden)
1. `plan_factorial.py` (hecho): genera el orden aleatorio y lo congela.
2. `corrida.py` (**hecho**, probado con el robot): ejecuta una fila del plan (modo, figura, v, réplica), con cámara, y guarda el formato único. Reutiliza el generador de `velocidad_maxima_camara.py`.
3. Scripts de la Fase 0 y 1 (`calibracion_sincronia.py`, `identificar_motor.py`, `mapa_error_pasos.py`).
4. `analisis/metricas.py` y `analisis/figuras.py`.
5. Visor en vivo (`visor_vivo.py`) ya sirve para vigilar cualquier corrida.

## Orden de ejecución
Fase 0 → 1 → 2 (con corridas de entrenamiento) → congelar plan y controlador → Fase 3 → Fase 4 → Fase 5 → redactar.
