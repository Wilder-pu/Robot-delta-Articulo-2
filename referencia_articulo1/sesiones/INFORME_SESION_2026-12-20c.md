# Informe 20/12/2026 (c) — Fase 4: pruebas 02 (vueltas) y 04 (ISO 9283) completas

## Condiciones
- Pi reiniciada antes de empezar (motores fríos); `delta-rpi5` detenido para liberar `/dev/delta_stm32` (sigue detenido, no restaurar sin que el usuario lo pida).
- Código congelado sin cambios; `corrida_fase4.py` con umbral de 40 cuentas, excepto **80 solo en la 04 en lazo abierto** (decisión del usuario, a declarar en el artículo).
- Cada corrida con homing previo; verificación XY al inicio de cada prueba (02: sesgo −0,06/−0,50 mm, residuo 0,34 mm; 04: sin abortos por sesgo).
- Al terminar: `E 0` enviado (`ok`), brazos sin par, motores apagados.

## Prueba 02 — 20 vueltas (12 corridas, `02_pasos_perdidos_y_deriva/sesion_1/`)
- Antes se hizo un ensayo en lazo cerrado (`ensayo_1`, P02_002, deriva ≈ 0): primera vez que la 02 se probó cerrada con el robot.
- Diseño: 2 modos × 2 velocidades (300, 450 mm/s) × 3 réplicas; sin abortos; detección de cámara 95–99,8 %.
- Resultados (`analisis/fase4_vueltas.py` → `analisis/salida/fase4_vueltas.csv`):

| Modo | v (mm/s) | M2 en la vuelta 20 (cuentas) | Deriva M2 (cuentas/vuelta) | Desplazamiento de la cámara en 20 vueltas (mm) |
|---|---|---|---|---|
| abierto | 300 | −21,0 | −0,25 | 2,2 |
| abierto | 450 | −23,7 | −0,43 | 2,0 |
| cerrado | 300 | 0,0 | 0,00 | 1,2 |
| cerrado | 450 | −0,5 | −0,02 | 1,1 |

- Abierto: el M2 arrastra el error sistemático conocido (≈ −21 a −24 cuentas) y además pierde 5–9 cuentas más en 20 vueltas; M1 y M3 derivan +0,05 a +0,18 cuentas/vuelta. Cerrado: deriva nula en los tres motores.
- La cámara ve un desplazamiento del orden de 1 mm también en cerrado, con sentido opuesto al del abierto; es la brecha cámara–encoders, sin explicar.

## Prueba 04 — ISO 9283 punto a punto (24 corridas, `04_iso9283_punto_a_punto/sesion_1/`)
- 2 modos × 2 velocidades (100, 300 mm/s) × 6 bloques de 5 ciclos = 30 llegadas por punto (P1 en (0,0); P2–P5 en (±60, ±60), z = −350). Sin abortos; detección 99–100 %.
- Error máximo del M2 en abierto: 24–27 cuentas (umbral 80). Análisis: `analisis/fase4_iso.py` → `analisis/salida/fase4_iso9283.csv`.
- Abierto: AP 1,8–3,3 mm (encoders y cámara coinciden), RP 0,25–0,43 mm (encoders) y 0,05–0,17 mm (cámara); casi sin efecto de la velocidad.
- Cerrado: AP por encoders 0,01–0,03 mm (el lazo cierra sobre ellos), por cámara 0,07–0,52 mm; RP por cámara 0,18–0,59 mm, del orden del ruido de la cámara en movimiento.

## Qué falta del Artículo 1 (estado tras esta sesión)
**Experimentos**
1. Prueba 03 (estrés de velocidad): subir `MAX_SPS`, recompilar y cargar el firmware (la Pi ya puede), definir el plan, congelarlo y medir. Antes, el plan debe tener huella del firmware nuevo.
2. Prueba 05 (perturbación): decidir el método (empujón a mano o masa colgada), diseñar y congelar el plan.
3. Fase 0.2: sincronía cámara–STM32 con LED (falta el LED); hoy hay un retardo ≈ 0,18 s sin incertidumbre.
4. Fase 0.5 (ficha): modelo exacto del NEMA 23 (preguntar al usuario), hash del firmware. Ángulo de HOME: faltan M3, repeticiones y marcar M2 (el código conserva 34,77°; medido M1 33,975°).
5. Fase 1: pendientes cargas y límite real de pasos/s (depende de subir `MAX_SPS`, igual que la 03).

**Preguntas abiertas (necesarias para interpretar)**
6. Brecha cámara–encoders en cerrado (≈ 0,36 mm por cada 100 mm/s en la Fase 3; ≈ 1 mm de corrimiento en la 02): causa sin explicar.
7. Corrimiento de la relación cámara–robot entre sesiones (≈ 1–2,7 mm; causa desconocida): hoy se corrige por traslación y se declara.
8. Diferencia sesión 1 frente a sesión 2 en cerrado (p = 0,003).
9. Revisar los cuadros perdidos de la cámara (`fallo_*.jpg` del ensayo de la 04).

**Análisis y redacción**
10. Figuras pendientes del plan: 1 (trayectorias superpuestas), 2 (error contra el tiempo/posición), 6 (nubes de llegadas ISO 9283 con AP/RP), 7 (perturbación), 8 (presupuesto de error), y la de pasos perdidos contra vueltas (02).
11. Estadística de la 02 y la 04 (hoy solo medias y tablas descriptivas; sin IC ni pruebas).
12. Borrador de métodos y resultados; declarar en el texto: umbral 80 en la 04 abierta, HOME 34,77° frente a ≈ 33,9° medido, corrección por traslación XY, carga no es factor, pérdida de pasos como resultado.
13. Actualizar `docs/PLAN_ARTICULO1.md`: sigue diciendo piso de ruido de la cámara ≈ 1 mm y cargas 0/200 g, contradicho por las mediciones (0,016 mm en reposo) y las decisiones del 14/12.

## Para retomar
Leer este informe y `INFORME_SESION_2026-12-20b.md`. Los motores están apagados; `delta-rpi5` detenido.

## Actualización posterior (20/12/2026)
- Ficha 0.5: motor NEMA 23 serie 57HS de JSS Motor, 1,8° (la página lista 57HS, no 23HS; el código exacto del modelo no se conoce). Se retira el hash del firmware de la ficha por indicación del usuario. M2 y M3 con el mismo ángulo de HOME que M1 (así estaba establecido).
- Retardo cámara–encoders ≈ 0,173 s por estimación (sin LED): el usuario lo da por bueno; la 0.2 queda cerrada con ese método.
- **Prueba 05 omitida:** el robot no está pensado para cargas; el estudio se limita a la precisión del movimiento. Queda fuera del artículo 1 (figura 7 también).
- Pendiente de lo anterior: solo la 03 (MAX_SPS + firmware), si el usuario la quiere, y el análisis/redacción.

## Prueba 03 (estrés de velocidad), réplica 1 — 21/12/2026
- Firmware `codigo/firmware_03_maxsps/` (solo cambia MAX_SPS 8000 → 15000) cargado en la placa; **hay que recargar el original al terminar la 03** (`codigo/build/original_delta_stm32f4ve.bin`).
- Plan congelado `protocolo/plan_fase4_03_estres.csv` (60 corridas: círculo R50 × 5 vueltas, 500–950 mm/s paso 50, 2 modos × 3 réplicas). Umbral 200 cuentas, ventana del firmware 300.
- **Cambio declarado:** los límites del controlador congelado (vmax 2500 cuentas/s ≈ 480 mm/s, slew 40000) rechazan la referencia por encima de ~480 mm/s; solo en la 03 se subieron a vmax 5000 y slew 110000 (en `corrida_fase4.py`). Ganancias (kpp 10, etc.) sin cambio.
- Réplica 1 (P03_001–020, `03_estres_velocidad/sesion_1/`): completas hasta **900 mm/s** (13 800 pasos/s). Sin pérdida de pasos en abierto: error máx. M2 23–27 cuentas (el desfase sistemático conocido, sin crecer con la velocidad), M1 10–15, M3 6–10; cerrado 5–12 cuentas. Deriva del M2 −0,5 a −1,2 cuentas/vuelta en abierto. Cámara 86–99,6 % de detección.
- 950 mm/s (14 500 pasos/s) se rechazó antes de moverse (referencia > 0,93·vmax); la ley de tiempo pide 4652 cuentas/s y el firmware admite 4704. **El límite de pérdida de pasos no se alcanzó**: el tope lo pone el firmware/driver (25 000 pulsos/vuelta), no el motor.
- Pendiente: réplicas 2 y 3 (P03_021–060) tras enfriar; decidir si se estresa por aceleración (cambios más bruscos) en lugar de velocidad.

## Prueba 03 completa (21/12/2026)
Réplicas 2 y 3 (P03_021–060) hechas en ≈ 35 min. En total 54 corridas completas (27 por modo, 500–900 mm/s) y 6 a 950 mm/s rechazadas antes de moverse (margen del controlador). Error máximo: abierto 33 cuentas (M2), cerrado 12; sin pérdida de pasos. Motores apagados (`E 0`).
**Pendiente inmediato: recargar el firmware original** (MAX_SPS 8000; el de la 03 sigue en la placa). Análisis estadístico de la 03 sin hacer.

## Cierre del 21/12/2026
- Firmware original recargado (`maxsps=8000` verificado). Estaba en `codigo/firmware_prueba_sinhoming/build/original_delta_stm32f4ve.bin`.
- Análisis de las pruebas 02, 03 y 04 con estadística e IC (`analisis/fase4_estadistica.py` → `analisis/salida/RESULTADOS_FASE4.md`, tablas `fase4_*.csv`) y figuras 1, 2, 6, 8, `fig_02` y `fig_03`.
- Hallazgo nuevo: en la 04 la repetibilidad del cerrado vista por la cámara (RP 0,18–0,59 mm) es peor que la del abierto (0,05–0,17 mm), aunque la exactitud mejora de 2,2 a 0,26 mm.
- Borrador de métodos y resultados: `docs/BORRADOR_articulo1.md`.
- Queda: causa de la brecha cámara–encoders y del corrimiento XY, figura 7 (omitida con la 05), revisión de `docs/PLAN_ARTICULO1.md`, redacción de introducción/discusión.
- Sesión guardada y Pi apagada (`shutdown`) el 21/12/2026. Al volver: `delta-rpi5` arranca solo y ocupa el puerto (pararlo con `sudo systemctl stop delta-rpi5`); firmware en la placa: original (MAX_SPS 8000).
