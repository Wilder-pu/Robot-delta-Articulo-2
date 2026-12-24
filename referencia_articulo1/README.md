# Robot delta: ¿los encoders mejoran la precisión real del efector? (Artículo 1)

Este repositorio reúne las pruebas, los datos y los resultados de un estudio que compara dos formas de mover un robot delta de 3 grados de libertad: **lazo abierto** (se mandan pasos a los motores y se confía en que se cumplen) y **lazo cerrado** (los encoders de cada motor corrigen la posición). La pregunta es si cerrar el lazo mejora la precisión que realmente tiene el efector, medida con una cámara independiente.

## Plataforma
| Elemento | Detalle |
|---|---|
| Robot | Delta de 3 GDL (base Rb = 86,5 mm, bíceps 137,7 mm, antebrazo 340 mm, efector 25,8 mm). Todas las pruebas se hacen a z = −350 mm; en ellas cada brazo recorre unos 29–37° desde su posición de HOME |
| Cómputo | Raspberry Pi 5 (trayectorias, registro, cámara) y STM32F407 «F4VE» (genera los pulsos y corre el lazo de control) |
| Actuación | 3 motores NEMA 23 bipolares (1,8°, 4,2 A, 0,9 Ω, 3,8 mH, 2,8 N·m) con drivers DM556 a 25 000 pulsos/vuelta |
| Medición propia | Encoders de 8000 cuentas/vuelta (≈ 0,32 cuentas por paso) |
| Medición independiente | Cámara USB 1080p a 30 fps que sigue un cuadrado negro de 10 mm en el efector; incertidumbre en reposo 0,016 mm RMS |

## Método
- **Controlador de lazo cerrado diseñado de cero** a partir de la identificación de los motores (ganancia, retardo, zona muerta, resonancia rotor–brazo de ≈ 17 Hz) y congelado antes de medir, con huellas SHA-256 del código (`protocolo/`, `00_base_comun/controlador/`).
- **Plan de corridas congelado** y orden aleatorio con semilla fija. Homing antes de cada corrida. Una carpeta por corrida con formato único.
- **Doble medición:** el error se calcula con los encoders (lo que el robot «cree») y con la cámara (lo que realmente ocurre). La diferencia entre ambos es la brecha que el estudio cuantifica.
- **Seguridad de la prueba:** si la discrepancia pasos–encoder supera 40 cuentas la sesión se detiene (80 solo en la prueba 04 en lazo abierto, 200 en la 03). La pérdida de pasos se registra como resultado; no se corrige.

## Vocabulario de las carpetas
| Término | Qué significa aquí |
|---|---|
| **Corrida** | Una ejecución de una trayectoria (una figura a una velocidad en un modo), con homing previo. Es la unidad de datos: una carpeta por corrida (`S1_001`, `P04_005`…). |
| **Sesión** | Una tanda completa de corridas con el plan congelado y los motores a temperatura controlada. Son las que entran en el análisis. La prueba 01 tiene dos sesiones de 256 corridas (`S1_…` y `S2_…`); cada una se ejecutó en varios tramos con pausas para enfriar los motores. |
| **Entrenamiento** | Corridas de ajuste del controlador, hechas antes de congelarlo. Quedan excluidas del análisis. |
| **Ensayo** | Corridas sueltas para comprobar que una prueba funciona antes de lanzarla. No entran en el análisis. |
| **Lazo abierto / cerrado** | Abierto: se mandan pasos y los encoders solo registran. Cerrado: los encoders corrigen la posición de cada motor. |
| **AP / RP** | Exactitud y repetibilidad de posición según ISO 9283. |
| **Brecha** | Diferencia entre el error visto por la cámara y el visto por los encoders. |

## Qué hay dentro de una corrida
| Archivo | Contenido |
|---|---|
| `corrida.json` | Metadatos: identificador, modo, figura, velocidad, firmware, homing, si fue excluida y por qué |
| `referencia.csv` | Trayectoria de referencia (posición en el tiempo) |
| `seguimiento.csv` | Pasos mandados, cuentas de los encoders, posición por cinemática directa y error de seguimiento |
| `camara.csv` | Posición del marcador vista por la cámara (píxeles y mm) y tiempo de cada cuadro |
| `metricas.json` | Errores de contorno y de seguimiento (RMS, p95, máximo), por encoders y por cámara |
| `resumen.json`, `informe.md` | Resumen generado por el software de registro |
| `vueltas.csv`, `llegadas.csv`, `analisis_fase4.json` | Solo en las pruebas 02 (por vuelta) y 04 (por llegada) |
| `imu.csv` | Registro de un sensor inercial; no se usa en este artículo |
| `_tiempos.csv` (junto a la carpeta) | Marcas de tiempo de los cuadros del video. Los videos `.avi` no se versionan |
| `_banco/` | Bitácora interna del software de comunicación con la placa; no son datos |

Los datos que se interpretan son los de las sesiones (`sesion_*`) de cada prueba. Las tablas que reúnen todas las corridas y los resultados están en `analisis/salida/`.

## Pruebas
Cada prueba vive en su carpeta numerada; los resultados de cada una están en la sección «Resultados» más abajo.

| Carpeta | Qué contiene | Datos que se interpretan |
|---|---|---|
| `00_base_comun/` | Todo lo que se mide antes de comparar los modos: `calibracion_camara/` (escala por planos, calibración XY, ruido en reposo y retardo cámara–encoders), `encoder_ppr/` (cuentas por paso), `identificacion/` (respuesta de los motores en lazo abierto), `controlador/` (diseño, pruebas articulares y controlador congelado), `espacio_trabajo/` (envolvente alcanzable), `repetibilidad_homing/` (10 homings) y `ficha_plataforma/` (motores, drivers, masas y ángulo de HOME). Los intentos de calibración XY (`xy_01`…`xy_06`) son anteriores a la calibración vigente (`modelo_xy.json`). | Los `RESULTADO.md` de cada subcarpeta |
| `01_figuras_abierto_vs_cerrado/` | **Prueba principal.** Círculo, cuadrado, hexágono y estrella a 100–450 mm/s, 2 modos, 4 réplicas. `sesion_1/` y `sesion_2/`: 256 corridas cada una. `entrenamiento_01/` (6 corridas) y `entrenamiento_02_450/` (8 corridas, comprobación a 450 mm/s): ajuste del controlador, excluidas. | `sesion_1/` y `sesion_2/` (512 corridas) |
| `02_pasos_perdidos_y_deriva/` | 20 vueltas seguidas del círculo, 2 modos × 2 velocidades × 3 réplicas. `ensayo_1/`: una corrida en cerrado previa a la sesión. | `sesion_1/` (12 corridas) |
| `03_estres_velocidad/` | Círculo R 50 mm a 500–950 mm/s con un firmware de mayor límite de pasos/s; 60 corridas planeadas (54 completas; 6 a 950 mm/s rechazadas antes de moverse). | `sesion_1/` |
| `04_iso9283_punto_a_punto/` | 5 puntos × 30 llegadas, exactitud (AP) y repetibilidad (RP), 2 modos × 2 velocidades, 24 corridas. `ensayo_1/` y `ensayo_2/`: un bloque de prueba cada uno. | `sesion_1/` (24 corridas) |
| `05_brecha_exposicion/` | Diagnóstico de la brecha cámara–encoders: círculo R 50 mm en cerrado con exposición fija de 6 y 2 ms, 18 corridas | `sesion_1/` |
| `06_exposicion_auto_vs_fija/` | Misma comparación en una sola sesión: exposición automática frente a 6 ms fijos, 24 corridas | `sesion_1/` |

## Otras carpetas
| Carpeta | Contenido |
|---|---|
| `analisis/` | Scripts de análisis y sus salidas en `analisis/salida/`: `corridas.csv` (una fila por corrida de la prueba 01), tablas `fase4_*.csv`, los `RESULTADOS*.md` con la estadística, `figuras/` (todas las figuras generadas) y `figuras_articulo/` (las figuras numeradas del artículo, con sus pies en `PIES_DE_FIGURA.md`) |
| `protocolo/` | Planes de corridas congelados, cada uno con su huella SHA-256, y huellas del código |
| `codigo/` | Solo lo que se usó en el artículo: firmware de la STM32 (original y la variante de la prueba 03), cinemática, límites, encoders, enlace con la placa, `PRUEBAS_CONTORLADORES/` (banco de medición `comparador.py`, trayectorias y métricas), `interfaz_articulo1/` (sesión con el robot, visión y calibración XY) y los scripts de las pruebas en `pruebas/`. Tras la toma de datos se retiró el código del control predictivo (MPC), el visor web y las interfaces gráficas, que no intervinieron; el comportamiento de los modos usados (abierto y cerrado PD→PI) no cambió. Las huellas de `protocolo/` corresponden al código tal como estaba al congelarlo (están en el historial de git) |
| `docs/` | Plan del artículo, borrador (`BORRADOR_articulo1.md`), notas de calibración e informes de cada sesión de trabajo (`docs/sesiones/`) |
| `documentos/` | Derivación de la cinemática del robot delta (`Cinematica_robot_Delta.pdf`) |

## Resultados
Estadística completa en [`analisis/salida/RESULTADOS.md`](analisis/salida/RESULTADOS.md) (prueba 01), [`RESULTADOS_FASE4.md`](analisis/salida/RESULTADOS_FASE4.md) (pruebas 02–04), [`RESULTADOS_BRECHA.md`](analisis/salida/RESULTADOS_BRECHA.md), [`RESULTADOS_05_exposicion.md`](analisis/salida/RESULTADOS_05_exposicion.md) y [`RESULTADOS_06_exposicion.md`](analisis/salida/RESULTADOS_06_exposicion.md). El texto del artículo está en [`docs/BORRADOR_articulo1.md`](docs/BORRADOR_articulo1.md) y sus figuras numeradas en `analisis/salida/figuras_articulo/`.

### Base común (`00_base_comun/`)
- **Encoders:** 0,320 cuentas por paso en los motores 1 y 3; el motor 2 tiene una ganancia 0,7–1,1 % mayor, lo que explica su error sistemático en lazo abierto.
- **Motores (lazo abierto):** zona muerta ≈ 2 cuentas, resonancia rotor–brazo de ≈ 17 Hz, sin pérdida de pasos hasta 7000 pasos/s.
- **Controlador congelado:** ganancia de posición kpp = 10; con kpp ≥ 20 el sistema oscila por la resonancia.
- **Cámara:** ruido en reposo 0,016 mm RMS; retardo cámara–encoders ≈ 0,173 s, estimado por correlación.
- **Homing:** 10 de 10 correctos, repetible a ±1 cuenta (0,12 mm RMS en el efector).
- **Espacio de trabajo medido:** z de −456 a −213 mm.

### Prueba 01 — figuras (512 corridas; error RMS del contorno)
El lazo cerrado reduce el error en todas las velocidades; la diferencia es significativa (Wilcoxon pareado, p < 1e-37).

| Medida | Lazo abierto | Lazo cerrado | Reducción |
|---|---|---|---|
| Por encoders | 1,40 mm | 0,20 mm | 87 % |
| Por cámara | 2,11 mm | 1,38 mm | 34 % |

- En lazo abierto el error es sistemático (el motor 2 acumula ≈ 22 cuentas) y no depende de la velocidad.
- En lazo cerrado los encoders ven 0,1–0,3 mm, pero la cámara ve un error que crece de 0,57 mm a 100 mm/s hasta 1,9 mm a 450 mm/s. Esa **brecha** aparece igual en abierto y en cerrado; las pruebas 05 y 06 muestran que se debe sobre todo a la exposición automática de la cámara. Las cifras de cámara en cerrado de esta prueba son, por tanto, una cota superior del error real.

### Prueba 02 — 20 vueltas
| Modo | Velocidad | Deriva del motor 2 (cuentas/vuelta) | Desplazamiento visto por la cámara |
|---|---|---|---|
| Abierto | 300–450 mm/s | −0,25 a −0,43 | 2,0–2,2 mm |
| Cerrado | 300–450 mm/s | ≈ 0 | 1,1–1,2 mm |

### Prueba 03 — estrés de velocidad
Círculo de R 50 mm a 500–900 mm/s (hasta 13 800 pasos/s por motor), 3 réplicas por modo. No se perdieron pasos en ninguna corrida: el error máximo fue de 33 cuentas en abierto (el desfase sistemático del motor 2, que no crece con la velocidad) y 12 en cerrado, lejos del umbral de 200. El límite de pérdida de pasos no se alcanzó; el tope lo fija el firmware y la configuración del driver, no el motor. A 950 mm/s la referencia excede el margen del controlador y no se ejecutó.

### Prueba 04 — exactitud y repetibilidad punto a punto (ISO 9283)
| Modo | AP (exactitud) | RP (repetibilidad) |
|---|---|---|
| Abierto | 1,8–3,3 mm, casi independiente de la velocidad | 0,25–0,43 mm (encoders), 0,05–0,17 mm (cámara) |
| Cerrado | 0,01–0,03 mm (encoders), 0,07–0,52 mm (cámara) | 0,18–0,59 mm (cámara, del orden de su ruido en movimiento) |

### Pruebas 05 y 06 — la brecha cámara–encoders y la exposición
Redondez del círculo (residuo radial, mm RMS) en lazo cerrado:

| Velocidad | Exposición automática (prueba 01) | Exposición automática (prueba 06) | Exposición fija 6 ms (prueba 05) | Exposición fija 6 ms (prueba 06) | Encoders |
|---|---|---|---|---|---|
| 100 mm/s | 0,14 | 0,18 | 0,24 | 0,25 | 0,09 |
| 200 mm/s | 0,59 | 0,92 | — | 0,21 | 0,10 |
| 300 mm/s | 1,27 | 1,22 | 0,22 | 0,26 | 0,12 |
| 450 mm/s | 1,33 | 1,49 | 0,53 | 0,46 | 0,13 |

Con exposición fija la cámara y los encoders quedan a 0,2–0,5 mm y no hay cuadros sin detección (con la automática se pierde hasta el 11 % a 450 mm/s). Con 2 ms fijos la imagen es demasiado oscura (28–68 % de cuadros sin detección) y esa condición no se interpreta. Cada celda tiene 3 réplicas.

![Trayectorias](analisis/salida/figuras_articulo/Fig1_trayectorias.png)
![Diagnóstico de la brecha](analisis/salida/figuras_articulo/Fig5_diagnostico_brecha.png)
![Exposición automática frente a fija](analisis/salida/figuras_articulo/Fig11_exposicion_misma_sesion.png)
![ISO 9283](analisis/salida/figuras_articulo/Fig8_iso9283_nubes.png)

## Limitaciones conocidas
- La relación cámara–robot se desplaza ≈ 1–2,7 mm entre sesiones, sin causa identificada; se corrige por traslación medida al inicio de cada prueba y se declara.
- Las 512 corridas de la prueba 01 y las pruebas 02–04 se grabaron con exposición automática de la cámara; las pruebas 05 y 06 (exposición fija) cubren solo el círculo en cerrado, con 3 réplicas por celda.
- El ángulo de HOME del código (34,77°) difiere ≈ 0,8° del medido en el motor 1 (33,975°).
- Un solo robot y dos sesiones; no se estudian cargas ni la aceleración como factor.
- Los vídeos (`.avi`, ≈ 2 GB) no se versionan y quedan solo en la Raspberry.
