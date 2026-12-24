# Resultados de las pruebas del robot delta

Los cinco CSV de esta carpeta reúnen ensayos físicos del robot. La serie de figuras usa el PD de posición y el PI de velocidad de la STM32 con realimentación de los encoders y referencias articulares directas desde la Raspberry Pi. El perfil H7 usa `kpp=7`, `kdp=0.01`, `kpv=0.12` y `kiv=0.60`. Las figuras se trazaron en el plano horizontal `Z ≈ −255,94 mm`, con referencias nominales a 50 Hz. Las velocidades indicadas son consignas pico. El robot acelera y frena a lo largo de cada trayectoria.

## Cómo leer los CSV

- **Para comparar pruebas**, filtra `tipo_registro=pasada`. En `RESULTADOS.csv` el valor se llama `pasadas`, y algunos ensayos históricos usan `resultados` o `etapas`. Agrupa por `ensayo`, `figura`, `perfil` y `velocidad_ref_pico_mm_s` cuando esas columnas estén disponibles.
- **Para graficar una trayectoria**, elige el `archivo` de una pasada y filtra `tipo_registro=muestra`. Grafica `ref_x` contra `ref_y` para la trayectoria programada y `enc_x` contra `enc_y` para la estimada. `ref_x/y/z`, `enc_x/y/z` y `cmd_x/y/z` están en milímetros. `t_s` es el tiempo relativo de la pasada en segundos.
- **Para analizar la vibración**, usa las filas `muestra_imu` de la misma pasada. Sus columnas `ax_m_s2`, `ay_m_s2` y `az_m_s2` son aceleraciones en m/s². La IMU y los encoders se registran en filas distintas y a ritmos distintos. Para cruzarlos, usa tiempo y archivo de origen, no el número de fila.
- **Para revisar las condiciones del ensayo**, consulta las filas `ensayo` y `homing` si existen, o el `resumen.json` original. `archivo` identifica la fuente de cada fila. Los campos vacíos son normales porque las filas de telemetría, resumen y homing tienen columnas distintas.

## Qué significa cada resultado

| Columna | Interpretación |
|---|---|
| `error_tramo_rms_mm` | Raíz de la media de los cuadrados de la distancia 3D entre la referencia y la posición estimada al mismo instante, durante el tramo medido. En las figuras corresponde al contorno. Cuanto menor, mejor seguimiento. Incluye retraso temporal. |
| `error_tramo_pico_mm` | Mayor distancia observada durante el tramo. Sirve para detectar una desviación puntual aunque el RMS sea bajo. |
| `cierre_enc_mm` | Distancia entre la primera y la última muestra del contorno. Un cierre pequeño indica que volvió cerca del inicio. Para evaluar el resto de la figura, usa el RMS y el pico de seguimiento. |
| `error_fk_rms_mm` y `error_fk_pico_mm` | Error estimado por cinemática directa durante la pasada completa evaluada. En las figuras incluyen la entrada, la salida y las esperas, por lo que pueden diferir de los errores del contorno. |
| `vibracion_rms_m_s2` | RMS vectorial de la aceleración de la IMU en la banda de 4 a 35 Hz para la ventana general de la pasada en estas series. Un valor menor indica menos aceleración vibratoria en esa banda. |
| `vibracion_contorno_rms_m_s2` y `vibracion_reposo_rms_m_s2` | Vibración durante el trazado y, cuando está disponible, con el robot ya asentado. Compara valores obtenidos con la misma banda, ventana y método de filtrado. |
| `aceleracion_pico_m_s2` | Máxima magnitud de aceleración registrada en la ventana analizada. Incluye aceleración debida al movimiento programado. |
| `velocidad_ref_pico_mm_s` y `velocidad_fk_pico_mm_s` | Pico programado y pico estimado al derivar la posición del efector. El pico estimado puede verse afectado por la cuantización y el ritmo de muestreo. |
| `recorrido_enc_mm`, `ancho_enc_mm` y `alto_enc_mm` | Extensión medida por los encoders en el eje del recorrido o en X e Y para las figuras. El ancho y el alto dependen de la orientación. Por ejemplo, el hexágono usado mide nominalmente 115,47 mm de ancho y 100 mm de alto. |
| `huecos_cola_firmware` | Veces que la cola de referencias se quedó sin segmentos durante la pasada, según el contador de la STM32. Cero es el resultado deseado. |
| `precision_aceptable` | En las figuras, indica que se cumplieron los límites de 0,55 mm RMS y 1,50 mm de pico. En el barrido horizontal se exigió además un recorrido de 100 ± 1 mm. |

La posición se estima a partir de los encoders de los motores mediante cinemática directa. La IMU mide aceleración en el efector. Cerca del centro de estas figuras, una cuenta de un encoder equivale a unos 0,095 mm de cambio cartesiano. Para verificar errores reales del efector mucho menores hace falta una referencia de posición independiente.

## Qué se midió en cada archivo

### 1. [RESULTADOS.csv](RESULTADOS.csv)

Consolidado histórico con ensayos articulares de PD/PI, recorridos horizontales de 100 mm, comparaciones de 50 y 100 Hz, barridos de velocidad y las tres figuras a **150 mm/s**. Según la serie, incluye posición y velocidad articulares, error de seguimiento, referencias y posiciones cartesianas, y aceleración de la IMU.

Para ver las figuras a 150 mm/s, filtra `ensayo=20261124_132408_pd_pi_figuras_100mm` y `tipo_registro=pasadas`. El cuadrado, el círculo y el hexágono dieron **0,140**, **0,269** y **0,153 mm RMS**, respectivamente. Para comparar ensayos históricos, verifica primero el perfil, la frecuencia de referencia y el controlador en su registro de origen. El consolidado incluye ensayos con controladores y trayectorias distintos.

### 2. [RESULTADOS300.csv](RESULTADOS300.csv)

Una pasada de cada figura a **300 mm/s** con H7, más las muestras de encoders e IMU y los tres homings. Las geometrías son un cuadrado de 100 × 100 mm, un círculo de radio 50 mm y un hexágono regular de apotema 50 mm.

| Figura | RMS del contorno | Pico del contorno | Cierre |
|---|---:|---:|---:|
| Cuadrado | 0,249 mm | 0,782 mm | 0,235 mm |
| Círculo | 0,286 mm | 0,844 mm | 0,153 mm |
| Hexágono | 0,285 mm | 0,659 mm | 0,186 mm |

Las tres pasadas cumplieron el criterio de seguimiento y tuvieron cero huecos en la cola. Para comparar con 150 mm/s, usa la misma figura en ambos archivos y los campos `error_tramo_*`.

### 3. [SINTONIA300.csv](SINTONIA300.csv)

Veinticuatro pasadas de las tres figuras a **300 mm/s**, con H7 como referencia y seis ajustes alternativos del PD/PI. Se midieron vibración del contorno y error de seguimiento. Para comparar perfiles, usa la misma figura y el mismo `ensayo`, ya que cada serie tiene su propia pasada de H7.

El PI más suave redujo la vibración un **10,9 % en promedio** frente al H7 de su serie, pero el hexágono llegó a **0,608 mm RMS y 2,042 mm de pico**. El PD más suave pasó el criterio en las tres figuras y redujo la vibración media un **3,4 %**, por debajo del umbral del 5 % que se había fijado para repetir un candidato en confirmación. Se conservó H7. El CSV incluye un intento detenido durante el homing, antes de trazar.

### 4. [PRECISION300.csv](PRECISION300.csv)

La versión actual compara las tres figuras con H7 a **90, 130, 180 y 300 mm/s**, con una pasada por figura y velocidad. El nombre se conservó al sobrescribir el archivo. Se midieron el error de seguimiento, el cierre y la vibración para evaluar el compromiso entre precisión y velocidad.

| Consigna pico | Peor RMS de las tres figuras | Peor pico | Cambio medio de vibración frente a 300 mm/s |
|---|---:|---:|---:|
| 90 mm/s | 0,109 mm | 0,330 mm | −48,0 % |
| 130 mm/s | 0,194 mm | 0,440 mm | −45,4 % |
| 180 mm/s | 0,496 mm | 1,306 mm | −33,7 % |
| 300 mm/s | 0,256 mm | 1,017 mm | Referencia |

**90 mm/s** dio la mejor combinación de precisión y vibración de esta serie. **130 mm/s** conservó gran parte de la reducción de vibración a cambio de un error mayor. La comparación anterior de ganancias y adelanto a 300 mm/s sigue disponible en su [registro original](datos/ensayos/20261124_140524_precision_pd_pi_300mm_s/resumen.json).

### 5. [PRECISION_BAJA_VIBRACION.csv](PRECISION_BAJA_VIBRACION.csv)

Nueve pasadas de las tres figuras a **40, 60 y 90 mm/s**, con H7 y entradas y salidas más suaves. Se midieron por separado la vibración durante el contorno y en reposo, usando ventanas de IMU independientes en la banda de 4 a 35 Hz. También se registró un intento interrumpido en el homing.

| Consigna pico | Peor RMS de las tres figuras | Peor pico | Cambio medio de vibración frente a 90 mm/s |
|---|---:|---:|---:|
| 40 mm/s | 0,107 mm | 0,302 mm | +35 % |
| 60 mm/s | 0,141 mm | 0,330 mm | +3 % |
| 90 mm/s | 0,110 mm | 0,387 mm | Referencia |

A **40 mm/s** bajó el peor pico, pero subió la vibración del conjunto. A **60 mm/s** mejoró el hexágono por separado, de 0,110 a 0,095 mm RMS y de 1,49 a 1,35 m/s² de vibración en el contorno. Con una sola consigna para las tres figuras y prioridad en reducir la vibración sin perder precisión, **90 mm/s con H7** fue el mejor compromiso observado.
