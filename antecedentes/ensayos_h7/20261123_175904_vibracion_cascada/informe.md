# Prueba física de vibración de la cascada con H7

El perfil **suave** obtuvo la menor mediana de vibración entre los cuatro perfiles medidos. La reducción frente a la configuración base fue del **13.8 %**.

| Perfil | Vibración RMS 4–35 Hz (m/s²) | Pico de aceleración (m/s²) | Error cartesiano RMS (mm) | Error cartesiano pico (mm) | Error articular pico (cuentas) |
|---|---:|---:|---:|---:|---:|
| base | 0.873 | 2.928 | 0.461 | 0.904 | 2.000 |
| suave | 0.753 | 2.549 | 0.201 | 0.520 | 2.000 |
| muy_suave | 0.807 | 2.743 | 0.158 | 0.433 | 2.000 |
| jerk_bajo | 0.797 | 2.971 | 0.147 | 0.392 | 2.000 |

Los valores son medianas de tres pasadas por perfil. Cada pasada ejecutó cuatro desplazamientos de 5 mm en X, alternando el sentido y regresando al centro. La trayectoria y las ganancias H7 se mantuvieron iguales. El error cartesiano se calculó mediante cinemática directa a partir de los encoders.

La vibración se calculó a partir de los tres ejes de la IMU, interpolados a 100 Hz, con ventana Hann y selección espectral de 4 a 35 Hz. El pico de aceleración corresponde a la magnitud de la aceleración lineal antes del filtrado. La selección admite aumentos de hasta 0,25 mm en el error RMS y 0,50 mm en el error pico respecto a la base.

La STM32 registró un hueco de cola en la primera pasada base y cero en las demás. El resultado base usa la mediana de las tres pasadas, por lo que esa primera pasada no fija el valor base de vibración. La IMU no reportó errores de lectura.

La configuración elegida está en [cascada_seleccionada.json](cascada_seleccionada.json). El ensayo dejó guardada la configuración que estaba en uso en [cascada_original.json](cascada_original.json) y el robot quedó detenido con los drivers habilitados.

El [resumen completo](resumen.json) incluye las métricas por pasada, el orden, los parámetros de referencia y los eventos del firmware. Los CSV conservan la telemetría por ciclo y las muestras originales de la IMU. La carpeta reproduccion incluye el script ejecutado y las configuraciones de hardware y calibración.
