# Prueba física de 100 mm en horizontal

Se completaron ocho pasadas con ganancias H7, dos por eje y perfil. Los recorridos reconstruidos con los encoders abarcaron de 99.85 a 100.89 mm.

| Eje | Vibración RMS 4–35 Hz (m/s²), base → suave | Reducción | Error cartesiano RMS (mm), base → suave | Aceleración pico (m/s²), base → suave |
|---|---:|---:|---:|---:|
| X | 1.525 → 1.387 | 9.0 % | 0.602 → 0.413 | 4.837 → 4.783 |
| Y | 1.599 → 1.343 | 16.0 % | 0.573 → 0.394 | 5.016 → 4.343 |

El efector se movió en líneas horizontales a Z = -249.02 mm en el marco del robot. Cada pasada incluyó una entrada desde el centro a −50 mm, una ida y una vuelta de 100 mm y el regreso al centro. Cada tramo de 100 mm duró 1,25 s, con una velocidad de referencia pico de 150 mm/s. El perfil base y el suave siguieron la misma referencia por eje.

Se reporta la mediana de dos pasadas por combinación. Las métricas se calcularon sobre la pasada completa. La vibración se obtuvo de los tres ejes de aceleración lineal de la IMU, interpolados a 100 Hz y filtrados de 4 a 35 Hz con ventana Hann. El error cartesiano se calculó por cinemática directa de los encoders.

La vibración base en Y varió entre 1,298 y 1,900 m/s² en las dos repeticiones. La primera pasada base en X registró un hueco de cola de la STM32. La IMU no reportó errores de lectura.

El robot quedó detenido con el lazo cerrado desactivado y los drivers habilitados. Se conservaron la configuración original y los perfiles ensayados. El [resumen](resumen.json) incluye los resultados individuales, el orden y los eventos de la STM32. Los 16 CSV contienen los datos de seguimiento y las muestras originales de la IMU. La carpeta reproduccion contiene el script ejecutado y los archivos de configuración y calibración.
