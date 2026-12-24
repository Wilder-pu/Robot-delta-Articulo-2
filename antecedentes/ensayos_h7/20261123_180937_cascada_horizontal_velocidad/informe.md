# Velocidad y precisión en recorridos horizontales de 100 mm

Se completaron 20 pasadas válidas para análisis con el perfil suave y las ganancias H7. Se cambió el tiempo de los tramos de 100 mm y se conservaron los parámetros de la cascada. El ensayo se hizo en ambos ejes a Z = −249,02 mm, con una ida y una vuelta de 100 mm por pasada.

| Consigna pico (mm/s) | Peor error RMS (mm) | Peor error pico (mm) | Recorrido medido (mm) | Pasadas dentro del criterio |
|---:|---:|---:|---:|---:|
| 150 | 0.479 | 1.013 | 100.12–100.71 | 4/4 |
| 155 | 0.573 | 1.193 | 99.97–100.08 | 0/2 |
| 160 | 0.561 | 1.392 | 100.17–100.28 | 1/2 |
| 165 | 0.597 | 1.244 | 100.05–100.28 | 1/2 |
| 170 | 0.582 | 1.525 | 100.17–100.46 | 0/2 |
| 175 | 0.624 | 1.192 | 100.06–100.40 | 1/2 |
| 195 | 0.663 | 1.165 | 100.26–100.57 | 0/2 |
| 215 | 0.818 | 1.808 | 100.37–100.39 | 0/2 |
| 234 | 0.903 | 2.344 | 99.82–100.76 | 0/2 |

La consigna de 150 mm/s fue la mayor que cumplió los tres criterios de ensayo en ambos ejes y en dos pasadas por eje durante la serie principal. El criterio fue un error RMS de hasta 0,55 mm, un pico de hasta 1,50 mm y un recorrido de 100 ± 1 mm. Los errores se obtuvieron por cinemática directa a partir de los encoders durante los dos tramos de 100 mm.

A 195 mm/s se redujo el tiempo de referencia por tramo de 1,250 a 0,962 s. Se midió hasta 0,663 mm RMS y 1,165 mm de pico entre X e Y, con una pasada por eje. La consigna de 234 mm/s se obtuvo para la trayectoria quíntica utilizada bajo los límites de velocidad, aceleración y jerk del perfil. A esa consigna el error llegó a 2,344 mm de pico.

La [serie piloto](../20261123_180630_cascada_horizontal_velocidad/resumen.json) se detuvo a 150 mm/s porque una pasada en X registró 0,551 mm RMS. La [primera serie fina](../20261123_180846_cascada_horizontal_velocidad/resumen.json) se interrumpió por un hueco en el muestreo de IMU anterior al recorrido. Se repitió la serie verificando la cobertura dentro de la ventana de medición.

La [serie principal](../20261123_180715_cascada_horizontal_velocidad/resumen.json) y la [serie fina](resumen.json) conservan las mediciones, eventos y estados del hardware. Cada carpeta incluye los CSV, el script ejecutado y la configuración del ensayo. Al terminar la serie fina el robot quedó detenido, con los drivers habilitados.
