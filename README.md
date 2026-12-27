# Robot delta: ¿un MPC con IMU sigue mejor la trayectoria que un PD/PI? (Artículo 2)

Este repositorio reúne las pruebas, los datos y los resultados de un estudio que compara tres formas de controlar un robot delta de 3 grados de libertad: un **PD/PI por motor**, ese mismo PD/PI con un **control predictivo (MPC)** encima usando los encoders, y el MPC usando además una **IMU** en el efector. Las preguntas son cuál sigue mejor la trayectoria, cuánto hace vibrar el efector y qué cuesta en cómputo.

**Estado (26/12/2026):** experimento principal completo, 384 de 384 corridas.

## En resumen
| Medias de todas las corridas | PD/PI | MPC + PD/PI | MPC + PD/PI + IMU |
|---|---|---|---|
| Error temporal RMS (mm) | **0,245** | 0,634 | 0,632 |
| Error de contorno, encoders (mm) | **0,129** | 0,218 | 0,224 |
| Error de contorno, cámara (mm) | 0,416 | 0,484 | 0,500 |
| Vibración 8-45 Hz (m/s²) | 1,675 | 1,702 | 1,654 |

- El **PD/PI solo** tuvo menos error temporal y de contorno por encoders que las dos condiciones con MPC (diferencias significativas).
- En la **cámara** y en la **vibración** no se encontraron diferencias significativas entre condiciones.
- La **IMU** no cambió de forma apreciable el resultado del MPC.

Estos resultados valen para este robot y estos controladores, con el ajuste descrito abajo; no dicen que un MPC sea peor en general.

## Las tres condiciones
| Nombre | En los datos | Qué hace |
|---|---|---|
| **PD/PI** | `cerrado` | La trayectoria pasa por la cinemática inversa a un PD de posición y PI de velocidad por motor (STM32) |
| **MPC + PD/PI** | `mpc_sin_imu` | Un MPC sobre el efector (X, Y, Z; 50 Hz, en la Raspberry Pi 5) genera las consignas del mismo PD/PI. La posición del efector se estima con los encoders |
| **MPC + PD/PI + IMU** | `mpc_imu` | Igual, y la estimación usa además la aceleración de la IMU |

```mermaid
flowchart LR
    T[Trayectoria] --> M[MPC del efector<br/>50 Hz, Raspberry Pi]
    M --> K[Cinemática inversa]
    T -. solo PD/PI .-> K
    K --> P[PD/PI por motor<br/>STM32]
    P --> R[Robot]
    R -- encoders --> P
    R -- encoders --> E[Estimador de Kalman]
    R -- IMU --> E
    E --> M
    C[Cámara cenital] -. solo evalúa .- R
```

## Plataforma
| Elemento | Detalle |
|---|---|
| Robot | Delta de 3 GDL (base Rb = 86,5 mm, bíceps 137,7 mm, antebrazo 340 mm, efector 25,8 mm). El experimento se hace a z = −350 mm |
| Cómputo | Raspberry Pi 5 (trayectorias, MPC, registro, cámara) y STM32F407 «F4VE» (pulsos y lazo de los motores) |
| Actuación | 3 motores NEMA 23 con drivers DM556 a 25 000 pulsos/vuelta |
| Medición propia | Encoders de 8000 cuentas/vuelta |
| IMU | BNO055 en el efector, aceleración lineal a 100 Hz |
| Medición independiente | Cámara USB 1080p a 30 fps, exposición fija de 6 ms |

## Método

### 1. Identificación y diseño, desde cero
- **Motores en lazo abierto** (`ident_02_art2`): ganancia ≈ 0,32 cuentas por paso, retardo paso-encoder de 0-4 ms, histéresis ≈ 1-2 cuentas.
- **Firmware:** el driver ejecutaba en sentido contrario el primer pulso tras invertir la dirección. Se corrigió y se verificó antes de diseñar (`dir_*`).
- **Efector e IMU** (`imu_01_art2`): un modo de vibración en X e Y de ≈ 19,5 Hz (ζ ≈ 0,15), sin modo claro en Z por debajo de 32 Hz; ruido de la IMU ≈ 0,05 m/s² en reposo y ≈ 0,6 en movimiento; retardo ≈ 20 ms.
- **Cascada:** una primera versión hacía vibrar el efector en vertical a 31,5 Hz sin que los encoders lo vieran. La IMU lo detectó y se descartó.

### 2. Sintonía y congelación
Los pesos se ajustaron en el robot con un criterio común, J = error RMS por encoders + 0,15 · vibración perpendicular + 0,05 · vibración paralela, y el mismo presupuesto: semillas, 30 variaciones y 4 finalistas repetidos 3 veces.

| | J en la sintonía (menor es mejor) | Parámetros principales |
|---|---|---|
| Cascada PD/PI | 0,574 | kpp 17,79 · kpv 0,037 · kiv 0,135 |
| MPC | 1,055 | 50 Hz · horizonte 15 pasos · fn 19,5 Hz · ζ 0,15 |

El MPC usa los mismos pesos con y sin IMU. Los controladores se congelaron con huellas SHA-256 (`00_base_comun/controlador_art2/CONGELADO.md`) antes del experimento.

### 3. Experimento
- 3 condiciones × 4 figuras (círculo R 50 mm, cuadrado, hexágono, estrella) × 4 velocidades (100, 200, 300, 450 mm/s) × 4 réplicas × 2 sesiones = **384 corridas**.
- Orden aleatorio con semilla fija (`protocolo/`), bloques de 48 corridas y homing antes de cada una.
- Verificación de la calibración de la cámara al empezar cada bloque.

### 4. Métricas y estadística
| Métrica | Qué significa | Con qué |
|---|---|---|
| Error temporal | Distancia a donde debía estar **en ese instante** (incluye el retraso) | Encoders |
| Error de contorno | Distancia a la **forma** de la trayectoria, sin contar el retraso | Encoders y cámara |
| Vibración | Aceleración RMS del efector en 8-45 Hz y 4-35 Hz | IMU |
| Cómputo | Tiempo del MPC en cada ciclo | Raspberry Pi |

Comparaciones pareadas sobre 16 celdas (figura × velocidad, con las réplicas promediadas): Wilcoxon de rangos con signo, corrección de Holm sobre las 15 comparaciones e IC 95 % por bootstrap.

## Resultados

Estadística completa: [`analisis/salida/RESULTADOS.md`](analisis/salida/RESULTADOS.md). Una fila por corrida: [`analisis/salida/corridas.csv`](analisis/salida/corridas.csv).

### Por velocidad
| Error temporal RMS (mm) | 100 | 200 | 300 | 450 mm/s |
|---|---|---|---|---|
| PD/PI | 0,126 | 0,191 | 0,255 | 0,408 |
| MPC + PD/PI | 0,221 | 0,449 | 0,718 | 1,149 |
| MPC + PD/PI + IMU | 0,223 | 0,449 | 0,722 | 1,136 |

| Contorno por encoders (mm) | 100 | 200 | 300 | 450 mm/s |
|---|---|---|---|---|
| PD/PI | 0,078 | 0,104 | 0,138 | 0,195 |
| MPC + PD/PI | 0,079 | 0,118 | 0,207 | 0,467 |
| MPC + PD/PI + IMU | 0,079 | 0,122 | 0,216 | 0,480 |

| Contorno por cámara (mm) | 100 | 200 | 300 | 450 mm/s |
|---|---|---|---|---|
| PD/PI | 0,327 | 0,360 | 0,390 | 0,588 |
| MPC + PD/PI | 0,330 | 0,357 | 0,417 | 0,831 |
| MPC + PD/PI + IMU | 0,353 | 0,356 | 0,429 | 0,862 |

A 100 mm/s el contorno es casi el mismo en las tres; la diferencia crece con la velocidad.

### Por figura (contorno por encoders, mm)
| | Círculo | Cuadrado | Hexágono | Estrella |
|---|---|---|---|---|
| PD/PI | 0,182 | 0,110 | 0,125 | 0,098 |
| MPC + PD/PI | 0,301 | 0,149 | 0,235 | 0,185 |
| MPC + PD/PI + IMU | 0,323 | 0,151 | 0,235 | 0,188 |

### Figuras
![Error temporal frente a velocidad](analisis/salida/error_vs_velocidad.png)
![Contorno frente a velocidad](analisis/salida/contorno_vs_velocidad.png)
![Vibración frente a velocidad](analisis/salida/vibracion_vs_velocidad.png)

Ejemplo de trayectorias y de error en el tiempo (sesión 1, réplica 1, 450 mm/s, por encoders). Son ilustrativas; las conclusiones salen de las 384 corridas.

![Trayectorias a 450 mm/s](analisis/salida/trayectorias_450.png)
![Error en el tiempo, círculo a 450 mm/s](analisis/salida/error_tiempo_450.png)

### ¿La IMU mejora la estimación de la posición del efector?
Estudio posterior sobre las 384 corridas grabadas, sin mover el robot: cada estimación se compara con lo que ve la cámara, en la dirección perpendicular a la trayectoria. Detalle: [`analisis/estimacion_imu/RESULTADO.md`](analisis/estimacion_imu/RESULTADO.md).

| Error frente a la cámara (mm RMS, media de las corridas) | 100 mm/s | 450 mm/s | Todas |
|---|---|---|---|
| Encoders | 0,277 | 1,079 | 0,581 |
| Filtro de Kalman del MPC sin IMU | 0,276 | 1,096 | 0,586 |
| Filtro de Kalman del MPC con IMU | 0,276 | 1,095 | 0,586 |
| Encoders + doble integral de la IMU (> 4 Hz, no causal) | 0,285 | 1,128 | 0,601 |
| Modelo lineal con encoders (aprendido en la otra sesión) | 0,308 | 0,790 | 0,449 |
| Modelo lineal con encoders + IMU (aprendido en la otra sesión) | 0,308 | 0,782 | 0,449 |

- **La IMU no mejoró la estimación** con ninguno de los métodos probados.
- Un modelo que usa solo los encoders redujo el error un 23 %. Casi todo se explica con la **posición** del efector (0,467 mm usando solo eso), lo que apunta a un error fijo de geometría o de calibración de la cámara; no se ha separado cuál. A 100 mm/s el modelo empeora.
- **Alcance:** la cámara (30 cuadros/s) no ve por encima de 15 Hz, así que no evalúa el modo de 19,5 Hz; no se estudió el retraso a lo largo de la trayectoria.

## Limitaciones conocidas
- **Cómputo del MPC:** en 41 de las 256 corridas con MPC algún ciclo superó los 20 ms del periodo (máximo 34,4 ms). En parte de ellas había un navegador abierto en la Pi; no se comprobó que fuera la causa.
- **Cámara:** la relación cámara-robot se desplaza entre días y se corrige por traslación. El 26/12 el desfase fue el mayor (2,0 y 2,5 mm RMS antes de corregir; ≈ 0,6 mm después, con límite de 0,7). Causa sin identificar.
- **Vibración:** el nivel cambia entre bloques y sesiones (≈ 1,8 frente a 1,6 m/s²), por igual en las tres condiciones.
- **Banda de vibración:** la de 8-45 Hz se eligió **después** de ver las primeras 96 corridas; por eso se reporta también la de 4-35 Hz.
- **IMU en el MPC:** el ruido que supone el estimador (3,83 m/s²) salió de la sintonía y es mayor que el medido (≈ 0,6).
- **Alcance:** un solo robot, sin carga, un solo plano (z = −350 mm) y dos sesiones.

## Qué hay dentro de una corrida
| Archivo | Contenido |
|---|---|
| `corrida.json` | Identificador, condición, figura, velocidad, firmware, ganancias, homing y estado |
| `referencia.csv` | Trayectoria de referencia en el tiempo |
| `seguimiento.csv` | Referencia, posición por encoders y cinemática directa, cuentas y errores |
| `camara.csv` | Marcador visto por la cámara (píxeles y mm) |
| `imu.csv` | Aceleración del efector (X, Y, Z) |
| `mpc.csv` | Solo con MPC: consigna, estimación, IMU usada, tiempo de cómputo e iteraciones |
| `metricas.json` | Errores de contorno y temporal (RMS, p95, máximo) |
| `resumen.json`, `informe.md` | Resumen generado por el software de registro |

## Carpetas
| Carpeta | Contenido |
|---|---|
| `01_controladores/experimento_final/` | **Datos del experimento** (`sesion_1`, `sesion_2`; IDs `S1_001`-`S2_192`) y notas de cada bloque (`LEEME.md`) |
| `01_controladores/sesion_*/` | Sintonía y pruebas previas; no entran en el análisis |
| `01_controladores/demo_en_vivo/` | Demostración; no entra en el análisis |
| `00_base_comun/` | Calibraciones, identificación, espacio de trabajo y controladores |
| `protocolo/` | Planes de corridas |
| `codigo/` | Firmware, control, MPC, estimador y banco de pruebas |
| `analisis/` | Scripts y resultados |
| `docs/` | Plan e informes de sesión |
| `documentos/` | Derivación de la cinemática del robot |
| `referencia_articulo1/`, `antecedentes/` | Material previo; no son datos de este artículo |

## Reproducir el análisis
No necesita el robot. Requiere Python con `numpy`, `pandas`, `scipy` y `matplotlib`.

    python3 analisis/analisis.py          # métricas, estadística y figuras
    python3 analisis/figuras_readme.py    # trayectorias de ejemplo
    python3 analisis/estimacion_imu/estudio.py    # estimación con IMU

## Pendiente
- Separar el error fijo dependiente de la posición: geometría del robot frente a calibración de la cámara.
- Oscilación residual y tiempo de asentamiento al parar.
- Robustez: perturbaciones y error en el modelo del MPC.
- Bibliografía y redacción.
