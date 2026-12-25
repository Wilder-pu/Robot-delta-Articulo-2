# Robot delta: PD/PI frente a MPC con y sin IMU (Artículo 2)

## La pregunta
¿Qué control sigue mejor la trayectoria en un robot delta de bajo costo, y cuánto hace vibrar el efector?

## Las tres condiciones
| Nombre | Qué hace |
|---|---|
| **PD/PI** | La trayectoria pasa por la cinemática inversa a un PD de posición y PI de velocidad por motor (STM32, 1 kHz) |
| **MPC + PD/PI** | Un MPC sobre el efector (X, Y, Z; 50 Hz, en la Raspberry Pi 5) corrige las consignas del mismo PD/PI. La posición del efector se estima con los encoders |
| **MPC + PD/PI + IMU** | Igual, y la estimación usa además la aceleración de la IMU del efector |

```
trayectoria -> [ MPC del efector ] -> cinemática inversa -> PD/PI -> motores
                      ^ encoders (+ IMU)
```
El PD/PI es idéntico en las tres. Los controladores se diseñaron desde cero y se congelaron (huellas SHA-256) antes del experimento.

## La plataforma
Motores NEMA 23 con drivers DM556 y encoders de 8000 cuentas/vuelta; STM32F407; Raspberry Pi 5; IMU BNO055 en el efector; cámara USB cenital como medición independiente.

## El experimento
- 3 condiciones × 4 figuras (círculo, cuadrado, hexágono, estrella) × 4 velocidades (100, 200, 300, 450 mm/s) × 4 réplicas × 2 sesiones = **384 corridas**, en el plano z = −350 mm.
- Orden aleatorio fijado de antemano (`protocolo/`) y homing antes de cada corrida.

| Qué se mide | Con qué |
|---|---|
| Error temporal y de contorno | Encoders y cámara |
| Vibración del efector (8-45 Hz y 4-35 Hz) | IMU |
| Tiempo de cómputo del MPC | Raspberry Pi |

La banda de 8-45 Hz se fijó **después** de ver las primeras 96 corridas; por eso se reportan las dos.

## Lo que se va a hacer
| # | Tarea | Estado |
|---|---|---|
| 1 | Identificación, diseño y sintonía de los tres controles | Hecho |
| 2 | Experimento de 384 corridas | **240 de 384** |
| 3 | Análisis y estadística pareada | Empezado (resultados parciales) |
| 4 | Oscilación residual y tiempo de asentamiento al parar | Pendiente |
| 5 | Robustez: perturbación y error en el modelo del MPC (fn ±20 %, retardo ±1 ciclo) | Pendiente |
| 6 | Bibliografía y redacción | Pendiente |

## Resultados hasta ahora
**Parciales.** Tablas, comparaciones estadísticas y figuras: [`analisis/salida/RESULTADOS.md`](analisis/salida/RESULTADOS.md).

![Error frente a velocidad](analisis/salida/error_vs_velocidad.png)

## Carpetas
| Carpeta | Contenido |
|---|---|
| `01_controladores/experimento_final/` | Corridas del experimento (`sesion_1`, `sesion_2`) |
| `01_controladores/sesion_*/` | Sintonía y pruebas previas |
| `01_controladores/demo_en_vivo/` | Demostración; no forma parte del experimento |
| `00_base_comun/` | Calibraciones, identificación y controladores |
| `protocolo/` | Planes de corridas |
| `codigo/` | Control, firmware y banco de pruebas |
| `analisis/` | Scripts y resultados |
| `docs/` | Plan e informes de sesión |
| `referencia_articulo1/`, `antecedentes/` | Material previo; no son datos de este artículo |

## Reproducir el análisis
    python3 analisis/analisis.py
