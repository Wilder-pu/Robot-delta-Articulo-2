# Plan del Artículo 2: cascada PD/PI con encoders frente a MPC con IMU (23/12/2026)

**Pregunta:** ¿el MPC que usa la IMU sigue mejor la trayectoria y vibra menos que la cascada, y a qué costo de cómputo?

Base: `docs/datos_a_recoger_por_articulo.md` (14/12/2026), corregida con lo aprendido en el artículo 1.

## Lo que ya sirve del artículo 1
| Elemento | Dónde |
|---|---|
| Cinemática, límites, enlace, encoders, firmware | `codigo/` |
| Ficha, masas, motores, ángulo de HOME | `00_base_comun/ficha_plataforma/` |
| Cuentas por paso, homing, espacio de trabajo | `00_base_comun/encoder_ppr/`, `repetibilidad_homing/`, `espacio_trabajo/` |
| Identificación de motores (resonancia rotor-brazo ≈ 17 Hz, ζ ≈ 0,1) | `00_base_comun/identificacion/ident_01/` |
| Controlador congelado del artículo 1 (no se usa: la cascada se rehace) | `00_base_comun/controlador/` |
| Calibración de cámara y detector | `00_base_comun/calibracion_camara/`, `codigo/interfaz_articulo1/` |
| Banco de corridas y análisis | `codigo/pruebas/corrida.py`, `analisis/` |

## Lo que hay de MPC (sin validar para publicar)
| Archivo | Qué es | Usa IMU | Dónde está conectado |
|---|---|---|---|
| `codigo/mpc_delta.py` | MPC articular (generador de trayectoria con anticipación) | No | `comparador.py`, modo `mpc` |
| `codigo/mpc_efector.py` + `estimador.py` + `cascada.py` | MPC cartesiano que manda sobre el PD/PI, con Kalman encoders + IMU | Sí | `controlador.py` (visor web) |

**El MPC con IMU no está conectado al banco de corridas.** `comparador.py` y `corrida.py` no lo ejecutan.

## Cascada desde cero
Identificación en lazo abierto en `00_base_comun/identificacion/ident_02_art2/` → modelo → diseño en emulador → escalones en el robot → figuras de entrenamiento → congelar. Los scripts del artículo 1 se reutilizan como herramientas, no sus resultados.

## Pendientes, en orden

### A. Decisiones (antes de programar)
1. **Cascada de referencia (decidido el 23/12).** Se diseña y sintoniza desde cero, con identificación nueva. No se usan H7, el controlador congelado del artículo 1 ni sus datos de identificación. Claude hace la sintonía.
2. **Carga de 100-200 g.** El plan original la pide, pero el 14/12 se decidió que la carga no es factor porque el robot no está pensado para masas. Propuesta: quitarla.
3. **Controladores.** Propuesta: tres (cascada, MPC sin IMU, MPC con IMU), para aislar el aporte de la IMU.

### B. Montaje y medición
4. **Exposición fija de 6 ms** con las 4 luces actuales (no se pueden añadir más; en la prueba 06 del artículo 1 bastaron). No cambiar las luces entre sesiones. Con exposición automática apareció una brecha falsa.
5. **IMU (BNO055).** Ya está montada. Falta comprobar lectura, ruido y sesgo en reposo, frecuencia real, alineación de ejes y latencia.
6. **Marcador e IMU a la vez en el efector.** Comprobar que la cámara sigue viendo el marcador y repetir la calibración XY.
7. **Flexibilidad del efector.** Golpes con la IMU en 4-6 posturas para medir fn y ζ. El código **supone** 6 Hz y 0,15.

### C. Software
8. Conectar el MPC con IMU y sin IMU a `corrida.py`, con el mismo formato de salida por corrida.
9. Registrar tiempo de cómputo del MPC por ciclo (media, p99, peor caso) y vacíos de cola.
10. Métricas nuevas: vibración de la IMU en banda, oscilación residual y tiempo de asentamiento, jerk, esfuerzo, restricciones violadas. La banda histórica (4-35 Hz) incluye la resonancia de 17 Hz.
11. Probar todo en el emulador (`emu_fw4.py`) antes del robot.

### D. Sintonía y congelación
12. Ajustar el MPC con el mismo presupuesto de ajuste que la cascada y registrar cómo se eligió cada peso.
13. Revisar los límites de velocidad: con vmax 2500 cuentas/s la referencia se rechaza por encima de ≈ 480 mm/s.
14. Corridas de entrenamiento (excluidas del análisis) y congelar con huellas SHA-256.

### E. Experimento
15. Propuesta: 3 controladores × 4 figuras × 4 velocidades (100, 200, 300, 450 mm/s) × 4 réplicas × 2 sesiones = **384 corridas**, orden aleatorio con semilla fija y homing antes de cada una.
16. Punto a punto: oscilación residual y asentamiento tras parar.
17. Robustez: perturbación, y error deliberado en el modelo del MPC (fn ±20 %, retardo ±1 ciclo).

### F. Análisis y redacción
18. Estadística pareada, figuras y borrador.
19. Bibliografía (MPC en robots paralelos, fusión IMU-encoders). El artículo 1 quedó con solo 3 referencias.

## Antecedente a tener en cuenta
`antecedentes/Resultados_paper/comparacion_paper.csv` (09/12/2026): el **MPC articular, sin IMU,** dio más error por cinemática directa que PD/PI (≈ 0,53 frente a 0,14-0,20 mm a 150 mm/s; 2-3,6 frente a 0,29 mm a 300 mm/s). Son 1 o 2 réplicas de 4, así que no es concluyente.

## Cambio de enfoque (25/12/2026): la IMU como medida independiente
**Pregunta:** ¿qué controlador sigue mejor la trayectoria y cuánto hace vibrar el efector?
- Error: encoders y cámara. Vibración del efector: IMU (100 Hz), igual para los tres controladores.
- MPC con IMU: se mantiene como tercera condición, en una sección corta; su resultado se reporta.
- Controladores congelados, plan de 384 corridas y figuras sin cambios.

**Banda de vibración:** principal 8-45 Hz; se reporta también la original 4-35 Hz.
Decidido **después** de ver el espectro de las primeras 96 corridas (`analisis/espectro_imu.py`) y antes de las 288 restantes:
declararlo así en el artículo. Motivo: el pico XY en 4-5 Hz parece ser el movimiento de la propia trayectoria (hipótesis sin comprobar).

Descartado: filtro de trayectoria (input shaping) a 19,5 Hz; la banda 17-22 Hz es solo el 16 % de la energía XY en 4-35 Hz.

**Nombres de las condiciones** (la comparación es la cascada sola frente a la misma cascada con un MPC encima):
1. PD/PI  2. MPC + PD/PI con encoders  3. MPC + PD/PI con encoders e IMU.
El PD/PI corre en la STM32 (1 kHz, por motor); el MPC del efector en la Pi (50 Hz), con un Kalman que estima la posición del efector.
