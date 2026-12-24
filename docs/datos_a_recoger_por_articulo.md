# Delta: datos a recoger por artículo (14/12/2026)

Medición: cámara 1080p/30 fps (exposición corta, LED de sincronía), encoders en las 3 articulaciones, IMU BNO055 en el efector.
Regla general: plan de pruebas escrito y congelado antes de medir; orden aleatorio; ≥2 sesiones (bloque); ≥4 réplicas por celda; registro de exclusiones con motivo y momento de la decisión.

## 0. Base común (una vez, sirve a los 4)
### Ficha de la plataforma
- Geometría medida: R, r, L1, L2 (con incertidumbre), ángulo de HOME, espacio de trabajo.
- Masas: brazo, par de antebrazos, rótulas, efector, IMU, marcador, cargas de prueba; inercias del CAD.
- Motor y driver: modelo NEMA23, par de retención, inercia del rotor, corriente y microstepping del DM556, DIP.
- Encoder confirmado (ppr real: ¿600 o 2000?), cuentas por paso.
- Versión de firmware y del software de la Pi (hash), ganancias y pesos congelados con fecha.
- Costo (BOM).
### Calibración de la cámara
- Intrínseca (tablero, ≥15 fotos), homografía al plano de trabajo para cada altura z usada.
- Error de escala con el marcador (RMS), ruido en reposo, fps real medido, exposición, resolución.
- Retardo y sincronía cámara–STM32 (LED), ruido de la sincronización.
### Calibración cinemática
- 20–30 puntos en reposo en 2–3 alturas: comando vs FK(encoders) vs cámara → error RMS estático.
- Repetibilidad del homing: 10 homings, cámara + encoders.
### IMU
- Ruido y sesgo en reposo, frecuencia real, alineación de ejes con el robot, latencia.
### Por cada corrida (formato único)
- Metadatos: id, fecha, sesión, orden, controlador, trayectoria, velocidad, altura z, carga, versión de firmware, observaciones, excluida y por qué.
- Señales: tiempo, referencia (xyz y q), comando a motores (pasos), encoders, error de seguimiento de la STM32, IMU (acc, gyro), cámara (t, x, y), estado de la cola / vacíos, tiempo de cómputo por ciclo.
### Trayectorias estándar
- Círculo R50, cuadrado 100, hexágono; movimiento punto a punto; 1–2 alturas z; mismas en todos los artículos.

## 1. Cinemática: lazo abierto (paso a paso) vs lazo cerrado (encoders)
Pregunta: ¿los encoders mejoran la precisión REAL del efector, y en qué condiciones?
- Diseño: modo (abierto/cerrado) × velocidad (90/180/300 mm/s) × figura (3) × 4 réplicas × 2 sesiones = 72 corridas; repetir con carga (0 y 200 g) si se puede.
- Error real con cámara (RMS, p95, máx, error de contorno) y error que ve el encoder → la diferencia es flexión/holgura que ningún lazo corrige.
- Pasos perdidos en lazo abierto: comando vs cuentas, por vuelta y acumulado en 20 vueltas seguidas (deriva).
- Condición de estrés que provoque pérdida de pasos (aceleración alta, carga, velocidad límite): velocidad a la que el lazo abierto empieza a perder pasos.
- Punto a punto tipo ISO 9283: 5 puntos × 30 llegadas → exactitud (AP) y repetibilidad (RP), abierto vs cerrado.
- Perturbación: empujón o frenado breve con la mano/peso → el cerrado recupera, el abierto queda desplazado (medir con cámara).
- Presupuesto de error: calibración estática + seguimiento dinámico + flexión.

## 2. Cascada PD/PI con encoders vs MPC con IMU
Pregunta: ¿el MPC que usa la IMU sigue mejor y vibra menos que la cascada, y a qué costo?
- Diseño: controlador (cascada H7, MPC con IMU, MPC sin IMU — para aislar el aporte de la IMU) × figura × velocidad × 4 réplicas × 2 sesiones.
- Datos para el modelo del MPC: escalón y barrido articular (respuesta real del lazo), golpes con IMU en 4–6 posturas/alturas → fn y ζ reales (hoy supuestos 6 Hz / 0,15).
- Registro de sintonía: cómo se eligieron ganancias y pesos, con el mismo presupuesto de ajuste para las dos técnicas.
- Métricas: error con cámara (RMS, máx, contorno), vibración IMU en banda, oscilación residual y tiempo de asentamiento tras parar (punto a punto), jerk, aceleración, esfuerzo, restricciones violadas.
- Cómputo: tiempo del MPC por ciclo en la Pi (media, p99, peor caso) y vacíos de cola.
- Robustez: carga 100–200 g, perturbación, error deliberado en el modelo del MPC (fn ±20 %, retardo ±1 ciclo).

## 3. MPC + agente de RL (PPO/SAC)
Pregunta: ¿el agente mejora al MPC, solo o combinado, y sin perder seguridad?
- Entrenamiento (MuJoCo): ≥5 semillas, curvas de aprendizaje, hiperparámetros, función de recompensa, rangos de aleatorización, horas de cómputo, versión del modelo MuJoCo.
- Comparación en simulación: MPC, RL solo, MPC+RL (residual y/o ajuste de pesos) con las mismas trayectorias.
- Robot: MPC vs MPC+RL (y RL solo si es seguro) con el mismo diseño factorial del artículo 2 pero con corridas propias.
- Generalización: trayectorias no vistas en el entrenamiento, carga distinta.
- Seguridad: número de intervenciones del supervisor, magnitud de la corrección residual, saturaciones.
- Cómputo: tiempo de inferencia en la Pi.
- Ablaciones: tamaño del límite de la corrección residual, con/sin IMU en la observación.

## 4. Controlador robusto en MuJoCo transferido al robot
Pregunta: ¿un controlador diseñado robusto en simulación funciona en el robot sin reajuste, y mejor que uno nominal?
- Identificación de MuJoCo: cada parámetro con cómo se midió y su incertidumbre (masas, inercias, respuesta del lazo, latencia, fricción, holgura, ruido IMU).
- Validación del simulador: mismos comandos en sim y real, brecha antes y después de identificar (error de trayectoria, respuesta a escalón, fn).
- Rangos de aleatorización justificados por la incertidumbre medida.
- Controladores: nominal (diseñado sin aleatorización) vs robusto (con aleatorización o MPC robusto) — ambos sin reajuste en el robot; y uno sintonizado en el robot como referencia superior.
- Condiciones en el robot: cargas 0/100/200 g, velocidades, trayectorias no vistas.
- Métrica central: degradación sim→real de cada controlador; ≥5 semillas si hay RL.

## Separación entre artículos
Cada artículo reporta sus propias corridas y su propia pregunta; la base común (calibraciones, ficha) se puede citar o resumir en todos.
