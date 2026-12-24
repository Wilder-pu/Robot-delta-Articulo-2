# Informe 23/12/2026: se crea el directorio del artículo 2

## Hecho
- Copia de código (commit `61ec0ef` del artículo 1), base común, referencia del artículo 1 y antecedentes. Los originales no se tocaron.
- Comprobado: sintaxis de `codigo/` e importación de los módulos principales. No se ejecutó ningún ensayo ni se movió el robot.
- `git init` sin commits ni remoto.

## No copiado
- `DELTA_CODEX/PRUEBAS_CONTORLADORES/RESULTADOS` (≈ 920 MB de pasadas históricas).
- Datos de corridas y videos del artículo 1 (siguen en `~/Documents/articulo_de_investigacion`).
- `codigo/datos/token.txt` (secreto del visor).

## Estado de la Pi
`delta-rpi5` estaba activo (ocupa `/dev/delta_stm32`); detenerlo antes de usar el robot.

## Para retomar
Leer `docs/PLAN_ARTICULO2.md`. Primero las tres decisiones de la sección A.

## Más tarde: identificación desde cero
Hecha (`00_base_comun/identificacion/ident_02_art2/RESULTADO.md`). `delta-rpi5` queda detenido y los motores liberados.
Sigue: medir la resonancia con excitación dedicada, modelo, diseño en emulador y prueba en el robot. Vigilar el desfase de M2 en cada corrida.

Resonancia (vib_01) y error de pulsos al invertir DIR (dir_01): ver sus RESULTADO.md. Firmware corregido compilado en codigo/firmware_art2_dir20us/, pendiente de cargar (BOOT0+RESET) y verificar con prueba_dir.py.

## Tarde: firmware corregido y M2
- `codigo/delta_stm32f4ve.ino` es ya el corregido (retiene 250 µs tras invertir DIR); cargado y verificado (`dir_04`, `dir_05`).
- `vib_02_art2` y `m2_01_quieto`: M2 cede de forma intermittente. Pedida revisión física de su driver y bornes.
- Sigue: modelo, diseño de la cascada en simulación y sintonía en el robot.

Cascada diseñada, probada y con 12 corridas de entrenamiento (`00_base_comun/controlador_art2/RESULTADO.md`). Sigue: recalibrar XY, conectar MPC al banco.

Cámara recalibrada (xy_07_art2) y MPC conectado (controlador_art2/MPC_conexion.md). Sigue: medir flexibilidad del efector y ruido de la IMU, luego sintonizar el MPC.

IMU y vibración medidos: 00_base_comun/identificacion/imu_01_art2/RESULTADO.md (modo XY ~19,5 Hz zeta 0,15; ruido en movimiento ~0,6 m/s²). Sigue: sintonizar MPC en emulador.

Vibración Z de cascada v1 corregida (v2), MPC sintonizado de cero y tanda 1 de 36 corridas: 01_controladores/sesion_2026-12-23/2_mpc/tanda_entrenamiento_01/RESULTADO.md.

IMU: ni ILC ni acelerómetro crudo mejoran frente a cámara (01_controladores/sesion_2026-12-23/3_imu/ilc_01/RESULTADO.md). Uso demostrado de la IMU: detectar vibración que los encoders no ven (cascada v1). Ganancias anteriores y v2 empatan en error.

Validación de la sintonía con IMU hecha (12/12): 01_controladores/sesion_2026-12-23/4_sintonia_con_imu/RESULTADO.md.
