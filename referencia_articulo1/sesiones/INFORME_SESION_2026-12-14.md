# Artículo 1 · Sesión del 14 de diciembre de 2026

Documento para retomar el trabajo. Pregunta del artículo: ¿los encoders mejoran la precisión real del efector frente al lazo abierto, y en qué condiciones?

## Estado al cerrar la sesión

- **El visor web `delta-rpi5` sigue detenido.** Para volver a usarlo, ejecuta en una terminal real: `sudo systemctl start delta-rpi5`. Esta sesión de Claude no puede usar sudo.
- **El robot quedó parado y sujetando**, con los drivers habilitados y en lazo abierto, cerca de z = −330 mm. El puerto está cerrado. La próxima prueba empieza con homing.
- **El código de trabajo es `Articulo_1/codigo/`.** Es una copia de `DELTA_CODEX` del 14/12, más los scripts nuevos. Las huellas SHA-256 están en `protocolo/huellas_codigo_20261214_fin_sesion.sha256`.
- **El visor web corre desde otra copia más antigua,** `/home/wilder/DELTA`. Falta decidir una sola fuente.

## Decisiones de esta sesión

1. **Las mediciones se repiten desde cero.** Los datos históricos son solo antecedentes.
2. **La carga no es un factor del estudio.** Todas las corridas se hacen sin carga añadida.
3. **Plano de las figuras: z = −350 mm.** Antes se usaba −255,94 mm, que está en el borde superior del espacio de trabajo.
4. **Cubo ISO 9283: 150 mm de lado, centrado en (0, 0, −350) mm** (z de −425 a −275).
   - P1 = (0, 0, −350)
   - P2 = (−60, −60, −410)
   - P3 = (60, 60, −410)
   - P4 = (60, 60, −290)
   - P5 = (−60, −60, −290)
5. **Límites operativos para todas las pruebas:**
   - modelo cinemático con rótulas a ±30°;
   - brazos al menos 115 cuentas (5,2°) por debajo del final de carrera, que es el margen del banco;
   - 10 mm de margen hacia dentro del borde.

## Pruebas realizadas (`00_base_comun/espacio_trabajo/`)

### Fase 1: exploración manual con los drivers deshabilitados y FK de los encoders

Se hicieron dos sesiones de unos 2 minutos cada una, con 25 236 muestras a 100 Hz. Detalle en [RESULTADO_FASE1.md](../../00_base_comun/espacio_trabajo/RESULTADO_FASE1.md).

- **Encoders íntegros.** Cada final de carrera se activó a mano con +6 a +18 cuentas, igual en las dos sesiones.
- **Z alcanzado:** de −456 a −213 mm.
- **θ de los brazos:** de −36° (final de carrera) hasta 104–127°.
- **Rótulas:** límite lateral real de ±35–38°, frente a ±30° del modelo.
- **Zona media:** el borde medido coincide con el hexágono del modelo. Radio operativo de 170 mm entre z = −280 y −410.
- **Zona alta:** el radio útil cae a 91 mm en z = −260 y a 60 mm en z = −250. Con el margen de 10 mm, el plano histórico −255,94 no deja sitio al cuadrado de 100 mm.

### Fase 2: verificación automática en lazo cerrado PD→PI H7, a 50 mm/s (`fase2_20261214_190122/`)

| Pasada | Resultado |
|---|---|
| Cubo ISO (8 esquinas y P1 a P5) | Completo. 0,18 mm RMS; 0,14 mm máximo en la llegada a los 16 vértices. |
| Círculo de radio 100 mm en z −275 | Completo. 0,11 mm RMS; 0,28 mm máximo. |
| Círculo de radio 100 mm en z −350 | **El homing falló: M3 no confirmó su final.** |
| Círculo de radio 100 mm en z −425 | No se ejecutó. |

### Fase 2b y 2c: el robot dibuja el contorno operativo

En cada altura: centro → 72 puntos del borde (uno cada 5°) → centro, a 40 mm/s, con un solo homing y las pasadas encadenadas.

| z (mm) | Radio del contorno (mm) | Lazo cerrado H7, RMS / máximo (mm) | Lazo abierto (solo cinemática), RMS / máximo (mm) | Desviación máxima de M2 en lazo abierto (cuentas) |
|---|---|---|---|---:|
| −250 | 50–186 | 0,10 / 0,43 | 1,56 / 4,72 | 33 |
| −270 | 134–186 | 0,13 / 0,49 | 2,30 / 5,37 | 36 |
| −290 | 160–186 | 0,14 / 0,62 (parcial: se detuvo a mano) | 2,77 / 5,81 | 37 |
| −310 | 160–186 | — | 3,46 / 6,51 | 40 |
| −330 | 160–186 | — | 4,65 / 6,74 (se detuvo a los 18,6 s) | 41 |
| −350 a −450 | 90–186 | pendiente | pendiente | — |

Los errores son entre la referencia y la FK de los encoders.

- **El lazo abierto se equivoca de 10 a 20 veces más que el cerrado,** y el error crece al bajar.
- **No es retraso:** ajustar el tiempo solo baja el RMS de 1,56 a 1,54 mm.
- **No hay pasos perdidos:** el error al final de la pasada es parecido al del inicio. Perder pasos daría saltos de unas 160 cuentas.
- **Es el ángulo de carga del rotor,** sobre todo en M2, que se queda atrás de los pasos mandados 33 a 41 cuentas. M1 y M3 no pasan de 9.
- **El aborto en z −330** lo hizo el umbral del banco de 40 cuentas (`UMBRAL_SEGUIMIENTO` en `comparador.py`).
- **Primer intento en z −310:** se detuvo porque M2 empezó 13 cuentas fuera de la tolerancia de encadenamiento, que era de 10. Ya se corrigió: 40 cuentas en lazo abierto. La carpeta vacía de ese intento (`…192644…_z-310`) quedó como registro.

## Problemas encontrados

1. **Homing intermitente, sobre todo en M3.**
   - En todo el historial hay 85 fallos «NO alcanzó el final»: 66 de M3, 13 de M2 y 6 de M1.
   - El final se detecta y frena el motor, pero al cerrar la fase se lee suelto. Es un final que se acciona en el umbral: hay que revisar la leva o palanca y el cable de M3.
   - **La placa no tiene el firmware del `.ino`:** no imprime el diagnóstico `detectado=… activo_al_cerrar=…`. No hay herramientas en la Pi para compilar ni cargar firmware (solo openocd, que necesita un ST-Link).
2. **M2 tiene menos rigidez en lazo abierto.** Hay que revisar la corriente y los DIP de su DM556 frente a los de M1 y M3, y su acople.
3. **Al detener el visor** puede quedar basura en el búfer de la STM32. Ya está resuelto con `enlace.limpiar()` en los scripts nuevos.

## Scripts nuevos

| Script | Uso |
|---|---|
| `codigo/pruebas/medir_espacio_trabajo.py` | Fase 1: homing, centro, liberar drivers (archivo LISTO), registro a mano, cierre (archivo FIN). |
| `analisis/espacio_trabajo.py` | FK, envolvente por cortes, modelo, figuras e ISO. Une varias sesiones y admite `--cuentas-max`. Ejecutar con `~/.local/share/delta-analisis/venv/bin/python -I`. |
| `analisis/cobertura_espacio.py` | Guía en vivo de la exploración: qué direcciones faltan por altura. |
| `codigo/pruebas/verificar_espacio_trabajo.py` | Fase 2: cubo ISO y círculos. Reintenta el homing y admite `--pasadas`. |
| `codigo/pruebas/dibujar_contorno_espacio.py` | Fases 2b y 2c: contornos con un solo homing. Admite `--modo pd_pi` o `--modo cinematica`, `--alturas` y `--solo-validar`. |

## Para retomar

1. **Decidir el umbral de aborto del lazo abierto** (propuesta: 100 cuentas, solo en lazo abierto; la ventana del firmware de 120 sigue como respaldo). Luego completar los contornos de z −330 a −450 en lazo abierto y de z −290 a −450 en lazo cerrado:
   ```bash
   cd ~/DELTA_CODEX/RESULTADOS_INFORME/Articulo_1/codigo
   OPENBLAS_NUM_THREADS=1 python3 pruebas/dibujar_contorno_espacio.py --puerto /dev/delta_stm32 \
     --salida ../00_base_comun/espacio_trabajo/<carpeta> --modo cinematica --alturas -330 -350 -370 -390 -410 -430 -450
   ```
   El visor debe estar detenido: `sudo systemctl stop delta-rpi5` en una terminal real.
2. **Revisar el final de carrera de M3 y el driver de M2.**
3. **Completar la fase 2** con los círculos en z −350 y −425.
4. **Corregir el software del banco para el artículo**:
   - límites de velocidad y aceleración iguales en lazo abierto y cerrado;
   - modo de registro de pérdida de pasos;
   - trayectorias ISO 9283, de 20 vueltas y de perturbación;
   - más campos por corrida;
   - generador del protocolo de lazo abierto frente a cerrado.
5. **Base común:** PPR del encoder, calibración de la cámara a 1080p con LED de sincronía, calibración cinemática estática, repetibilidad del homing (10 homings) e IMU en reposo.
