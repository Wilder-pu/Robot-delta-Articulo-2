# Banco de ensayos de controladores Delta

## Abrir la interfaz

Haz doble clic en **Pruebas DELTA** en el escritorio de la Raspberry Pi. También puedes ejecutar `./Abrir_pruebas_DELTA` desde `DELTA_CODEX`.

- **1. Simulación** abre el banco en una ventana de Tkinter y guarda las pasadas en `SIMULACION/`.
- **2. Robot físico** pide confirmación y, si el visor habitual está activo, lo pausa. Si el sistema solicita permisos, usa la contraseña de tu usuario de la Raspberry Pi. El lanzador abre el banco en una ventana de Tkinter.
- **3. Archivar un video en una pasada física** pide el ID de **Resultados** y permite seleccionar el archivo que transferiste del celular.

Deja abierta la terminal durante la sesión. Cierra la ventana para detener el ensayo y salir. El lanzador vuelve a iniciar el visor habitual si lo había pausado.

En Raspberry Pi OS, la interfaz usa `python3-tk`. Las funciones de la pestaña **Cámara** y **Analizar video** también usan `python3-opencv`.

### Inicio manual

Abre una terminal en la carpeta `DELTA_CODEX` de la Raspberry Pi y ejecuta el simulador.

```bash
OPENBLAS_NUM_THREADS=1 python3 PRUEBAS_CONTORLADORES/interfaz_tk.py --puerto sim
```

El simulador usa la misma interfaz y archiva los resultados en `SIMULACION/`.

Para pasar al robot físico, detener el simulador si se está usando y liberar el puerto de la STM32. El visor habitual corre como servicio `delta-rpi5` y debe estar detenido durante la sesión física. Con el área de trabajo libre y el paro físico accesible, usa estos comandos.

```bash
sudo systemctl stop delta-rpi5
OPENBLAS_NUM_THREADS=1 python3 PRUEBAS_CONTORLADORES/interfaz_tk.py --puerto /dev/delta_stm32
```

El BNO055 comienza a muestrear al abrir la aplicación y continúa entre pasadas. El robot se mueve al confirmar una pasada. El botón **Parar** detiene la pasada mediante la STM32. Para el paro de emergencia usa el corte físico. Cerrar la ventana y ejecutar `sudo systemctl start delta-rpi5` para volver al visor habitual.

## Pasada

**Home** busca los finales de carrera y verifica el cero de encoders sin registrar una pasada. Confirma que el recorrido está despejado. **Parar** también funciona durante Home.

1. Escoger **Solo cinemática**, **PD de posición**, **PI de velocidad**, **PD → PI en cascada** o **MPC articular**. En **Solo cinemática**, cada punto de la referencia se convierte por cinemática inversa en posiciones articulares y se envía en lazo abierto durante el recorrido. Todos los modos usan H7 para la aproximación inicial. Los encoders y el BNO055 registran la respuesta en los cinco modos.
   En **Parámetros del controlador** se pueden editar las ganancias, el observador y los límites del PD/PI, o el horizonte, el jerk y los pesos del MPC articular. Al ensayar PD o PI por separado, las ganancias del otro lazo se ponen a cero. Los cambios se aplican al iniciar y se guardan con los resultados. **Restaurar valores iniciales** recupera los valores del modo seleccionado.
2. Elegir **Cuadrado**, **Círculo** o **Hexágono**. Indicar el lado, el diámetro o la distancia entre caras, según la figura. Las coordenadas se refieren al TCP en el marco de la base y el plano Z empieza en −255,94 mm. El programa genera una referencia quíntica a 50 Hz y se detiene en cada vértice del cuadrado o del hexágono.
3. Pulsar **Previsualizar** y escribir un **Nombre**. Ajustar el encuadre bajo el efector. Si grabas por fuera del banco, inicia la grabación antes de confirmar. Comprueba que el celular y su soporte queden fuera del recorrido del efector. Pulsar **Iniciar pasada** tras confirmar que el área está despejada. Durante el recorrido, el visor dibuja la posición estimada por encoders sobre la referencia XY, muestra sus coordenadas XYZ y grafica los últimos ocho segundos de aceleración lineal medida por la IMU.
4. Repetir con la misma referencia para los otros controladores. La interfaz resalta los resultados completos con el mismo identificador. La primera validación física de los modos aislados puede hacerse con una línea corta a velocidad reducida. Los 90 mm/s del formulario proceden de ensayos históricos de H7.
5. Revisar el estado y el mensaje de cualquier intento incompleto. El historial conserva su telemetría parcial y su causa. Las cifras de intentos incompletos describen el tramo capturado.

Las pasadas físicas se archivan en `RESULTADOS/<ID>/`. El nombre aparece en el historial, el informe y el resumen. Cada carpeta contiene `informe.md`, `resumen.json`, `seguimiento.csv`, `imu.csv` y, tras validar el recorrido, `referencia.csv`. `seguimiento.csv` contiene el tiempo, la referencia, la FK y las cuentas, errores y velocidades de cada encoder. La IMU registra aceleración lineal original en m/s². Al abrir una pasada en **Resultados** se puede revisar la gráfica completa. En la tabla, una celda de vibración vacía significa que falta cobertura suficiente para la banda de 4–35 Hz o que la IMU es simulada. [Análisis histórico](ANTECEDENTES.md)

## Video fijo bajo el efector

### Cámara conectada a la Raspberry Pi

En **Cámara**, selecciona **USB** o **Celular**. Para el celular, indica la URL de la imagen JPEG. Pulsa **Activar cámara** y comprueba el encuadre del marcador. Al iniciar la pasada, el banco graba la cámara junto con la telemetría.

**Autoenfoque continuo USB** viene activado e indica si se pudo aplicar el ajuste. El visor marca el punto negro y el cuadrado en vivo. **Ampliar punto central** sigue el punto con un recorte de la vista previa y la grabación conserva el cuadro completo. El autoenfoque de la Trust USB detectada elige su zona internamente. Comprueba la nitidez del marcador a la altura de trabajo.

La grabación de Tkinter se guarda como `video_camara.avi`. En pasadas completas el banco intenta sincronizar las detecciones del punto y el cuadrado con el inicio de referencia y guardar `video_xy.csv`. El estado de la pestaña **Cámara** indica si se guardó el seguimiento. En **Resultados → Abrir carpeta** puedes abrir la grabación o los CSV. La calibración histórica de la C270 a 32 cm sigue disponible para grabaciones WebM compatibles ya archivadas.

En **Resultados → IMU, encoders y video**, mueve el control de muestra para leer XYZ relativo al inicio en cada muestra del recorrido. Pulsa **Exportar posición IMU** para guardar todos los valores en `posicion_imu.csv`. La gráfica superpone XY y muestra las diferencias RMS y pico entre cada par, usando los tiempos comunes con cobertura suficiente. Si se guardó la verificación óptica con marcas fijas, la comparación usa esa medición.

El selector **Estimación de posición** ofrece tres curvas calculadas después de la pasada. Todas conservan los tiempos originales y suponen orientación fija del efector.

- **Pasa-bajos y paradas** suaviza la aceleración con corte aproximado de 6 Hz y corrige la velocidad en las paradas programadas. Usa la aceleración y los tiempos de parada.
- **Kalman original** estima posición, velocidad y sesgo a partir de la aceleración y el reposo inicial y final.
- **Fusión IMU + encoders** predice entre lecturas con la aceleración y corrige con la posición de los encoders. Su cercanía a los encoders forma parte del diseño. El video permite contrastar la curva fusionada.

El CSV incluye las posiciones de los modos disponibles en cada muestra de la IMU. Compara el rango Z estimado con el programado antes de interpretar las discrepancias XY. La integración de la aceleración puede amplificar la deriva y los errores de orientación.

### Seguimiento del marcador

Para seguir automáticamente el marcador móvil con círculo amarillo, cuadrado negro de 10 × 10 mm y punto negro central de 1 mm:

1. Mantén la cámara fija, enfocada y sin cambiar el zoom. Procura que el cuadrado completo se vea al inicio y que el punto permanezca visible durante la pasada a Z constante.
2. Selecciona la pasada en **Resultados**, pulsa **Analizar video** y abre la grabación. Usa el deslizador y los botones de fotograma para ubicar el inicio de referencia después de la aproximación. Pulsa **Usar fotograma como t=0**.
3. Pulsa **Seguir punto negro**. En cada fotograma procesado, el visor vuelve a medir las cuatro esquinas del cuadrado de 10 × 10 mm y detecta el punto negro. Estima una sola escala a partir de la mediana de las detecciones y convierte cada posición respecto al primer punto. Mantén la orientación del marcador y su altura constantes. Los fotogramas donde falta el cuadrado completo o el punto se descartan y el visor muestra el recuento.
4. El banco guarda la trayectoria cuando termina el análisis. La gráfica superpone el recorrido XY y la referencia. `video_xy.csv` contiene la posición relativa al primer punto negro, sus píxeles originales y el error por fotograma. La comparación alinea los ejes con las muestras sincronizadas, por lo que el error depende de la precisión del tiempo cero.

El resumen muestra la escala en mm/px. El CSV guarda la escala equivalente y las escalas horizontal `u_mm_por_px` y vertical `v_mm_por_px`. Las últimas cuatro columnas indican cuánto aporta un píxel horizontal o vertical al X e Y en milímetros después de orientar la trayectoria. La escala basada en el marcador supone un plano de trabajo aproximadamente paralelo a la imagen. Para verificar la perspectiva en el plano, usa marcas fijas con coordenadas conocidas.

En **Contornos centrados**, el visor desplaza ambas curvas para llevar sus centros al mismo punto. El error de seguimiento es la distancia XY de cada punto del video al segmento más cercano de la referencia, sin emparejar por tiempo. Se muestran RMS, máximo y P95 en milímetros, junto con el tramo del video utilizado.

En **Centradas y corregidas en ángulo**, cada curva se gira en XY usando los puntos de referencia de los mismos instantes y se centra por el punto medio de sus extremos en X e Y. El gráfico XY indica el giro aplicado y el RMS con los centros alineados antes de girar. El gráfico de error muestra la distancia al segmento de referencia más cercano en cada muestra y anota el RMS, el pico y el P95 tras el giro. La corrección conserva la escala y las distancias medidas.

Si el marcador está 15 mm por debajo del TCP y el desplazamiento es vertical y constante, ambos recorren el mismo XY. La escala óptica se mide en el propio marcador y debe corresponder a ese plano. Mantén el plano del marcador a altura constante durante la grabación.

### Medición manual con referencias fijas

1. Coloca un marcador visible cerca del centro del TCP y mide las coordenadas XY de al menos cuatro marcas fijas no colineales en el **mismo plano**. Distribúyelas alrededor del área trazada, sin invadir el recorrido. Con cinco o más marcas puedes estimar el residual de ajuste. Con cuatro, mide una marca conocida adicional para comprobar la calibración.
2. Conserva la orientación y el zoom del celular. Si puedes, incluye un reloj UTC o una señal de sincronización registrada en el video. Con un fotograma de hora UTC conocida, calcula `video_t0 = tiempo_del_fotograma + (UTC_de_inicio_de_referencia − UTC_del_fotograma)`. El inicio está en el detalle y en `resumen.json`. Registra la incertidumbre de la sincronización y evita deducir el inicio únicamente de cuando el efector empieza a moverse si estás midiendo retardo.
3. Selecciona la pasada física en **Resultados → Analizar video** y abre la grabación. Busca el fotograma y marca los píxeles de las referencias, asignando a cada una su X e Y. Marca el centro del identificador del efector en fotogramas de todo el recorrido. Ingresa el tiempo `video_t0` y el método de sincronización.
4. Pulsa **Calcular error óptico XY**. La aplicación guarda `optica.csv` y `optica.json` con el error respecto a la referencia en el tiempo, la diferencia respecto a FK, las marcas usadas, la cobertura y el residual de calibración. La medición corresponde al plano XY. Un desplazamiento vertical o un marcador fuera del plano puede introducir error por perspectiva.

Para conservar el archivo original junto a los resultados, transfiérelo del celular a la Raspberry Pi, selecciona la pasada y pulsa **Adjuntar video**. También puedes archivarlo por ID desde la terminal.

```bash
python3 PRUEBAS_CONTORLADORES/servidor_pruebas.py --adjuntar-video ID_DE_LA_PASADA /ruta/grabacion.mp4
```

### Análisis independiente con OpenCV

`analisis_trayectoria.py` usa el centro del contorno negro y una escala fija obtenida del lado exterior de 10 mm. Si el umbral inicial pierde el contorno por iluminación, el detector vuelve a buscarlo con contraste local dentro del disco. Si solo queda visible el disco, el CSV conserva su centro y deja vacíos el ángulo y el lado detectado. El comando genera una gráfica y dos CSV, uno con la detección en píxeles y otro con la trayectoria en milímetros. Requiere OpenCV, NumPy, pandas, SciPy y Matplotlib.

En esta Raspberry Pi, desde `PRUEBAS_CONTORLADORES`, puedes usar el entorno instalado para el análisis.

```bash
OPENCV_FOR_THREADS_NUM=1 "$HOME/.local/share/delta-analisis/venv/bin/python" \
  analisis_trayectoria.py /ruta/grabacion.mp4 /ruta/salida 1 110 30 36
```

Los cuatro argumentos finales son el factor de ampliación, el umbral de negro y los dos límites del radio del disco en píxeles originales. El último argumento opcional limita el tiempo de la gráfica y del CSV en milímetros.
