# Interfaz del Artículo 1

Ventana de escritorio (tkinter) con solo las pruebas que necesita el artículo 1. Cada prueba crea
`Articulo_1/resultados/Prueba#` (el número siguiente, nunca se reutiliza) con `meta.json` (tipo, estado, parámetros, hash del código)
y sus CSV.

```bash
cd ~/Documents/articulo_de_investigacion/codigo
OPENBLAS_NUM_THREADS=1 python3 interfaz_articulo1/app.py                  # robot real
OPENBLAS_NUM_THREADS=1 python3 interfaz_articulo1/app.py --puerto sim     # emulador del robot (la cámara sigue siendo real)
```

Antes de mover el robot real: `sudo systemctl stop delta-rpi5` en una terminal, área despejada y paro a mano. La interfaz pregunta
antes de la primera orden de movimiento. El botón PARO está siempre visible.

## Orden recomendado

1. **Cámara → Activar.** Comprobar 30 fps y que el marcador se detecta. Elegir exposición manual (5 a 10 ms) para pruebas con movimiento.
2. **Cámara → Generar tablero PDF**, imprimirlo al 100 %, pegarlo en una superficie plana. **Nueva calibración**, ≥ 15 fotos con el tablero
   en posiciones e inclinaciones distintas, **Calcular**. Guarda `00_base_comun/calibracion_camara/intrinseca.json`.
3. **Cámara → Ruido en reposo** (no mueve el robot).
4. **Homing ×N** (10 homings).
5. **PPR del encoder.**
6. **Cámara → Escala y plano** (mueve el robot a una rejilla en z = −350): ajusta la homografía píxeles → mm del robot y guarda
   `homografia_z-350.json`.
7. **Velocidad máxima**: sube la velocidad del círculo hasta que falla el motor o la cámara deja de seguir el marcador.

## Qué mide cada prueba

| Prueba | Resultado |
|---|---|
| Ruido en reposo | fps real, % de detección, desviación del marcador (px y mm) |
| Homing ×N | cuentas de cada encoder justo antes de fijar el cero y posición del marcador tras cada homing; fallos |
| PPR | cuentas por vuelta de cada motor y a qué encoder equivale (8000 → 2000 PPR; 2400 → 600 PPR) |
| Escala y plano | homografía, px/mm y RMS del ajuste frente a la cinemática directa |
| Velocidad máxima | por velocidad y modo: error FK, error de seguimiento, deriva final (pasos perdidos), % de detección, huecos, ajuste de elipse, error cámara–encoders y desfase temporal |

## Criterios (editables en la pestaña o en `pruebas.py`)

- **Motor falla** si la pasada se interrumpe, si el error de seguimiento supera el umbral (100 cuentas en lazo abierto y 40 en cerrado
  por defecto; 120 es la ventana del firmware) o si la deriva final (diferencia entre el error al final y al inicio de la pasada) supera
  60 cuentas. Perder pasos de verdad da saltos de unas 160 cuentas; el ángulo de carga del rotor llega a 33–41 cuentas y se relaja al parar.
- **Cámara sigue** si detecta el marcador en ≥ 95 % de los cuadros del recorrido y con no más de 2 cuadros perdidos seguidos.
- El **límite útil** de cada modo es el menor de los dos.

## Limitaciones conocidas

- La sincronía cámara–STM32 no tiene LED: el desfase se estima por mínimos cuadrados y es solo un valor aproximado.
- La velocidad pico de `Trayectoria` está limitada a 300 mm/s; para sobrepasarla hay que cambiar `trayectoria.py`.
- Los límites de velocidad y aceleración del lazo abierto (`robot_config.json`: 90 °/s y 400 °/s²) se anulan en esta interfaz para que
  ambos modos tengan las mismas condiciones. Queda el techo de pasos por segundo del firmware, que el banco avisa si se supera.
- La IMU debe estar calibrada (3/3 en giroscopio y acelerómetro): el banco la exige en cada pasada.
