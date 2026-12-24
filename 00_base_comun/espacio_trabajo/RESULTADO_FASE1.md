# Espacio de trabajo real: resultado de la fase 1 (14/12/2026)

## Datos

| Sesión | Duración | Muestras | Homing | Cierre en los finales (cuentas) |
|---|---:|---:|---|---|
| `fase1_20261214_183736` | 123 s | 12 345 | 3 finales activos, cero en [−3, 0, 0] | [10, −4, 1] |
| `fase1_20261214_184619` | 129 s | 12 891 | 3 finales activos, cero en [−2, −1, 0] | [17, 31, 21] |

- **Integridad de los encoders.** En las dos sesiones, cada final de carrera se activó a mano con +6 a +18 cuentas. Es la misma posición en ambas, así que no se perdieron cuentas. Esas cuentas positivas son el recorrido del final por encima del punto en que el homing fija el cero, que se alcanza con la aproximación lenta.
- **Muestras excluidas.** Se descartaron 195 muestras con velocidad mayor de 500 mm/s, ocurridas entre los segundos 13 y 23 de la primera sesión, probablemente por una caída o un golpe. Ahí aparecían ángulos de rótula de hasta 53°.

## Límites físicos medidos (FK de encoders)

| | M1 | M2 | M3 |
|---|---|---|---|
| θ geométrico (°), mínimo a máximo | −35,6 a 116,6 | −36,2 a 127,5 | −35,7 a 103,5 |
| Rótula lateral \|β\|, percentil 99,5 (°) | 37,8 | 34,9 | 34,9 |

- **Z alcanzado:** de −456 a −213 mm.
- **Rótulas:** el modelo supone un límite lateral de ±30°, y el valor medido fue de ±35 a ±38°. Usar ±30° es conservador.
- **Cortes medios (z de −405 a −265 mm):** el radio inscrito de la envolvente convexa medida fue de 121 a 168 mm, frente a 170 mm del modelo. La diferencia se debe sobre todo a direcciones donde no se llegó al borde.
- **Zona alta (z > −265 mm):** el corte del modelo tiene muescas cóncavas, donde un brazo llega a su final de carrera. Ahí la envolvente convexa no es válida.

## Espacio operativo

Se toma el modelo con rótulas a ±30° y los brazos al menos 115 cuentas (5,2°) por debajo del final, que es el margen que exige el banco de ensayos.

| z (mm) | −240 | −250 | −260 | −270 | −280 a −410 | −420 | −440 | −460 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Radio inscrito (mm) | 36 | 60 | 91 | 144 | 170 | 167 | 126 | 69 |

- **Plano histórico, z = −255,94 mm:** el radio inscrito operativo es de unos 75 mm. Las figuras de 100 mm caben, pero el cuadrado (70,7 mm a la esquina) queda sin el margen de 10 mm. Ese plano está en el borde superior del espacio de trabajo.
- **Cubo ISO 9283 del modelo operativo, con 10 mm de margen:** 169 mm de lado, centrado en z = −350 mm.

## Propuesta (pendiente de aprobación)

- **Plano de las figuras:** z = −350 mm. Está en el centro de la banda de radio pleno y en el plano medio del cubo ISO.
- **Cubo ISO 9283:** 150 mm de lado, centrado en (0, 0, −350) mm, para z de −425 a −275 mm.
  - P1 = (0, 0, −350)
  - P2 = (−60, −60, −410)
  - P3 = (60, 60, −410)
  - P4 = (60, 60, −290)
  - P5 = (−60, −60, −290)
- **Fase 2:** el robot recorre ese volumen en lazo cerrado y despacio: las 8 esquinas del cubo, los 5 puntos ISO y círculos de 100 mm de radio en z = −275, −350 y −425 mm. En cada punto se comprueba que llega y que la FK coincide con el comando.

## Archivos

- `combinado_fase1/`: análisis con todas las muestras válidas.
- `combinado_fase1_operativo/`: análisis solo con las muestras de cuentas ≤ −115.
- En cada carpeta: `informe.md`, `espacio_trabajo.json`, `cortes_z.csv`, `puntos_fk.csv` y figuras.
