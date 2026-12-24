# Espacio de trabajo real: procedimiento

**Objetivo:** medir el volumen que alcanza el TCP en el robot físico. Ese volumen limita todas las trayectorias del artículo.

## Fase 1: exploración manual

Script: `codigo/pruebas/medir_espacio_trabajo.py`. Cada ejecución se guarda en `fase1_<fecha_hora>/`.

1. Se detiene el servicio `delta-rpi5`, porque la STM32 solo admite un programa a la vez.
2. El script hace el homing, comprueba los tres finales de carrera y el cero de los encoders, y lleva el efector con H7 al centro (0, 0, −255,94 mm).
3. El operador sujeta el efector. Al recibir el aviso `LISTO`, el script deshabilita los drivers (E 0) y empieza a registrar los encoders a 100 Hz y los finales de carrera a 10 Hz.
4. El operador lleva el efector despacio por todo el volumen, sin forzar los topes mecánicos:
   - el punto más bajo alcanzable;
   - el contorno exterior a varias alturas, cada 2 a 3 cm, desde abajo hasta arriba;
   - barridos radiales hacia el centro y vuelta al borde, en varias direcciones;
   - al final, el efector arriba y al centro, hasta que los tres brazos toquen sus finales de carrera, sostenido unos 2 s.
5. El aviso `FIN` cierra el registro. Los drivers quedan deshabilitados y el operador deja el efector en reposo.

**Control de calidad:** con los tres finales activos al final, las cuentas deben estar cerca de 0. Así se comprueba que no se perdieron cuentas durante la exploración.

## Análisis

```bash
~/.local/share/delta-analisis/venv/bin/python -I analisis/espacio_trabajo.py 00_base_comun/espacio_trabajo/fase1_<...>
```

El análisis calcula la FK de cada muestra y divide el volumen en cortes de 10 mm en Z. En cada corte obtiene el radio máximo en 36 sectores y el radio inscrito, y los compara con el modelo (`limites.Espacio`). Con un margen de 10 mm calcula:

- el radio útil por altura;
- si caben las figuras en z = −255,94 mm;
- el cubo ISO 9283 más grande y sus puntos P1 a P5.

## Fase 2: verificación automática

El robot recorre en lazo cerrado, despacio, una rejilla dentro del volumen útil medido. En cada punto se comprueba que llega y que el error FK frente al comando es pequeño. El script se prepara con los resultados de la fase 1.
