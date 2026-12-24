# Ángulo de HOME sobre la horizontal — 20/12/2026

Medición con la página `codigo/pruebas/angulo_home_web.py` (homing, bajar el brazo hasta la horizontal, cuentas del encoder × 0,045°/cuenta).

| Motor | Cuentas | θ_home (encoder) | Celular | Nota |
|---|---|---|---|---|
| M1 | −755 | 33,975° | 0,0° | única medición (`20261220_145052/`) |

Valor usado en el código: 34,77° (`THETA0` en `cinematica.py`). El usuario estima ≈ 33,9°, coincide con el encoder (≈ 0,8° menos que el código).
**Decisión del usuario (20/12/2026): se conserva 34,77° en el código.** Declarar en el artículo la diferencia (~0,8°, del orden de 3 mm en la altura de HOME) y que las 512 corridas se hicieron con 34,77°.
El ángulo de HOME de los motores está establecido por la geometría del robot. Pendiente solo: repeticiones (solo hay una medición de M1; incertidumbre del cero ±2 cuentas = ±0,09°).
