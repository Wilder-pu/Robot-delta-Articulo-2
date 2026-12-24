# Cascada del artículo 2 (23/12/2026), diseñada de cero

- Diseño: `codigo/pruebas/disenar_cascada_art2.py` sobre `identificacion/vib_03_art2` → `diseno.json`, `ganancias_art2.json`. Ms = 1,59. Zona muerta de reposo `D 1 2` en la prueba de escalones.
- Escalones de 60 cuentas (`escalones_01/`): error final 1-2 cuentas, sin oscilación.
- 12 corridas de entrenamiento (`01_controladores/sesion_2026-12-23/1_cascada/entrenamiento_cascada_01/`, 4 figuras x 100, 300, 450 mm/s), todas completas; contorno por encoders 0,12-0,25 mm RMS; cámara 0,29-0,68 mm RMS; detección 100 % con 6 ms.
- Calibración XY: sesgo de 2,3 mm corregido por traslación (residuo 0,25 mm). Recalibrar antes del experimento.
- Aún no congelado.

## Cascada v2 (23/12/2026): la v1 provocaba vibración vertical
- Con la v1, en cualquier figura el efector vibraba en vertical a 31,5 Hz, con la IMU saturando a ±4 g (std Z 16,6 m/s² en el círculo a 100; en lazo abierto 0,74). Los encoders no lo ven y no se revisó la IMU en las 12 corridas de entrenamiento: **esas corridas quedan descartadas como referencia**.
- Diagnóstico: `01_controladores/sesion_2026-12-23/1_cascada/diag_vibracion_z_01` y `_02`. La causa es la ganancia derivativa y la de posición (poco margen de fase).
- v2 (`ganancias_art2.json`): kpp 8, kdp 0, kpv 0,027 (resto igual). Validación en `01_controladores/sesion_2026-12-23/1_cascada/validacion_cascada_v2`: std Z 0,75–2,7 m/s², error máximo 2–6 cuentas, contorno 0,11–0,46 mm (encoders), 0,28–0,63 mm (cámara).
- v1 guardada en `ganancias_art2_v1_vibra.json`.
