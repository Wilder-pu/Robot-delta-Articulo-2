# Sesión 23/12/2026 (una sola prueba)
- `1_cascada/` entrenamiento v1 (vibraba), diagnóstico, validación v2 y comparación de ganancias
- `2_mpc/` conexión, identificación y tanda de 36 corridas
- `3_imu/` aprendizaje por repetición y acelerómetro crudo
- `4_sintonia_con_imu/` `exploracion/` (157 evaluaciones) y `validacion/`

## Sintonía con IMU (pendiente de terminar)
Ganancias: `exploracion/ganancias_enc.json` y `ganancias_imu.json`. En las figuras de sintonía (error mm / vib m/s2): v2 0,29/1,58; solo encoders 0,21/2,30; con IMU 0,26/1,53.
Validación solo encoders (12 corridas): temporal 0,251, contorno encoders 0,128, cámara 0,429 mm, vib 2,31. v2: 0,322 / 0,205 / 0,418 / 1,66.
**Falta validar las ganancias con IMU** (se interrumpió en la primera corrida):

    cd codigo && GAN_ART2=../01_controladores/sesion_2026-12-23/4_sintonia_con_imu/exploracion/ganancias_imu.json python3 pruebas/corrida_art2.py --plan ../protocolo/plan_comparar_ganancias.csv --salida ../01_controladores/sesion_2026-12-23/4_sintonia_con_imu/validacion/imu --verificar-xy

Otros pendientes: error de amortiguamiento en el modelo del MPC/estimador; nada congelado; sin commits.

Validación con IMU completada: ver 4_sintonia_con_imu/RESULTADO.md (lo de "falta validar" queda resuelto).
