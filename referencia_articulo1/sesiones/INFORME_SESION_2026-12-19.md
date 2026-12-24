# Informe de sesión 19/12/2026 — cierre de la sesión 1 de la Fase 3

**Estado:** sesión 1 COMPLETA: S1_001–S1_256, las 256 con estado «completo», ninguna excluida ni abortada por umbral (40 cuentas).
Carpeta: `01_figuras_abierto_vs_cerrado/sesion_1/`. Plan: `protocolo/plan_corridas.csv`.

## Cómo se hizo
- Tramo 1 (S1_001–050, 18/12), tramo 2 (S1_051–196, `log_tramo2.txt`), tramo 3 (S1_197–256, `log_tramo3.txt`). Pausas para reposo de motores con `E 0`.
- S1_197 se interrumpió con SIGINT durante el análisis de vídeo (movimiento ya hecho); se archivó en `intento_interrumpido_S1_197/` y se repitió entera.
- Homing antes de cada corrida. En cada tramo, verificación XY con corrección por traslación (`verificacion_xy.json` guarda la del último tramo: sesgo 1,54 mm, residuo 0,18 mm; las de los tramos anteriores quedan en los logs). Debe declararse en el artículo.
- Temperatura de motores: no medida/registrada en los tramos 2 y 3 (solo «fríos»); ≈34 °C en el tramo 1.

## Resultados preliminares (RMS de error de contorno, mm; sin análisis estadístico aún)
| modo | n | encoders (FK): rango / mediana | cámara: rango / mediana |
|---|---|---|---|
| cerrado | 128 | 0,09–0,48 / 0,19 | 0,20–3,04 / 1,54 |
| abierto | 128 | 1,17–2,24 / 1,41 | 0,75–4,52 / 2,14 |
- Pendiente sin explicar: brecha cámara–encoders en cerrado (la cámara ve mucho más error que los encoders).

## Pendiente
Sesión 2 (256 corridas), ficha 0.5, 0.2 (LED), causa del corrimiento XY, análisis por velocidad y figura. Repositorio sin commits.

## Cierre
Al terminar se enviaron `E 0` (motores sin par) y apagado de la Pi, a pedido del usuario.
