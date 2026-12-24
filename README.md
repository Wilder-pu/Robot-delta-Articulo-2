# Robot delta: cascada PD/PI frente a MPC con IMU (Artículo 2)

Estado: preparación. Aún no hay mediciones propias. Qué falta: `docs/PLAN_ARTICULO2.md`.

| Carpeta | Contenido |
|---|---|
| `codigo/` | Código del artículo 1 anterior a su limpieza (commit `61ec0ef`), con MPC, estimador, cascada, visor web y banco de pruebas |
| `00_base_comun/` | Calibraciones, identificación, ficha y controlador congelado del artículo 1 |
| `01_controladores/` | Corridas del experimento principal (vacía) |
| `protocolo/` | Planes congelados del artículo 2 (vacía) |
| `analisis/` | Análisis del artículo 2 (vacía; los scripts del 1 están en `referencia_articulo1/analisis/`) |
| `referencia_articulo1/` | Borrador, plan, README, protocolo, análisis e informes del artículo 1 |
| `antecedentes/` | Ensayos previos con H7 y MPC (no cuentan como datos del artículo; los videos no se versionan) |
| `docs/`, `documentos/` | Plan, notas de sesión y cinemática |

Las huellas de `00_base_comun/controlador/huellas_fase2.sha256` son del artículo 1. En esta copia no coinciden todas (`corrida.py` y `modelo_xy.json` cambiaron después de congelar, y el plan está en `referencia_articulo1/protocolo/`). El artículo 2 necesita su propia congelación.
