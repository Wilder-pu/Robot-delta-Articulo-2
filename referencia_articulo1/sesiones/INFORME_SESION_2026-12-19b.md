# Informe de sesión 19/12/2026 (parte 2) — Fase 3, sesión 2 en curso

**Estado:** sesión 2 de la Fase 3: **S2_001–S2_113 completas (113 de 256)**; faltan 143 (S2_114–S2_256). Carpeta: `01_figuras_abierto_vs_cerrado/sesion_2/`. Ninguna corrida pasó el umbral de 40 cuentas.

## Cómo se hizo
- Lanzamiento: `cd codigo/pruebas; python3 corrida.py --plan ../../protocolo/plan_corridas.csv --salida ../../01_figuras_abierto_vs_cerrado/sesion_2 --sesion 2 --verificar-xy --nota "..."` (omite las ya completas; homing antes de cada corrida). Antes: `sudo systemctl stop delta-rpi5` (contraseña en memoria).
- Tramo 1 (S2_001–063, `log_tramo1.txt`; sesgo XY 1,18 mm, residuo 0,27), tramo 2 (064–088, `log_tramo2.txt`; sesgo 2,82, residuo 0,22), tramo 3 (089–113, `log_tramo3.txt`; sesgo 2,67, residuo 0,18). Pausas pedidas por el usuario para reposo de motores: se espera a que termine la corrida en curso, SIGINT a corrida.py (el `KeyboardInterrupt` del log es esperado) y `E 0`.
- Temperatura de motores: no medida (solo «fríos»).
- El sesgo cámara–robot sube a ~2,7 mm en los tramos 2–3 (vs 1,2–1,5 en sesión 1); la corrección por traslación lo absorbe (residuo ≈0,2 mm), pero hay que declararlo y sigue sin causa conocida.

## Métricas preliminares (RMS contorno, mm; abierto y cerrado juntos, sin análisis estadístico)
| tramo | FK min/mediana/máx | cámara min/mediana/máx |
|---|---|---|
| 1 (25 primeras) | 0,11 / 1,20 / 1,61 | 0,72 / 1,98 / 2,94 |
| 2 (64–88) | 0,10 / 1,23 / 1,64 | 0,22 / 1,51 / 2,38 |
| 3 (89–113) | 0,09 / 0,31 / 1,85 | 0,20 / 1,55 / 2,80 |

## Para retomar
Cuando el usuario avise motores fríos y área despejada: `sudo systemctl stop delta-rpi5`, lanzar corrida.py como arriba con `log_tramo4.txt`. Avisar cada 25 corridas completas sin detener; el usuario avisa si hay sobrecalentamiento. Pendiente además: ficha 0.5, 0.2 (LED), causa del corrimiento XY, brecha cámara–encoders, análisis. Repositorio sin commits.

## Cierre
Motores sin par (`E 0`) y apagado de la Pi a pedido del usuario.
