# Informe 20/12/2026 (b) — GitHub, análisis Fase 3, ficha 0.5, ángulo de HOME, Fase 4 (preparada y ensayo 04)

## Hecho
- **GitHub:** repo `Wilder-pu/Robot-Delta-3-grados-de-libertad` (público) con todo el trabajo; `gh` en `~/.local/bin`; commits con correo noreply; `.avi`, `archivo_previo/` y `codigo/datos/token.txt` ignorados.
- **Análisis Fase 3** (`analisis/consolidar.py`, `analisis/analisis.py` → `analisis/salida/`): contorno por encoders abierto 1,40 → cerrado 0,20 mm (−87 %); por cámara 2,11 → 1,38 mm (−34 %, Wilcoxon p<1e-37). Abierto: error constante con la velocidad (M2 ≈ 22 cuentas). Cerrado: la cámara crece 0,57 → 1,9 mm de 100 a 450 mm/s mientras los encoders ven 0,1–0,3 mm (brecha ≈ 0,36 mm/100 mm/s, sin explicar). Sesión 1 vs 2 en cerrado: p = 0,003. Sin tendencia con el orden (temperatura controlada ≤ 50 °C, reposo hasta ambiente).
- **Ficha 0.5 parcial** (`00_base_comun/ficha_plataforma/`): masas (efector 22 g, brazos 3×24 g, barillas 6×15 g estimadas, rótulas ABS despreciables → 184 g), DM556 a 25 000 pulsos/vuelta y 4,3 A, geometría del CAD válida. Falta el modelo exacto del NEMA 23 (no asegurar sin confirmar) y el hash del firmware.
- **Ángulo de HOME:** página web `codigo/pruebas/angulo_home_web.py` (probada en simulación y en el robot). M1 = 33,975° (−755 cuentas); el usuario estima ≈ 33,9°. **Decisión: se conserva 34,77° en el código**; declarar la diferencia (~0,8°) en el artículo. M2 se bajó a 35,2° pero no se marcó. Falta M3 y repeticiones (`ficha_plataforma/angulo_home/RESULTADO.md`).
- **Fase 4 preparada** (no tocan código congelado): `codigo/pruebas/trayectorias_fase4.py`, `plan_fase4.py`, `corrida_fase4.py`, `analisis/fase4_iso.py`; planes congelados `protocolo/plan_fase4_02_vueltas.csv` (12 corridas) y `plan_fase4_04_iso9283.csv` (24: 2 modos × 2 v (100, 300) × 6 bloques de 5 ciclos = 30 ciclos, puntos P1 (0,0) y P2–P5 (±60,±60) a z = −350, espera 1 s). Ningún motor da vuelta completa (recorrido ≈ 30° por brazo).
- **Umbral:** 40 cuentas en todo, excepto **80 solo en la prueba 04 en lazo abierto** (decisión del usuario; `corrida_fase4.py`). Declararlo en el artículo.

## Ensayos de la 04 con el robot (`04_iso9283_punto_a_punto/`)
- `ensayo_1` (P04_001, abierto, 300 mm/s): detenido a los 6 s, M2 pasó de 40 cuentas (−41) llegando a (−60,−60). Discrepancia del M2 que depende de la postura, no pérdida de pasos en movimiento.
- `ensayo_2` (umbral 80): completo, 25 llegadas, |e| máx = [8, 36, 5]; detección de cámara 92,7 % (se conservó el AVI, ignorado por git). AP por encoders 2,6–4,3 mm, por cámara 1,5–3,6 mm; RP de 5 llegadas no es concluyente. El M2 llegó solo a 36 (< 40): varía entre corridas.
- Verificación XY: sesgo (−1,5…−1,8, −0,7…−1,1) mm, residuo 0,33–0,38 mm.

## Estado al pausar
Sin procesos en marcha; `delta-rpi5` detenido (no restaurar sin que el usuario lo pida). Los drivers pueden seguir sujetando los brazos (no se envió `E 0`).

## Pendiente
1. Lanzar la 04 completa (24 corridas) y la 02 (12) por tramos con pausas de enfriamiento (aviso del usuario cuando los motores estén fríos). Probar antes la 02 en cerrado con el robot (solo se probó en simulación el abierto).
2. Revisar por qué la cámara perdió 7 % de cuadros en el ensayo (fallo_*.jpg en `ensayo_2/P04_001/`).
3. Prueba 03 (requiere subir `MAX_SPS` y recompilar el firmware) y 05 (perturbación: empujón a mano o masa colgada, por decidir).
4. Modelo del NEMA 23, hash del firmware, M2/M3 del ángulo de HOME, LED de sincronía (0.2), causa del corrimiento XY y de la brecha cámara–encoders, figuras 1, 2 y 8, borrador de métodos/resultados.
