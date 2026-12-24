# Pulsos ejecutados en sentido contrario al invertir (23/12/2026)

Mismo vaivén (40 pasos, 2000 pasos/s, 200 veces) con el primer pulso lejos o pegado al cambio de DIR (`codigo/pruebas/prueba_dir.py`).

| Cambio de desfase (cuentas) | M1 | M2 | M3 |
|---|---|---|---|
| Lejos (≈250 µs) | +1 | +2 | 0 |
| Pegado (6 µs) | +128 | +128 | +127 |

+128 = 200 x 0,64 cuentas: en cada ciclo, en uno de los dos cambios, el primer pulso se ejecuta en el sentido anterior (2 micropasos).

- Causa en el firmware: `T_DIR_US = 6`, con salidas en colector abierto hacia el optoacoplador del DM556.
- Corrección propuesta: `codigo/firmware_art2_dir20us/` (20 µs). Compilado, **sin cargar ni verificar**.
- Explica las ≈+30 cuentas por motor de `vib_01_art2`.
- **No explica** el corrimiento de -65 cuentas de M2 en `ident_02_art2` (signo contrario); sigue sin causa.
- El firmware del artículo 1 tiene el mismo valor. No se ha medido cuánto afectó a sus corridas en lazo abierto.
