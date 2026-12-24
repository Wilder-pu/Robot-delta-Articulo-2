# Paso 0.3 — PPR del encoder (17/12/2026)

Método: firmware de prueba con REQUIRE_HOMING=0 (`codigo/firmware_prueba_sinhoming`), servidor `codigo/pruebas/jog_motor.py`; cada motor baja en pasos de 10° (de 5° el primero del M1) con el brazo sujeto;
el M1 además con un celular fijo al brazo (phyphox, acelerómetro con g, ángulo = atan2(x, y), solo cambios de ángulo con el brazo quieto). Datos: `jog.csv`, `celular.csv`, `ajuste_m1.json`.

| Motor | Rango | Cuentas por paso (nominal 0,32) | Cuentas por 25000 pasos |
|---|---|---|---|
| M1 | 85° | 0,3204 ± 0,0004 | 8010 |
| M2 | 50° | 0,3237 (incrementos 0,3225–0,3254) | 8093 |
| M3 | 50° | 0,3203 | 8008 |

- Celular frente a encoder (M1, 10 puntos, 85°): 8116 ± 14 cuentas/vuelta (+1,4 % sobre 8000), residuo RMS 0,135°. Se atribuye a la ganancia del acelerómetro (|g| medido 9,63–9,78 en vez de 9,81), con una incertidumbre sistemática de ~1 %.
- Conclusión: 8000 cuentas/vuelta y 25000 pasos/vuelta son consistentes entre sí (M1 y M3 al 0,1 %). No es una medida absoluta del PPR (límite declarado: el celular no alcanza para eso).
- El M2 da ~1 % más cuentas por paso que M1 y M3. Hipótesis sin probar: relación con el error sistemático del M2 en lazo abierto.
- Regreso al cero tras 85°: M1 +8 cuentas (0,36°); M2 0; M3 +1. 
- La lectura de cuentas por paso del 16/12 (316–318 por 1000) no se reprodujo (320,4 con el firmware actual de la placa).
