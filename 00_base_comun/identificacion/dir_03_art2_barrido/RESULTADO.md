# Tiempo DIR -> pulso que necesita el driver (23/12/2026), firmware con T_DIR_US = 20

Primer pulso en el tick n tras cambiar DIR (≈20 + 50(n-1) µs), 100 vaivenes. Tick 1 y 2: ≈+65 cuentas (falla siempre). Tick 3 y 4: 0. Hace falta entre 70 y 120 µs.
`dir_02_art2_20us`: subir solo T_DIR_US a 20 no arregla nada. Corrección: `codigo/firmware_art2_dir/` (retiene 5 ticks = 250 µs sin bloquear).
