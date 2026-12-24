# Experimento final (empezado el 24/12/2026)
Sesión 1, **bloque 1 completo: S1_001–S1_048 (48/384)**. Sigue el bloque 2 (S1_049–S1_096).

Para seguir (corrida.py omite las completas), desde `codigo/`:

    python3 -u pruebas/corrida_art2.py --plan ../protocolo/plan_experimento_s1.csv --ids S1_049,...,S1_096 --salida ../01_controladores/experimento_final/sesion_1 --verificar-xy --nota "bloque 2"

Al terminar, dejar los motores sin par (enviar `E 0`). Descansar motores entre bloques.

Antes de correr:
- `sha256sum -c 00_base_comun/controlador_art2/huellas.sha256`
- detener `delta-rpi5` (se vuelve a iniciar al encender la Pi).
- si la STM32 aparece en DFU tras apagar: `dfu-util -a 0 -s 0x08000000:leave -U <archivo> -Z 1024` (solo sale del DFU, no graba).

Medias del bloque 1 (1 réplica, preliminar): error temporal RMS cascada 0,255 mm,
MPC sin IMU 0,651, MPC con IMU 0,636; contorno (encoders) 0,129 / 0,218 / 0,224.
MPC: cómputo máximo 21,5 ms (> periodo de 20 ms); declarar como limitación.
