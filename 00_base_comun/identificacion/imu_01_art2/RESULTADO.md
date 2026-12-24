# IMU y vibración del efector (23/12/2026) · pruebas/imu_efector.py + analizar_imu_efector.py

**Ruido en reposo** (99,5 Hz, sin muestras repetidas, 30 s): std X/Y/Z 0,036/0,028/0,027 m/s² (motores sueltos), 0,046/0,034/0,071 (lazo cerrado). Sesgo Z -0,20 m/s².
**Ruido en movimiento** (residuo tras quitar el seno excitado): mediana 0,44/0,54/0,64 m/s², p90 0,9–1,5; 55 % por encima de 25 Hz.
**Retardo de la IMU** respecto a los encoders: unos 20 ms.

**Vibración en X e Y**
- Caída libre tras golpes (24 golpes en los tres ejes; vale para X e Y): 19,5 Hz (18,5–21,1), zeta 0,15 (0,10–0,22), R² 0,65–0,87.
- Los encoders también oscilan a 19,6 Hz, con la mitad de amplitud: es un modo acoplado motor + estructura.
- Senos 2–25 Hz: máximo |IMU/encoders| 1,8 a 16–18 Hz. El ajuste de un solo modo es malo (fn 14–22 Hz según eje y retardo, zeta ~0,4, error 0,23–0,35).

**Z:** no se identifica ningún modo claro por debajo de 32 Hz.

**Para el MPC:** fn=6 Hz (valor supuesto) es falso. Usar de partida fn≈19 Hz, zeta≈0,15, sigma_a≈0,6. A 50 Hz de control un modo de 19,5 Hz tiene solo 2,6 muestras por periodo y el retardo de 20 ms son unos 140° de fase: no esperar amortiguarlo activamente.
