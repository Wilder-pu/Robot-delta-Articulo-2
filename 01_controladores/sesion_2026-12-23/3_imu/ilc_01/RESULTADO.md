# Comparación de ganancias, aprendizaje por repetición e IMU (23/12/2026)
**Ganancias** (`comparacion_ganancias/`, 12 corridas cada juego, medias): anteriores (kpp 7, kiv 0,6) contorno encoders 0,195 / cámara 0,414 / temporal 0,358 mm, vib 3,07; v2: 0,205 / 0,418 / 0,349, vib 2,75. Empate en error. Las anteriores no tienen la vibración vertical de la v1.

**Aprendizaje por repetición** (`ilc_01/`, cuadrado y estrella a 300, 3 vueltas): solo con encoders baja el contorno según encoders de 0,19→0,07 y 0,14→0,07 mm. La cámara no muestra mejora clara (medias de las 3 vueltas 0,37 y 0,39; sin corrección 0,39 y 0,29). Con IMU tampoco (0,38 y 0,34).

**¿La IMU acierta?** (`pruebas/imu_vs_camara.py`): sumar a los encoders la desviación de la IMU empeora el acuerdo con la cámara (74 corridas: 0,339→0,362 mm; mejora en 8). Acelerómetro sin fusión (`imu_cruda_01/`, 4 corridas): 0,297→0,314. Límite: la cámara solo valida el contorno en XY con ~0,3 mm de incertidumbre.
