"""Artículo 2 · corrida.py con la cascada nueva, aproximación en lazo abierto y exposición fija de 6 ms. Mismos argumentos."""
import os
import identificar_art2  # noqa: F401  (aplica la aproximación y la exposición)
if os.environ.get("IMU_CRUDA"):
    import imu_cruda  # noqa: F401  (acelerómetro sin fusión)
import corrida

corrida.GAN = corrida.CODIGO.parent / "00_base_comun/controlador_art2/ganancias_art2.json"
corrida.GAN = type(corrida.GAN)(os.environ.get("GAN_ART2", corrida.GAN))          # variantes para diagnóstico

if __name__ == "__main__":
    corrida.main()
