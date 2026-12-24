# Retardo cámara–encoders (20/12/2026)
El retardo se estima con datos ya medidos: en 36 corridas completas de la sesión 1 en lazo cerrado a v ≥ 250 mm/s
(`01_figuras_abierto_vs_cerrado/sesion_1/S1_0*`), se desplaza la serie de la cámara (x, y) en pasos de 5 ms y se toma el retardo que minimiza el RMS contra la posición por encoders (FK), ambas sin media.

**Retardo ≈ 0,173 s** (mediana; rango intercuartil 0,158–0,175 s; valores extremos −0,40 y 0,20 s en corridas atípicas). Coincide con el ≈ 0,18 s medido antes.
Limitaciones: depende del reloj de la Pi para la cámara frente al inicio de la referencia, incluye cualquier retardo dinámico real entre encoder y efector y su incertidumbre no es independiente. Declararlo como estimación, no como calibración de sincronía.
