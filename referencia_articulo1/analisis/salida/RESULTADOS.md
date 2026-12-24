# Resultados Fase 3 (generado por analisis.py)

## Error de contorno, cámara (mm RMS)
ANOVA sobre log(métrica); R²=0.705; Shapiro–Wilk de residuos W=0.949 p=3.26e-12; Brown–Forsythe (modo) p=0.355

|                        |   sum_sq |   df |        F |   PR(>F) |
|:-----------------------|---------:|-----:|---------:|---------:|
| C(modo)                |  35.2911 |    1 | 348.402  |   0      |
| C(figura)              |   1.1568 |    3 |   3.8068 |   0.0103 |
| C(v)                   |  49.2077 |    7 |  69.3986 |   0      |
| C(sesion)              |   1.9609 |    1 |  19.3586 |   0      |
| C(modo):C(figura)      |   1.0523 |    3 |   3.4627 |   0.0163 |
| C(modo):C(v)           |  11.7927 |    7 |  16.6315 |   0      |
| C(figura):C(v)         |   4.504  |   21 |   2.1174 |   0.0029 |
| C(modo):C(figura):C(v) |   3.0164 |   21 |   1.418  |   0.1039 |
| Residual               |  45.2784 |  447 | nan      | nan      |

## Error de contorno, encoders/FK (mm RMS)
ANOVA sobre log(métrica); R²=0.998; Shapiro–Wilk de residuos W=0.920 p=7.87e-16; Brown–Forsythe (modo) p=8.78e-13

|                        |   sum_sq |   df |           F |   PR(>F) |
|:-----------------------|---------:|-----:|------------:|---------:|
| C(modo)                | 518.095  |    1 | 189596      |   0      |
| C(figura)              |   7.7532 |    3 |    945.762  |   0      |
| C(v)                   |  14.6247 |    7 |    764.553  |   0      |
| C(sesion)              |   0.0431 |    1 |     15.7595 |   0.0001 |
| C(modo):C(figura)      |   7.0685 |    3 |    862.24   |   0      |
| C(modo):C(v)           |  15.2864 |    7 |    799.148  |   0      |
| C(figura):C(v)         |   0.675  |   21 |     11.7628 |   0      |
| C(modo):C(figura):C(v) |   0.6621 |   21 |     11.5374 |   0      |
| Residual               |   1.2215 |  447 |    nan      | nan      |

## Seguimiento temporal, encoders/FK (mm RMS)
ANOVA sobre log(métrica); R²=0.996; Shapiro–Wilk de residuos W=0.876 p=8.48e-20; Brown–Forsythe (modo) p=7.32e-08

|                        |   sum_sq |   df |           F |   PR(>F) |
|:-----------------------|---------:|-----:|------------:|---------:|
| C(modo)                | 465.318  |    1 | 112460      |   0      |
| C(figura)              |   0.5474 |    3 |     44.0964 |   0      |
| C(v)                   |  17.5876 |    7 |    607.237  |   0      |
| C(sesion)              |   0.0214 |    1 |      5.1821 |   0.0233 |
| C(modo):C(figura)      |   0.5725 |    3 |     46.1197 |   0      |
| C(modo):C(v)           |  16.5261 |    7 |    570.587  |   0      |
| C(figura):C(v)         |   0.1018 |   21 |      1.1714 |   0.2717 |
| C(modo):C(figura):C(v) |   0.0787 |   21 |      0.9053 |   0.5845 |
| Residual               |   1.8495 |  447 |    nan      | nan      |

Wilcoxon pareado contorno_camara_mm_rms: n=256 pares, W=1133, p=3.73e-38; diferencia media abierto−cerrado = 0.726 ± 0.073 mm (IC95); reducción relativa mediana 34 %
  v=100: abierto 1.66 → cerrado 0.57 mm
  v=150: abierto 1.59 → cerrado 0.88 mm
  v=200: abierto 1.91 → cerrado 1.13 mm
  v=250: abierto 2.11 → cerrado 1.46 mm
  v=300: abierto 2.27 → cerrado 1.59 mm
  v=350: abierto 2.28 → cerrado 1.72 mm
  v=400: abierto 2.41 → cerrado 1.80 mm
  v=450: abierto 2.61 → cerrado 1.90 mm

Wilcoxon pareado contorno_fk_mm_rms: n=256 pares, W=0, p=9.64e-44; diferencia media abierto−cerrado = 1.195 ± 0.023 mm (IC95); reducción relativa mediana 87 %
  v=100: abierto 1.42 → cerrado 0.10 mm
  v=150: abierto 1.41 → cerrado 0.13 mm
  v=200: abierto 1.39 → cerrado 0.16 mm
  v=250: abierto 1.38 → cerrado 0.19 mm
  v=300: abierto 1.41 → cerrado 0.22 mm
  v=350: abierto 1.37 → cerrado 0.25 mm
  v=400: abierto 1.38 → cerrado 0.28 mm
  v=450: abierto 1.42 → cerrado 0.30 mm

Wilcoxon pareado seguimiento_temporal_fk_mm_rms: n=256 pares, W=0, p=9.64e-44; diferencia media abierto−cerrado = 1.727 ± 0.026 mm (IC95); reducción relativa mediana 84 %
  v=100: abierto 2.05 → cerrado 0.16 mm
  v=150: abierto 2.05 → cerrado 0.21 mm
  v=200: abierto 2.03 → cerrado 0.25 mm
  v=250: abierto 2.02 → cerrado 0.30 mm
  v=300: abierto 2.07 → cerrado 0.35 mm
  v=350: abierto 2.03 → cerrado 0.39 mm
  v=400: abierto 2.05 → cerrado 0.45 mm
  v=450: abierto 2.11 → cerrado 0.49 mm

abierto: sesión 1 vs 2 (cámara) Mann–Whitney p=0.227; Spearman orden vs error FK rho=-0.08 p=0.192
cerrado: sesión 1 vs 2 (cámara) Mann–Whitney p=0.00321; Spearman orden vs error FK rho=0.01 p=0.838

abierto: |e| máx (cuentas) por motor: M1=11, M2=28, M3=6; variación en corrida |media| (cuentas): M1=0.25, M2=5.11, M3=1.07

cerrado: |e| máx (cuentas) por motor: M1=6, M2=6, M3=6; variación en corrida |media| (cuentas): M1=0.41, M2=0.55, M3=0.34
Abierto, e_max M2 vs velocidad (media): 100:22.0, 150:22.0, 200:21.6, 250:21.8, 300:22.4, 350:21.9, 400:22.3, 450:23.0
abierto: cámara ~ FK + v: coef FK=0.61, coef v=0.287 mm por 100 mm/s (p=5.8e-23), R²=0.34
cerrado: cámara ~ FK + v: coef FK=0.29, coef v=0.360 mm por 100 mm/s (p=4.5e-23), R²=0.54