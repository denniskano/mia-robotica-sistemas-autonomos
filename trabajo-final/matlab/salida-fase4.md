# Salida de la fase 4 en MATLAB Online

Corrida del 2026-12-29 con `correr_todo` en MATLAB R2026b Update 2 (`GUIA-RAPIDA-MATLAB.md`). Los siete scripts terminaron en `OK`. Las fases 1 y 2 repitieron los números de `salida.md` y `salida-fase2.md`, y los cinco scripts de la fase 4 dieron los de `MANUAL-MATLAB.md`, que salen de Python.

Simulink mostró además una advertencia sobre el paquete de Raspberry Pi de MATLAB (`rpiutils.internal.getLinuxRoot`). Es de la instalación de MATLAB Online y no cambia el resultado.

El modelo que generó esta corrida es `control_monoarticular.slx`. Para abrirlo y pulsar **Run**, los `.m` de esta carpeta tienen que estar junto a él. Las figuras `f4_*` de `figuras/` son de la misma corrida; `f4_simulink_modelo.png` es una captura del diagrama.

## `simular_fase4_discreto`

```text
1. Modelo lineal en home: polos de la planta sola (1/s): [-505.5 -240.3 -56.32 -1.284 -1.281 -0.708]
   c2d de MATLAB contra Van Loan: max |dAk| = 0.00e+00, max |dBk| = 0.00e+00

   Lazo cerrado a T = 1 ms (home, sin carga): radio espectral max |z|
                        |z| max    |z| retardo       T lim (ms)  T lim ret. (ms)
PD + G                   0.9968         0.9968             27.6             18.2
Par calculado            0.9683         0.9768             78.1             36.8
Par calculado PID        0.9749         0.9786             16.1              6.7

   Atraso de fase del retenedor a wn = 40 rad/s (deg): T = 1 ms: 1.15  T = 5 ms: 5.73  T = 10 ms: 11.46  T = 20 ms: 22.92

2. Tarea no lineal con carga: error maximo de la punta (mm)
T (ms)               PD + G    Par calculado
1                      64.4              4.4
10                     64.9              4.5
20                     65.4              5.7
40                     67.7              7.6
80                    100.4             28.8
```

## `simular_fase4_tres_puntos`

```text
Metrica                                  PD + G      Par calculado  Par calculado PID
RMSE error punta (mm)                   21.5545             3.1757             0.1695
Max error punta (mm)                    45.7654             4.8120             1.3989
Error al soltar en B (mm)                7.0241             3.3231             0.0663
Error al soltar en C (mm)                7.7829             3.1316             0.0652
Max |tau1| (N m)                         2.5564             2.6752             2.6729
Max |tau2| (N m)                         3.1344             3.1385             3.1385
Max |tau3| (N m)                         2.9340             3.1077             3.0916
Tiempo saturado (%)                      0.0000             0.0000             0.0000
Energia (J)                              5.9694             5.8535             5.7896
```

## `simular_fase4_tabla_clase`

```text
Inferencia en x = 60, phi = 80 grados
  SI phi es RV Y x es RC ENTONCES delta es 0 NB   (fuerza 0.372)
  SI phi es VE Y x es RC ENTONCES delta es 1 NM   (fuerza 0.500)
  delta = -41.94 grados

    x0     y0   phi0   meta      error x      error phi
    20     20      0     50      -0.4266         2.0000
    80     30    200     50       0.4669        -2.0000
    30     20    270     50       0.1894        -2.0000
    70     20     90     50      -0.5638         2.0000
```

## `simular_fase4_estacionamiento`

```text
Inferencia en x = 0.20 m, fi = -20 grados
  SI fi es RV Y -x es LEC ENTONCES delta es 5 PM   (fuerza 0.133)
  SI fi es RV Y -x es LC ENTONCES delta es 2 NS   (fuerza 0.851)
  SI fi es VE Y -x es LEC ENTONCES delta es 6 PB   (fuerza 0.133)
  SI fi es VE Y -x es LC ENTONCES delta es 5 PM   (fuerza 0.149)
  centroide: delta = 20.00 grados

Inicio                    Exito   Choque  Correcciones   Tiempo (s)   Error x (mm)
x = 1.0, fi = 0               1        0             0        19.65         1.9623
x = -1.2, fi = -120           1        0             1        49.15         1.7683
x = 0.6, muy cerca            1        0             1        30.60         3.1415
de frente a la cochera        1        0             0        23.75         5.7015
```

## `simular_fase4_simulink`

```text
No hay activacion.txt: se usa activar = 1
Ganancias: Kp = 4800 1/s^2, Kd = 120 1/s, Ki = 64000 1/s^3
Equivalentes en par en home, D(i,i) Kp: 25.831, 107.165, 14.544 N m/rad

RMSE error punta (mm)                  0.1695
Max error punta (mm)                   1.3989
Error al soltar en B (mm)              0.0663
Error al soltar en C (mm)              0.0652
Max |tau| (N m)                        2.6729     3.1385     3.0916
```
