Robot de Ramzy, Hammad y Maged (2024), Tabla 2.
l1 = 0.040 m, l2 = 0.290 m, l3 = 0.240 m.

Error directa DHL vs ecuaciones (6)-(8): 0.000e+00 m
Error inversa luego directa: 0.000e+00 m
q pedido     = [ 0.4000  0.7000 -0.8000] rad
q recuperado = [ 0.4000  0.7000 -0.8000] rad

Cuatro soluciones de la inversa para la punta de q de prueba:
  cintura +, codo +  q = [ 0.4000 -0.0203  0.8000] rad, error directa = 1.3e-16 m, dentro de límites
  cintura +, codo -  q = [ 0.4000  0.7000 -0.8000] rad, error directa = 0.0e+00 m, dentro de límites
  cintura -, codo +  q = [-2.7416  2.4416  0.8000] rad, error directa = 1.9e-16 m, FUERA de límites
  cintura -, codo -  q = [-2.7416 -3.1213 -0.8000] rad, error directa = 2.4e-16 m, FUERA de límites

Argumento del arccos de la ecuación (11) en este punto: 1.785
Queda fuera de [-1, 1]. Esa inversa no se usa.

det J regular              = 0.022997
det cerrado - det J        = 3.469e-18
det J codo estirado        = 3.241e-18
det J codo plegado         = -8.077e-19
det J punta en el eje de q1 = 0.000e+00
sin(q3) en esa postura     = -0.922
punta en esa postura (m)   = [ 0.000e+00  4.857e-17  0.4824]

Jacobiano analítico vs numérico: max |dif| = 1.779e-11
Velocidad J*qp vs derivada numérica: max |dif| = 1.428e-05 m/s (vel. máx 0.255 m/s)

Control de posición. Error final = 2.776e-17 m. Pasos = 160.
Seguimiento. Error máximo = 1.3946e-04 m. Error final = 6.0740e-05 m.

Cúbica: velocidad inicial = 0.000e+00, final = 0.000e+00 rad/s
Quíntica: aceleración inicial = 0.000e+00, final = 8.882e-16 rad/s^2
Espacio de trabajo con los límites supuestos (m):
  x en [-0.530,  0.530], y en [-0.530,  0.530], z en [-0.345,  0.570]
  alcance máximo desde la base = 0.570 m (l1 + l2 + l3 = 0.570 m)

Validación contra la Tabla 3 (26 posturas, errores en mm):
                                         med|x|   med|y|   med|z|      máx
Tabla 2 vs experimental                    1.00     1.73     3.49     9.93
Tabla 2 vs teórica del artículo            3.73     3.33     3.06     5.97
Ajuste vs teórica del artículo             0.34     0.22     0.13     0.56
Ajuste vs experimental                     2.57     2.34     2.34     7.16
Errores medios que reporta el artículo (teórica vs exp.): 2.90  2.29  2.40
Largos ajustados a la teórica: l1 = 0.0398 m, l2 = 0.2954 m, l3 = 0.2400 m


Orígenes de la cadena en q de prueba (columnas: base, 1, 2, punta):
         0         0    0.2043    0.4242
         0         0    0.0864    0.1794
         0    0.0400    0.2268    0.2029

Figuras guardadas en figuras