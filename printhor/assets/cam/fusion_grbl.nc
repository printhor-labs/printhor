(In the style of the grbl post of Autodesk Fusion: written for these tests)
(1001)
(T1 D=6. CR=0. - ZMIN=-2. - flat end mill)
G90 G94
G17
G21
G28 G91 Z0
G90

(2D Contour1)
T1
S5000 M3
G17 G90 G94
G54
G0 X22.6 Y-0.6
Z15
G0 Z5
G1 Z1 F333.3
Z-1.4
G18 G3 X22 Z-2 I-0.6 K0
G1 X20 F1000
G17 G2 X0 Y0 I-10 J0.3
X20 Y-0.6 I10 J-0.3
G1 X-5 Y12.5
G18 G2 X-5.6 Z-1.4 I0 K0.6
G0 Z15
G17
M5
G28 G91 Z0
G90
G28 G91 X0 Y0
G90
M30
%
