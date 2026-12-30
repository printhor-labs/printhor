; Generated in the style of Kiri:Moto
; --- process: {name:"default"}
G21 ; set units to MM (required)
G90 ; absolute position mode (required)
; op: outline
M6 T1 ; change tool to end mill
M3 S1000
G0 X0 Y0 Z10
G0 X12.5 Y-1.5
G0 Z1
G1 Z-1 F150
G1 X25 Y11 F500
G1 X25 Y25
G0 Z10
M5 ; spindle off
M30 ; program end
