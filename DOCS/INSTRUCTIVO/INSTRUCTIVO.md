# Instructivo – Mini SCARA paletizador (Equipo 6)

## 1. Materiales
Ver `Lista_de_compras.xlsx`. Principales: Arduino **Leonardo** + cable USB, **PCA9685** (I²C 0x40), 1 servo MG90S (J1), 1 servo SG90 (J2), servo de pinza, 2 servos de rotación continua 360° (Z cremallera y muñeca J4), fuente **5 V / 5 A** para los servos, cables, tornillos, PLA (naranja y blanco).

## 2. Impresión 3D
Impresora usada: Bambu Lab X1C, PLA.
- Piezas base: `ROBOT/STL/piezas_a_imprimir/` (01 a 12). El cubo 10 se imprime ×3 (cubos de 20 mm).
- Cremallera y muñeca J4 actualizadas: `ROBOT/STL/actualizacion_J4/` (usar estas versiones si difieren de 07 y 11).
- Refuerzos (recomendados): `ROBOT/STL/refuerzos/` – `PLACA_UNICA_refuerzos.3mf` imprime todos en una placa. Ver `DOCS/INSTRUCTIVO/montaje/REFUERZOS_Mini_SCARA.pdf`.
- Piezas opcionales de potenciómetros (`ROBOT/STL/opcional_sensores_no_usados/`): no se usan en el montaje final.
- Vista previa del conjunto: `ROBOT/STL/ensamble/ensamble_completo.stl`.

> Nota: si hay dudas sobre qué versión de cada pieza se imprimió, el equipo debe confirmarlo antes de publicar (ver sección Pendientes del README).

## 3. Montaje mecánico
Seguir `DOCS/INSTRUCTIVO/montaje/Manual_Mini_SCARA_montaje_y_cableado.pdf` (paso a paso con imágenes) y `DOCS/INSTRUCTIVO/montaje/REFERENCIA_Mini_SCARA.pdf` (contexto y cálculos).

## 4. Cableado
Canales del PCA9685:

| Canal | Función |
|---|---|
| 0 | J1 (hombro) |
| 5 | J2 (codo) |
| 3 | Pinza |
| 4 | Muñeca (360°) |
| 8 | Z cremallera (360°) |

- Leonardo **D2 (SDA)** y **D3 (SCL)** → SDA/SCL del PCA9685.
- Leonardo 5 V y GND → VCC y GND lógicos del PCA9685.
- Fuente 5 V / 5 A → borne V+ del PCA9685 (los servos **nunca** se alimentan desde el Arduino). Unir GND de la fuente con GND del Arduino.
- Diagramas: `DOCS/INSTRUCTIVO/montaje/diagrama_final_180.png`, `donde_va_cada_servo.png`.

## 5. Calibración
1. Cargar `FIRMWARE/auxiliares/calibrar_servos/calibrar_servos.ino` y ajustar centros y pinza.
2. En el firmware funcional las constantes principales están al inicio: `CENTRO_J1`, `CENTRO_J2`, apertura/cierre de pinza (110° / 135°) y tiempos de Z (`T_BAJAR_*`, `T_SUBIR_*`). Ajustar si el montaje difiere.
3. Plantillas de cubos: imprimir `DOCS/INSTRUCTIVO/plantillas/` en A4 horizontal **al 100 %** y verificar que la barra mida 100 mm. Colocar los cubos en las posiciones marcadas.

## 6. Cargar el código
1. Arduino IDE → Gestor de bibliotecas → instalar **Adafruit PWM Servo Driver Library**.
2. Abrir `FIRMWARE/mini_scara_funcional/mini_scara_funcional.ino`.
3. Placa: **Arduino Leonardo**; elegir el puerto COM; Cargar.

## 7. Uso
Monitor serie, 115200 baudios, “Nueva línea”:

| Comando | Acción |
|---|---|
| `go` | Ejecuta la secuencia completa (3 cubos) |
| `sim` | Simula la secuencia sin mover (solo cálculo) |
| `stop` | Detiene |
| `next` / `n` | Siguiente paso (modo paso a paso) |
| `rep` / `r` | Repite el paso |
| `centrar` / `home` | Lleva los brazos al centro |
| `pos` | Muestra posición actual |
| `abrir` / `cerrar` | Pinza |
| `subir [ms]` / `bajar [ms]` | Mueve Z por tiempo |
| `tsub`, `tbm`, `tba`, `zdir`, `neutro`, `mun` | Ajustes de tiempos y neutros |

La secuencia dura unos 3 minutos. Antes de cada corrida: brazos centrados, cubos en la plantilla, pinza abierta, fuente de 5 V encendida.

## 8. Panel web (simulación y monitoreo)
- Simulación: abrir `WEB/Panel_Mini_SCARA_simulacion.html` en cualquier navegador.
- Modo en vivo con el Arduino: carpeta `WEB/panel_local/` (ejecutar `iniciar_panel.bat` en Windows o `iniciar_panel.sh`; usar Chrome o Edge). Guía: `DOCS/INSTRUCTIVO/Guia_Correr_Panel_Local.pdf`.
- El PID mostrado es un modelo simulado; no es medición del robot.

## 9. Problemas frecuentes
- Servos que zumban o tiemblan: revisar fuente (5 V / 5 A) y GND común.
- Z no baja/sube lo correcto: ajustar `NEUTRO_Z` y los tiempos (el eje Z no tiene sensor).
- Punto fuera de alcance: el cubo 4 se omite a propósito.
- No conecta el panel en vivo: cerrar el Monitor Serie de Arduino (solo un programa puede usar el puerto).

## 10. Cinemática inversa (resumen)
`c2 = (x² + y² − L1² − L2²) / (2·L1·L2)`, `q2 = ±acos(c2)`, `q1 = atan2(y, x) − atan2(L2·sin q2, L1 + L2·cos q2)`. Se prueba primero el codo + y se acepta si |q| ≤ 90°.
