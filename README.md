# Proyecto Grupal 2 — Firmware de adquisición, frenado y ABS

Firmware para ESP32 DevKit con disco de 8 marcas, sensor infrarrojo AD33838, motor DC, mini L298N y servomotor SG90.

## Estructura

- \`01_adquisicion_velocidad/\`: diagnóstico del sensor, medición de RPM y control manual.
- \`02_prueba_lazo_abierto/\`: ensayo de frenado convencional sin modulación ABS.
- \`03_control_abs/\`: demostración ABS con modulación automática del servo.

Los sketches son independientes. Abrir en Arduino IDE el archivo \`.ino\` de la carpeta correspondiente.

## Hardware y pines

| Función | ESP32 |
|---|---:|
| AD33838 DO (salida digital) | GPIO 27 |
| L298N ENA (PWM) | GPIO 25 |
| L298N IN1 | GPIO 26 |
| L298N IN2 | GPIO 33 |
| SG90 señal | GPIO 18 |

### Sensor AD33838

- VCC: fuente de 5 V (o 3.3 V si el módulo funciona correctamente con ella).
- GND: GND común.
- DO: GPIO 27, pero **solo después de verificar que el nivel HIGH no supere 3.3 V**.
- El módulo AD33838 especifica salida digital activa en HIGH y alimentación de 3.3 a 5 V.
- Con la alimentación del sensor en 5 V, medir DO respecto a GND antes de conectarlo al ESP32. Si HIGH es aproximadamente 5 V, usar divisor: DO → resistencia de 10 kΩ → nodo GPIO27; nodo GPIO27 → resistencia de 15 kΩ → GND. El nodo queda cerca de 3.0 V cuando DO está en 5 V.
- Si HIGH ya está entre 3.0 y 3.3 V, se puede conectar directamente. Nunca aplicar 5 V a un GPIO del ESP32.
- El firmware usa flanco RISING porque la salida del AD33838 es activa en HIGH. Si la señal real del módulo no produce un pulso por marca, comprobarla con el sketch 01 y cambiar el flanco a FALLING solo después de observar la señal.

### Motor y mini L298N

- Motor a OUT1/OUT2.
- Fuente del motor a Vs/+12V y GND del driver, respetando el voltaje nominal del motor y de la placa.
- GPIO25 → ENA. Retirar el jumper ENA si la placa lo incorpora, para que el ESP32 pueda controlar el PWM.
- GPIO26 → IN1; GPIO33 → IN2.
- No alimentar el motor desde el pin 5V del ESP32.
- Verificar el regulador/jumper de 5 V de la variante concreta del L298N. No unir dos salidas de fuentes de 5 V.

### Servo SG90

- Señal: GPIO18.
- Rojo: fuente regulada externa de 5 V.
- Marrón/negro: GND.
- No alimentar el SG90 desde el pin 3V3 del ESP32.
- Usar una fuente de 5 V capaz de entregar la corriente de arranque del servo (recomendado 1 A o más para disponer de margen).
- Unir GND de ESP32, L298N, sensor y fuente del servo. Mantener la alimentación positiva del servo separada de la del motor.

## Requisitos de software

- Arduino IDE.
- Paquete de placas ESP32 de Espressif.
- Biblioteca **ESP32Servo** (Library Manager).
- Monitor Serial a 115200 baudios.
- Los sketches incluyen compatibilidad con Arduino-ESP32 2.x y 3.x para el PWM LEDC.

## Disco y medición de velocidad

El disco tiene 8 marcas por revolución, separadas 45°. El firmware cuenta un flanco por marca.

\[
RPM = \frac{60\,000\,000}{8\,\Delta t_{\mu s}}
\]

Donde \(\Delta t\) es el tiempo entre dos marcas consecutivas. La resolución temporal depende de la velocidad y de las ocho marcas instaladas.

## 01 — Adquisición de velocidad

Abrir \`01_adquisicion_velocidad/01_adquisicion_velocidad.ino\`.

Comandos por Serial:

- \`HELP\`: ayuda.
- \`M 0..255\`: PWM manual del motor.
- \`S 0..180\`: posición manual del servo.
- \`R 0..180\`: definir y ordenar el ángulo de liberación.
- \`STOP\`: motor apagado y servo en el ángulo de liberación.

La salida de datos es CSV con tiempo, pulsos, periodo, RPM, velocidad angular, PWM y ángulo del servo.

Primero girar el disco a mano y confirmar que una vuelta produce 8 pulsos. Ajustar la posición y el potenciómetro del sensor hasta detectar todas las marcas sin pulsos falsos.

## 02 — Frenado a lazo abierto

Abrir \`02_prueba_lazo_abierto/02_prueba_lazo_abierto.ino\`.

Comandos:

- \`R <angulo>\`: definir posición de liberación.
- \`S <angulo>\`: mover servo manualmente, solo en reposo.
- \`TEST <PWM> <RPM_objetivo> <angulo_freno> <tiempo_max_ms>\`
- \`ABORT\`: detener el motor y liberar el servo.

Ejemplo de sintaxis (no usar los valores sin calibrar): \`TEST 90 100 120 12000\`.

El ensayo acelera hasta la RPM objetivo, deshabilita ENA y aplica una posición fija al servo. Guarda filas CSV con las fases SPINUP y BRAKE. Esta prueba sirve como referencia de frenado convencional; no es ABS.

## 03 — Control ABS didáctico

Abrir \`03_control_abs/03_control_abs.ino\`.

Comandos:

- \`HELP\`: ayuda.
- \`ABS <PWM> <RPM_objetivo> <angulo_freno> <angulo_liberacion> <duracion_ms>\`
- \`THR <liberar_pct> <reaplicar_pct>\`: umbrales de deslizamiento, por defecto 20 y 10.
- \`R <angulo>\`: definir el ángulo de liberación.
- \`S <angulo>\`: mover el servo manualmente, solo en reposo.
- \`M <PWM>\`: PWM manual del motor, solo en reposo.
- \`STOP\` o \`ABORT\`: detener el motor y liberar el freno.

Ejemplo de sintaxis (solo después de calibrar el servo): \`ABS 100 100 120 90 15000\`.

Secuencia:

1. El servo queda en la posición de liberación.
2. El motor acelera con PWM fijo hasta alcanzar la RPM objetivo.
3. El firmware toma la RPM medida como referencia virtual.
4. El motor conserva el PWM durante la fase ABS para que el disco pueda recuperar velocidad al liberar el freno.
5. El servo alterna entre aplicar y liberar el freno según el deslizamiento estimado.
6. Al terminar, se apaga el motor y se libera el servo.

La salida CSV incluye tiempo, fase, RPM de referencia, RPM medida, deslizamiento estimado, PWM y ángulo del servo.

### Alcance y limitación del ABS

Este banco tiene un sensor de velocidad en el disco, pero no mide una velocidad independiente del vehículo o de un rodillo de referencia. Por eso el firmware implementa un **ABS didáctico con referencia virtual de RPM**, calculada al comenzar la frenada. El porcentaje calculado es una diferencia relativa respecto a esa referencia; no es el deslizamiento neumático-carretera de un vehículo real.

Para calcular el deslizamiento real se necesita medir también la velocidad lineal/vehicular de referencia mediante otro sensor, encoder o rodillo independiente. El motor que permanece con PWM constante durante la prueba es una forma de mantener una referencia de movimiento en este prototipo, no un modelo completo de la dinámica de un automóvil.

Los umbrales iniciales 20 % / 10 % son parámetros de demostración, no valores universales ni una calibración automotriz. Se pueden modificar con \`THR\`.

## Calibración obligatoria del SG90

1. Desconectar la varilla o zapata del servo.
2. Encender el sistema con el servo descargado.
3. En el sketch 01 o 03 probar posiciones pequeñas: \`S 90\`, \`S 95\`, \`S 100\`, etc.
4. Identificar el ángulo que deja el freno completamente liberado.
5. Identificar un ángulo de contacto que no fuerce el servo ni el mecanismo.
6. Configurar el ángulo de liberación con \`R <angulo>\`.
7. Ejecutar el ensayo con PWM bajo y duración corta.
8. No mantener el servo presionando contra un tope mecánico. El ángulo es una orden de posición, no una medición de fuerza o torque.

La dirección de aplicación depende de cómo esté montado el brazo del SG90; no asumir que un ángulo mayor siempre frena más.

## Procedimiento recomendado

1. Comprobar alimentación, tierras comunes y niveles eléctricos del DO.
2. Ejecutar el sketch 01 y validar ocho pulsos por vuelta.
3. Con el motor desconectado mecánicamente del freno, calibrar el SG90.
4. Ejecutar el sketch 01 con PWM bajo.
5. Realizar pruebas 02 de frenado convencional y guardar CSV.
6. Ejecutar 03 con PWM bajo, RPM alcanzable y umbrales conservadores.
7. Repetir variando una sola condición por ensayo.
8. Comparar las curvas de RPM y deslizamiento estimado entre frenado convencional y ABS.

## Seguridad

- Fijar la estructura y proteger el disco y la transmisión.
- Mantener manos, cabello y ropa lejos de partes móviles.
- Comenzar con PWM bajo.
- No bloquear el disco manualmente mientras el motor está energizado.
- Tener acceso a la alimentación para cortar el sistema ante vibración, calentamiento o ruido anormal.
- El control es experimental y no debe utilizarse en un vehículo real.
