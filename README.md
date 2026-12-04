# Proyecto Grupal 2 — Firmware de adquisición, frenado y ABS

Firmware para **NodeMCU ESP-32S V1.1**, sensor infrarrojo AD33838, driver **MX1508**, motor DC N20 y servomotor SG90.

Los tres sketches son independientes. Abre en Arduino IDE el archivo `.ino` de la etapa que quieras probar.

## Estructura

- `01_adquisicion_velocidad/`: diagnóstico del sensor, medición de RPM y control manual del motor/servo.
- `02_prueba_lazo_abierto/`: ensayo de frenado convencional sin modulación ABS.
- `03_control_abs/`: demostración ABS didáctica con modulación automática del servo.

## Hardware y pines

| Función | Pin NodeMCU ESP-32S |
|---|---:|
| AD33838 DO | GPIO 27 |
| MX1508 IN1 (PWM del motor A) | GPIO 26 |
| MX1508 IN2 (dirección del motor A) | GPIO 25 |
| SG90 señal | GPIO 14 |

GPIO14 se utiliza para la señal del servo SG90; está en el mismo lado de la placa que GPIO27 en el modelo de NodeMCU ESP-32S utilizado.

### Sensor AD33838

- VCC: 3.3 V.
- GND: GND común.
- DO: GPIO 27.
- El sketch cuenta el flanco RISING y considera ocho marcas por revolución.
- Verifica que el nivel HIGH de DO no supere 3.3 V antes de conectarlo al ESP32. Nunca apliques 5 V directamente a un GPIO.
- El firmware configura el pin como INPUT. Si la salida de tu módulo requiere pull-up externo, utiliza una resistencia de 4.7 kΩ a 3.3 V y confirma el nivel con multímetro.

### Driver MX1508 y motor N20

Este proyecto utiliza el módulo rojo MX1508 de dos canales, no el L298N tradicional. **No tiene una entrada ENA**: la velocidad se controla aplicando PWM a una de las entradas del puente H.

Usamos el canal A:

| MX1508 | Conexión |
|---|---|
| IN1 | GPIO 26 (PWM) |
| IN2 | GPIO 25 |
| MOTOR-A | Los dos terminales del motor N20 |
| + | Positivo de la fuente del motor |
| - | Negativo de la fuente / GND común |

Funcionamiento utilizado por el firmware:

| IN1 | IN2 | Resultado |
|---|---|---|
| PWM | LOW | Giro en un sentido y control de velocidad |
| LOW | LOW | Rueda libre (coast) |
| LOW | HIGH | Giro en sentido contrario |
| HIGH | HIGH | Frenado eléctrico del motor |

El firmware mantiene IN2 en LOW y aplica PWM a IN1. Cuando ordena PWM 0, el motor queda en rueda libre. El frenado mecánico del disco se realiza con el SG90.

**Alimentación del motor:**

- El MX1508 se especifica normalmente para aproximadamente 2–9.6 V; 10 V es un límite absoluto indicado en documentación del circuito integrado.
- La fuente de 9 V está cerca del extremo superior. Antes de conectarla, mide su salida con multímetro y confirma que no exceda el rango del módulo. Algunas fuentes no reguladas pueden entregar más de su valor nominal sin carga.
- No conectes la fuente de 12 V al MX1508.
- El negativo de la fuente del motor debe compartir GND con el MX1508 y la ESP32.
- No alimentes el motor desde la ESP32 ni desde el módulo HW-131.
- Comienza con PWM bajo, disco protegido y rueda levantada. Evita bloquear el eje: la corriente de arranque o de bloqueo puede superar la capacidad del driver.

### Servo SG90

- Señal naranja: GPIO 14.
- Rojo: fuente regulada externa de 5 V.
- Marrón/negro: GND.
- Une el GND de la fuente de 5 V con GND de ESP32 y MX1508.
- No alimentes el servo desde el pin 3V3 ni desde un GPIO.
- Calibra los ángulos sin conectar la zapata o varilla y evita forzar el servo contra topes mecánicos.

## Requisitos de software

- Arduino IDE.
- Paquete de placas ESP32 de Espressif.
- Biblioteca **ESP32Servo** (instalable desde Library Manager).
- Monitor Serial a 115200 baudios.
- Los sketches incluyen compatibilidad con Arduino-ESP32 2.x y 3.x para PWM LEDC.

## Disco y medición de velocidad

El disco tiene ocho marcas por revolución, separadas 45°. El firmware cuenta un flanco por marca.

\[
RPM = \frac{60\,000\,000}{8\,\Delta t_{\mu s}}
\]

\(\Delta t\) es el tiempo entre dos marcas consecutivas.

## 01 — Adquisición de velocidad

Archivo: `01_adquisicion_velocidad/01_adquisicion_velocidad.ino`

Comandos por Serial:

- `HELP`: ayuda.
- `M 0..255`: PWM manual del motor.
- `S 0..180`: posición manual del servo.
- `R 0..180`: definir y ordenar el ángulo de liberación.
- `STOP`: motor apagado y servo en el ángulo de liberación.

La salida CSV contiene tiempo, pulsos, periodo, RPM, velocidad angular, PWM y ángulo del servo.

Primero gira el disco a mano y confirma que una vuelta produce ocho pulsos. Ajusta la posición y el potenciómetro del sensor para detectar todas las marcas sin pulsos falsos.

## 02 — Frenado a lazo abierto

Archivo: `02_prueba_lazo_abierto/02_prueba_lazo_abierto.ino`

**Modo automático habilitado:** al encender o reiniciar la ESP32, el programa espera 5 segundos y ejecuta una sola prueba automáticamente. El motor gira durante 7 segundos con PWM 255 (100 %) y el servo permanece a 90° (freno liberado). Al cumplirse los 7 segundos, el PWM del motor pasa a 0 y el servo aplica el freno a 120°. El frenado se registra hasta que la velocidad baja a 5 RPM o menos, con un máximo de 6000 ms; al finalizar, el servo vuelve a 90°. El monitor serial muestra el estado y los datos; no es necesario escribir comandos. La prueba automática no se repite hasta reiniciar la placa.

Comandos:

- `HELP`
- `R <angulo>`: definir posición de liberación.
- `S <angulo>`: mover servo manualmente, solo en reposo.
- `TEST <PWM> <RPM_objetivo> <angulo_freno> <tiempo_max_ms>`
- `ABORT`: detener el motor y liberar el servo.

Ejemplo de sintaxis (no usar valores sin calibrar): `TEST 90 100 120 12000`.

En el modo automático, el ensayo utiliza una fase de giro temporizada de 7 segundos. En los ensayos manuales iniciados con `TEST`, conserva el comportamiento de aceleración hasta la RPM objetivo. En ambos casos pone IN1 e IN2 en LOW para dejar el motor en rueda libre y aplica una posición fija al servo. Registra las fases SPINUP y BRAKE. Esta prueba es la referencia de frenado convencional; no es ABS.

## 03 — Control ABS didáctico

Archivo: `03_control_abs/03_control_abs.ino`

**Modo automático habilitado:** al encender o reiniciar la ESP32, el programa espera 5 segundos y ejecuta una prueba ABS automáticamente. La configuración inicial es PWM 255 (100 %), objetivo 20 RPM, aplicación a 120°, liberación a 90° y duración de 10000 ms. El monitor serial muestra el estado y los datos; no es necesario escribir comandos. La prueba automática no se repite hasta reiniciar la placa.

Comandos:

- `HELP`
- `ABS <PWM> <RPM_objetivo> <angulo_freno> <angulo_liberacion> <duracion_ms>`
- `THR <liberar_pct> <reaplicar_pct>`: umbrales de deslizamiento; por defecto 20 y 10.
- `R <angulo>`: definir el ángulo de liberación.
- `S <angulo>`: mover servo manualmente, solo en reposo.
- `M <PWM>`: PWM manual del motor, solo en reposo.
- `STOP` o `ABORT`: detener el motor y liberar el freno.

Ejemplo de sintaxis (solo después de calibrar el servo): `ABS 100 100 120 90 15000`.

Secuencia:

1. El servo queda en posición de liberación.
2. El motor acelera con PWM fijo hasta alcanzar la RPM objetivo.
3. El firmware toma la RPM medida como referencia virtual.
4. El motor conserva el PWM durante la modulación para permitir que el disco recupere velocidad al liberar el freno.
5. El servo alterna entre aplicar y liberar el freno según el deslizamiento estimado.
6. Al terminar, se apaga el motor y se libera el servo.

La salida CSV incluye tiempo, fase, RPM de referencia, RPM medida, deslizamiento estimado, PWM y ángulo del servo.

### Alcance y limitación del ABS

El banco tiene un sensor de velocidad en el disco, pero no mide una velocidad independiente del vehículo o de un rodillo de referencia. Por eso el firmware implementa un **ABS didáctico con referencia virtual de RPM**, calculada al comenzar la frenada. El porcentaje calculado es una diferencia relativa respecto a esa referencia; no es el deslizamiento neumático-carretera de un vehículo real.

Para calcular el deslizamiento real se necesita medir también la velocidad lineal/vehicular de referencia mediante otro sensor, encoder o rodillo independiente. Los umbrales iniciales 20 % / 10 % son parámetros de demostración, no valores universales ni una calibración automotriz. Se pueden modificar con `THR`.

## Calibración del SG90

En el montaje actual, el usuario confirmó que 90° corresponde a la posición inicial/liberada y que 120° aplica el freno correctamente sin forzar el mecanismo. Por ello, los dos sketches automáticos utilizan esos ángulos.

1. Desconecta la varilla o zapata del servo.
2. Enciende el sistema con el servo descargado.
3. En el sketch 01 o 03 prueba posiciones pequeñas con `S 90`, `S 95`, `S 100`, etc.
4. Identifica el ángulo que deja el freno completamente liberado.
5. Identifica un ángulo de contacto que no fuerce el servo ni el mecanismo.
6. Configura el ángulo de liberación con `R <angulo>`.
7. Ejecuta el ensayo con PWM bajo y duración corta.
8. No mantengas el servo presionando contra un tope mecánico. El ángulo es una orden de posición, no una medición de fuerza o torque.

La dirección de aplicación depende del montaje del brazo del SG90; no asumas que un ángulo mayor siempre frena más.

## Procedimiento recomendado

1. Comprobar alimentación, tierras comunes y nivel lógico de DO.
2. Ejecutar el sketch 01 y validar ocho pulsos por vuelta.
3. Con el motor desconectado mecánicamente del freno, calibrar el SG90.
4. Ejecutar el sketch 01 con PWM bajo y comprobar el sentido de giro.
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
