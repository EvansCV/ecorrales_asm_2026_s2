# Proyecto Grupal 2 - Firmware inicial

## Hardware
- ESP32 DevKit V1
- Sensor infrarrojo KY-033
- Driver L298N
- Motor DC
- Servomotor MG90S
- Disco con 8 marcas separadas 45 grados

## Pines propuestos

| Funcion | ESP32 |
|---|---:|
| KY-033 DO | GPIO 27 |
| L298N ENA (PWM) | GPIO 25 |
| L298N IN1 | GPIO 26 |
| L298N IN2 | GPIO 33 |
| MG90S señal | GPIO 18 |

KY-033 VCC -> 3V3; GND -> GND.
L298N OUT1/OUT2 -> motor.
L298N Vs/+12V -> fuente del motor adecuada a su placa y motor.
MG90S rojo -> fuente regulada externa de 5 V; marron -> GND; señal -> GPIO18.
Unir GND de ESP32, L298N y fuente del servo.

## Alimentacion y seguridad

- No alimentar el MG90S desde 3V3 del ESP32.
- Usar fuente externa regulada de 5 V para el servo, con capacidad suficiente (recomendado al menos 1 A).
- Mantener la alimentacion del motor separada de la del ESP32.
- Todas las tierras deben compartir referencia.
- Retirar el jumper ENA del L298N para usar PWM en GPIO25.
- Verificar el jumper/regulador de 5 V del L298N segun la variante de la placa. No conectar dos fuentes de 5 V a la misma linea.
- Fijar el disco, proteger partes moviles y mantener manos/ropa lejos del disco.
- Probar primero el servo sin la zapata conectada. No forzar topes mecanicos.
- Empezar con PWM bajo y subir gradualmente.
- El firmware deshabilita ENA al comenzar el frenado; esto corta el accionamiento del puente y deja el motor en rueda libre. No es una desconexion galvanica de la fuente del motor.

## Libreria Arduino

Instalar `ESP32Servo` desde el Library Manager.
Seleccionar una placa ESP32 Dev Module / ESP32 DevKit V1.
Monitor Serial: 115200 baudios.
Los sketches contemplan Arduino-ESP32 2.x y 3.x para el PWM LEDC.

## Sketch 01: adquisicion

Abrir `01_adquisicion_velocidad/01_adquisicion_velocidad.ino`.

Comandos:
- `M 0..255`: comando PWM al motor.
- `S 0..180`: mover servo.
- `R 0..180`: definir el angulo de liberacion.
- `STOP`: PWM=0 y servo al angulo de liberacion definido en el sketch.

Primero girar el disco a mano con el motor apagado. Una vuelta completa debe producir 8 pulsos. Si no cuenta correctamente, cambiar `FALLING` por `RISING` en `attachInterrupt`, revisar alineacion y ajustar el potenciometro del KY-033.

## Sketch 02: prueba a lazo abierto

Abrir `02_prueba_lazo_abierto/02_prueba_lazo_abierto.ino`.

Comandos:
- `R <angulo>`: establece el angulo de liberacion.
- `S <angulo>`: posicion manual del servo, solo en reposo.
- `TEST <PWM> <RPM_objetivo> <angulo_freno> <tiempo_max_ms>`
- `ABORT`: aborta, deshabilita el motor y libera el servo.

Ejemplo solo ilustrativo: `TEST 90 400 110 12000`.

La prueba acelera hasta alcanzar la RPM objetivo, deshabilita ENA y aplica un escalon de posicion al servo. Registra filas CSV con fase SPINUP y BRAKE.

## Calibracion obligatoria del MG90S

1. Desconectar la zapata o varilla de freno del brazo del servo.
2. Encender con el servo descargado.
3. Usar `S 90`, `S 95`, `S 100`, etc., en incrementos pequenos para identificar el recorrido.
4. Definir el angulo que deja la zapata completamente liberada mediante `R <angulo>`.
5. Identificar un angulo de contacto que no fuerce el servo ni bloquee mecanicamente el mecanismo.
6. Conectar la zapata y verificar que el servo no llega a un tope. No mantener el servo presionando contra un tope.
7. Empezar con diferencias angulares pequenas y comprobar que el disco desacelera sin vibraciones ni desprendimiento.

El angulo no es una medicion de fuerza o torque. Es una variable de mando; la fuerza real depende de la geometria, el brazo, la zapata y la friccion.

## Procedimiento de pruebas

1. Verificar 8 pulsos por revolucion girando el disco a mano.
2. Ejecutar sketch 01 con PWM bajo y comprobar la adquisicion de RPM.
3. Registrar giro libre con el freno liberado.
4. Calibrar la posicion de liberacion y de frenado del MG90S.
5. Ejecutar sketch 02 con una velocidad objetivo alcanzable y PWM moderado.
6. Repetir manteniendo constantes PWM y RPM inicial objetivo, cambiando solo el angulo de frenado.
7. Guardar la salida serial de cada ensayo como CSV y documentar condiciones iniciales.

La primera medicion debe servir para validar el sensor y la repetibilidad; no usarla aun como identificacion definitiva del modelo.
