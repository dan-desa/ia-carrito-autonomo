# Carro Autónomo con Raspberry Pi

Proyecto de inteligencia artificial aplicada a robótica. Consiste en un carro capaz de desplazarse de forma autónoma sobre una carretera marcada en el suelo, detectar señales mediante marcadores visuales y transmitir en tiempo real lo que ve su cámara a través de WiFi.

---

## ¿Qué hace el carro?

- Sigue una línea amarilla marcada en el suelo usando una red neuronal
- Detecta señales de intersección y STOP mediante marcadores ArUco (QR visuales)
- Se detiene automáticamente si detecta un obstáculo con los sensores
- Transmite el video de la cámara en vivo vía WiFi a cualquier navegador
- Se controla a sí mismo: avanza, retrocede, gira a la izquierda y a la derecha
- Detección de semáforos (requería clasificación de colores en condiciones variables de luz)
- Conducción autónoma completa en todos los escenarios de la pista

---

## Hardware utilizado

| Componente | Función |
|---|---|
| Raspberry Pi | Cerebro del sistema — corre todo el software |
| Cámara Raspberry Pi | Captura las imágenes del entorno |
| Arduino | Controla los motores a partir de comandos seriales |
| 3 sensores ultrasónicos | Miden distancia al frente, izquierda y derecha |
| Motores DC | Mueven el carro |

---

## Archivo principal: `carro_stream.py`

Todo el sistema corre desde un solo archivo. Al iniciarse, lanza cuatro procesos en paralelo:

| Hilo | Responsabilidad |
|---|---|
| Cámara | Captura frames, detecta línea y marcadores, anota la imagen |
| Sensores | Lee los tres sensores ultrasónicos continuamente |
| Control | Toma decisiones de movimiento según el estado del carro |
| Flask | Sirve el stream de video y el panel de estado por WiFi |

---

## Librerías utilizadas

**`opencv-python` (`cv2`)**
Visión por computadora. Se usa para detectar la línea amarilla del suelo (filtro de color HSV) y leer los marcadores ArUco.

**`picamera2`**
Interfaz para controlar la cámara oficial de la Raspberry Pi. Configura la resolución y captura los frames.

**`flask`**
Framework web ligero. Levanta un servidor HTTP en el puerto 5000 para transmitir el video y los datos del carro por WiFi.

**`pyserial` (`serial`)**
Comunicación serial con el Arduino. La Raspberry Pi le envía las velocidades de cada motor como texto: `35,35` para avanzar, `0,0` para detenerse.

**`RPi.GPIO`**
Control de los pines GPIO de la Raspberry Pi. Se usa para activar y leer los sensores ultrasónicos.

**`numpy`**
Manejo eficiente de los datos de imagen como matrices numéricas.

**`threading`, `time`, `math`**
Librería estándar de Python. Permiten correr los cuatro hilos en paralelo, medir tiempos y calcular la red neuronal.

---

## Configuración principal

```python
CAM_W, CAM_H  = 640, 480       # Resolución de la cámara
PUERTO_SERIAL = '/dev/ttyAMA0' # Puerto del Arduino
VEL_BASE      = 35             # Velocidad al seguir la línea (35%)
VEL_GIRO      = 100            # Velocidad al girar en intersecciones (100%)
DIST_CHOQUE   = 3.0            # Distancia mínima antes de detenerse (cm)
STOP_SECS     = 3.0            # Tiempo de pausa ante señal STOP
```

Los colores de la línea se definen en espacio HSV para ser más estables ante cambios de iluminación:

```python
COLOR_BAJO = np.array([15,  80,  80])  # Amarillo oscuro
COLOR_ALTO = np.array([40, 255, 255])  # Amarillo claro
```

---

## Red neuronal (MLP 3→10→2)

El carro no usa reglas fijas para seguir la línea — usa una red neuronal entrenada previamente. Los pesos están guardados directamente en el código como constantes.

**Entradas (3 valores):**
- Posición horizontal de la línea (normalizada de -1 a 1)
- Posición vertical dentro del campo visual
- Confianza de la detección (qué tan clara está la línea)

**Salidas (2 valores):**
- Velocidad motor izquierdo
- Velocidad motor derecho

La función de activación es `tanh`, que produce valores entre -1 y 1, reescalados luego a la velocidad base del 35%.

---

## Detección de señales (ArUco)

Se usan marcadores ArUco del diccionario `DICT_4X4_50`. Cada ID representa una señal distinta:

| ID | Señal | Acción |
|---|---|---|
| 0 | Intersección en cruz | Seguir al frente |
| 1 | Intersección en T | Girar a la derecha |
| 2 | Esquina derecha | Girar a la derecha |
| 3 | Intersección L | Girar a la derecha |
| 4 | Esquina izquierda | Girar a la izquierda |
| 5 | Intersección L invertida | Girar a la izquierda |
| 6 | STOP | Detenerse 3 segundos |

El comando no se ejecuta al instante — se guarda en cola y se ejecuta cuando el carro llega a la intersección y pierde la línea.

---

## Lógica de control (prioridades)

El hilo de control revisa el estado en este orden:

```
1. ¿Hay obstáculo muy cerca?  →  Detenerse (prioridad máxima)
2. ¿Hay línea visible?        →  Seguirla con la red neuronal
3. ¿Hay comando en cola?      →  Ejecutar giro o STOP
4. Sin línea y sin comando    →  Retroceder y oscilar buscando la línea
```

---

## Stream de video

Al iniciar el sistema se muestra en consola la dirección para ver el stream:

```
Stream: http://<IP-de-la-Raspberry>:5000
```

Abriendo esa dirección en cualquier navegador de la misma red WiFi se puede ver en tiempo real lo que capta la cámara, con la línea resaltada, los marcadores identificados y el estado del carro.

---

## Diagrama de flujo

Ver [`diagrama-flujo.md`](./diagrama-flujo.md) para el diagrama del sistema en formato Mermaid.

---

## Ejecutar

```bash
python3 carro_stream.py
```

Requiere correr en la Raspberry Pi con el Arduino conectado y la cámara activa.
