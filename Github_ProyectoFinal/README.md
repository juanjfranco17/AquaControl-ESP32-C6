# AquaControl — ESP32-C6

Sistema de instrumentación y control automático del nivel de agua. Universidad Nacional de Colombia, sede Manizales · Instrumentación Electrónica · 2026-2.

**Integrantes:** Cristian David Trujillo Rodas, María José López y Juan Jacobo Franco Ocampo.

## Contexto y objetivo
Controlar el nivel de agua de un tanque mediante dos bombas y supervisión local desde un navegador. Medir nivel sin contacto, temperatura y humedad; compensar la velocidad del sonido con temperatura y proteger los actuadores.

![Montaje hidráulico](docs/imagenes/montaje_hidraulico.png)

## Especificaciones
| Elemento | Conexión / función |
|---|---|
| SHT3X | 3,3 V; SDA GPIO0, SCL GPIO1; temperatura y humedad |
| HC-SR04 | 5 V; TRIG GPIO2; ECHO GPIO3 mediante divisor 10 kΩ / 18 kΩ |
| Llenado (bomba 2) | GPIO22, IRLZ44N |
| Drenaje (bomba 1) | GPIO23, IRLZ44N |
| LED integrado | GPIO8 |
| Alimentación | USB-C 5 V y dos AA de 3 V para bombas; GND común |

HC-SR04 instalado sobre el tanque, orientado hacia el agua. SHT3X mide el aire y debe mantenerse protegido de salpicaduras. Variante exacta del SHT3X y precisión nominal pendientes de confirmar. El filtrado ultrasónico y los intervalos de actualización están definidos en el firmware.

## Esquemático y montaje
![Esquemático](docs/imagenes/esquematico.png)

![Baquela](docs/imagenes/baquela.png)

Plano de referencia: verificar valores y soldaduras inferiores. Cada bomba se conecta entre +3 V y drenador; fuente a GND, compuerta mediante 220 Ω, pull-down 100 kΩ y diodo 1N5822 con cátodo a +3 V. No unir los positivos de las fuentes.

## Modelo y control
- Velocidad del sonido: v = 331,3 + 0,606 T (m/s).
- Distancia: d = v × ToF / 20000 (cm, ToF en µs).
- Nivel: h = 23 − d (cm); porcentaje = 100 h / 18.
- Objetivo seleccionable: 3,5–18 cm; márgenes efectivos: 4–17,5 cm.
- Histéresis: ±0,5 cm. Límite continuo de bombeo: 60 s.
- Reactivación manual desde dashboard tras alerta de tiempo; revisar agua, temperatura de bombas y mangueras antes de reactivar. No sustituye protección física.

## Instalación
Con ESP-IDF 5.2.6 configurado, abrir la raíz del repositorio en VS Code y ejecutar:

```bash
idf.py set-target esp32c6
idf.py build
idf.py flash monitor
```

Conectar a la red AquaControl-C6 (clave definida en el firmware) y abrir http://192.168.4.1. El HTML está embebido y no necesita internet. Cambiar la clave de demostración antes de otros usos.

## Dashboard y API
`GET /api/status`, `POST /api/target`, `POST /api/auto`, `POST /api/stop`, `POST /api/restart`. Interfaz con nivel, porcentaje, temperatura, humedad, distancia, velocidad del sonido, tiempo de vuelo y estados de actuadores.

## Resultados experimentales
Ocho mediciones frente a regla: seis de subida y dos de regreso. Error absoluto medio 3,10 mm; máximo 5,80 mm; RMSE 3,47 mm; error relativo absoluto medio 2,65 %. No equivalen a una certificación de precisión.

![Resultados](docs/resultados/grafica.png)

[Datos CSV](docs/resultados/mediciones.csv) · [Presentación](docs/presentacion.pptx) · [Videos](docs/videos/README.md)

## Estado y limitaciones
Firmware de la última versión compartida, sin nueva compilación ni prueba física en este entorno. Archivos CMake y dependencia LED reconstruidos para organizar el proyecto. Pendientes: videos, captura real del dashboard, identificación exacta del sensor, comprobación de conexiones y validación de seguridad hidráulica. Revisar consentimiento de integrantes antes de publicar fotografías y presentación.
