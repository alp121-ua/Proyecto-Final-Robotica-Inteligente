# Navegación autónoma guiada por lenguaje natural y evitación de peatones

[![ROS 2](https://img.shields.io/badge/ROS2-Jazzy%20Jalisco-blue)](https://docs.ros.org/en/jazzy/index.html)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)](https://gazebosim.org/)
[![Nav2](https://img.shields.io/badge/Nav2-AMCL%20%2B%20MPPI-green)](https://docs.nav2.org/)
[![YOLOv8](https://img.shields.io/badge/PyTorch-YOLOv8-red)](https://docs.ultralytics.com/)
[![Ollama](https://img.shields.io/badge/LLM-qwen2.5%3A3b-lightgrey)](https://ollama.com/)

Proyecto final (Práctica II, opción 5: propuesta libre) de **Robótica Inteligente**, curso 2026/2027, Grado en Ingeniería en Inteligencia Artificial, Universidad de Alicante.

Un TurtleBot 4 simulado en Gazebo Harmonic trabaja en un almacén con operarios caminando por los pasillos. Recibe órdenes en lenguaje natural ("pásate por donde se descarga la mercancía y luego vuelve a cargar"), que interpreta un LLM local verificado por un parser de reglas, y navega con Nav2 (AMCL + Navfn + MPPI). La cámara OAK-D detecta a las personas con YOLOv8: el robot las rodea si hay hueco y, si no lo hay, frena, se para y espera a que se libere el paso.

## Índice

1. [Inicio rápido](#inicio-rápido)
2. [Instalación](#instalación-una-vez)
3. [Ejecución: dos terminales](#ejecución-dos-terminales)
4. [Reproducir los experimentos](#reproducir-los-experimentos)
5. [Arquitectura](#arquitectura)
6. [Comportamiento ante personas](#comportamiento-ante-personas)
7. [Resultados](#resultados)
8. [Escenarios y lugares](#escenarios-y-lugares)
9. [Tests](#tests)
10. [Problemas conocidos](#problemas-conocidos)
11. [Estructura del repositorio](#estructura-del-repositorio)

## Inicio rápido

```bash
# Anfitrión: clonar en el workspace montado en el contenedor e instalar (una vez)
cd ~/ros2_ws/src
git clone https://github.com/alp121-ua/Proyecto-Final-Robotica-Inteligente.git robotica_inteligente
docker start robotica_inteligente_grado
docker exec -u root robotica_inteligente_grado \
    bash /home/developer/ros2_ws/src/robotica_inteligente/scripts/instalar_dependencias.sh

# Terminal 1 (contenedor): simulación, Nav2, RViz y YOLOv8
ros2 launch robotica_inteligente demo.launch.py

# Terminal 2 (contenedor): órdenes en lenguaje natural
ros2 run robotica_inteligente nli_parser_node
```

## Instalación (una vez)

Todo se ejecuta dentro del contenedor Docker de la asignatura (`robotica_inteligente_grado`, ROS 2 Jazzy, Gazebo Harmonic, TurtleBot 4). La carpeta `~/ros2_ws` del anfitrión está montada en `/home/developer/ros2_ws` del contenedor, así que el repositorio se clona en `~/ros2_ws/src` del anfitrión con el nombre `robotica_inteligente`.

```bash
# En el anfitrión
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/alp121-ua/Proyecto-Final-Robotica-Inteligente.git robotica_inteligente
xhost +local:docker
docker start robotica_inteligente_grado
docker exec -u root robotica_inteligente_grado \
    bash /home/developer/ros2_ws/src/robotica_inteligente/scripts/instalar_dependencias.sh
```

`scripts/instalar_dependencias.sh` hace cuatro cosas y se puede repetir sin problema:

1. Instala YOLOv8 (`ultralytics`) para el usuario `developer` con `numpy<2`, para no romper el numpy de ROS.
2. Quita el `setuptools` que arrastra pip, porque rompe `colcon build --symlink-install`.
3. Instala Ollama y descarga el modelo `qwen2.5:3b` (unos 2 GB).
4. Compila el paquete.

Otro modelo: `docker exec -u root -e MODELO=qwen2.5:1.5b ...` (más rápido y menos preciso; luego `-p llm_model:=qwen2.5:1.5b` al lanzar el nodo de órdenes).

La primera ejecución necesita internet: Gazebo descarga de Fuel los modelos del almacén y la animación de los peatones, y YOLOv8 descarga sus pesos (`yolov8n.pt`).

Tras cambiar `setup.py` o añadir ficheros hay que recompilar:

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select robotica_inteligente && source install/setup.bash
```

## Ejecución: dos terminales

Cada terminal se abre dentro del contenedor con `docker exec -it --user developer robotica_inteligente_grado bash` (el `.bashrc` ya hace el `source`).

| Terminal | Comando | Qué hace |
|---|---|---|
| 1 | `ros2 launch robotica_inteligente demo.launch.py` | Gazebo con el escenario 3, robot, AMCL, Nav2, base de carga, RViz, YOLOv8 y registro de métricas |
| 2 | `ros2 run robotica_inteligente nli_parser_node` | Órdenes en lenguaje natural. Arranca Ollama si hace falta y avisa con "LLM listo" cuando el modelo está cargado; hasta entonces usa reglas |
| 2 | `ros2 run robotica_inteligente experimentos` | Experimento de evasión (ver [Reproducir los experimentos](#reproducir-los-experimentos)). No usarlo a la vez que el nodo de órdenes: los dos mandarían metas a Nav2 |

Esperar a que RViz muestre el mapa y el robot antes de dar órdenes.

Argumentos de la terminal 1:

| Argumento | Uso |
|---|---|
| `gui:=false` | Sin ventana de Gazebo; todo se ve en RViz. Menos carga para la GPU, recomendado para los experimentos |
| `rtf:=0.5` | Simulación al 50 % del tiempo real. Si el PC no da abasto, los mensajes llegan con retraso, AMCL pierde al robot y Nav2 falla con `Extrapolation Error` o `Timed out`. Con `gui:=false` conviene usarlo |
| `escenario:=escenario1\|escenario2\|warehouse` | Otro mundo (por defecto `escenario3`) |
| `people_layer:=false` | Sin medidas para personas |
| `rviz:=false` | Sin RViz |

`demo.launch.py` agrupa `simulation_nav2.launch.py` (simulación, Nav2 y RViz) y `dynamic_perception.launch.py` (YOLOv8 y métricas), que se pueden seguir lanzando por separado en dos terminales. `simulation_nav2.launch.py` acepta además `dock_layer:=false`, `nav_delay:=12.0` (si Gazebo tarda en arrancar) y `render_engine:=ogre` (no recomendado: Ogre 1 se cuelga con los peatones animados).

### Órdenes de ejemplo

```
robot> lugares
robot> ve al pasillo central
robot> pásate por la zona de carga, luego por la cafetería y vuelve a cargar
robot> ve al sitio donde los operarios se toman el café
robot> dónde estás
robot> para
robot> llévame al fondo del almacén con cuidado con los operarios
robot> tengo poca batería
```

También desde otro proceso: `ros2 topic pub --once /nli/command std_msgs/msg/String "{data: 've a la cafeteria'}"`. Sin LLM: `ros2 run robotica_inteligente nli_parser_node --ros-args -p llm:=false`. Sin lenguaje natural: `ros2 run robotica_inteligente go_to pasillo_central zona_carga inicio`.

En la terminal de órdenes se ve lo que hace el robot: "Persona cerca: reduzco la velocidad", "Persona justo delante: me paro", "Camino bloqueado: espero a que se libere (intento 2/30)", "Paso libre: continúo". En RViz se ven los lugares, la ruta de cada orden, las personas detectadas con sus posiciones futuras, las zonas de frenado y parada y la imagen de YOLO.

## Reproducir los experimentos

Con la terminal 1 en marcha (para los experimentos, mejor `ros2 launch robotica_inteligente demo.launch.py gui:=false rtf:=0.5`), cada experimento es un único comando en la terminal 2. Los resultados se guardan en `~/ros2_ws/metricas/`.

**Evasión de peatones:**

```bash
ros2 run robotica_inteligente experimentos                          # 2 repeticiones por condición, cerca de una hora
ros2 run robotica_inteligente experimentos --ros-args -p repeticiones:=1   # unos 30 minutos
```

Recorre la ruta inicio → pasillo central → zona de carga → pasillo de arriba → inicio (`config/experimentos.yaml`) en dos condiciones, con los mismos peatones: `con_deteccion` (YOLO, capa de personas y zonas de frenado y parada) y `solo_lidar` (las personas son obstáculos más para el LiDAR). Las condiciones se cambian en caliente, con parámetros dinámicos, sin relanzar nada. El script espera solo a que Nav2, AMCL y YOLO estén listos, así que se puede lanzar justo después de la terminal 1. Guarda `experimento_<fecha>.md` (tabla resumen) y `experimento_<fecha>.csv` (una fila por tramo; columnas explicadas en [`resultados/README.md`](resultados/README.md)).

Es robusto ante incidentes: si un tramo falla o el robot choca 6 veces en un mismo tramo, guarda la posición real del robot (Gazebo) junto a la de AMCL, coloca el robot en el destino de ese tramo y sigue. El tramo cuenta como fallo y aparece en la columna *Recolocaciones*. Al acabar cada tramo también compara AMCL con la posición real y, si se ha desviado más de 0.5 m, lo corrige antes del siguiente.

**Lenguaje natural** (no necesita la simulación):

```bash
ros2 run robotica_inteligente nli_eval --llm --salida ~/ros2_ws/metricas
```

Interpreta las 56 órdenes de `config/nli_eval.yaml` con reglas, con el LLM solo y con LLM + reglas, y guarda en `evaluacion_lenguaje_<fecha>.md` el acierto de cada método, el acierto en paráfrasis, el tiempo por orden y los fallos. Sin `--llm`, evalúa solo las reglas.

## Arquitectura

Un paquete `ament_python` (`robotica_inteligente`) con cinco nodos propios sobre la pila del TurtleBot 4 y Nav2. Solo se usan interfaces estándar (`std_msgs`, `geometry_msgs`, `sensor_msgs`, `visualization_msgs`, `nav2_msgs`, `irobot_create_msgs`, `lifecycle_msgs`, `rcl_interfaces`).

```mermaid
flowchart LR
    U([Operador]) -- "texto o /nli/command" --> NLI[nli_parser_node]
    NLI -- "HTTP /api/chat" --> OLL[(Ollama<br/>qwen2.5:3b)]
    SEM[[semantic_map.yaml]] --> NLI
    NLI -- "acción NavigateToPose" --> BT
    NLI -- "acciones Undock / Dock" --> CR[Create 3]
    NLI -- "/nli/lugares, /nli/plan" --> RV[RViz2]
    NLI -- "srv SetParameters" --> NAV2

    CAM[OAK-D<br/>rgb + depth] --> DET[dynamic_obstacle_node<br/>YOLOv8 + tracking]
    DET -- "/people/cloud" --> NAV2
    DET -- "/people/poses, /people/markers,<br/>/people/debug_image" --> RV
    DOCK[dock_obstacle_node] -- "/dock/cloud" --> NAV2

    subgraph NAV2 [Nav2]
      BT[bt_navigator<br/>bt_esperar_personas.xml] --> PL[planner Navfn]
      BT --> CT[controller MPPI]
      CM[collision_monitor<br/>PeopleSlowdown / PeopleStop]
      CC[costmaps<br/>people_layer, dock_layer]
    end
    CM -- "/collision_monitor_state" --> NLI
    CT -- cmd_vel --> CM
    CM -- cmd_vel --> ROB[TurtleBot 4<br/>Gazebo Harmonic]
    ROB -- "/scan, /odom, /hazard_detection" --> NAV2
    AMCL[AMCL] -- "TF map→odom" --> NAV2
```

### Nodos propios

| Nodo | Entradas | Salidas | Función |
|---|---|---|---|
| `nli_parser_node` | Terminal, `/nli/command` (`String`), `dock_status`, `collision_monitor_state` | Acción `navigate_to_pose`; acciones `undock` y `dock`; `/nli/lugares` y `/nli/plan` (`MarkerArray`); `/nli/feedback` (`String` JSON); servicio `set_parameters` de costmaps y collision monitor | Interpreta la orden (LLM + reglas), encadena destinos, desacopla y acopla a la base, informa de lo que hace el robot y vuelve a activar las medidas para personas si alguien las ha apagado |
| `dynamic_obstacle_node` | `/oakd/rgb/preview/image_raw`, `/oakd/rgb/preview/depth`, `/oakd/rgb/preview/camera_info`, TF | `/people/cloud` (`PointCloud2`), `/people/poses` (`PoseArray`), `/people/markers`, `/people/debug_image` | YOLOv8 sobre imagen y profundidad sincronizadas, proyección 3D, seguimiento con velocidad y predicción a 1.5 s |
| `dock_obstacle_node` | Pose de la base | `/dock/cloud` (`PointCloud2`, 1 Hz) | Marca en los costmaps la base de carga, que mide 10 cm y el LiDAR no ve |
| `metrics_node` | `/navigate_to_pose/_action/status`, `/nli/feedback`, `/people/poses`, `/scan`, `/hazard_detection` | CSV en `~/ros2_ws/metricas/` | Una fila por meta: duración, longitud, distancia mínima a personas y obstáculos, choques, resultado |
| `experiment_runner` (`experimentos`) | `/people/poses`, `/odom`, `/hazard_detection`, `collision_monitor_state`, TF; servicio `bt_navigator/get_state` | Acciones `navigate_to_pose` y `undock`; servicios `set_parameters` y `clear_entirely_*_costmap`; `/initialpose`; CSV y Markdown | Experimento automático con y sin medidas para personas |

Herramientas sin ROS: `nli_eval` (evaluación del lenguaje natural), `go_to` (navegación por nombre de lugar) y `tools/generar_escenario3.py` (genera el mundo con peatones comprobando sus rutas sobre el mapa).

### Interpretación de órdenes

El LLM (`qwen2.5:3b` en Ollama, dentro del contenedor) recibe la lista de lugares con sus alias y devuelve JSON con un esquema fijo: intención, destinos (enumerados, no puede inventarlos) y si hay que evitar personas. Un parser de reglas (alias, erratas con `difflib`, varios destinos, palabras de cancelar y de cargar) verifica la respuesta:

- Si las reglas encuentran el lugar por su nombre exacto y el LLM dice otra cosa, ganan las reglas.
- Si la orden describe el lugar con otras palabras ("donde se toman el café"), manda el LLM.
- "Parar", "cargar" y las órdenes ambiguas ("ve al pasillo") las resuelven siempre las reglas.
- Si el LLM no responde en 8 s o no está instalado, se usan solo las reglas.

## Comportamiento ante personas

Siempre activo. Solo se apaga para comparar, con `people_layer:=false` o en el experimento.

1. **Rodear.** `dynamic_obstacle_node` publica en `/people/cloud` un disco de 0.40 m de radio alrededor de cada persona y, si se mueve, discos de 0.30 m en las posiciones donde estará dentro de 0.5, 1.0 y 1.5 s. Para eso sigue a cada persona entre imágenes y estima su velocidad (`utils/tracking.py`). La capa `people_layer` de los costmaps lo marca y la inflación añade margen, así que el planificador (que replanifica a 1 Hz) busca un camino que las rodee. Un abanico de puntos a 6 m y el LiDAR en 360° limpian la capa cerca del robot, para que no queden restos de personas que ya se han ido. Más allá de 6 m esas dos limpiezas no llegan, así que en el costmap global un anillo de 360° a 15 m (`/people/clear_far`, una vez por segundo) borra la capa de personas entre 6 y 15 m: ahí la cámara nunca marca, así que cualquier marca es antigua.
2. **Frenar y parar.** El collision monitor tiene dos zonas delante del robot que solo miran a las personas: a menos de 1.8 m frena al 40 %, y a menos de 0.65 m se para. Como incluyen las posiciones predichas, el robot frena antes de que alguien se le cruce. Son `velocity_polygon`: solo existen cuando el robot avanza, así que parado puede girar sobre sí mismo para buscar otro hueco.
3. **Esperar.** Si no hay camino (pasillo tapado) o el robot no avanza porque tiene a alguien delante, el árbol de comportamiento `config/bt_esperar_personas.xml` lo deja quieto 3 s y vuelve a intentarlo, hasta 30 veces (unos 2 minutos). El de Nav2 por defecto giraría y retrocedería, que con gente alrededor es peligroso.

## Resultados

Ficheros completos en [`resultados/`](resultados/), generados con los comandos de [Reproducir los experimentos](#reproducir-los-experimentos). Tiempos en segundos de simulación.

### Evasión de peatones

Ruta inicio → pasillo central → zona de carga → pasillo de arriba → inicio en el escenario 3, 3 repeticiones por condición (24 tramos):

| Condición | Tramos | Éxito | Tiempo medio (s) | Longitud media (m) | Dist. mín. a persona (m) | Paradas por persona | Frenadas por persona | Choques |
|---|---|---|---|---|---|---|---|---|
| con_deteccion | 12 | 100 % | 97.7 | 25.7 | 0.50 (media por tramo 1.66) | 15 | 46 | 0 |
| solo_lidar | 12 | 100 % | 95.8 | 25.1 | 0.78 (media por tramo 1.76) | 0 | 0 | 0 |

Con la métrica de velocidad cerca de personas, 1 repetición por condición (8 tramos):

| Condición | Éxito | Vel. con persona a < 1.5 m delante (m/s) | Muestras con persona cerca | Tiempo medio (s) | Dist. mín. a persona (m) | Paradas | Frenadas |
|---|---|---|---|---|---|---|---|
| con_deteccion | 100 % | 0.162 | 14 | 97.0 | 0.84 (media por tramo 2.23) | 5 | 11 |
| solo_lidar | 100 % | 0.184 | 54 | 96.4 | 0.85 (media por tramo 0.95) | 0 | 0 |

Lectura:

- Las dos condiciones completan todos los tramos sin choques. El robot ya evitaba a las personas con el LiDAR, que las ve como obstáculos; la diferencia está en cómo se comporta cerca de ellas.
- Con detección el robot reacciona a las personas: 20 paradas y 57 frenadas en total, frente a 0 sin detección. Esas reacciones cuestan poco tiempo: 1.9 s y 0.6 s más por tramo de media.
- En la segunda prueba, el robot pasa casi 4 veces menos tiempo con una persona a menos de 1.5 m delante (14 muestras frente a 54) y va un 12 % más despacio cuando eso ocurre. Es una sola repetición, así que estas cifras son orientativas.
- La distancia mínima a una persona no separa las condiciones de forma consistente: en Gazebo los peatones son actores con trayectoria fija que no esquivan al robot y caminan hacia él aunque esté parado.

### Lenguaje natural

56 órdenes de `config/nli_eval.yaml`: directas, varios destinos, erratas, cargar, cancelar, ambiguas, lugares que no existen y 6 paráfrasis que describen el lugar sin nombrarlo.

| Método | Acierto total | Acierto en paráfrasis |
|---|---|---|
| Solo reglas | 89.3 % | 0 % |
| Solo LLM (`qwen2.5:3b`) | 91.1 % | 100 % |
| LLM + reglas (lo que usa el robot) | 98.2 % | 100 % |

Las reglas fallan todas las paráfrasis; el LLM solo confunde lugares de nombre parecido y "cargar" con "zona de carga"; la combinación se queda con lo mejor de cada uno. El único fallo restante es "ve a la cocina": la cocina no existe en el mapa y el sistema no la rechaza. Cada orden tarda unos 0.4 s con el LLM cargado en GPU.

`dynamic_obstacle_node` escribe cada 5 s los FPS de YOLOv8, los ms de inferencia y las personas por imagen.

## Escenarios y lugares

| Escenario | Qué tiene | Orden de prueba |
|---|---|---|
| escenario3 (por defecto) | Almacén en hora punta: 9 operarios que cruzan los pasillos de lado a lado a 0.45 m/s y se paran 4 s en cada extremo. Cruzan las rutas a todos los destinos, a más de 0.6 m de los obstáculos y a más de 1.7 m de cada destino. Cruzan en vez de recorrer los pasillos a lo largo porque en Gazebo los actores no esquivan al robot: así el robot siempre los ve venir | "pásate por el pasillo central, la zona de carga y el pasillo de arriba y vuelve a cargar" |
| escenario1 | Un peatón que va y vuelve cada 12 s entre (4.47, −14.35) y (−0.59, −14.11), cruzando la ruta hacia `pasillo_central` | "ve al pasillo central evitando a la gente" |
| escenario2 | Muro de 7.2 m en x = −5.61 que corta la entrada oeste del pasillo izquierdo. No está en el mapa: Nav2 lo descubre con el LiDAR y replanifica por el este (de 18.4 m a 33.9 m) | "ve al pasillo de arriba" |

Los tres mundos son el `warehouse` del TurtleBot 4 con los obstáculos añadidos. El operario quieto que trae ese mundo está movido de (1, −1) a (−4.5, 2.5) y borrado del mapa, porque el robot se atascaba entre él y la base de carga. `escenario3.sdf` se genera con `python3 tools/generar_escenario3.py`: para añadir o mover operarios se edita su lista `RUTAS` y se vuelve a ejecutar.

Lugares de `config/semantic_map.yaml`:

| Lugar | x, y (m) | Alias de ejemplo |
|---|---|---|
| inicio | −0.70, 0.00 (delante de la base de carga) | base, casa, punto de partida |
| pasillo_central | 1.75, −19.75 | pasillo principal, pasillo de abajo |
| pasillo_izquierdo | −1.36, 13.48 | pasillo de arriba, pasillo norte |
| zona_descanso | −12.50, 9.50 | cafetería, sala de descanso |
| zona_carga | 11.00, −8.00 | zona de almacenamiento, zona de descarga, muelle |
| zona_norte | 5.00, 22.00 | fondo del almacén |
| pasillo_oeste | −12.00, −13.00 | pasillo izquierdo de abajo |

Notas de funcionamiento:

- La simulación y la ventana de Gazebo van en procesos separados: si la ventana se cierra o se cuelga, la simulación y Nav2 siguen.
- AMCL arranca con la pose inicial del robot, así que no hace falta "2D Pose Estimate".
- El robot aparece acoplado a su base. `nli_parser_node`, `go_to` y el experimento lo detectan con `/dock_status` y lanzan `/undock` antes de salir.

## Tests

Tests sin ROS (parser, LLM con un servidor falso, visión, seguimiento, parámetros de Nav2, mundos, lectura de Gazebo):

```bash
cd ~/ros2_ws/src/robotica_inteligente && python3 -m pytest test
```

## Problemas conocidos

| Síntoma | Causa y solución |
|---|---|
| `ModuleNotFoundError: robotica_inteligente` al lanzar tras compilar | `setuptools` instalado con pip rompe `--symlink-install`. `pip3 uninstall -y --break-system-packages setuptools`, borrar `build/` e `install/` del paquete y recompilar. El script de instalación ya lo hace |
| `Extrapolation Error`, `Timed out` o AMCL pierde al robot | El PC no mantiene la simulación a tiempo real. Lanzar con `rtf:=0.5` y `gui:=false` |
| Gazebo se cierra con un error en `libgz-rendering-ogre` | Ogre 1 se cuelga con los actores animados. El launch usa `ogre2` por defecto; no cambiar `render_engine` |
| No se encuentra un fichero nuevo de `config/` o `launch/` | Recompilar el paquete (los ficheros nuevos no se enlazan solos) |
| El nodo de órdenes dice que no hay LLM | Ollama no está instalado o el modelo no se ha descargado: repetir el script de instalación. Mientras tanto funciona con reglas |

## Estructura del repositorio

```
robotica_inteligente/                     (paquete ament_python)
├── package.xml, setup.py, setup.cfg
├── launch/
│   ├── demo.launch.py                    terminal 1: simulación + Nav2 + RViz + YOLOv8
│   ├── simulation_nav2.launch.py         Gazebo + TB4 + AMCL + Nav2 + base + RViz
│   └── dynamic_perception.launch.py      YOLOv8 + métricas
├── config/
│   ├── semantic_map.yaml                 lugares y alias
│   ├── people_layer.yaml                 capa de personas, collision monitor, ajustes de costmaps
│   ├── bt_esperar_personas.xml           árbol de comportamiento: esperar en vez de girar o retroceder
│   ├── dock_layer.yaml                   capa con la base de carga
│   ├── nli_eval.yaml                     órdenes de evaluación del lenguaje natural
│   └── experimentos.yaml                 ruta, repeticiones y condiciones del experimento
├── maps/mapa_laboratorio.{pgm,yaml}      mapa SLAM del almacén
├── worlds/escenario{1,2,3}.sdf, fragmentos/
├── resultados/                           resultados de los experimentos de la memoria
├── scripts/instalar_dependencias.sh      YOLOv8 + Ollama + modelo + compilación
├── tools/generar_escenario3.py           genera escenario3.sdf comprobando las rutas
├── robotica_inteligente/
│   ├── nli_parser_node.py, dynamic_obstacle_node.py, dock_obstacle_node.py
│   ├── metrics_node.py, experiment_runner.py, nli_eval.py, go_to_node.py
│   └── utils/  nlu.py, llm.py, vision.py, tracking.py, params.py,
│               semantic_map.py, dock.py, metrics.py, gz.py
└── test/
```

## Autores

Alejandro López, Marcos Segurado, Izan Cuesta, Jesús Cano y Pablo Candela. Grado en Ingeniería en Inteligencia Artificial, Universidad de Alicante.
