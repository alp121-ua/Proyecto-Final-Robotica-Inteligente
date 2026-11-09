# Navegación Autónoma Guiada por Lenguaje Natural y Evitación Dinámica de Peatones



[![ROS 2](https://img.shields.io/badge/ROS2-Jazzy%20Jalisco-blue)](https://docs.ros.org/en/jazzy/index.html)

[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)](https://gazebosim.org/)

[![Nav2](https://img.shields.io/badge/Nav2-AMCL%20%2B%20MPPI-green)](https://navigation.ros.org/)

[![PyTorch](https://img.shields.io/badge/PyTorch-YOLOv8-red)](https://pytorch.org/)



Proyecto final de desarrollo (Práctica II - Opción 5: Propuesta Libre) para la asignatura **Robótica Inteligente** (Curso Académico 2026/2027) del Grado en Ingeniería en Inteligencia Artificial de la Universidad de Alicante (UA).



---



## 📋 Descripción del Proyecto



Este proyecto integra **Modelos de Procesamiento de Lenguaje Natural (NLI / LLM)** y **Percepción Visual 2D/3D con Aprendizaje Profundo (YOLOv8 / PyTorch)** sobre la pila de navegación autónoma **Nav2** en el middleware ROS 2 Jazzy. 



El objetivo principal es permitir que un usuario interaccione mediante comandos de voz o texto en lenguaje natural ("*Ve a la zona de carga evitando a los peatones*") con un robot móvil (TurtleBot 4 en Gazebo Harmonic). El sistema traduce las intenciones del usuario en metas cinemáticas en el mapa mientras detecta, proyecta y evita obstáculos dinámicos (personas en movimiento) en tiempo real.



### ✨ Características Principales

* **Parsing de Lenguaje Natural (NLI Parser Node):** Nodo de ROS 2 en Python que interpreta comandos no estructurados en texto y los mapea a metas en el espacio cartesiano (x, y, theta) e invoca la acción `NavigateToPose` de Nav2.

* **Detección Dinámica de Peatones:** Procesamiento en tiempo real de los streams de cámara del robot mediante arquitecturas convolucionales/vision transformers para identificar personas en el entorno.

* **Proyección Espacial y TF2:** Extracción de coordenadas tridimensionales de las detecciones y transformación al marco de referencia del mapa global (`map` / `odom`) empleando `tf2`.

* **Planificación Reactiva en Nav2:** Actualización continua de la capa de obstáculos del *Costmap* local para forzar al controlador MPPI a replanificar trayectorias fluidas sin colisiones dinámicas.



---



## 🏗️ Arquitectura del Sistema



                     ┌───────────────────────┐

                     │   Entrada de Texto    │

                     └──────────┬────────────┘

                                │ (Comando no estructurado)

                                ▼

                     ┌───────────────────────┐

                     │    nli_parser_node    │

                     └──────────┬────────────┘

                                │ (Action Goal: NavigateToPose)

                                ▼

 ┌────────────────┐  ┌───────────────────────┐  ┌────────────────┐

 │ Cámara Robot   ├─►│ dynamic_obstacle_node ├─►│ Layer Costmap  │

 └────────────────┘  └──────────┬────────────┘  └───────┬────────┘

                                │ (Transform TF2)       │

                                ▼                       ▼

                     ┌───────────────────────────────────────────┐

                     │         Nav2 Stack (AMCL + MPPI)          │

                     └──────────────────┬────────────────────────┘

                                        │ (cmd_vel)

                                        ▼

                     ┌───────────────────────────────────────────┐

                     │    TurtleBot 4 (Gazebo Harmonic)          │

                     └───────────────────────────────────────────┘



---



## 🛠️ Requisitos e Instalación



Todo el proyecto se encuentra adaptado para ejecutarse dentro del contenedor Docker oficial de la asignatura (`robotica_inteligente_grado`).



### 1. Clonar el repositorio

Clona este repositorio dentro de la carpeta compartida entre el anfitrión y el contenedor:



cd ~/ros2_ws/src

git clone https://github.com/tu-usuario/robotica_inteligente.git





### 2. Arrancar el contenedor Docker

Desde el terminal del sistema anfitrión:



docker start robotica_inteligente_grado

docker exec -it --user developer robotica_inteligente_grado bash





### 3. Compilar el espacio de trabajo

Dentro del contenedor:



cd ~/ros2_ws

colcon build --symlink-install

source install/setup.bash





---



## 🚀 Guía de Ejecución



El despliegue del sistema se realiza en tres pasos modulares mediante terminales independientes en el contenedor:



### Paso 1: Entorno de Simulación y Navegación

Lanza Gazebo Harmonic con la plataforma TurtleBot 4, el mapa estático y la pila Nav2:



ros2 launch robotica_inteligente simulation_nav2.launch.py use_sim_time:=true





### Paso 2: Percepción y Detección Dinámica

Arranca el nodo de inferencia visual y actualización de obstáculos en el Costmap:



ros2 launch robotica_inteligente dynamic_perception.launch.py use_sim_time:=true





### Paso 3: Interfaz de Lenguaje Natural (NLI CLI)

Lanza la interfaz interactiva para enviar órdenes por texto al robot:



ros2 run robotica_inteligente nli_parser_node





#### Ejemplos de comandos aceptados:

* "Dirígete al pasillo principal esquivando a la gente"

* "Ve a la zona de almacenamiento"

* "Navega hacia la posición del laboratorio"



---



## 📁 Estructura del Repositorio



robotica_inteligente/

├── CMakeLists.txt / package.xml

├── launch/

│   ├── simulation_nav2.launch.py       # Launch unificado Gazebo + Nav2 + RViz2

│   └── dynamic_perception.launch.py   # Launch del nodo de detección de personas

├── config/

│   ├── nav2_params.yaml               # Configuración del MPPI Controller y Costmaps

│   └── semantic_map.yaml              # Diccionario semántico de ubicaciones del mapa

├── robotica_inteligente/

│   ├── __init__.py

│   ├── nli_parser_node.py             # Cliente de acción Nav2 + Parser NLI/LLM

│   ├── dynamic_obstacle_node.py       # Detección YOLO + Proyección TF2 al mapa

│   └── utils/                         # Scripts auxiliares de visión y transformaciones

└── README.md



---



## 📊 Métricas y Evaluación



El rendimiento del sistema se cuantifica analizando tres ejes clave:

1. **Tasa de Acierto del Parsing NLI:** Porcentaje de intenciones y coordenadas extraídas correctamente frente a comandos ambiguos o informales.

2. **Frecuencia de Procesamiento (FPS):** Cómputo del tiempo de inferencia del detector de visión y la latencia de actualización del árbol de transformaciones `tf2`.

3. **Eficacia de Evasión Dinámica:** Número de intervenciones del controlador MPPI con colisiones cero ante peatones cruzando la trayectoria proyectada.



---



## 👥 Autores



* **Alejandro López, Marcos Segurado, Izan Cuesta, Jesús Cano, Pablo Candela** — *Grado en Ingeniería en IA, Universidad de Alicante*
