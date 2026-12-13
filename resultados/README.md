# Resultados

Salidas tal como las generan los scripts del paquete. Para obtener otras nuevas, con la simulación en marcha (`ros2 launch robotica_inteligente demo.launch.py gui:=false rtf:=0.5`): `ros2 run robotica_inteligente experimentos` (se guardan en `~/ros2_ws/metricas/`).

| Fichero | Qué es |
|---|---|
| `experimento_20261213_123510.md/.csv` | Experimento de evasión, 3 repeticiones por condición (24 tramos). Versión del script sin la métrica de velocidad cerca de personas |
| `experimento_20261213_151741.md/.csv` | Experimento de evasión, 1 repetición por condición (8 tramos), con velocidad cerca de personas y error de AMCL por tramo |

Columnas del CSV: `resultado` (conseguida, abortada, timeout, atascado), `tiempo_s` (tiempo simulado), `longitud_m`, `dist_min_persona_m` (persona detectada por YOLO más cercana), `paradas_persona` y `frenadas_persona` (veces que el collision monitor ha activado PeopleStop y PeopleSlowdown), `esperas` (recuperaciones del árbol de comportamiento), `choques` (bumper), `vel_cerca_persona_m_s` (velocidad media con una persona a menos de 1.5 m y ±60° delante), `muestras_cerca`, `error_amcl_m` (distancia entre la posición de AMCL y la real de Gazebo al acabar el tramo), `recolocado` (`amcl` si se corrigió AMCL, `robot` si se recolocó el robot tras un fallo) y `pos_real`.
