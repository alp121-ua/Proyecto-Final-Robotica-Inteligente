#!/usr/bin/env bash
# Instala lo que el proyecto necesita dentro del contenedor de la asignatura.
# Se ejecuta UNA vez, desde el anfitrión (fuera de Docker):
#
#   docker exec -u root robotica_inteligente_grado \
#       bash /home/developer/ros2_ws/src/robotica_inteligente/scripts/instalar_dependencias.sh
#
# Hace:
#   1. YOLOv8 (ultralytics) para el usuario developer, sin tocar el numpy de ROS.
#   2. Quita el setuptools nuevo que arrastra pip (rompe colcon --symlink-install).
#   3. Ollama (servidor de LLM local) y el modelo de lenguaje.
#   4. Compila el paquete.
# Se puede repetir sin problema: lo que ya está instalado se salta.
set -euo pipefail

USUARIO="${USUARIO:-developer}"
MODELO="${MODELO:-qwen2.5:3b}"
WS="/home/${USUARIO}/ros2_ws"
# -s /bin/bash: el shell de login de developer es sh, que no tiene `source`
como_usuario() { su - "$USUARIO" -s /bin/bash -c "$*"; }

if [ "$(id -u)" -ne 0 ]; then
  echo "Ejecuta este script como root: docker exec -u root robotica_inteligente_grado bash $0" >&2
  exit 1
fi

echo "== 1/4 YOLOv8 (ultralytics)"
if como_usuario "python3 -c 'import ultralytics'" 2>/dev/null; then
  echo "   ya instalado"
else
  como_usuario "pip3 install --user --break-system-packages ultralytics 'numpy<2'"
fi

echo "== 2/4 setuptools del sistema"
if como_usuario "python3 -c 'import setuptools,sys; sys.exit(0 if \"/.local/\" in setuptools.__file__ else 1)'"; then
  como_usuario "pip3 uninstall -y --break-system-packages setuptools"
fi
como_usuario "python3 -c 'import setuptools; print(\"   setuptools\", setuptools.__version__)'"

echo "== 3/4 Ollama + modelo ${MODELO}"
if ! command -v ollama >/dev/null 2>&1; then
  apt-get update -qq
  apt-get install -y -qq curl zstd ca-certificates >/dev/null
  curl -fsSL https://ollama.com/install.sh | sh
fi
ollama --version || true
# el modelo se guarda en ~/.ollama del usuario que lo usa (developer)
como_usuario "
  if ! curl -s http://localhost:11434/api/tags >/dev/null; then
    nohup ollama serve > ~/.ros/ollama.log 2>&1 &
    for i in \$(seq 1 30); do curl -s http://localhost:11434/api/tags >/dev/null && break; sleep 1; done
  fi
  ollama pull ${MODELO}
"

echo "== 4/4 Compilar el paquete"
como_usuario "source /opt/ros/jazzy/setup.bash && cd ${WS} && colcon build --symlink-install --packages-select robotica_inteligente"

echo
echo "Listo. Abre terminales nuevas con:"
echo "  docker exec -it --user ${USUARIO} robotica_inteligente_grado bash"
