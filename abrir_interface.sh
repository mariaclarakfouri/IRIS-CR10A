#!/bin/bash
# Compila o workspace e abre a interface do Dobot (robô + GUI + gêmeo virtual).
#
#   iris                    robô REAL, com o gêmeo seguindo em tempo real
#   iris gemeo              SIMULAÇÃO: só o gêmeo virtual se move, o robô real não
#   iris sem-gemeo          robô REAL, sem abrir o gêmeo
#
# A ferramenta na ponta (célula, mão COVVI, nada...) não é opção daqui: é escolhida
# na aba Campo do Experimento, e o gêmeo, os robôs 3D e a segurança seguem.
set -e

# A pasta do projeto é a deste arquivo: funciona em qualquer computador e pasta.
WORKSPACE_DIR="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"

ARGS=()
for opcao in "$@"; do
    case "$opcao" in
        gemeo|sim)   ARGS+=(modo:=sim) ;;
        sem-gemeo)   ARGS+=(gemeo:=false) ;;
        com-celula|com-célula|sem-nada)
            echo "Aviso: \"$opcao\" não existe mais. A ferramenta na ponta agora se escolhe"
            echo "na aba Campo do Experimento (o gêmeo e a segurança seguem). Abrindo assim mesmo."
            ;;
        *)
            echo "Opção desconhecida: $opcao"
            echo "Use: iris [gemeo | sem-gemeo]   (iris ajuda para detalhes)"
            exit 1
            ;;
    esac
done

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "O ROS 2 Humble não está instalado neste computador (falta /opt/ros/humble)."
    echo "Veja a seção Instalação do README.md."
    exit 1
fi
source /opt/ros/humble/setup.bash
cd "$WORKSPACE_DIR"
# Compila só se algum arquivo do projeto mudou desde a última compilação (ou
# depois de um git pull). Sem mudança, pula os ~4 s do colcon. Para forçar:
# apague install/.compilado (ou rode colcon build).
MARCA=install/.compilado
if [ ! -f "$MARCA" ] || [ -n "$(find src -newer "$MARCA" -not -path '*/__pycache__/*' -print -quit)" ]; then
    colcon build
    touch "$MARCA"
else
    echo "Nada mudou desde a última compilação: abrindo direto."
fi
source install/setup.bash
# Mão COVVI (aba Prótese): o driver e as mensagens moram no workspace do
# cr10twin (~/install, ou IRIS_COVVI_WS). Carrega só esses dois pacotes, e só
# se existirem; sem eles a interface abre normal e a aba avisa.
# Aponta direto para as pastas de cada pacote, sem os scripts de ambiente do
# colcon: um ~/install copiado de outro lugar (ex.: compilado em
# ~/RoboticArm/install) pode ter esses scripts apontando para a pasta antiga, ou
# nem tê-los, e mesmo assim os pacotes funcionam.
COVVI_WS="${IRIS_COVVI_WS:-$HOME/install}"
for pacote in covvi_interfaces covvi_hand_driver; do
    P="$COVVI_WS/$pacote"
    if [ ! -d "$P" ]; then
        continue
    fi
    export AMENT_PREFIX_PATH="$P${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    if [ -d "$P/lib" ]; then
        export LD_LIBRARY_PATH="$P/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
    for py in "$P"/lib/python3*/site-packages "$P"/local/lib/python3*/dist-packages; do
        if [ -d "$py" ]; then
            export PYTHONPATH="$py${PYTHONPATH:+:$PYTHONPATH}"
        fi
    done
done

# Segurança de rede: o ROS 2 (DDS) só conversa dentro deste computador.
# Sem isso, outro computador na mesma rede rodando ROS 2 no mesmo
# ROS_DOMAIN_ID enxergaria estes nós e poderia chamar /connect, /move_joint...
# Não afeta o robô: a conexão com o CR10A é TCP (portas 29999 e 30004), não DDS.
# Fica depois dos "source" para nenhum deles mudar o valor.
export ROS_LOCALHOST_ONLY=1

ros2 launch dobot_control dobot_bringup.launch.py "${ARGS[@]}"
