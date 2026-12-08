#!/bin/bash
# source env/env_notebook.sh [interface]   (notebooks/VMs: Maestro, IHM e estacao TM)
# Carregado automaticamente por todo terminal novo (linha no ~/.bashrc).
#
# Ordem de escolha do ROS_IP:
#   1. interface passada como argumento (ex.: source env_notebook.sh enp0s3);
#   2. IP da SESSAO gravado por configurar_sessao.sh em ~/.celula_sessao, se esse IP
#      ainda pertence a esta maquina;
#   3. IP detectado pela rota ate o robo.
for d in noetic melodic; do
  if [ -f /opt/ros/$d/setup.bash ]; then source /opt/ros/$d/setup.bash; break; fi
done
[ -f ~/catkin_ws/devel/setup.bash ] && source ~/catkin_ws/devel/setup.bash

unset CELULA_MY_IP CELULA_ROBOT_IP CELULA_TM_IP
[ -f ~/.celula_sessao ] && . ~/.celula_sessao
export ROBOT_IP=${CELULA_ROBOT_IP:-192.168.1.100}
export TM_IP=${CELULA_TM_IP:-192.168.1.50}

_ips_locais=$(ip -4 -o addr show 2>/dev/null | awk '{print $4}' | cut -d/ -f1)
MY_IP=""
if [ -n "$1" ]; then
  MY_IP=$(ip -4 addr show "$1" | awk '/inet /{print $2}' | cut -d/ -f1 | head -n1)
elif [ -n "$CELULA_MY_IP" ]; then
  if echo "$_ips_locais" | grep -qx "$CELULA_MY_IP"; then
    MY_IP=$CELULA_MY_IP
  else
    echo "AVISO: o IP da sessao ($CELULA_MY_IP) nao esta mais nesta maquina."
    echo "       Rode de novo: source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh <IP>"
  fi
fi
if [ -z "$MY_IP" ]; then
  MY_IP=$(ip route get "$ROBOT_IP" 2>/dev/null \
          | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' | head -n1)
fi
unset _ips_locais
if [ -z "$MY_IP" ]; then
  echo "Nao foi possivel descobrir o IP local. Rode configurar_sessao.sh <IP> ou passe a interface (ex.: enp0s3)."
  return 1 2>/dev/null || exit 1
fi
if [ "$MY_IP" = "$ROBOT_IP" ]; then
  echo "ERRO: o IP desta maquina e o MESMO do robo ($ROBOT_IP). Corrija a rede antes de usar o ROS."
fi
export MY_IP
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://$ROBOT_IP:11311
export ROS_IP=$MY_IP
echo "ROS_DISTRO=$ROS_DISTRO  ROS_MASTER_URI=$ROS_MASTER_URI  ROS_IP=$ROS_IP"
