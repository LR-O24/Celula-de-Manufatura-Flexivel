#!/bin/bash
# source env/env_notebook.sh [interface]   (Notebook 1 = Maestro, Notebook 2 = TM)
# Detecta a distro instalada (noetic ou melodic) e o IP local pela rota ate o robo.
for d in noetic melodic; do
  if [ -f /opt/ros/$d/setup.bash ]; then source /opt/ros/$d/setup.bash; break; fi
done
[ -f ~/catkin_ws/devel/setup.bash ] && source ~/catkin_ws/devel/setup.bash
export ROBOT_IP=192.168.1.100
if [ -n "$1" ]; then
  MY_IP=$(ip -4 addr show "$1" | awk '/inet /{print $2}' | cut -d/ -f1 | head -n1)
else
  MY_IP=$(ip route get "$ROBOT_IP" 2>/dev/null \
          | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' | head -n1)
fi
if [ -z "$MY_IP" ]; then
  echo "Nao foi possivel descobrir o IP local. Passe a interface (ex.: wlp2s0)."
  return 1 2>/dev/null || exit 1
fi
export MY_IP
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://$ROBOT_IP:11311
export ROS_IP=$MY_IP
echo "ROS_DISTRO=$ROS_DISTRO  ROS_MASTER_URI=$ROS_MASTER_URI  ROS_IP=$ROS_IP"
