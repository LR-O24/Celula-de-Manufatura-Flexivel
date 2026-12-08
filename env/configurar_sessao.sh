#!/bin/bash
# Configura a SESSAO deste notebook/VM (rodar UMA vez ao chegar no laboratorio):
#
#   source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh 192.168.1.103
#   source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh          (detecta o IP)
#
# O que faz:
#   1. confere que o IP informado e DESTA maquina (evita ROS_IP errado, como o do robo);
#   2. grava a escolha em ~/.celula_sessao: todo terminal novo (via env_notebook.sh no
#      ~/.bashrc) ja abre com ROS_IP/ROS_MASTER_URI certos;
#   3. testa a rede: robo, roscore, braco (Ethernet Slave e Listen) e IP Filter do braco;
#   4. sincroniza o relogio com o robo (evita "extrapolation into the past");
#   5. limpa nos "fantasmas" de sessoes anteriores (rosnode cleanup).
#
# Variaveis opcionais (antes do source): ROBOT_IP (padrao 192.168.1.100),
# TM_IP (padrao 192.168.1.50). Opcao --sem-relogio pula a sincronizacao.

_celula_sessao() {
  local PKG="$HOME/catkin_ws/src/celula_integrada"
  local ROBO="${ROBOT_IP:-192.168.1.100}"
  local TM="${TM_IP:-192.168.1.50}"
  local FILTRO_MIN=100 FILTRO_MAX=110   # IP Filter do Ethernet Slave no TMflow
  local IP="" SEM_RELOGIO=0 arg resp
  for arg in "$@"; do
    case "$arg" in
      --sem-relogio) SEM_RELOGIO=1 ;;
      -h|--help) sed -n '2,17p' "$PKG/env/configurar_sessao.sh"; return 0 ;;
      *) IP="$arg" ;;
    esac
  done

  echo "=================== CELULA: CONFIGURAR SESSAO ==================="
  local LOCAIS
  LOCAIS=$(ip -4 -o addr show 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -v '^127\.')

  # 1) IP deste notebook ------------------------------------------------------
  if [ -z "$IP" ]; then
    IP=$(ip route get "$ROBO" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' | head -n1)
    echo "IP nao informado; detectado pela rota ate o robo: ${IP:-nenhum}"
  fi
  if [ -z "$IP" ] || ! echo "$LOCAIS" | grep -qx "$IP"; then
    echo "ERRO: o IP '${IP:-vazio}' nao pertence a esta maquina."
    echo "      IPs desta maquina: $(echo $LOCAIS)"
    echo "      Use um deles:  source $PKG/env/configurar_sessao.sh <IP>"
    return 1
  fi
  if [ "$IP" = "$ROBO" ]; then
    echo "ERRO: este notebook esta com o MESMO IP do robo ($ROBO). Corrija o IP da rede da VM."
    return 1
  fi
  local OCT=${IP##*.}
  if [ "${IP%.*}" != "${TM%.*}" ] || [ "$OCT" -lt "$FILTRO_MIN" ] || [ "$OCT" -gt "$FILTRO_MAX" ]; then
    echo "AVISO: $IP esta fora do IP Filter do braco (${TM%.*}.$FILTRO_MIN ~ $FILTRO_MAX)."
    echo "       O tm_driver sera recusado pelo TMflow: ajuste o IP Filter ou o IP deste notebook."
  fi

  # 2) grava a sessao e configura ESTE terminal --------------------------------
  cat > "$HOME/.celula_sessao" <<EOF
# Gerado por configurar_sessao.sh em $(date '+%d/%m/%Y %H:%M')
CELULA_MY_IP=$IP
CELULA_ROBOT_IP=$ROBO
CELULA_TM_IP=$TM
EOF
  if [ -f "$PKG/env/env_notebook.sh" ]; then
    source "$PKG/env/env_notebook.sh" >/dev/null
  fi
  echo "Sessao: ROS_IP=$ROS_IP  ROS_MASTER_URI=$ROS_MASTER_URI  (salvo em ~/.celula_sessao)"
  if ! grep -q "env_notebook.sh" "$HOME/.bashrc" 2>/dev/null; then
    echo "AVISO: o ~/.bashrc nao carrega o env_notebook.sh; terminais novos NAO herdam a sessao."
    echo "       Corrija com: echo 'source $PKG/env/env_notebook.sh' >> ~/.bashrc"
  fi

  # 3) testes de rede -------------------------------------------------------------
  echo "------------------------------- rede -------------------------------"
  local ok_master=0
  _celula_ok() { if [ "$1" = 0 ]; then echo "  [ OK ] $2"; else echo "  [FALHA] $2 -> $3"; fi; }
  ping -c1 -W2 "$ROBO" >/dev/null 2>&1; _celula_ok $? "robo $ROBO responde" "robo desligado ou fora da rede"
  nc -z -w3 "$ROBO" 11311 >/dev/null 2>&1; local r=$?
  _celula_ok $r "roscore no robo (porta 11311)" "suba o roscore no robo: nohup roscore > /tmp/roscore.log 2>&1 &"
  [ $r = 0 ] && ok_master=1
  ping -c1 -W2 "$TM" >/dev/null 2>&1; _celula_ok $? "braco $TM responde" "braco desligado ou cabo fora do roteador"
  nc -z -w3 "$TM" 5891 >/dev/null 2>&1; _celula_ok $? "Ethernet Slave do braco (5891)" "TMflow: Setting > Connection > Ethernet Slave = Enable"
  nc -z -w3 "$TM" 5890 >/dev/null 2>&1; _celula_ok $? "Listen node do braco (5890)" "TMflow: de Play no projeto Listen_task"

  # 4) relogio ----------------------------------------------------------------------
  if [ $SEM_RELOGIO = 0 ]; then
    echo "------------------------------ relogio ------------------------------"
    read -r -p "Sincronizar o relogio desta maquina com o do robo agora? [S/n] " resp
    if [ -z "$resp" ] || [ "$resp" = "s" ] || [ "$resp" = "S" ]; then
      echo "(pede a senha do root do robo e depois a do sudo desta maquina)"
      local t_robo
      t_robo=$(ssh -o ConnectTimeout=5 root@"$ROBO" 'date +%s.%N' 2>/dev/null)
      if [ -n "$t_robo" ] && sudo date -s "@$t_robo" >/dev/null; then
        echo "  [ OK ] relogio ajustado para o do robo ($(date '+%H:%M:%S'))"
      else
        echo "  [FALHA] nao consegui ler o relogio do robo por SSH"
      fi
    fi
  fi

  # 5) nos fantasmas ----------------------------------------------------------------
  if [ $ok_master = 1 ] && command -v rosnode >/dev/null 2>&1; then
    echo "------------------------------ rosnode ------------------------------"
    echo "Nos registrados agora: $(rosnode list 2>/dev/null | tr '\n' ' ')"
    read -r -p "Limpar nos de sessoes anteriores que nao respondem (rosnode cleanup)? [S/n] " resp
    if [ -z "$resp" ] || [ "$resp" = "s" ] || [ "$resp" = "S" ]; then
      echo y | rosnode cleanup >/dev/null 2>&1
      echo "  [ OK ] nos restantes: $(rosnode list 2>/dev/null | tr '\n' ' ')"
    fi
  fi

  echo "============================== PRONTO =============================="
  echo "Proximos passos (cada um num terminal novo):"
  echo "  T2: roslaunch celula_integrada estacao_tm.launch       (espere 'tm_node pronto')"
  echo "  T3: roslaunch celula_integrada estacao_maestro.launch  (Maestro + IHM + RViz)"
  echo "  T4: tail -F ~/celula_logs/execucao_celula.csv"
  echo "IHM:  http://$IP:8080   (nesta maquina: http://localhost:8080)"
  echo "Guia: $PKG/docs/GUIA_TESTE.md"
  return 0
}
_celula_sessao "$@"
