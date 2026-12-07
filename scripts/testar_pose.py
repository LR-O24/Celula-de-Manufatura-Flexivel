#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Move o braco TM para UMA pose gravada, com confirmacao antes de executar.

Uso (com 'estacao_tm.launch tm_node:=false' rodando e o Listen_task em Play no TMflow):
    rosrun celula_integrada testar_pose.py home
    rosrun celula_integrada testar_pose.py pre_pick --vel 0.05

1. Le a pose de config/poses_gravadas.yaml (recusa pose zerada ou inexistente).
2. Confere a AREA DE TRABALHO (config/poses_tm.yaml, limites_juntas_graus; ex.: J1 entre
   -90 e 90 graus): o destino, a posicao atual e cada ponto da trajetoria planejada.
3. Movimento PTP (juntas interpoladas em linha reta, suave, sem "zigue-zague"), com
   cada ponto conferido na area de trabalho e na colisao do MoveIt. --ompl usa o
   planejador por amostragem do MoveIt (o comportamento antigo).
4. Mostra o deslocamento de cada junta e PERGUNTA antes de mover.
Velocidade padrao: 10% da maxima do MoveIt (somada ao % de velocidade do TMflow).
"""
from __future__ import print_function

import math
import os
import sys

import rospy
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tm_seguranca as seg  # noqa: E402

JUNTAS = ["shoulder_1_joint", "shoulder_2_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

try:
    input_ = raw_input  # Python 2 (Melodic)
except NameError:
    input_ = input


def pasta_config():
    try:
        import rospkg
        base = rospkg.RosPack().get_path("celula_integrada")
    except Exception:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    return os.path.join(base, "config")


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    vel = 0.10
    usar_ompl = "--ompl" in args
    if usar_ompl:
        args.remove("--ompl")
    if "--vel" in args:
        i = args.index("--vel")
        vel = float(args[i + 1])
        del args[i:i + 2]
    if not args:
        print(__doc__)
        sys.exit(1)
    nome = args[0]
    vel = max(0.01, min(vel, 0.3))

    with open(os.path.join(pasta_config(), "poses_gravadas.yaml")) as f:
        poses = (yaml.safe_load(f) or {}).get("poses") or {}
    with open(os.path.join(pasta_config(), "poses_tm.yaml")) as f:
        limites = seg.limites_rad(yaml.safe_load(f) or {})
    if nome not in poses:
        print("ERRO: pose '%s' nao gravada. Disponiveis: %s" % (nome, sorted(poses)))
        sys.exit(1)
    alvo = poses[nome]
    if all(abs(v) < 1e-6 for v in alvo.values()):
        print("ERRO: pose '%s' esta zerada (gravada sem conexao). Grave de novo." % nome)
        sys.exit(1)
    v = seg.violacoes(alvo, limites)
    if v:
        print("ERRO: a pose '%s' esta FORA da area de trabalho: %s" % (nome, "; ".join(v)))
        sys.exit(1)

    import moveit_commander
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("testar_pose", anonymous=True)
    grupo = seg.conectar_move_group(moveit_commander, "tmr_arm")
    grupo.set_max_velocity_scaling_factor(vel)
    grupo.set_max_acceleration_scaling_factor(vel)
    grupo.set_planning_time(10.0)

    print("Aguardando o braco estar parado...")
    parado, atual = seg.esperar_parado(grupo, None, timeout=60.0)
    if not parado:
        print("ERRO: o braco nao parou em 60 s (ainda executando um movimento anterior?).")
        sys.exit(1)
    if all(abs(x) < 1e-6 for x in atual.values()):
        print("ERRO: o MoveIt le o braco todo zerado: o driver nao esta conectado ao Ethernet Slave.")
        sys.exit(1)
    v = seg.violacoes(atual, limites)
    if v:
        print("ERRO: o braco esta AGORA fora da area de trabalho (%s).\n"
              "Leve-o para dentro da faixa pelo TMflow (jog/FREE) e rode de novo." % "; ".join(v))
        sys.exit(1)

    print("\nPose '%s'  (velocidade %.0f%% do maximo do MoveIt)" % (nome, vel * 100))
    print("%-18s %9s %9s %9s" % ("junta", "atual", "alvo", "delta"))
    for j in JUNTAS:
        a, b = math.degrees(atual[j]), math.degrees(alvo[j])
        print("%-18s %8.1f° %8.1f° %+8.1f°" % (j, a, b, b - a))

    traj = None
    metodo = "OMPL"
    if not usar_ompl:
        traj, motivo = seg.planejar_ptp(grupo, alvo, limites, vel)
        if motivo == seg.JA_NA_POSE:
            print("\nO braco ja esta na pose '%s'; nada a mover." % nome)
            return
        if traj is None and motivo != seg.SEM_SERVICO:
            print("\nERRO: movimento PTP recusado: %s" % motivo)
            sys.exit(1)
        if traj is None:
            print("\nAVISO: sem /check_state_validity para conferir o PTP; usando o OMPL.")
        else:
            metodo = "PTP (juntas em linha reta)"
    grupo.set_path_constraints(seg.restricao_caminho(limites))
    if traj is None:
        grupo.set_joint_value_target(dict(alvo))
        traj = seg.extrair_trajetoria(grupo.plan())
    if traj is None:
        grupo.clear_path_constraints()
        print("\nERRO: o MoveIt nao encontrou um plano ate '%s' dentro da area de trabalho." % nome)
        sys.exit(1)
    v = seg.checar_trajetoria(traj, limites)
    if v:
        grupo.clear_path_constraints()
        print("\nERRO: a trajetoria planejada sai da area de trabalho (%s). Nada foi movido." % v[0])
        sys.exit(1)

    pontos = traj.joint_trajectory.points
    duracao = pontos[-1].time_from_start.to_sec()
    print("\nPlano OK [%s]: %d pontos, ~%.1f s." % (metodo, len(pontos), duracao))
    print("Area de trabalho respeitada em todos os pontos: %s" % ", ".join(
        "%s [%.0f°, %.0f°]" % (j, math.degrees(a), math.degrees(b)) for j, (a, b) in sorted(limites.items())))
    print("Confirme que o caminho esta livre (Pioneer, mesas, pessoas) e que ha alguem no botao de emergencia.")
    if input_("Executar o movimento? [s/N] ").strip().lower() not in ("s", "sim", "y", "yes"):
        grupo.clear_path_constraints()
        print("Cancelado; nada foi movido.")
        return
    ok = grupo.execute(traj, wait=True)
    grupo.clear_path_constraints()
    if not ok:
        grupo.stop()
        print("FALHA na execucao (o Listen_task esta rodando? is_sct_connected?).")
        sys.exit(1)
    # o driver do TM conclui a execucao antes do braco chegar: confere as juntas reais
    print("Trajetoria enviada; aguardando o braco chegar em '%s'..." % nome)
    chegou, atual = seg.esperar_parado(grupo, alvo, timeout=120.0)
    if chegou:
        print("Movimento concluido: braco parado em '%s'." % nome)
    else:
        print("ATENCAO: o braco NAO chegou em '%s' em 120 s." % nome)
        sys.exit(1)


if __name__ == "__main__":
    main()
