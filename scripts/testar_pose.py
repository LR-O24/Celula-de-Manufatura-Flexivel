#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Move o braco TM para UMA pose gravada, com confirmacao antes de executar.

Uso (com 'estacao_tm.launch tm_node:=false' rodando e o Listen_task em Play no TMflow):
    rosrun celula_integrada testar_pose.py home
    rosrun celula_integrada testar_pose.py pre_pick --vel 0.05

1. Le a pose de config/poses_gravadas.yaml (recusa pose zerada ou inexistente).
2. Planeja com o MoveIt e mostra a trajetoria no RViz ("Planned Path").
3. Mostra o deslocamento de cada junta e PERGUNTA antes de mover.
Velocidade padrao: 10% da maxima do MoveIt (somada ao % de velocidade do TMflow).
"""
from __future__ import print_function

import math
import os
import sys

import rospy
import yaml

JUNTAS = ["shoulder_1_joint", "shoulder_2_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]

try:
    input_ = raw_input  # Python 2 (Melodic)
except NameError:
    input_ = input


def arquivo_poses():
    try:
        import rospkg
        base = rospkg.RosPack().get_path("celula_integrada")
    except Exception:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    return os.path.join(base, "config", "poses_gravadas.yaml")


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    vel = 0.10
    if "--vel" in args:
        i = args.index("--vel")
        vel = float(args[i + 1])
        del args[i:i + 2]
    if not args:
        print(__doc__)
        sys.exit(1)
    nome = args[0]
    vel = max(0.01, min(vel, 0.3))

    with open(arquivo_poses()) as f:
        poses = (yaml.safe_load(f) or {}).get("poses") or {}
    if nome not in poses:
        print("ERRO: pose '%s' nao gravada. Disponiveis: %s" % (nome, sorted(poses)))
        sys.exit(1)
    alvo = poses[nome]
    if all(abs(v) < 1e-6 for v in alvo.values()):
        print("ERRO: pose '%s' esta zerada (gravada sem conexao). Grave de novo." % nome)
        sys.exit(1)

    import moveit_commander
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("testar_pose", anonymous=True)
    grupo = moveit_commander.MoveGroupCommander("tmr_arm")
    grupo.set_max_velocity_scaling_factor(vel)
    grupo.set_max_acceleration_scaling_factor(vel)
    grupo.set_planning_time(5.0)

    atual = dict(zip(grupo.get_active_joints(), grupo.get_current_joint_values()))
    if all(abs(v) < 1e-6 for v in atual.values()):
        print("ERRO: o MoveIt le o braco todo zerado: o driver nao esta conectado ao Ethernet Slave.")
        sys.exit(1)

    print("\nPose '%s'  (velocidade %.0f%% do maximo do MoveIt)" % (nome, vel * 100))
    print("%-18s %9s %9s %9s" % ("junta", "atual", "alvo", "delta"))
    for j in JUNTAS:
        a, b = math.degrees(atual[j]), math.degrees(alvo[j])
        print("%-18s %8.1f° %8.1f° %+8.1f°" % (j, a, b, b - a))

    grupo.set_joint_value_target(dict(alvo))
    plano = grupo.plan()
    # Melodic: plan() devolve RobotTrajectory; Noetic: (sucesso, trajetoria, tempo, erro)
    traj = plano[1] if isinstance(plano, tuple) else plano
    pontos = traj.joint_trajectory.points if traj else []
    if not pontos:
        print("\nERRO: o MoveIt nao encontrou um plano ate '%s'." % nome)
        sys.exit(1)
    duracao = pontos[-1].time_from_start.to_sec()
    print("\nPlano OK: %d pontos, ~%.1f s. Veja a trajetoria no RViz (Planned Path)." % (len(pontos), duracao))
    print("Confirme que o caminho esta livre (Pioneer, mesas, pessoas) e que ha alguem no botao de emergencia.")
    if input_("Executar o movimento? [s/N] ").strip().lower() not in ("s", "sim", "y", "yes"):
        print("Cancelado; nada foi movido.")
        return
    ok = grupo.execute(traj, wait=True)
    grupo.stop()
    print("Movimento concluido." if ok else "FALHA na execucao (o Listen_task esta rodando? is_sct_connected?).")


if __name__ == "__main__":
    main()
