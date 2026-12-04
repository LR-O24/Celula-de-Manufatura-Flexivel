#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Grava a pose ATUAL do braco TM (lida do /joint_states) com um nome.

Uso (com o tm_driver rodando; o braco pode ser movido pelo TMflow ou pelo botao FREE):
    rosrun celula_integrada gravar_pose.py home
    rosrun celula_integrada gravar_pose.py pick
    rosrun celula_integrada gravar_pose.py --listar

As poses vao para config/poses_gravadas.yaml como {junta: angulo_rad}; o tm_node
as usa no lugar dos placeholders de config/poses_tm.yaml. Gravar de novo um nome
substitui a pose anterior.
"""
from __future__ import print_function

import math
import os
import sys

import rospy
import yaml
from sensor_msgs.msg import JointState

JUNTAS_TM = ["shoulder_1_joint", "shoulder_2_joint", "elbow_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
NOMES_ESPERADOS = ["home", "pre_pick", "pick", "pre_place_esquerda", "place_esquerda",
                   "pre_place_direita", "place_direita"]
OBRIGATORIAS = ["home", "pre_pick", "pick", "place_esquerda", "place_direita"]


def arquivo_padrao():
    try:
        import rospkg
        base = rospkg.RosPack().get_path("celula_integrada")
    except Exception:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    return os.path.join(base, "config", "poses_gravadas.yaml")


def carregar(caminho):
    if not os.path.exists(caminho):
        return {}
    with open(caminho) as f:
        dados = yaml.safe_load(f) or {}
    return dados.get("poses", {}) or {}


def salvar(caminho, poses):
    with open(caminho, "w") as f:
        f.write("# Gerado por scripts/gravar_pose.py: angulos em RADIANOS, por nome de junta.\n"
                "# Para regravar uma pose: rosrun celula_integrada gravar_pose.py <nome>\n")
        yaml.safe_dump({"poses": poses}, f, default_flow_style=False)


def listar(poses):
    if not poses:
        print("Nenhuma pose gravada ainda.")
    for nome in sorted(poses):
        graus = ["%7.2f" % math.degrees(poses[nome][j]) for j in JUNTAS_TM if j in poses[nome]]
        print("%-20s J1..J6 (graus) = [%s]" % (nome, ", ".join(graus)))
    faltam = [n for n in OBRIGATORIAS if n not in poses]
    print("\nFaltam (obrigatorias): %s" % (", ".join(faltam) if faltam else "nenhuma"))


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    caminho = arquivo_padrao()
    if "--arquivo" in args:
        i = args.index("--arquivo")
        caminho = args[i + 1]
        del args[i:i + 2]
    poses = carregar(caminho)
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return
    if args[0] == "--listar":
        listar(poses)
        return

    nome = args[0]
    if nome not in NOMES_ESPERADOS:
        print("AVISO: '%s' nao e um dos nomes usados pelo tm_node: %s" % (nome, NOMES_ESPERADOS))

    rospy.init_node("gravar_pose", anonymous=True)
    try:
        js = rospy.wait_for_message("/joint_states", JointState, timeout=5.0)
    except rospy.ROSException:
        print("ERRO: nenhum /joint_states em 5 s. O tm_driver esta rodando e conectado?")
        sys.exit(1)
    lidas = dict(zip(js.name, js.position))
    faltando = [j for j in JUNTAS_TM if j not in lidas]
    if faltando:
        print("ERRO: /joint_states sem as juntas %s (recebidas: %s)" % (faltando, list(js.name)))
        sys.exit(1)
    poses[nome] = dict((j, round(float(lidas[j]), 5)) for j in JUNTAS_TM)
    salvar(caminho, poses)
    print("Pose '%s' gravada em %s" % (nome, caminho))
    print("J1..J6 (graus): [%s]" % ", ".join("%.2f" % math.degrees(poses[nome][j]) for j in JUNTAS_TM))
    print("Confira com os angulos mostrados no TMflow.\n")
    listar(poses)


if __name__ == "__main__":
    main()
