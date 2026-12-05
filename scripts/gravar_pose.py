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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tm_seguranca as seg  # noqa: E402

JUNTAS_TM = ["shoulder_1_joint", "shoulder_2_joint", "elbow_joint",
             "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
NOMES_ESPERADOS = ["home", "pre_pick", "pick", "pre_place_esquerda", "place_esquerda",
                   "pre_place_direita", "place_direita"]
OBRIGATORIAS = ["home", "pre_pick", "pick", "place_esquerda", "place_direita"]


DICA_CONEXAO = (
    "Confira: (1) TMflow > Setting > Connection > Ethernet Slave: STATUS Enable, Data Table com\n"
    "Joint_Angle marcado e modo BINARY; (2) rostopic echo -n1 /feedback_states (is_svr_connected\n"
    "e robot_link devem ser True); (3) mensagens de erro no terminal do estacao_tm.launch.")


def ethernet_slave_conectado(timeout=3.0):
    """True/False pelo /feedback_states do tm_driver; None se nao der para saber."""
    try:
        from tm_msgs.msg import FeedbackState
    except ImportError:
        return None
    try:
        fb = rospy.wait_for_message("/feedback_states", FeedbackState, timeout=timeout)
    except rospy.ROSException:
        return None
    return bool(fb.is_svr_connected)


def arquivo_padrao():
    try:
        import rospkg
        base = rospkg.RosPack().get_path("celula_integrada")
    except Exception:
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    return os.path.join(base, "config", "poses_gravadas.yaml")


def carregar_limites(caminho_poses):
    """Area de trabalho de config/poses_tm.yaml (mesma pasta do arquivo de poses)."""
    cfg = os.path.join(os.path.dirname(os.path.abspath(caminho_poses)), "poses_tm.yaml")
    if not os.path.exists(cfg):
        return {}
    with open(cfg) as f:
        return seg.limites_rad(yaml.safe_load(f) or {})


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


def invalida(pose, limites):
    """Motivo pelo qual a pose nao sera usada pelo tm_node, ou ''."""
    if all(abs(v) < 1e-6 for v in pose.values()):
        return "zerada"
    v = seg.violacoes(pose, limites)
    return ("fora da area de trabalho: " + "; ".join(v)) if v else ""


def listar(poses, limites=None):
    limites = limites or {}
    if not poses:
        print("Nenhuma pose gravada ainda.")
    for nome in sorted(poses):
        vals = [poses[nome][j] for j in JUNTAS_TM if j in poses[nome]]
        graus = ["%7.2f" % math.degrees(v) for v in vals]
        motivo = invalida(poses[nome], limites)
        aviso = ("   <- INVALIDA (%s): grave de novo" % motivo) if motivo else ""
        print("%-20s J1..J6 (graus) = [%s]%s" % (nome, ", ".join(graus), aviso))
    if limites:
        print("\nArea de trabalho: %s" % ", ".join(
            "%s [%.0f°, %.0f°]" % (j, math.degrees(a), math.degrees(b)) for j, (a, b) in sorted(limites.items())))
    faltam = [n for n in OBRIGATORIAS if n not in poses or invalida(poses[n], limites)]
    print("\nFaltam (obrigatorias): %s" % (", ".join(faltam) if faltam else "nenhuma"))


def main():
    args = rospy.myargv(argv=sys.argv)[1:]
    caminho = arquivo_padrao()
    if "--arquivo" in args:
        i = args.index("--arquivo")
        caminho = args[i + 1]
        del args[i:i + 2]
    poses = carregar(caminho)
    limites = carregar_limites(caminho)
    if not args or args[0] in ("-h", "--help"):
        print(__doc__)
        return
    if args[0] == "--listar":
        listar(poses, limites)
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
    conectado = ethernet_slave_conectado()
    if conectado is False:
        print("ERRO: o tm_driver NAO esta conectado ao Ethernet Slave do braco "
              "(/feedback_states is_svr_connected = False).\n" + DICA_CONEXAO)
        sys.exit(1)
    if all(abs(lidas[j]) < 1e-6 for j in JUNTAS_TM):
        print("ERRO: as 6 juntas vieram exatamente 0.0. O tm_driver publica zeros enquanto nao "
              "recebe dados do braco; pose NAO gravada.\n" + DICA_CONEXAO)
        sys.exit(1)
    nova = dict((j, round(float(lidas[j]), 5)) for j in JUNTAS_TM)
    v = seg.violacoes(nova, limites)
    if v:
        print("ERRO: o braco esta FORA da area de trabalho (%s); pose NAO gravada.\n"
              "Reposicione dentro da faixa (config/poses_tm.yaml, limites_juntas_graus)." % "; ".join(v))
        sys.exit(1)
    poses[nome] = nova
    salvar(caminho, poses)
    print("Pose '%s' gravada em %s" % (nome, caminho))
    print("J1..J6 (graus): [%s]" % ", ".join("%.2f" % math.degrees(poses[nome][j]) for j in JUNTAS_TM))
    print("Confira com os angulos mostrados no TMflow.\n")
    listar(poses, limites)


if __name__ == "__main__":
    main()
