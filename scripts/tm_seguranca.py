#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Limites de seguranca das juntas do TM (area de trabalho).

Os limites ficam em config/poses_tm.yaml, em GRAUS:
    limites_juntas_graus:
      shoulder_1_joint: [-90, 90]   # J1: o braco so trabalha no semicirculo da frente

Aplicados em tres camadas (tm_node.py e testar_pose.py):
  1. pose de destino fora do limite -> recusada antes de planejar;
  2. MoveIt planeja com restricao de caminho (JointConstraint) -> nao "da a volta";
  3. todos os pontos da trajetoria planejada sao conferidos antes de executar.
As funcoes de verificacao nao dependem de ROS (testadas em test/test_offline.py).
"""
import math

MARGEM_RAD = 1e-6   # so arredondamento numerico: mesma regra da restricao do MoveIt


def limites_rad(cfg):
    """{junta: (min_rad, max_rad)} a partir de cfg['limites_juntas_graus']."""
    lim = {}
    for junta, (lo, hi) in (cfg.get("limites_juntas_graus") or {}).items():
        lo, hi = float(lo), float(hi)
        if lo >= hi:
            raise ValueError("limite invalido para %s: [%s, %s]" % (junta, lo, hi))
        lim[junta] = (math.radians(lo), math.radians(hi))
    return lim


def violacoes(valores, limites):
    """Lista de textos 'junta=X° fora de [a°, b°]' para um {junta: rad}."""
    out = []
    for junta, (lo, hi) in sorted(limites.items()):
        if junta not in valores:
            continue
        v = float(valores[junta])
        if v < lo - MARGEM_RAD or v > hi + MARGEM_RAD:
            out.append("%s=%.2f° fora de [%.0f°, %.0f°]" % (
                junta, math.degrees(v), math.degrees(lo), math.degrees(hi)))
    return out


def violacoes_trajetoria(nomes, pontos, limites):
    """Confere cada ponto (lista de posicoes na ordem 'nomes'). Retorna a 1a violacao ou []."""
    for i, posicoes in enumerate(pontos):
        v = violacoes(dict(zip(nomes, posicoes)), limites)
        if v:
            return ["ponto %d/%d: %s" % (i + 1, len(pontos), "; ".join(v))]
    return []


def restricao_caminho(limites):
    """moveit_msgs/Constraints que mantem cada junta limitada durante TODO o caminho."""
    from moveit_msgs.msg import Constraints, JointConstraint
    c = Constraints()
    c.name = "area_de_trabalho"
    for junta, (lo, hi) in sorted(limites.items()):
        jc = JointConstraint()
        jc.joint_name = junta
        jc.position = 0.5 * (lo + hi)
        jc.tolerance_above = 0.5 * (hi - lo)
        jc.tolerance_below = 0.5 * (hi - lo)
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


def extrair_trajetoria(plano):
    """plan() devolve RobotTrajectory (Melodic) ou (ok, traj, t, erro) (Noetic)."""
    traj = plano[1] if isinstance(plano, tuple) else plano
    if traj is None or not traj.joint_trajectory.points:
        return None
    return traj


def checar_trajetoria(traj, limites):
    jt = traj.joint_trajectory
    return violacoes_trajetoria(jt.joint_names, [p.positions for p in jt.points], limites)


# ------------------------------------------------------- roteiro do braco
def roteiro_transferencia(destino):
    """Sequencia do braco para retirar a peca do Pioneer (C4) e depositar na mesa.

    Sempre passa pelas pre-poses (movimento fluido e seguro):
      home -> pre_pick -> pick -> pre_pick -> pre_place_X -> place_X -> pre_place_X -> home
    Itens: ('etapa', nome_feedback) | ('garra', 'abrir'|'fechar') | ('mover', pose)."""
    pre_place, place = "pre_place_" + destino, "place_" + destino
    return [
        ("etapa", "IR_PRE_PICK"), ("garra", "abrir"),
        ("mover", "pre_pick"), ("mover", "pick"),
        ("etapa", "PICK_STARTED"), ("garra", "fechar"),     # inicio da pega
        ("mover", "pre_pick"),
        ("etapa", "PICK_CLEAR"),                            # braco fora do Pioneer: libera
        ("etapa", "IR_PLACE"), ("mover", pre_place), ("mover", place),
        ("etapa", "PLACING"), ("garra", "abrir"),
        ("mover", pre_place),
        ("etapa", "HOME"), ("mover", "home"),               # fim do ciclo: descanso
    ]


def poses_do_roteiro(destino):
    return sorted(set(v for k, v in roteiro_transferencia(destino) if k == "mover"))


def em_home(atual, home, tol=math.radians(2.0)):
    """Braco parado na pose 'home' (todas as juntas dentro de tol)?"""
    return all(abs(float(atual[j]) - float(home[j])) < tol for j in home)


def saida_segura_home(atual, poses, limiar_abaixado_rad=math.radians(15.0)):
    """Sequencia segura de poses para levar o braco do estado 'atual' ate 'home'
    (usada pelo comando de Reset da IHM).

    Se o braco estiver abaixado (shoulder_2_joint > limiar), sobe PRIMEIRO pela
    pre-pose correspondente ao setor de J1 (pre_pick perto de C4, pre_place_esquerda
    a esquerda, pre_place_direita a direita) antes de girar para 'home'."""
    home = poses.get("home")
    if not home or not isinstance(home, dict):
        return ["home"]
    if atual and all(j in atual for j in home) and em_home(atual, home):
        return []
    seq = []
    if atual and "shoulder_2_joint" in atual and "shoulder_1_joint" in atual:
        j1 = float(atual["shoulder_1_joint"])
        j2 = float(atual["shoulder_2_joint"])
        if j2 > float(home.get("shoulder_2_joint", 0.0)) + limiar_abaixado_rad:
            if j1 > math.radians(40.0) and "pre_place_esquerda" in poses:
                pre = "pre_place_esquerda"
            elif j1 < math.radians(-25.0) and "pre_place_direita" in poses:
                pre = "pre_place_direita"
            elif "pre_pick" in poses:
                pre = "pre_pick"
            else:
                pre = None
            if pre and pre != "home":
                p_pre = poses[pre]
                if not (isinstance(p_pre, dict) and em_home(p_pre, home)):
                    seq.append(pre)
    seq.append("home")
    return seq


# ------------------------------------------------- conexao com o MoveIt
def conectar_move_group(moveit_commander, nome_grupo, espera_s=10.0):
    """Cria o MoveGroupCommander esperando o move_group subir.

    O padrao do moveit_commander e esperar so 5 s: na VM o move_group leva 10-20 s
    para carregar e o no morria com "Unable to connect to move_group action server".
    Aqui tenta de novo indefinidamente (ate o shutdown), avisando no log."""
    import rospy
    tentativa = 0
    while not rospy.is_shutdown():
        tentativa += 1
        try:
            try:
                return moveit_commander.MoveGroupCommander(nome_grupo, wait_for_servers=espera_s)
            except TypeError:   # moveit_commander sem o argumento wait_for_servers
                return moveit_commander.MoveGroupCommander(nome_grupo)
        except RuntimeError as e:
            rospy.logwarn("Aguardando o move_group (MoveIt) subir... tentativa %d (%s)", tentativa, e)
            rospy.sleep(1.0)
    raise rospy.ROSInterruptException("shutdown antes de conectar ao move_group")


# --------------------------------------------- esperar o braco chegar/parar
# O driver do TM conclui a action de trajetoria quando ENVIA os pontos ao
# controlador, nao quando o braco CHEGA (e com o % de velocidade do TMflow o braco
# real e bem mais lento). Planejar o proximo movimento antes disso faz o MoveIt
# recusar: "start point deviates from current robot state".
TOL_CHEGADA_RAD = math.radians(0.5)
LIMIAR_PARADO_RAD = math.radians(0.05)   # variacao maxima entre leituras (0.1 s) para "parado"


class Acompanhamento(object):
    """Logica pura de 'chegou e parou' (testavel sem ROS): alimente com leituras."""

    def __init__(self, alvo=None, tol=TOL_CHEGADA_RAD, estavel_s=0.5):
        self.alvo, self.tol, self.estavel_s = alvo, tol, estavel_s
        self.anterior, self.t_estavel = None, None

    def atualizar(self, atual, t):
        parado = (self.anterior is not None and
                  max(abs(float(atual[j]) - float(self.anterior[j])) for j in atual) < LIMIAR_PARADO_RAD)
        chegou = self.alvo is None or max(abs(float(atual[j]) - float(self.alvo[j]))
                                          for j in self.alvo) < self.tol
        self.anterior = dict(atual)
        if parado and chegou:
            if self.t_estavel is None:
                self.t_estavel = t
            return t - self.t_estavel >= self.estavel_s
        self.t_estavel = None
        return False


def esperar_parado(grupo, alvo=None, timeout=120.0, tol=TOL_CHEGADA_RAD, cancelado=None):
    """Bloqueia ate o braco estar PARADO (e, se 'alvo', dentro de tol do alvo).
    'cancelado': funcao opcional; se retornar True (ex.: emergencia), desiste na hora.
    Retorna (ok, leitura_atual)."""
    import time
    import rospy
    nomes = grupo.get_active_joints()
    acomp = Acompanhamento(alvo, tol)
    fim = time.time() + timeout
    atual = None
    while time.time() < fim and not rospy.is_shutdown():
        if cancelado is not None and cancelado():
            return False, atual
        atual = dict(zip(nomes, grupo.get_current_joint_values()))
        if acomp.atualizar(atual, time.time()):
            return True, atual
        rospy.sleep(0.1)
    return False, atual


# ------------------------------------------------------------ movimento PTP
# Interpolacao LINEAR das juntas entre a pose atual e o destino (como o PTP do
# TMflow): caminho suave e previsivel, sem o "zigue-zague" do planejador por
# amostragem (OMPL) e sem singularidade (nao ha calculo cartesiano no caminho).
JA_NA_POSE = "ja_na_pose"
SEM_SERVICO = "sem_servico_validade"
PASSO_PTP_RAD = math.radians(2.0)     # distancia maxima entre pontos conferidos
TOL_JA_NA_POSE_RAD = math.radians(0.2)


def interpolar(inicio, fim, nomes, passo_max=PASSO_PTP_RAD):
    """Pontos [posicoes na ordem 'nomes'] de inicio ate fim (inclusive), em linha reta
    no espaco das juntas, com no maximo 'passo_max' rad de variacao por junta."""
    maior = max(abs(float(fim[j]) - float(inicio[j])) for j in nomes)
    n = max(1, int(math.ceil(maior / passo_max)))
    return [[float(inicio[j]) + (float(fim[j]) - float(inicio[j])) * k / float(n) for j in nomes]
            for k in range(n + 1)]


def ja_na_pose(atual, alvo, nomes, tol=TOL_JA_NA_POSE_RAD):
    return max(abs(float(alvo[j]) - float(atual[j])) for j in nomes) < tol


def planejar_ptp(grupo, alvo, limites, vel_scaling, acc_scaling=None):
    """Trajetoria PTP conferida (limites + colisao do MoveIt) e temporizada.

    Retorna (RobotTrajectory, '') ou (None, motivo). motivo == JA_NA_POSE quando nao ha
    o que mover; == SEM_SERVICO quando nao da para conferir colisao (use o OMPL)."""
    import rospy
    from moveit_msgs.msg import RobotTrajectory
    from moveit_msgs.srv import GetStateValidity, GetStateValidityRequest
    from trajectory_msgs.msg import JointTrajectoryPoint

    nomes = grupo.get_active_joints()
    atual = dict(zip(nomes, grupo.get_current_joint_values()))
    if ja_na_pose(atual, alvo, nomes):
        return None, JA_NA_POSE
    pontos = interpolar(atual, alvo, nomes)
    v = violacoes_trajetoria(nomes, pontos, limites)
    if v:
        return None, "fora da area de trabalho: " + v[0]

    try:
        rospy.wait_for_service("/check_state_validity", timeout=2.0)
    except rospy.ROSException:
        return None, SEM_SERVICO
    validade = rospy.ServiceProxy("/check_state_validity", GetStateValidity)
    req = GetStateValidityRequest()
    req.group_name = grupo.get_name()
    req.robot_state.joint_state.name = list(nomes)
    for i, pos in enumerate(pontos):
        req.robot_state.joint_state.position = list(pos)
        resp = validade(req)
        if not resp.valid:
            corpos = sorted(set("%s/%s" % (c.contact_body_1, c.contact_body_2) for c in resp.contacts))
            return None, "colisao no ponto %d/%d (%s)" % (i + 1, len(pontos), ", ".join(corpos) or "?")

    traj = RobotTrajectory()
    traj.joint_trajectory.joint_names = list(nomes)
    for pos in pontos:
        p = JointTrajectoryPoint()
        p.positions = list(pos)
        traj.joint_trajectory.points.append(p)
    # velocidades/aceleracoes e tempos respeitando os limites do robo, escalados.
    # A aceleracao TAMBEM precisa ser limitada: sem isso a trajetoria fica mais
    # agressiva do que o braco consegue seguir e o MoveIt aborta a execucao.
    acc = vel_scaling if acc_scaling is None else acc_scaling
    try:
        traj = grupo.retime_trajectory(grupo.get_current_state(), traj, vel_scaling, acc)
    except TypeError:   # moveit_commander antigo: so aceita o fator de velocidade
        traj = grupo.retime_trajectory(grupo.get_current_state(), traj, vel_scaling)
    if not traj.joint_trajectory.points:
        return None, "falha ao temporizar a trajetoria"
    return traj, ""
