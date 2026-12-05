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
