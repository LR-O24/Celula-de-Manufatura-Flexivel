#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""No do robo TM: Action Server 'transfer_piece' (celula_integrada/TransferPiece).

Modos (~modo):
  moveit   : MoveIt! (move_group) move o braco real (sim:=false) ou o fake
             controller do MoveIt (sim:=true); gripper via tm_msgs/SetIO.
  simulado : sem MoveIt nem braco; cada etapa so espera ~tempo_etapa segundos.
             Serve para testar Maestro + Pioneer quando o TM nao esta disponivel.

Sequencia (feedback 'etapa'):
  IR_PRE_PICK -> PICK_STARTED -> PICK_CLEAR -> IR_PLACE -> PLACING -> HOME
"""
import os
import sys

import actionlib
import rospy
import yaml

from celula_integrada.msg import (TransferPieceAction, TransferPieceFeedback,
                                  TransferPieceResult)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tm_seguranca as seg  # noqa: E402


class Preemptado(Exception):
    pass


class TMNode(object):
    def __init__(self):
        with open(rospy.get_param("~poses")) as f:
            self.cfg = yaml.safe_load(f)
        self.poses = dict(self.cfg.get("poses") or {})     # placeholders (so para simulacao)
        self.gravadas = set()
        caminho_grav = rospy.get_param("~poses_gravadas", "")
        if caminho_grav and os.path.exists(caminho_grav):
            with open(caminho_grav) as f:
                grav = (yaml.safe_load(f) or {}).get("poses") or {}
            for nome in [n for n, p in grav.items() if all(abs(v) < 1e-6 for v in p.values())]:
                rospy.logwarn("Pose gravada '%s' esta toda zerada (gravada sem conexao com o "
                              "braco?) e sera IGNORADA. Grave de novo.", nome)
                del grav[nome]
            self.poses.update(grav)                          # {junta: rad} ensinadas no braco
            self.gravadas = set(grav)
        # Area de trabalho (ex.: J1 entre -90 e 90 graus): poses fora dela sao descartadas.
        self.limites = seg.limites_rad(self.cfg)
        rospy.loginfo("Area de trabalho: %s", self.limites or "sem limites")
        for nome in sorted(self.gravadas):
            v = seg.violacoes(self.poses[nome], self.limites)
            if v:
                rospy.logerr("Pose '%s' FORA da area de trabalho (%s): sera IGNORADA.",
                             nome, "; ".join(v))
                self.gravadas.discard(nome)
                del self.poses[nome]
        # No braco real, so move para poses ENSINADAS (gravar_pose.py), nunca placeholders.
        self.exigir_gravadas = bool(rospy.get_param("~exigir_poses_gravadas", True))
        rospy.loginfo("Poses gravadas: %s", sorted(self.gravadas) or "nenhuma")
        self.modo = rospy.get_param("~modo", "moveit")
        self.simular_gripper = rospy.get_param("~simular_gripper", False) or self.modo == "simulado"
        self.tempo_etapa = float(rospy.get_param("~tempo_etapa", 2.0))

        # ptp: juntas interpoladas em linha reta (suave, como o PTP do TMflow; padrao)
        # ompl: planejador por amostragem do MoveIt (pode fazer "zigue-zague")
        self.modo_movimento = str(self.cfg.get("modo_movimento", "ptp")).lower()
        self.vel_scaling = float(self.cfg.get("vel_scaling", 0.2))

        self.group = None
        if self.modo == "moveit":
            import moveit_commander
            moveit_commander.roscpp_initialize(sys.argv)
            nome_grupo = rospy.get_param("~grupo", self.cfg.get("grupo_moveit", "tmr_arm"))
            self.group = moveit_commander.MoveGroupCommander(nome_grupo)
            self.group.set_max_velocity_scaling_factor(self.cfg.get("vel_scaling", 0.2))
            self.group.set_max_acceleration_scaling_factor(self.cfg.get("acc_scaling", 0.2))
            self.group.set_planning_time(self.cfg.get("planning_time", 10.0))
            if self.limites:
                # o planejador nao pode sair da area de trabalho em nenhum ponto do caminho
                self.group.set_path_constraints(seg.restricao_caminho(self.limites))
            rospy.loginfo("MoveIt! pronto (grupo %s, frame %s, efetuador %s, movimento %s)", nome_grupo,
                          self.group.get_planning_frame(), self.group.get_end_effector_link(),
                          self.modo_movimento)
        else:
            rospy.logwarn("tm_node em modo SIMULADO: nenhum movimento real sera executado.")

        self.io = None
        g = self.cfg["gripper"]
        if not self.simular_gripper:
            from tm_msgs.srv import SetIO, SetIORequest
            self.SetIORequest = SetIORequest
            rospy.loginfo("Aguardando servico %s...", g["servico"])
            rospy.wait_for_service(g["servico"], timeout=30)
            self.io = rospy.ServiceProxy(g["servico"], SetIO)
        else:
            rospy.logwarn("Gripper SIMULADO (apenas log).")

        self.server = actionlib.SimpleActionServer(
            "transfer_piece", TransferPieceAction, self.execute, auto_start=False)
        self.server.start()
        if self.group is not None and rospy.get_param("~ir_home_ao_iniciar", False):
            self.ir_para("home")
        rospy.loginfo("tm_node pronto (action: transfer_piece, modo: %s).", self.modo)

    # ----------------------------------------------------------- primitivas
    def tem_pose(self, nome):
        """Pose disponivel? No braco real, so as ensinadas contam."""
        if self.group is not None and self.exigir_gravadas:
            return nome in self.gravadas
        return nome in self.poses

    def ir_para(self, nome):
        if self.group is None:
            rospy.loginfo("[simulado] movendo para %s", nome)
            rospy.sleep(self.tempo_etapa)
            return True
        if self.exigir_gravadas and nome not in self.gravadas:
            rospy.logerr("Pose '%s' nao foi ensinada (rosrun celula_integrada gravar_pose.py %s); "
                         "movimento recusado.", nome, nome)
            return False
        alvo = self.poses[nome]
        # dict {junta: rad} (gravar_pose.py) ou lista na ordem do grupo (placeholders)
        if not isinstance(alvo, dict):
            alvo = dict(zip(self.group.get_active_joints(), alvo))
        v = seg.violacoes(alvo, self.limites)
        if v:
            rospy.logerr("Pose '%s' fora da area de trabalho (%s); movimento recusado.", nome, "; ".join(v))
            return False
        atual = dict(zip(self.group.get_active_joints(), self.group.get_current_joint_values()))
        v = seg.violacoes(atual, self.limites)
        if v:
            rospy.logerr("Braco esta fora da area de trabalho (%s); leve-o para dentro pelo TMflow.",
                         "; ".join(v))
            return False
        # planeja -> confere cada ponto -> executa (nunca executa um plano nao conferido)
        traj = None
        if self.modo_movimento == "ptp":
            traj, motivo = seg.planejar_ptp(self.group, alvo, self.limites, self.vel_scaling)
            if motivo == seg.JA_NA_POSE:
                rospy.loginfo("Ja na pose '%s'; nada a mover.", nome)
                return True
            if traj is None and motivo != seg.SEM_SERVICO:
                rospy.logerr("Movimento PTP ate '%s' recusado: %s", nome, motivo)
                return False
            if traj is None:
                rospy.logwarn("Sem /check_state_validity para conferir o PTP; usando o OMPL.")
        if traj is None:
            self.group.set_joint_value_target(dict(alvo))
            traj = seg.extrair_trajetoria(self.group.plan())
            self.group.clear_pose_targets()
        if traj is None:
            rospy.logerr("MoveIt! nao encontrou plano ate '%s' dentro da area de trabalho", nome)
            return False
        v = seg.checar_trajetoria(traj, self.limites)
        if v:
            rospy.logerr("Trajetoria ate '%s' sai da area de trabalho (%s); recusada.", nome, v[0])
            return False
        ok = self.group.execute(traj, wait=True)
        self.group.stop()
        if not ok:
            rospy.logerr("MoveIt! falhou ao executar ate '%s'", nome)
        return ok

    def _set_io(self, estado):
        g = self.cfg["gripper"]
        if self.io is None:
            rospy.loginfo("[gripper simulado] estado=%s", estado)
        else:
            req = self.SetIORequest()
            req.module = self.SetIORequest.MODULE_ENDEFFECTOR
            req.type = self.SetIORequest.TYPE_DIGITAL_OUT
            req.pin = int(g["pin"])
            req.state = float(estado)
            resp = self.io(req)
            if hasattr(resp, "ok") and not resp.ok:
                raise RuntimeError("SetIO recusado pelo tm_driver")
        rospy.sleep(g.get("tempo_acionamento", 0.8))

    def fechar_gripper(self):
        self._set_io(self.cfg["gripper"]["fechar_estado"])

    def abrir_gripper(self):
        self._set_io(self.cfg["gripper"]["abrir_estado"])

    # --------------------------------------------------------------- action
    def execute(self, goal):
        fb = TransferPieceFeedback()
        res = TransferPieceResult()
        chave_place = "place_" + goal.destino
        rospy.loginfo("Pedido: retirar %s do Pioneer e depositar na %s", goal.peca, goal.destino)

        def etapa(nome):
            if self.server.is_preempt_requested():
                raise Preemptado()
            fb.etapa = nome
            self.server.publish_feedback(fb)
            rospy.loginfo("etapa: %s", nome)

        def mover(nome):
            if not self.ir_para(nome):
                raise RuntimeError("falha ao ir para %s" % nome)

        if not self.tem_pose(chave_place):
            res.success, res.message = False, "destino invalido: %s" % goal.destino
            self.server.set_aborted(res)
            return

        try:
            # Retirada (sobre o Pioneer). O Pioneer esta parado em C4.
            etapa("IR_PRE_PICK")
            self.abrir_gripper()
            mover("pre_pick")
            mover("pick")
            etapa("PICK_STARTED")      # inicio da pega confirmado ao Maestro
            self.fechar_gripper()
            mover("pre_pick")          # ergue a peca acima do Pioneer
            etapa("PICK_CLEAR")        # braco livre do Pioneer: pode partir
            # Transferencia para a mesa de deposito (em paralelo com o Pioneer)
            etapa("IR_PLACE")
            mover("pre_" + chave_place if self.tem_pose("pre_" + chave_place) else chave_place)
            mover(chave_place)
            etapa("PLACING")
            self.abrir_gripper()
            if self.tem_pose("pre_" + chave_place):
                mover("pre_" + chave_place)
            etapa("HOME")
            mover("home")
        except Preemptado:
            rospy.logwarn("Missao do TM preemptada; voltando para home.")
            self.ir_para("home")
            res.success, res.message = False, "preemptado"
            self.server.set_preempted(res)
            return
        except Exception as e:
            rospy.logerr("TM abortado: %s", e)
            res.success, res.message = False, str(e)
            self.server.set_aborted(res)
            return

        res.success, res.message = True, "peca %s depositada (%s)" % (goal.peca, goal.destino)
        self.server.set_succeeded(res)


if __name__ == "__main__":
    rospy.init_node("tm_node")
    TMNode()
    rospy.spin()
