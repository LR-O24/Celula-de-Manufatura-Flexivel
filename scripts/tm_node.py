#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""No do robo TM: Action Server 'transfer_piece' (celula_integrada/TransferPiece).

Modos (~modo):
  moveit   : MoveIt! (move_group) move o braco real (sim:=false) ou o fake
             controller do MoveIt (sim:=true); gripper via tm_msgs/SetIO.
  simulado : sem MoveIt nem braco; cada etapa so espera ~tempo_etapa segundos.
             Serve para testar Maestro + Pioneer quando o TM nao esta disponivel.

Roteiro (sempre pelas pre-poses; todas obrigatorias):
  home -> pre_pick -> pick -> pre_pick -> pre_place_X -> place_X -> pre_place_X -> home
Feedback 'etapa': IR_PRE_PICK -> PICK_STARTED -> PICK_CLEAR -> IR_PLACE -> PLACING -> HOME
Publica ~estado (std_msgs/String, latched, 2 Hz): HOME | OCUPADO | FORA_DE_HOME.
"""
import json
import os
import sys

import actionlib
import rospy
import yaml
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger, TriggerResponse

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
        self.acc_scaling = float(self.cfg.get("acc_scaling", self.vel_scaling))
        # tempo maximo para o braco chegar/parar (o % de velocidade do TMflow deixa lento)
        self.timeout_chegada = float(self.cfg.get("timeout_chegada_s", 120.0))

        self.group = None
        if self.modo == "moveit":
            import moveit_commander
            moveit_commander.roscpp_initialize(sys.argv)
            nome_grupo = rospy.get_param("~grupo", self.cfg.get("grupo_moveit", "tmr_arm"))
            self.group = seg.conectar_move_group(moveit_commander, nome_grupo)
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

        self.ocupado = False
        self.etapa_atual = "IDLE"
        self.acao_atual = "Aguardando em Home"
        self.pose_alvo = "home"
        self.garra_estado = "aberta"
        self.estado_pub = rospy.Publisher("~estado", String, queue_size=1, latch=True)
        self.telemetria_pub = rospy.Publisher("~telemetria", String, queue_size=1, latch=True)
        rospy.Subscriber("~set_vel_scaling", Float32, self._set_vel_cb, queue_size=1)
        self.srv_home = rospy.Service("~ir_home", Trigger, self._srv_ir_home)
        # Emergencia da IHM: PARA o braco (STOP no Listen node do TMflow) e bloqueia
        # novos movimentos ate o reset (Bool False). Nao substitui o botao fisico.
        self.emergencia = False
        rospy.Subscriber("/celula/emergencia", Bool, self._emergencia_cb, queue_size=1)

        self.server = actionlib.SimpleActionServer(
            "transfer_piece", TransferPieceAction, self.execute, auto_start=False)
        self.server.start()
        if self.group is not None and rospy.get_param("~ir_home_ao_iniciar", False):
            self.ir_para("home")
        self._publicar_estado()
        rospy.Timer(rospy.Duration(0.5), self._publicar_estado)   # /tm_node/estado a 2 Hz
        rospy.loginfo("tm_node pronto (action: transfer_piece, modo: %s).", self.modo)

    # ----------------------------------------------------------- primitivas
    def tem_pose(self, nome):
        """Pose disponivel? No braco real, so as ensinadas contam."""
        if self.group is not None and self.exigir_gravadas:
            return nome in self.gravadas
        return nome in self.poses

    def _emergencia_cb(self, msg):
        if not msg.data:
            if self.emergencia:
                rospy.logwarn("Emergencia liberada (reset da IHM): movimentos permitidos de novo.")
            self.emergencia = False
            return
        if self.emergencia:
            return
        self.emergencia = True
        rospy.logerr("EMERGENCIA da IHM: parando o braco.")
        self.acao_atual = "PARADO (EMERGENCIA)"
        if self.group is not None:
            try:
                self.group.stop()              # cancela a trajetoria no MoveIt
            except Exception:
                pass
            try:                               # e para o controlador do TM de fato
                from tm_msgs.srv import SetEvent, SetEventRequest
                rospy.wait_for_service("tm_driver/set_event", timeout=1.0)
                rospy.ServiceProxy("tm_driver/set_event", SetEvent)(
                    SetEventRequest(func=SetEventRequest.STOP, arg0=0, arg1=0))
            except Exception as e:
                rospy.logerr("Nao foi possivel enviar STOP ao tm_driver (%s): use o botao fisico!", e)
        if self.server.is_active():
            self.server.preempt_request = True
        self._publicar_estado()

    def ir_para(self, nome):
        if self.emergencia:
            rospy.logerr("Emergencia ativa: movimento ate '%s' recusado.", nome)
            return False
        self.pose_alvo = nome
        self.acao_atual = "Movendo para %s" % nome
        self._publicar_estado()
        if self.group is None:
            rospy.loginfo("[simulado] movendo para %s", nome)
            rospy.sleep(max(0.2, self.tempo_etapa * (0.2 / max(0.05, self.vel_scaling))))
            self.acao_atual = "Em %s" % nome
            self._publicar_estado()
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
        # so planeja a partir do braco PARADO (senao o ponto inicial ja esta errado)
        parado, atual = seg.esperar_parado(self.group, None, timeout=self.timeout_chegada,
                                              cancelado=lambda: self.emergencia)
        if not parado:
            rospy.logerr("Braco nao parou em %.0f s; movimento ate '%s' recusado.", self.timeout_chegada, nome)
            return False
        v = seg.violacoes(atual, self.limites)
        if v:
            rospy.logerr("Braco esta fora da area de trabalho (%s); leve-o para dentro pelo TMflow.",
                         "; ".join(v))
            return False
        # planeja -> confere cada ponto -> executa (nunca executa um plano nao conferido)
        traj = None
        if self.modo_movimento == "ptp":
            traj, motivo = seg.planejar_ptp(self.group, alvo, self.limites, self.vel_scaling, self.acc_scaling)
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
        if not ok:
            self.group.stop()
            rospy.logerr("MoveIt! falhou ao executar ate '%s'", nome)
            return False
        # o execute() do driver retorna antes do braco chegar: espera a CHEGADA real
        chegou, atual = seg.esperar_parado(self.group, alvo, timeout=self.timeout_chegada,
                                              cancelado=lambda: self.emergencia)
        if not chegou:
            rospy.logerr("Braco nao chegou em '%s' em %.0f s.", nome, self.timeout_chegada)
            return False
        rospy.loginfo("Chegou em '%s'.", nome)
        self.acao_atual = "Em %s" % nome
        self._publicar_estado()
        return True

    def _set_vel_cb(self, msg):
        v = max(0.05, min(1.0, float(msg.data)))
        self.vel_scaling = v
        self.acc_scaling = v
        if self.group is not None:
            try:
                self.group.set_max_velocity_scaling_factor(v)
                self.group.set_max_acceleration_scaling_factor(v)
            except Exception as e:
                rospy.logwarn("Falha ao ajustar escala de velocidade no MoveIt: %s", e)
        rospy.loginfo("Escala de velocidade do TM ajustada para %.0f%%", v * 100.0)
        self._publicar_estado()

    def _srv_ir_home(self, _req):
        if self.ocupado:
            return TriggerResponse(success=False,
                                   message="Braco ocupado; cancele/emergencia antes de resetar")
        if self.exigir_gravadas and self.group is not None and "home" not in self.gravadas:
            return TriggerResponse(success=False, message="Pose 'home' nao ensinada")
        self.ocupado = True
        self.etapa_atual = "RESET_HOME"
        self.acao_atual = "Retornando para Home"
        self._publicar_estado()
        try:
            if self.group is None:
                ok = self.ir_para("home")
            else:
                nomes = self.group.get_active_joints()
                atual = dict(zip(nomes, self.group.get_current_joint_values()))
                seq = seg.saida_segura_home(atual, self.poses)
                ok = True
                for alvo in seq:
                    if alvo in self.poses and not self.ir_para(alvo):
                        ok = False
                        break
            self.etapa_atual = "IDLE" if ok else "ERRO"
            self.acao_atual = "Aguardando em Home" if ok else "Falha ao retornar para Home"
            return TriggerResponse(success=ok,
                                   message="Braco em home" if ok else "Falha ao levar braco para home")
        except Exception as e:
            self.etapa_atual = "ERRO"
            self.acao_atual = "Erro no reset: %s" % e
            return TriggerResponse(success=False, message=str(e))
        finally:
            self.ocupado = False
            self._publicar_estado()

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
        self.acao_atual = "Fechando garra"
        self._publicar_estado()
        self._set_io(self.cfg["gripper"]["fechar_estado"])
        self.garra_estado = "fechada"
        self._publicar_estado()

    def abrir_gripper(self):
        self.acao_atual = "Abrindo garra"
        self._publicar_estado()
        self._set_io(self.cfg["gripper"]["abrir_estado"])
        self.garra_estado = "aberta"
        self._publicar_estado()

    # --------------------------------------------------------------- action
    def execute(self, goal):
        fb = TransferPieceFeedback()
        res = TransferPieceResult()
        rospy.loginfo("Pedido: retirar %s do Pioneer e depositar na %s", goal.peca, goal.destino)
        ultima = {"pose": None}

        def etapa(nome):
            if self.server.is_preempt_requested():
                raise Preemptado()
            self.etapa_atual = nome
            self.acao_atual = "Etapa %s (%s -> %s)" % (nome, goal.peca, goal.destino)
            fb.etapa = nome
            self.server.publish_feedback(fb)
            self._publicar_estado()
            rospy.loginfo("etapa: %s", nome)

        def mover(nome):
            # registra o ALVO antes de mover: se falhar no meio do caminho, o braco
            # esta perto dele e a saida segura e pela pre-pose desse alvo
            ultima["pose"] = nome
            if not self.ir_para(nome):
                raise RuntimeError("falha ao ir para %s" % nome)

        # Todas as poses do roteiro (inclusive as pre-poses) sao obrigatorias.
        if goal.destino not in ("esquerda", "direita"):
            res.success, res.message = False, "destino invalido: %s" % goal.destino
            self.server.set_aborted(res)
            return
        faltam = [p for p in seg.poses_do_roteiro(goal.destino) if not self.tem_pose(p)]
        if faltam:
            res.success, res.message = False, "poses nao ensinadas: %s" % ", ".join(faltam)
            rospy.logerr("Pedido recusado: %s", res.message)
            self.server.set_aborted(res)
            return

        self.ocupado = True
        try:
            # home -> pre_pick -> pick -> pre_pick -> pre_place_X -> place_X -> pre_place_X -> home
            for tipo, valor in seg.roteiro_transferencia(goal.destino):
                if tipo == "etapa":
                    etapa(valor)
                elif tipo == "garra":
                    (self.abrir_gripper if valor == "abrir" else self.fechar_gripper)()
                else:
                    if self.server.is_preempt_requested():
                        raise Preemptado()
                    mover(valor)
        except Preemptado:
            if self.emergencia:
                # emergencia: o braco fica PARADO onde esta (nada de voltar sozinho)
                rospy.logerr("Missao do TM interrompida por EMERGENCIA; braco parado.")
                self.etapa_atual = "EMERGENCIA"
                self.acao_atual = "PARADO (EMERGENCIA) - use Reset na IHM"
                res.success, res.message = False, "emergencia"
                self.server.set_preempted(res)
                return
            rospy.logwarn("Missao do TM preemptada; voltando para home pela pre-pose.")
            self.etapa_atual = "PREEMPTADO"
            self.acao_atual = "Cancelado; voltando para Home"
            self._publicar_estado()
            em_home = self._voltar_home(ultima["pose"], goal.destino)
            self.etapa_atual = "IDLE" if em_home else "ERRO"
            self.acao_atual = "Aguardando em Home" if em_home else "Cancelado fora de Home"
            res.success, res.message = False, "preemptado"
            self.server.set_preempted(res)
            return
        except Exception as e:
            if self.emergencia:
                rospy.logerr("Missao do TM interrompida por EMERGENCIA (%s); braco parado.", e)
                self.etapa_atual = "EMERGENCIA"
                self.acao_atual = "PARADO (EMERGENCIA) - use Reset na IHM"
                res.success, res.message = False, "emergencia"
                self.server.set_aborted(res)
                return
            rospy.logerr("TM abortado: %s. Voltando para home pela pre-pose.", e)
            self.etapa_atual = "ERRO"
            self.acao_atual = "Erro (%s); voltando para Home" % e
            self._publicar_estado()
            rospy.sleep(1.0)    # deixa o braco/driver assentar antes do movimento de retorno
            em_home = self._voltar_home(ultima["pose"], goal.destino)
            res.success = False
            res.message = "%s; braco %s" % (e, "voltou para home" if em_home else "NAO voltou para home")
            self.acao_atual = "Abortado (em Home)" if em_home else "Abortado (FORA de Home)"
            if not em_home:
                rospy.logerr("O braco NAO conseguiu voltar para home: leve-o pelo TMflow ou "
                             "com 'rosrun celula_integrada testar_pose.py home'.")
            self.server.set_aborted(res)
            return
        finally:
            self.ocupado = False
            self._publicar_estado()

        self.etapa_atual = "IDLE"
        self.acao_atual = "Aguardando em Home"
        self._publicar_estado()
        res.success, res.message = True, "peca %s depositada (%s)" % (goal.peca, goal.destino)
        self.server.set_succeeded(res)

    def _voltar_home(self, ultima_pose, destino):
        """Volta para home saindo PRIMEIRO pela pre-pose (nunca arrasta pela peca/mesa).
        Tenta ate 2 vezes cada trecho. Retorna True se terminou em home."""
        saida = {"pick": "pre_pick", "place_" + destino: "pre_place_" + destino}.get(ultima_pose)
        for alvo in ([saida] if saida else []) + ["home"]:
            for tentativa in (1, 2):
                if self.ir_para(alvo):
                    break
                rospy.logwarn("Retorno: falha ao ir para %s (tentativa %d)", alvo, tentativa)
                rospy.sleep(1.0)
            else:
                return False
        return True

    # ------------------------------------------------- estado para o Maestro
    def _publicar_estado(self, _evento=None):
        """HOME | OCUPADO | FORA_DE_HOME (o Pioneer so parte com o braco em HOME)."""
        if self.ocupado:
            estado = "OCUPADO"
        elif self.group is None:
            estado = "HOME"                       # modo simulado
        else:
            try:
                nomes = self.group.get_active_joints()
                atual = dict(zip(nomes, self.group.get_current_joint_values()))
                home = self.poses.get("home")
                disponivel = ("home" in self.gravadas) if self.exigir_gravadas else (home is not None)
                if not disponivel:
                    estado = "FORA_DE_HOME"           # sem 'home' ensinada nao da para confirmar
                else:
                    if not isinstance(home, dict):
                        home = dict(zip(nomes, home))
                    estado = "HOME" if seg.em_home(atual, home) else "FORA_DE_HOME"
            except Exception:
                estado = "FORA_DE_HOME"
        self.estado_pub.publish(String(estado))
        tele = {
            "estado": estado,
            "ocupado": bool(self.ocupado),
            "etapa": self.etapa_atual,
            "acao": self.acao_atual,
            "pose_alvo": self.pose_alvo,
            "garra": self.garra_estado,
            "vel_scaling": round(float(self.vel_scaling), 3),
            "acc_scaling": round(float(self.acc_scaling), 3),
            "modo": self.modo,
            "simular_gripper": bool(self.simular_gripper),
        }
        self.telemetria_pub.publish(String(json.dumps(tele)))


if __name__ == "__main__":
    rospy.init_node("tm_node")
    TMNode()
    rospy.spin()
