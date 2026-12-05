#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""No Maestro: integrador da celula de manufatura flexivel.

Coordena o Pioneer 3DX (action move_base + /amcl_pose + /odom) e o braco TM
(action transfer_piece). Compativel com Python 2.7 (Melodic) e 3 (Noetic).

Maquina de estados de cada missao (fila ja ordenada por prioridade):

    IR_COLETA -> CARREGANDO -> [ESPERA_TM] -> IR_ENTREGA -> VALIDA_POSE
              -> HANDSHAKE -> LIBERADO  (Pioneer segue para a proxima missao
                                         enquanto o TM termina a deposicao)
"""
import json
import math
import os
import shutil
import threading
import time

import actionlib
import rospy
import tf.transformations as tft
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger, TriggerResponse

from celula_integrada.msg import TransferPieceAction, TransferPieceGoal

import celula_util as cu
import ordenacao

# Nomes do parametro de velocidade linear maxima do DWA conforme a distro:
# Hydro: max_trans_vel | Kinetic+: max_vel_trans | ambos: max_vel_x
CHAVES_VEL_DWA = ("max_vel_x", "max_trans_vel", "max_vel_trans")

NOMES_STATUS = dict((getattr(GoalStatus, n), n) for n in
                    ("PENDING", "ACTIVE", "PREEMPTED", "SUCCEEDED", "ABORTED",
                     "REJECTED", "PREEMPTING", "RECALLING", "RECALLED", "LOST"))


def yaw_de(q):
    return tft.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


class EstatVel(object):
    """Velocidade linear medida pela odometria durante um trecho de navegacao
    (evidencia de que o Pioneer respeitou o max_vel da peca)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.ativo = False
        self.reset()

    def reset(self):
        self.vmax, self.soma, self.n = 0.0, 0.0, 0

    def iniciar(self):
        with self.lock:
            self.reset()
            self.ativo = True

    def parar(self):
        with self.lock:
            self.ativo = False
            media = self.soma / self.n if self.n else 0.0
            return self.vmax, media

    def amostra(self, v):
        with self.lock:
            if self.ativo:
                v = abs(v)
                self.vmax = max(self.vmax, v)
                if v > 0.02:
                    self.soma += v
                    self.n += 1


class Maestro(object):
    def __init__(self):
        g = rospy.get_param
        # ---------------------------------------------------------- parametros
        self.plano_path = g("~plano")
        self.log_path = os.path.expanduser(g("~log", "~/execucao_celula.csv"))
        self.vel_padrao = float(g("~vel_padrao", 0.35))          # trecho de coleta
        self.vel_limite = float(g("~vel_limite_seguranca", 0.6))  # teto absoluto
        self.tempo_carga = float(g("~tempo_carga", 3.0))
        self.nav_timeout = float(g("~nav_timeout", 120.0))
        self.nav_tentativas = int(g("~nav_tentativas", 3))
        self.tol_pos = float(g("~tol_pos", 0.05))                       # m
        self.tol_ang = math.radians(float(g("~tol_ang_deg", 3.0)))      # rad
        self.max_iter_corr = int(g("~max_iter_correcao", 6))
        self.n_amostras = int(g("~n_amostras_amcl", 5))
        # Validacao em C4 so com o AMCL confiante: variancia x/y maxima (m^2). Na bateria 1
        # o normal foi ~0.008; um "ok" saiu com 0.737. Acima do limite, mede de novo.
        self.cov_max = float(g("~cov_max_validacao", 0.05))
        self.max_remedicoes_cov = int(g("~max_remedicoes_cov", 5))
        self.esperar_tm_antes_c4 = bool(g("~esperar_tm_antes_c4", True))
        self.pick_timeout = float(g("~pick_timeout", 90.0))
        self.tm_tentativas = int(g("~tm_tentativas", 2))
        self.evento_liberacao = g("~evento_liberacao", "PICK_CLEAR")
        self.local_final = g("~local_final", "")
        # Partida: Pioneer em C4 (posicao original) e braco em home
        self.exigir_inicio_em_c4 = bool(g("~exigir_inicio_em_c4", True))
        self.tol_inicio_pos = float(g("~tol_inicio_pos", 0.30))                    # m
        self.tol_inicio_ang = math.radians(float(g("~tol_inicio_ang_deg", 20.0)))  # rad
        self.exigir_braco_home = bool(g("~exigir_braco_home", True))
        # Falha do braco: para a bateria com o Pioneer em C4 (nao manda o robo embora
        # com o braco em pose incerta)
        self.abortar_se_tm_falhar = bool(g("~abortar_se_tm_falhar", True))
        self.abortar = None
        self.emergencia = False
        # aguardar_inicio: nao comeca sozinho; espera /maestro/iniciar (botao da IHM) e,
        # ao terminar, volta a esperar (varias baterias sem reiniciar o launch)
        self.aguardar_inicio = bool(g("~aguardar_inicio", False))
        self.evt_iniciar = threading.Event()
        self.ativo = not self.aguardar_inicio
        self.estado_tm = None
        self.dwa_ns = g("~dwa_ns", "/move_base/DWAPlannerROS")
        self.v_ang_corr = float(g("~vel_ang_correcao", 0.3))
        self.v_lin_corr = float(g("~vel_lin_correcao", 0.08))

        # --------------------------------------------------- plano e ordenacao
        self.cfg = ordenacao.carregar(self.plano_path)
        self.locais = dict((k, [float(v) for v in p]) for k, p in self.cfg["locais"].items())
        self.catalogo = self.cfg["catalogo_pecas"]
        self.fila = ordenacao.ordenar(self.cfg)

        self.status_pub = rospy.Publisher("/maestro/status", String, queue_size=1, latch=True)
        self._csv_log = cu.LogCSV(self.log_path, lambda: rospy.Time.now().to_sec(), rospy.loginfo)
        self.log = self._registrar_evento
        self.log("-", "-", "-", "INIT", "plano_arquivo",
                 " ".join(ordenacao.descrever(self.cfg["plano"], self.catalogo)))
        self.log("-", "-", "-", "INIT", "fila_ordenada",
                 " ".join(ordenacao.descrever(self.fila, self.catalogo)))

        # ------------------------------------------------------------- ROS I/O
        self.odom = None
        self.vel = EstatVel()
        self.amcl_lock = threading.Lock()
        self.amcl_msg, self.amcl_cont = None, 0
        rospy.Subscriber("/odom", Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self._amcl_cb, queue_size=5)
        rospy.Subscriber(g("~topico_estado_tm", "/tm_node/estado"), String, self._estado_tm_cb, queue_size=1)
        rospy.Subscriber("/celula/emergencia", Bool, self._emergencia_cb, queue_size=1)
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        self.mb = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self._esperar_servidor(self.mb, "move_base")
        self.tm = actionlib.SimpleActionClient("transfer_piece", TransferPieceAction)
        self._esperar_servidor(self.tm, "transfer_piece (tm_node)")

        self.dwa = None
        self.chaves_vel = []
        try:
            from dynamic_reconfigure.client import Client
            self.dwa = Client(self.dwa_ns, timeout=15)
            cfg_atual = self.dwa.get_configuration(timeout=5) or {}
            self.chaves_vel = [k for k in CHAVES_VEL_DWA if k in cfg_atual]
            rospy.loginfo("DWA reconfiguravel; chaves de velocidade: %s", self.chaves_vel)
        except Exception as e:
            rospy.logwarn("dynamic_reconfigure do DWA indisponivel (%s): max_vel NAO sera aplicada!", e)

        self.amcl_update = rospy.ServiceProxy("request_nomotion_update", Empty)

        # estado da concorrencia com o TM
        self.tm_livre = threading.Event()
        self.tm_livre.set()
        self.liberado = threading.Event()
        self.tm_falhou = False
        rospy.on_shutdown(self._shutdown)
        self.srv_iniciar = rospy.Service("/maestro/iniciar", Trigger, self._srv_iniciar)

    # ----------------------------------------------------------------- util
    def _registrar_evento(self, missao, peca, origem, estado, evento, detalhe=""):
        self._csv_log(missao, peca, origem, estado, evento, detalhe)
        try:
            payload = {
                "ativo": bool(self.ativo),
                "emergencia": bool(self.emergencia),
                "missao": missao,
                "total_missoes": len(self.fila),
                "peca": peca,
                "origem": origem,
                "estado": estado,
                "evento": evento,
                "detalhe": detalhe,
                "fila": [
                    {
                        "idx": k,
                        "peca": item["peca"],
                        "origem": item["origem"],
                        "prioridade": int(self.catalogo[item["peca"]]["prioridade"]),
                        "destino_tm": self.catalogo[item["peca"]]["destino_tm"],
                        "max_vel": float(self.catalogo[item["peca"]]["max_vel"]),
                    }
                    for k, item in enumerate(self.fila)
                ],
            }
            self.status_pub.publish(String(json.dumps(payload)))
        except Exception:
            pass

    def _emergencia_cb(self, msg):
        if not msg.data:
            return
        self.emergencia = True
        self.abortar = "emergencia acionada pela IHM"
        # a mensagem pode chegar ainda durante o __init__: so usa o que ja existe
        for nome in ("mb", "tm"):
            try:
                getattr(self, nome).cancel_all_goals()
            except Exception:
                pass
        self.parar()
        for nome in ("liberado", "tm_livre"):
            evt = getattr(self, nome, None)
            if evt is not None:
                evt.set()
        self.log("-", "-", "-", "EMERGENCIA", "acionada", "parada imediata solicitada")

    # ------------------------------------------------- disparo pela IHM
    def _srv_iniciar(self, _req):
        if self.ativo:
            return TriggerResponse(success=False, message="Maestro ja esta executando uma bateria")
        if not self.aguardar_inicio:
            return TriggerResponse(success=False, message="Maestro nao esta em modo aguardar_inicio")
        self.evt_iniciar.set()
        return TriggerResponse(success=True, message="Bateria do Maestro iniciada (%d missoes)" % len(self.fila))

    def _nova_bateria(self):
        """Zera o estado e abre um CSV novo (o anterior ja foi arquivado em baterias/)."""
        self.abortar, self.emergencia, self.tm_falhou = None, False, False
        self.liberado.clear()
        self.tm_livre.set()
        self.ativo = True
        self._csv_log.fechar()
        self._csv_log = cu.LogCSV(self.log_path, lambda: rospy.Time.now().to_sec(), rospy.loginfo)
        self.log("-", "-", "-", "INIT", "plano_arquivo",
                 " ".join(ordenacao.descrever(self.cfg["plano"], self.catalogo)))
        self.log("-", "-", "-", "INIT", "fila_ordenada",
                 " ".join(ordenacao.descrever(self.fila, self.catalogo)))

    def executar(self):
        if not self.aguardar_inicio:
            self.run()
            return
        while not rospy.is_shutdown():
            self.ativo = False
            self.log("-", "-", "-", "BATERIA", "aguardando_inicio",
                     "clique em 'Plano completo' na IHM (ou rosservice call /maestro/iniciar)")
            rospy.loginfo("Maestro aguardando o inicio pela IHM (/maestro/iniciar)...")
            while not self.evt_iniciar.wait(0.2):
                if rospy.is_shutdown():
                    return
            self.evt_iniciar.clear()
            self._nova_bateria()
            self.run()

    def _esperar_servidor(self, cliente, nome):
        while not rospy.is_shutdown():
            rospy.loginfo("Aguardando action server %s...", nome)
            if cliente.wait_for_server(rospy.Duration(5.0)):
                rospy.loginfo("%s conectado.", nome)
                return
        raise rospy.ROSInterruptException("shutdown")

    def _odom_cb(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_de(p.orientation))
        self.vel.amostra(m.twist.twist.linear.x)

    def _amcl_cb(self, m):
        with self.amcl_lock:
            self.amcl_msg = m
            self.amcl_cont += 1

    def _shutdown(self):
        self.ativo = False
        try:
            self.mb.cancel_all_goals()
            self.cmd_pub.publish(Twist())
        except Exception:
            pass
        self._csv_log.fechar()

    def set_vel(self, v):
        """Reconfigura a velocidade linear maxima do DWA. Retorna o valor lido de volta."""
        v = min(float(v), self.vel_limite)
        if self.dwa is None or not self.chaves_vel:
            return None
        try:
            novo = self.dwa.update_configuration(dict((k, v) for k in self.chaves_vel))
            return novo.get(self.chaves_vel[0], v) if novo else v
        except Exception as e:
            rospy.logwarn("Falha ao reconfigurar velocidade: %s", e)
            return None

    def parar(self):
        self.cmd_pub.publish(Twist())

    # ------------------------------------------------------------ navegacao
    def _goal(self, nome):
        x, y, th = self.locais[nome]
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = "map"
        # Time(0) = "transformacao mais recente": a meta e um ponto fixo no mapa, entao nao
        # depende do relogio da maquina do Maestro (diferenca de relogio entre PCs fazia o
        # move_base recusar a meta com "extrapolation into the past").
        g.target_pose.header.stamp = rospy.Time(0)
        g.target_pose.pose.position.x = x
        g.target_pose.pose.position.y = y
        q = tft.quaternion_from_euler(0, 0, th)
        o = g.target_pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return g

    def navegar(self, ctx, nome, estado):
        """Envia meta ao move_base e aguarda. O desvio de obstaculos dinamicos e
        feito pelo proprio move_base (obstacle_layer + replanejamento)."""
        for tent in range(1, self.nav_tentativas + 1):
            if rospy.is_shutdown() or self.emergencia:
                return False
            self.log(*ctx, estado=estado, evento="inicio_navegacao",
                     detalhe="destino=%s tentativa=%d" % (nome, tent))
            self.vel.iniciar()
            self.mb.send_goal(self._goal(nome))
            terminou = self.mb.wait_for_result(rospy.Duration(self.nav_timeout))
            vmax, vmed = self.vel.parar()
            if not terminou:
                self.mb.cancel_goal()
                self.log(*ctx, estado=estado, evento="timeout_navegacao", detalhe=nome)
                continue
            st = self.mb.get_state()
            if st == GoalStatus.SUCCEEDED:
                self.log(*ctx, estado=estado, evento="chegada",
                         detalhe="%s vel_max_obs=%.3f vel_media=%.3f" % (nome, vmax, vmed))
                return True
            self.log(*ctx, estado=estado, evento="navegacao_falhou",
                     detalhe="%s status=%s" % (nome, NOMES_STATUS.get(st, st)))
            if self.emergencia:
                return False
            rospy.sleep(1.0)
        return False

    # ----------------------------------------------- validacao de pose (C4)
    def _amostra_amcl(self, timeout=2.0):
        """Pede uma atualizacao do AMCL com o robo parado e espera o /amcl_pose novo.
        (O AMCL so publica apos uma atualizacao do filtro; parado, ele nao atualiza.)"""
        with self.amcl_lock:
            antes = self.amcl_cont
        try:
            self.amcl_update()
        except Exception:
            pass
        fim = time.time() + timeout
        while time.time() < fim and not rospy.is_shutdown():
            with self.amcl_lock:
                if self.amcl_cont > antes:
                    return self.amcl_msg, True
            rospy.sleep(0.05)
        with self.amcl_lock:
            return self.amcl_msg, False

    def medir_pose(self):
        """Mediana de N amostras do /amcl_pose (media circular no yaw)."""
        xs, ys, yaws, covs, novas = [], [], [], [], 0
        for _ in range(self.n_amostras):
            m, nova = self._amostra_amcl()
            if m is None:
                raise rospy.ROSException("nenhum /amcl_pose recebido")
            novas += int(nova)
            p = m.pose.pose
            xs.append(p.position.x)
            ys.append(p.position.y)
            yaws.append(yaw_de(p.orientation))
            covs.append(max(m.pose.covariance[0], m.pose.covariance[7]))
        pose = (cu.mediana(xs), cu.mediana(ys), cu.media_circular(yaws))
        return pose, max(covs), novas

    def girar(self, delta):
        """Gira 'delta' rad em malha fechada pela odometria."""
        if self.odom is None or abs(delta) < math.radians(0.3):
            return
        alvo = cu.wrap(self.odom[2] + delta)
        r, t0 = rospy.Rate(20), time.time()
        while not rospy.is_shutdown() and not self.emergencia and time.time() - t0 < 15.0:
            err = cu.wrap(alvo - self.odom[2])
            if abs(err) < math.radians(0.4):
                break
            w = cu.clip(1.0 * err, -self.v_ang_corr, self.v_ang_corr)
            if abs(w) < 0.06:
                w = math.copysign(0.06, err)
            t = Twist()
            t.angular.z = w
            self.cmd_pub.publish(t)
            r.sleep()
        self.parar()

    def andar(self, dist):
        """Avanca (dist > 0) ou recua (dist < 0) em malha fechada pela odometria."""
        if self.odom is None or abs(dist) < 0.005:
            return
        x0, y0 = self.odom[0], self.odom[1]
        sinal = 1.0 if dist > 0 else -1.0
        r, t0 = rospy.Rate(20), time.time()
        while not rospy.is_shutdown() and not self.emergencia and time.time() - t0 < 15.0:
            falta = abs(dist) - math.hypot(self.odom[0] - x0, self.odom[1] - y0)
            if falta < 0.004:
                break
            t = Twist()
            t.linear.x = sinal * cu.clip(0.8 * falta, 0.03, self.v_lin_corr)
            self.cmd_pub.publish(t)
            r.sleep()
        self.parar()

    def validar_e_corrigir(self, ctx, nome):
        alvo = self.locais[nome]
        it, remedicoes = 0, 0
        while it <= self.max_iter_corr:
            if self.emergencia:
                return False
            rospy.sleep(0.5)    # deixa o robo assentar antes de medir
            try:
                pose, cov, novas = self.medir_pose()
            except rospy.ROSException as e:
                self.log(*ctx, estado="VALIDA_POSE", evento="sem_amcl_pose", detalhe=str(e))
                return False
            e, dth, _, _ = cu.erro_pose(alvo, pose)
            det = "iter=%d erro_pos=%.4fm erro_ang=%.2fdeg cov=%.5f amostras_novas=%d/%d" % (
                it, e, math.degrees(dth), cov, novas, self.n_amostras)
            situacao = cu.avaliar_validacao(alvo, pose, cov, self.tol_pos, self.tol_ang, self.cov_max)
            if situacao == "covariancia_alta":
                # AMCL incerto: nao aprova nem corrige; espera o filtro convergir e mede de novo
                remedicoes += 1
                self.log(*ctx, estado="VALIDA_POSE", evento="covariancia_alta",
                         detalhe="%s cov_max=%.3f remedicao=%d/%d" % (
                             det, self.cov_max, remedicoes, self.max_remedicoes_cov))
                if remedicoes >= self.max_remedicoes_cov:
                    self.log(*ctx, estado="VALIDA_POSE", evento="FALHA",
                             detalhe="covariancia do AMCL continua acima de %.3f" % self.cov_max)
                    return False
                rospy.sleep(1.0)
                continue
            if situacao == "ok":
                self.log(*ctx, estado="VALIDA_POSE", evento="ok", detalhe=det)
                return True
            self.log(*ctx, estado="VALIDA_POSE", evento="fora_tolerancia", detalhe=det)
            if it == self.max_iter_corr:
                break
            it += 1
            passos = cu.plano_correcao(alvo, pose, self.tol_pos)
            self.log(*ctx, estado="VALIDA_POSE", evento="correcao_fina",
                     detalhe=" ".join("%s:%.3f" % (k, (math.degrees(v) if k == "girar" else v))
                                      for k, v in passos))
            for tipo, v in passos:
                (self.girar if tipo == "girar" else self.andar)(v)
        return False

    # --------------------------------------------------------- TM (action)
    def enviar_tm(self, ctx, destino):
        self.tm_livre.clear()
        self.liberado.clear()
        self.tm_falhou = False
        goal = TransferPieceGoal(peca=ctx[1], destino=destino)
        self.tm.send_goal(goal,
                          done_cb=lambda s, r: self._tm_done(ctx, s, r),
                          feedback_cb=lambda fb: self._tm_fb(ctx, fb))

    def _tm_fb(self, ctx, fb):
        if fb.etapa == "PICK_STARTED":
            self.log(*ctx, estado="HANDSHAKE", evento="pega_iniciada", detalhe="confirmacao do TM")
        else:
            self.log(*ctx, estado="TM", evento="feedback", detalhe=fb.etapa)
        if fb.etapa == self.evento_liberacao:
            self.liberado.set()

    def _tm_done(self, ctx, status, result):
        ok = status == GoalStatus.SUCCEEDED and result is not None and result.success
        self.tm_falhou = not ok
        self.log(*ctx, estado="TM", evento="conclusao" if ok else "falha_tm",
                 detalhe=(result.message if result else "status=%s" % NOMES_STATUS.get(status, status)))
        self.liberado.set()      # destrava quem espera, mesmo em falha
        self.tm_livre.set()

    def esperar_tm_livre(self, ctx, motivo):
        if self.tm_livre.is_set():
            return
        self.log(*ctx, estado="ESPERA_TM", evento="inicio", detalhe=motivo)
        while not rospy.is_shutdown() and not self.tm_livre.wait(0.2):
            pass
        self.log(*ctx, estado="ESPERA_TM", evento="fim", detalhe=motivo)

    def handshake(self, ctx, destino):
        for tent in range(1, self.tm_tentativas + 1):
            if self.emergencia:
                return False
            self.esperar_tm_livre(ctx, "antes_do_handshake")
            self.log(*ctx, estado="HANDSHAKE", evento="inicio",
                     detalhe="destino=%s tentativa=%d" % (destino, tent))
            self.enviar_tm(ctx, destino)
            if not self.liberado.wait(self.pick_timeout):
                self.log(*ctx, estado="HANDSHAKE", evento="timeout_pega")
                self.tm.cancel_goal()
                self.tm_livre.wait(10.0)
                continue
            if self.tm_falhou:
                # o tm_node tenta voltar para home pela pre-pose ao falhar; so repete com o
                # braco confirmado em HOME, senao a bateria e abortada (braco em pose incerta)
                self.tm_livre.wait(10.0)
                fim = time.time() + 5.0
                while time.time() < fim and self.estado_tm != "HOME" and not rospy.is_shutdown():
                    rospy.sleep(0.2)
                if self.exigir_braco_home and self.estado_tm != "HOME":
                    self.log(*ctx, estado="HANDSHAKE", evento="braco_fora_de_home",
                             detalhe="estado_braco=%s; sem nova tentativa" % self.estado_tm)
                    break
                continue
            return True
        if self.abortar_se_tm_falhar:
            self.abortar = "braco falhou na missao %s (%s)" % (ctx[0], ctx[1])
        return False

    # --------------------------------------------------------------- missao
    def executar_missao(self, i, m):
        peca, org = m["peca"], m["origem"]
        info = self.catalogo[peca]
        ctx = (i, peca, org)
        self.log(*ctx, estado="MISSAO", evento="inicio",
                 detalhe="prioridade=%d idx_arquivo=%d" % (info["prioridade"], m["idx_original"]))

        # 1) Navegacao para coleta (velocidade padrao)
        aplicada = self.set_vel(self.vel_padrao)
        self.log(*ctx, estado="IR_COLETA", evento="velocidade_max",
                 detalhe="solicitada=%.2f aplicada=%s" % (self.vel_padrao, aplicada))
        if not self.navegar(ctx, org, "IR_COLETA"):
            return False

        # 2) Simulacao de carga
        self.log(*ctx, estado="CARREGANDO", evento="inicio", detalhe="%.1fs" % self.tempo_carga)
        rospy.sleep(self.tempo_carga)
        self.log(*ctx, estado="CARREGANDO", evento="fim")

        # 3) Navegacao para entrega com o max_vel da peca
        if self.esperar_tm_antes_c4:   # C4 ocupado pelo braco ainda trabalhando?
            self.esperar_tm_livre(ctx, "antes_de_ir_para_C4")
            self.esperar_braco_home(ctx, "antes_de_ir_para_C4")   # C4 so com o braco em home
        aplicada = self.set_vel(info["max_vel"])
        self.log(*ctx, estado="IR_ENTREGA", evento="velocidade_max",
                 detalhe="catalogo=%.2f aplicada=%s" % (float(info["max_vel"]), aplicada))
        if not self.navegar(ctx, "C4", "IR_ENTREGA"):
            return False

        # 4) Validacao de pose (< 5 cm, < 3 graus) com correcao fina
        self.log(*ctx, estado="VALIDA_POSE", evento="inicio",
                 detalhe="tol_pos=%.3fm tol_ang=%.1fdeg" % (self.tol_pos, math.degrees(self.tol_ang)))
        if not self.validar_e_corrigir(ctx, "C4"):
            self.log(*ctx, estado="VALIDA_POSE", evento="FALHA",
                     detalhe="validacao nao aprovada (tolerancia ou covariancia); braco NAO acionado")
            return False

        # 5) Handshake com o TM e liberacao concorrente do Pioneer
        if not self.handshake(ctx, info["destino_tm"]):
            return False
        self.log(*ctx, estado="LIBERADO", evento="pioneer_livre",
                 detalhe="gatilho=%s; TM segue depositando em paralelo" % self.evento_liberacao)
        return True

    def resumo(self, resultado):
        for t in cu.tempos_por_missao(self._csv_log.linhas):
            campos = ("ciclo_pioneer", "nav_coleta", "nav_entrega", "validacao",
                      "handshake_ate_liberacao", "tm_total", "paralelismo")
            det = " ".join("%s=%s" % (c, "-" if t[c] is None else "%.2f" % t[c]) for c in campos)
            self.log(t["missao"], t["peca"], t["origem"], "RESUMO", "tempos_s", det)
        self.ativo = False
        self.log("-", "-", "-", "BATERIA", "fim", str(resultado))

    # ------------------------------------------------ condicoes de partida
    def _estado_tm_cb(self, m):
        self.estado_tm = m.data

    def esperar_braco_home(self, ctx, motivo):
        """Bloqueia ate o tm_node publicar HOME (braco parado na pose de descanso)."""
        if not self.exigir_braco_home or self.estado_tm == "HOME":
            return True
        self.log(*ctx, estado="ESPERA_HOME_TM", evento="inicio",
                 detalhe="%s estado_braco=%s" % (motivo, self.estado_tm))
        t_aviso = time.time()
        while not rospy.is_shutdown() and not self.emergencia and self.estado_tm != "HOME":
            if time.time() - t_aviso > 10.0:
                rospy.logwarn("Aguardando o braco em HOME (estado atual: %s). Leve-o para 'home' "
                              "(testar_pose.py home) ou confira o tm_node.", self.estado_tm)
                t_aviso = time.time()
            rospy.sleep(0.2)
        self.log(*ctx, estado="ESPERA_HOME_TM", evento="fim", detalhe=motivo)
        return not rospy.is_shutdown()

    def verificar_inicio(self):
        """Partida so com o Pioneer em C4 (posicao original) e o braco em home."""
        ctx = ("-", "-", "-")
        if self.exigir_inicio_em_c4:
            try:
                pose, cov, _ = self.medir_pose()
            except rospy.ROSException as e:
                self.log(*ctx, estado="INICIO", evento="FALHA", detalhe="sem /amcl_pose: %s" % e)
                return False
            e, dth, _, _ = cu.erro_pose(self.locais["C4"], pose)
            det = "erro_pos=%.3fm erro_ang=%.1fdeg (tol %.2fm / %.0fdeg)" % (
                e, math.degrees(dth), self.tol_inicio_pos, math.degrees(self.tol_inicio_ang))
            if e > self.tol_inicio_pos or abs(dth) > self.tol_inicio_ang:
                self.log(*ctx, estado="INICIO", evento="FALHA",
                         detalhe="Pioneer fora de C4: " + det + ". Posicione-o em C4 (origem) e reinicie.")
                return False
            self.log(*ctx, estado="INICIO", evento="pioneer_em_c4", detalhe=det)
        if not self.esperar_braco_home(ctx, "partida"):
            return False
        self.log(*ctx, estado="INICIO", evento="braco_em_home")
        return True

    def run(self):
        while self.odom is None and not rospy.is_shutdown():
            rospy.loginfo_throttle(5, "Aguardando /odom...")
            rospy.sleep(0.2)
        if not self.verificar_inicio():
            self.ativo = False
            self.log("-", "-", "-", "BATERIA", "ABORTADA", "condicoes de partida nao atendidas")
            self._csv_log.fechar()
            rospy.logerr("Bateria NAO iniciada: confira o log (estado INICIO).")
            return
        t0 = rospy.Time.now().to_sec()
        self.log("-", "-", "-", "BATERIA", "inicio", "%d missoes" % len(self.fila))
        resultado = {"ok": 0, "falha": 0}
        for i, m in enumerate(self.fila):
            if rospy.is_shutdown() or self.emergencia:
                break
            try:
                ok = self.executar_missao(i, m)
            except Exception as e:
                rospy.logerr("Excecao na missao %d: %s", i, e)
                ok = False
            resultado["ok" if ok else "falha"] += 1
            self.log(i, m["peca"], m["origem"], "MISSAO", "fim" if ok else "FALHA")
            if self.abortar:
                self.log("-", "-", "-", "BATERIA", "ABORTADA",
                         "%s; Pioneer parado em C4. Confira o terminal do tm_node." % self.abortar)
                resultado["abortada"] = self.abortar
                break
        if not self.emergencia:
            self.esperar_tm_livre(("-", "-", "-"), "fim_da_bateria")
            self.set_vel(self.vel_padrao)
            if self.local_final and not rospy.is_shutdown():
                self.navegar(("-", "-", "-"), self.local_final, "RETORNO")
        resultado["duracao_s"] = round(rospy.Time.now().to_sec() - t0, 2)
        self.resumo(resultado)
        self._csv_log.fechar()
        arquivo = self._arquivar()
        rospy.loginfo("Bateria concluida: %s. Log: %s (copia: %s)", resultado, self.log_path, arquivo)

    def _arquivar(self):
        """Guarda uma copia datada de cada bateria (o execucao_celula.csv e sobrescrito)."""
        try:
            pasta = os.path.join(os.path.dirname(os.path.abspath(self.log_path)), "baterias")
            if not os.path.isdir(pasta):
                os.makedirs(pasta)
            destino = os.path.join(pasta, "execucao_celula_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
            shutil.copy(self.log_path, destino)
            return destino
        except Exception as e:
            rospy.logwarn("Nao foi possivel arquivar o log: %s", e)
            return None


if __name__ == "__main__":
    rospy.init_node("maestro")
    try:
        Maestro().executar()
    except rospy.ROSInterruptException:
        pass
