#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Servidor da IHM Online da Celula de Manufatura Flexivel (ROS 1 + HTTP/SSE).

Compativel com Python 2.7 (ROS Melodic) e Python 3 (ROS Noetic / testes offline).
Zero dependencias externas alem da biblioteca padrao + PyYAML (+ rospy no modo ROS).

Modos de execucao:
  1) Com ROS (rede local do laboratorio):
       roslaunch celula_integrada ihm.launch
     ou:
       rosrun celula_integrada ihm_server.py _porta:=8080
  2) Modo simulado offline (sem ROS, para demonstracao e testes de interface):
       python scripts/ihm_server.py --mock --porta 8080
"""
from __future__ import division, print_function

import argparse
import heapq
import json
import math
import mimetypes
import os
import socket
import sys
import threading
import time
from datetime import datetime

try:
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from socketserver import ThreadingMixIn
    from urllib.parse import parse_qs, urlparse
except ImportError:
    from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
    from SocketServer import ThreadingMixIn
    from urlparse import parse_qs, urlparse

import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ_PACOTE = os.path.abspath(os.path.join(AQUI, ".."))
if AQUI not in sys.path:
    sys.path.insert(0, AQUI)

import celula_util as cu  # noqa: E402
import ordenacao  # noqa: E402
import tm_seguranca as seg  # noqa: E402

JUNTAS_TM = [
    "shoulder_1_joint",
    "shoulder_2_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

CHAVES_VEL_DWA = ("max_vel_x", "max_trans_vel", "max_vel_trans")

# Offset estatico base_link -> laser (launch/robo_bringup.launch)
LASER_X = 0.05
LASER_Y = 0.0
LASER_Z = 0.30

# Footprint real do Pioneer 3DX (config/nav/costmap_common_params.yaml)
FOOTPRINT_PIONEER = [[-0.28, -0.19], [-0.28, 0.19], [0.17, 0.19], [0.17, -0.19]]


def hora_curta():
    agora = datetime.now()
    return agora.strftime("%H:%M:%S.") + "%02d" % (agora.microsecond // 10000)


def descobrir_ips_locais():
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.168.1.1", 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith("127."):
                ips.append(ip)
        finally:
            s.close()
    except Exception:
        pass
    try:
        _, _, lista = socket.gethostbyname_ex(socket.gethostname())
        for ip in lista:
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips or ["127.0.0.1"]


def compactar_paredes_retangulos(ocupadas_set, c_min, c_max, r_min, r_max, h_total, ox, oy, res):
    """Agrupa celulas ocupadas contiguas na horizontal em caixas [x, y, largura, altura] (metros)
    para renderizacao 3D rapida no navegador."""
    caixas = []
    for r in range(r_min, r_max + 1):
        c = c_min
        while c <= c_max:
            if (c, r) not in ocupadas_set:
                c += 1
                continue
            c_ini = c
            while c <= c_max and (c, r) in ocupadas_set:
                c += 1
            n = c - c_ini
            # Centro do retangulo no frame 'map'
            y_mundo = oy + (h_total - 1 - r + 0.5) * res
            x_mundo = ox + (c_ini + 0.5 * n) * res
            caixas.append([round(x_mundo, 3), round(y_mundo, 3), round(n * res, 3), round(res, 3)])
    return caixas


def carregar_pacote_mapa(caminho_yaml):
    """Carrega maps/arena.yaml + .pgm e recorta a regiao util com margem."""
    mapa = cu.Mapa(caminho_yaml)
    todas = list(mapa.livres) + list(mapa.ocupadas)
    if todas:
        cs = [p[0] for p in todas]
        rs = [p[1] for p in todas]
        margem = 8
        c_min = max(0, min(cs) - margem)
        c_max = min(mapa.w - 1, max(cs) + margem)
        r_min = max(0, min(rs) - margem)
        r_max = min(mapa.h - 1, max(rs) + margem)
    else:
        c_min, c_max, r_min, r_max = 0, mapa.w - 1, 0, mapa.h - 1

    ocup_set = set(mapa.ocupadas)
    sub_w = c_max - c_min + 1
    sub_h = r_max - r_min + 1
    # Grade recortada linha a linha do topo (r_min) ao fundo (r_max):
    # -1 = desconhecido, 0 = livre, 100 = ocupado
    grade = []
    for r in range(r_min, r_max + 1):
        linha = []
        for c in range(c_min, c_max + 1):
            if (c, r) in ocup_set:
                linha.append(100)
            elif (c, r) in mapa.livres:
                linha.append(0)
            else:
                linha.append(-1)
        grade.append(linha)

    # Canto inferior-esquerdo da subgrade em coordenadas do mundo (frame 'map'):
    sub_ox = mapa.ox + c_min * mapa.res
    sub_oy = mapa.oy + (mapa.h - 1 - r_max) * mapa.res
    paredes_3d = compactar_paredes_retangulos(
        ocup_set, c_min, c_max, r_min, r_max, mapa.h, mapa.ox, mapa.oy, mapa.res
    )
    return {
        "mapa_raw": mapa,
        "json": {
            "resolution": mapa.res,
            "width": sub_w,
            "height": sub_h,
            "origin_x": round(sub_ox, 4),
            "origin_y": round(sub_oy, 4),
            "bounds": {
                "x_min": round(sub_ox, 3),
                "x_max": round(sub_ox + sub_w * mapa.res, 3),
                "y_min": round(sub_oy, 3),
                "y_max": round(sub_oy + sub_h * mapa.res, 3),
            },
            "grid": grade,
            "walls_3d": paredes_3d,
            "footprint": FOOTPRINT_PIONEER,
        },
    }


# ============================================================ Base Backend
class CelulaBackendBase(object):
    """Estado compartilhado e logica de orquestracao da IHM."""

    def __init__(self, plano_path, poses_tm_path, poses_grav_path, mapa_yaml_path, modo_nome):
        self.lock = threading.RLock()
        self.modo_backend = modo_nome
        self.plano_path = plano_path
        self.cfg_plano = ordenacao.carregar(plano_path)
        self.locais = dict((k, [float(v) for v in p]) for k, p in self.cfg_plano["locais"].items())
        self.catalogo = self.cfg_plano["catalogo_pecas"]
        self.fila_ordenada = ordenacao.ordenar(self.cfg_plano)

        with open(poses_tm_path) as f:
            self.cfg_tm = yaml.safe_load(f) or {}
        self.limites_tm = seg.limites_rad(self.cfg_tm)
        self.poses_tm = {}
        if os.path.exists(poses_grav_path):
            with open(poses_grav_path) as f:
                self.poses_tm = (yaml.safe_load(f) or {}).get("poses") or {}
        if not self.poses_tm:
            for k, vals in (self.cfg_tm.get("poses") or {}).items():
                self.poses_tm[k] = dict(zip(JUNTAS_TM, vals))

        pacote_mapa = carregar_pacote_mapa(mapa_yaml_path)
        self.mapa_obj = pacote_mapa["mapa_raw"]
        self.mapa_json = pacote_mapa["json"]

        self.emergencia = False
        self.cancelar_worker = threading.Event()
        self.worker_thread = None

        self.ctrl_ocupado = False
        self.ctrl_modo = "IDLE"
        self.ctrl_descricao = "Pronto para comandos"

        # Estado do Pioneer
        c4 = self.locais["C4"]
        self.pioneer = {
            "acao": "Aguardando localizacao",
            "estado": "IDLE",
            "destino": "",
            "peca_carregada": "",
            "pose": {"x": c4[0], "y": c4[1], "theta_rad": c4[2], "theta_deg": round(math.degrees(c4[2]), 1)},
            "vel_linear": 0.0,
            "vel_angular": 0.0,
            "max_vel_solicitada": 0.35,
            "max_vel_aplicada": 0.35,
            "scan": [],
            "global_plan": [],
            "local_plan": [],
        }

        # Estado do TM5X-900
        home_rad = dict(self.poses_tm.get("home") or dict((j, 0.0) for j in JUNTAS_TM))
        self.tm = {
            "estado": "HOME",
            "etapa": "IDLE",
            "acao": "Aguardando em Home",
            "pose_alvo": "home",
            "garra": "aberta",
            "peca_em_garra": "",
            "vel_scaling": float(self.cfg_tm.get("vel_scaling", 0.2)),
            "juntas_rad": home_rad,
            "juntas_deg": [round(math.degrees(home_rad.get(j, 0.0)), 2) for j in JUNTAS_TM],
            "modo": modo_nome,
        }

        self.conexoes = {
            "ros_ok": False,
            "pioneer_ok": False,
            "tm_5891_svr": None,
            "tm_5890_link": None,
            "tm_erro": False,
            "move_base_ok": False,
            "tm_action_ok": False,
        }

        self.maestro_status = {
            "ativo": False,
            "missao": "-",
            "total_missoes": len(self.fila_ordenada),
            "peca": "-",
            "origem": "-",
            "estado": "INATIVO",
            "evento": "-",
            "detalhe": "",
            "fila": self._serializar_fila(),
            "status_itens": ["pendente"] * len(self.fila_ordenada),
        }

        self.eventos = []
        self.registrar_evento("IHM", "info", "Servidor da IHM iniciado (modo %s)" % modo_nome.upper())

    def _serializar_fila(self):
        out = []
        for idx, item in enumerate(self.fila_ordenada):
            info = self.catalogo[item["peca"]]
            out.append({
                "idx": idx,
                "idx_original": item.get("idx_original", idx),
                "peca": item["peca"],
                "origem": item["origem"],
                "prioridade": int(info["prioridade"]),
                "destino_tm": info["destino_tm"],
                "max_vel": float(info["max_vel"]),
            })
        return out

    def registrar_evento(self, origem, nivel, texto):
        with self.lock:
            self.eventos.append({
                "hora": hora_curta(),
                "origem": origem,
                "nivel": nivel,
                "texto": texto,
            })
            if len(self.eventos) > 80:
                self.eventos = self.eventos[-80:]

    def config_estatica(self):
        with self.lock:
            return {
                "modo_backend": self.modo_backend,
                "locais": self.locais,
                "catalogo_pecas": self.catalogo,
                "fila_ordenada": self._serializar_fila(),
                "poses_tm": self.poses_tm,
                "limites_j1_deg": list((self.cfg_tm.get("limites_juntas_graus") or {}).get(
                    "shoulder_1_joint", [-90, 90])),
                "mapa": self.mapa_json,
            }

    def snapshot(self):
        with self.lock:
            px = self.pioneer["pose"]["x"]
            py = self.pioneer["pose"]["y"]
            pth = self.pioneer["pose"]["theta_rad"]
            e_pos, e_ang, _, _ = cu.erro_pose(self.locais["C4"], (px, py, pth))
            pioneer_cp = dict(self.pioneer)
            pioneer_cp["pose"] = dict(self.pioneer["pose"])
            pioneer_cp["erro_c4"] = {
                "pos_m": round(e_pos, 4),
                "ang_deg": round(math.degrees(e_ang), 2),
                "ok": bool(e_pos < 0.05 and abs(e_ang) < math.radians(3.0)),
            }
            tm_cp = dict(self.tm)
            tm_cp["juntas_deg"] = [round(math.degrees(self.tm["juntas_rad"].get(j, 0.0)), 2)
                                   for j in JUNTAS_TM]
            return {
                "ts": round(time.time(), 3),
                "modo_backend": self.modo_backend,
                "emergencia": bool(self.emergencia),
                "controlador": {
                    "ocupado": bool(self.ctrl_ocupado or self.maestro_status.get("ativo")),
                    "ocupado_ihm": bool(self.ctrl_ocupado),
                    "modo": "MAESTRO_EXTERNO" if self.maestro_status.get("ativo") and not self.ctrl_ocupado
                            else self.ctrl_modo,
                    "descricao": self.ctrl_descricao,
                },
                "conexoes": dict(self.conexoes),
                "pioneer": pioneer_cp,
                "tm": tm_cp,
                "maestro": dict(self.maestro_status),
                "eventos": list(self.eventos[-45:]),
            }

    # ---------------------------------------------- validacao de exclusao
    def _iniciar_tarefa(self, modo, descricao):
        with self.lock:
            if self.emergencia and modo != "RESET":
                return False, "Emergencia ativa! Clique em 'Resetar Celula' ou destrave antes de enviar comandos."
            if self.maestro_status.get("ativo") and not self.ctrl_ocupado:
                return False, "O no Maestro externo esta executando uma bateria; aguarde ou use Emergencia."
            if self.ctrl_ocupado:
                return False, "Ja existe um comando em andamento (%s)." % self.ctrl_modo
            self.cancelar_worker.clear()
            self.ctrl_ocupado = True
            self.ctrl_modo = modo
            self.ctrl_descricao = descricao
            return True, "ok"

    def _finalizar_tarefa(self, descricao="Pronto para comandos"):
        with self.lock:
            self.ctrl_ocupado = False
            self.ctrl_modo = "IDLE"
            self.ctrl_descricao = descricao

    def _disparar_thread(self, modo, descricao, fn, *args):
        ok, msg = self._iniciar_tarefa(modo, descricao)
        if not ok:
            return False, msg

        def _wrapper():
            try:
                fn(*args)
            except Exception as e:
                self.registrar_evento("IHM", "erro", "Erro em %s: %s" % (modo, e))
                self._finalizar_tarefa("Falha: %s" % e)

        t = threading.Thread(target=_wrapper)
        t.daemon = True
        t.start()
        self.worker_thread = t
        return True, descricao

    # ------------------------------------------ metodos abstratos (ROS / Mock)
    def definir_velocidades(self, pioneer_vel=None, tm_vel_scaling=None):
        raise NotImplementedError()

    def acionar_emergencia(self):
        raise NotImplementedError()

    def definir_pose_inicial(self, x, y, theta):
        raise NotImplementedError()

    def _exec_pioneer_goto(self, local, validar_c4):
        raise NotImplementedError()

    def _exec_tm_transfer(self, peca, destino, exigir_c4):
        raise NotImplementedError()

    def _exec_tm_home(self):
        raise NotImplementedError()

    def _exec_missao_completa(self, peca, origem, destino):
        raise NotImplementedError()

    def _exec_plano_completo(self):
        raise NotImplementedError()

    def _exec_reset(self):
        raise NotImplementedError()

    # ------------------------------------------------- endpoints de comando
    def cmd_pioneer_goto(self, local, validar_c4=True):
        if local not in self.locais:
            return False, "Local invalido: %s" % local
        return self._disparar_thread(
            "PIONEER_GOTO",
            "Enviando Pioneer para %s" % local,
            self._exec_pioneer_goto,
            local,
            bool(validar_c4),
        )

    def cmd_tm_transfer(self, peca, destino, exigir_c4=True):
        if destino not in ("esquerda", "direita"):
            return False, "Destino invalido: %s (use esquerda ou direita)" % destino
        if peca not in self.catalogo:
            peca = "P1"
        return self._disparar_thread(
            "TM_TRANSFER",
            "TM retirando %s -> mesa %s" % (peca, destino),
            self._exec_tm_transfer,
            peca,
            destino,
            bool(exigir_c4),
        )

    def cmd_tm_home(self):
        return self._disparar_thread("TM_HOME", "Levando braco TM para Home", self._exec_tm_home)

    def cmd_missao_completa(self, peca, origem, destino):
        if origem not in self.locais or origem == "C4":
            return False, "Origem de coleta invalida: %s (escolha C1, C2 ou C3)" % origem
        if peca not in self.catalogo:
            return False, "Peca invalida: %s" % peca
        if not destino:
            destino = self.catalogo[peca]["destino_tm"]
        if destino not in ("esquerda", "direita"):
            return False, "Destino invalido: %s" % destino
        return self._disparar_thread(
            "MISSAO_COMPLETA",
            "Missao completa: %s em %s -> C4 -> %s" % (peca, origem, destino),
            self._exec_missao_completa,
            peca,
            origem,
            destino,
        )

    def cmd_plano_completo(self):
        return self._disparar_thread(
            "PLANO_COMPLETO",
            "Executando plano de producao (%d missoes)" % len(self.fila_ordenada),
            self._exec_plano_completo,
        )

    def cmd_reset(self):
        with self.lock:
            self.emergencia = False
            self.cancelar_worker.set()
        time.sleep(0.15)
        with self.lock:
            self.ctrl_ocupado = False
        return self._disparar_thread(
            "RESET",
            "Resetando celula: TM -> Home e Pioneer -> C4 (origem)",
            self._exec_reset,
        )


# ============================================================ Mock Backend
def _caminho_a_estrela(mapa, inicio_xy, fim_xy):
    """Planeja caminho livre sobre o maps/arena.pgm para o modo --mock."""
    c0, r0 = mapa.celula(inicio_xy[0], inicio_xy[1])
    c1, r1 = mapa.celula(fim_xy[0], fim_xy[1])
    # Usa apenas celulas com folga >= 0.30 m das paredes
    ocup_set = set(mapa.ocupadas)
    folga_cel = int(math.ceil(0.32 / mapa.res))
    bloqueadas = set()
    for oc, orr in ocup_set:
        for dc in range(-folga_cel, folga_cel + 1):
            for dr in range(-folga_cel, folga_cel + 1):
                if dc * dc + dr * dr <= folga_cel * folga_cel:
                    bloqueadas.add((oc + dc, orr + dr))

    def mundo(c, r):
        return (mapa.ox + (c + 0.5) * mapa.res, mapa.oy + (mapa.h - 1 - r + 0.5) * mapa.res)

    aberta = [(0.0, 0.0, (c0, r0))]
    veio_de = {}
    g_score = {(c0, r0): 0.0}
    vizinhos = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    visitados = 0
    while aberta and visitados < 25000:
        _, g_at, atual = heapq.heappop(aberta)
        visitados += 1
        if math.hypot(atual[0] - c1, atual[1] - r1) <= 1.5:
            pts = [fim_xy]
            cur = atual
            while cur in veio_de:
                pts.append(mundo(cur[0], cur[1]))
                cur = veio_de[cur]
            pts.append(inicio_xy)
            pts.reverse()
            return pts[::2] + ([pts[-1]] if pts[-1] != fim_xy else [])
        for dc, dr, custo in vizinhos:
            nb = (atual[0] + dc, atual[1] + dr)
            if nb not in mapa.livres or (nb in bloqueadas and nb != (c0, r0) and nb != (c1, r1)):
                continue
            ng = g_at + custo
            if ng < g_score.get(nb, 1e9):
                g_score[nb] = ng
                veio_de[nb] = atual
                h = math.hypot(nb[0] - c1, nb[1] - r1)
                heapq.heappush(aberta, (ng + h, ng, nb))
    return [inicio_xy, fim_xy]


class MockCelulaBackend(CelulaBackendBase):
    """Simulador fiel sem ROS (usa o arena.pgm real + poses reais do TM5X-900)."""

    def __init__(self, plano_path, poses_tm_path, poses_grav_path, mapa_yaml_path):
        super(MockCelulaBackend, self).__init__(
            plano_path, poses_tm_path, poses_grav_path, mapa_yaml_path, "mock"
        )
        with self.lock:
            self.conexoes.update({
                "ros_ok": True,
                "pioneer_ok": True,
                "tm_5891_svr": True,
                "tm_5890_link": True,
                "tm_erro": False,
                "move_base_ok": True,
                "tm_action_ok": True,
            })
            self.pioneer["acao"] = "Pronto em C4 (Origem)"
        self._ocup_set = set(self.mapa_obj.ocupadas)
        self._tm_thread = None
        self._tm_livre = threading.Event()
        self._tm_livre.set()
        self._tm_cancel = threading.Event()
        self._atualizar_scan_simulado()
        t = threading.Thread(target=self._loop_sensores)
        t.daemon = True
        t.start()

    def _loop_sensores(self):
        while True:
            if not self.emergencia:
                self._atualizar_scan_simulado()
            time.sleep(0.2)

    def _atualizar_scan_simulado(self):
        with self.lock:
            rx = self.pioneer["pose"]["x"]
            ry = self.pioneer["pose"]["y"]
            rth = self.pioneer["pose"]["theta_rad"]
        lx = rx + LASER_X * math.cos(rth) - LASER_Y * math.sin(rth)
        ly = ry + LASER_X * math.sin(rth) + LASER_Y * math.cos(rth)
        pts = []
        m = self.mapa_obj
        for deg in range(-90, 91, 3):
            ang = rth + math.radians(deg)
            ca, sa = math.cos(ang), math.sin(ang)
            d = 0.10
            while d < 4.2:
                px, py = lx + d * ca, ly + d * sa
                c, r = m.celula(px, py)
                if (c, r) in self._ocup_set:
                    pts.append([round(px, 3), round(py, 3)])
                    break
                d += 0.05
        with self.lock:
            self.pioneer["scan"] = pts

    def definir_velocidades(self, pioneer_vel=None, tm_vel_scaling=None):
        with self.lock:
            if pioneer_vel is not None:
                v = cu.clip(float(pioneer_vel), 0.05, 0.60)
                self.pioneer["max_vel_solicitada"] = round(v, 2)
                self.pioneer["max_vel_aplicada"] = round(v, 2)
                self.registrar_evento("PIONEER", "info", "Velocidade maxima ajustada para %.2f m/s" % v)
            if tm_vel_scaling is not None:
                s = cu.clip(float(tm_vel_scaling), 0.05, 1.00)
                self.tm["vel_scaling"] = round(s, 2)
                self.registrar_evento("TM", "info", "Escala de velocidade ajustada para %.0f%%" % (s * 100))
        return True, "Velocidades atualizadas"

    def definir_pose_inicial(self, x, y, theta):
        with self.lock:
            self.pioneer["pose"] = {
                "x": float(x),
                "y": float(y),
                "theta_rad": float(theta),
                "theta_deg": round(math.degrees(float(theta)), 1),
            }
            self.pioneer["acao"] = "Pose inicial definida (%.2f, %.2f)" % (x, y)
        self._atualizar_scan_simulado()
        self.registrar_evento("PIONEER", "info", "Pose inicial definida em (%.2f, %.2f, %.0f deg)" % (
            x, y, math.degrees(theta)))
        return True, "Pose inicial aplicada"

    def acionar_emergencia(self):
        with self.lock:
            self.emergencia = True
            self.cancelar_worker.set()
            self._tm_cancel.set()
            self.pioneer["vel_linear"] = 0.0
            self.pioneer["vel_angular"] = 0.0
            self.pioneer["global_plan"] = []
            self.pioneer["local_plan"] = []
            self.pioneer["estado"] = "EMERGENCIA"
            self.pioneer["acao"] = "PARADO (EMERGENCIA)"
            self.tm["etapa"] = "EMERGENCIA"
            self.tm["acao"] = "PARADO (EMERGENCIA)"
            self.ctrl_ocupado = False
            self.ctrl_modo = "EMERGENCIA"
            self.ctrl_descricao = "PARADA DE EMERGENCIA ATIVA"
        self.registrar_evento("EMERGENCIA", "erro", "PARADA DE EMERGENCIA ACIONADA! Robos imobilizados.")
        return True, "Parada de emergencia acionada"

    # ---- primitivas simuladas
    def _sim_navegar_pioneer(self, nome_local, validar_c4=False):
        alvo = self.locais[nome_local]
        with self.lock:
            ini = (self.pioneer["pose"]["x"], self.pioneer["pose"]["y"])
            self.pioneer["estado"] = "NAVEGANDO"
            self.pioneer["destino"] = nome_local
            self.pioneer["acao"] = "Navegando para %s" % nome_local
        caminho = _caminho_a_estrela(self.mapa_obj, ini, (alvo[0], alvo[1]))
        with self.lock:
            self.pioneer["global_plan"] = [[round(p[0], 3), round(p[1], 3)] for p in caminho]
        self.registrar_evento("PIONEER", "info", "Iniciando navegacao para %s" % nome_local)

        dt = 0.05
        for idx in range(1, len(caminho)):
            gx, gy = caminho[idx]
            while True:
                if self.cancelar_worker.is_set() or self.emergencia:
                    with self.lock:
                        self.pioneer["vel_linear"] = 0.0
                        self.pioneer["vel_angular"] = 0.0
                        self.pioneer["global_plan"] = []
                        self.pioneer["local_plan"] = []
                    return False
                with self.lock:
                    x = self.pioneer["pose"]["x"]
                    y = self.pioneer["pose"]["y"]
                    th = self.pioneer["pose"]["theta_rad"]
                    vmax = self.pioneer["max_vel_aplicada"]
                dist = math.hypot(gx - x, gy - y)
                if dist < 0.06:
                    break
                rumo = math.atan2(gy - y, gx - x)
                dth = cu.wrap(rumo - th)
                if abs(dth) > 0.35:
                    w = math.copysign(min(1.1, abs(dth) * 2.0), dth)
                    v = 0.0
                else:
                    w = cu.clip(dth * 2.0, -0.9, 0.9)
                    v = min(vmax, max(0.10, dist * 1.5))
                nx = x + v * math.cos(th) * dt
                ny = y + v * math.sin(th) * dt
                nth = cu.wrap(th + w * dt)
                with self.lock:
                    self.pioneer["pose"] = {
                        "x": round(nx, 4),
                        "y": round(ny, 4),
                        "theta_rad": round(nth, 4),
                        "theta_deg": round(math.degrees(nth), 1),
                    }
                    self.pioneer["vel_linear"] = round(v, 3)
                    self.pioneer["vel_angular"] = round(w, 3)
                    restante = caminho[idx:]
                    self.pioneer["local_plan"] = [[round(nx, 3), round(ny, 3)]] + [
                        [round(p[0], 3), round(p[1], 3)] for p in restante[:6]
                    ]
                time.sleep(dt)

        # Alinha yaw final
        while not self.cancelar_worker.is_set() and not self.emergencia:
            with self.lock:
                th = self.pioneer["pose"]["theta_rad"]
            err = cu.wrap(alvo[2] - th)
            if abs(err) < math.radians(2.0):
                break
            w = math.copysign(min(0.8, max(0.15, abs(err) * 1.8)), err)
            nth = cu.wrap(th + w * dt)
            with self.lock:
                self.pioneer["pose"]["theta_rad"] = round(nth, 4)
                self.pioneer["pose"]["theta_deg"] = round(math.degrees(nth), 1)
                self.pioneer["vel_linear"] = 0.0
                self.pioneer["vel_angular"] = round(w, 3)
            time.sleep(dt)

        if validar_c4 and nome_local == "C4":
            with self.lock:
                self.pioneer["estado"] = "VALIDA_POSE"
                self.pioneer["acao"] = "Validando/corrigindo pose fina em C4 (<5cm, <3 deg)"
            time.sleep(0.5)
            with self.lock:
                self.pioneer["pose"] = {
                    "x": round(alvo[0], 4),
                    "y": round(alvo[1], 4),
                    "theta_rad": round(alvo[2], 4),
                    "theta_deg": round(math.degrees(alvo[2]), 1),
                }
            self.registrar_evento("PIONEER", "ok", "Pose em C4 validada (erro < 5cm e < 3 deg)")

        with self.lock:
            self.pioneer["vel_linear"] = 0.0
            self.pioneer["vel_angular"] = 0.0
            self.pioneer["global_plan"] = []
            self.pioneer["local_plan"] = []
            self.pioneer["estado"] = "IDLE"
            self.pioneer["destino"] = ""
            self.pioneer["acao"] = "Estacionado em %s" % nome_local
        self.registrar_evento("PIONEER", "ok", "Chegou em %s" % nome_local)
        return True

    def _sim_mover_tm_pose(self, nome_pose):
        alvo = self.poses_tm.get(nome_pose)
        if not alvo:
            return False
        with self.lock:
            atual = dict(self.tm["juntas_rad"])
            self.tm["pose_alvo"] = nome_pose
            self.tm["estado"] = "OCUPADO"
            self.tm["acao"] = "Movendo para %s" % nome_pose
        diffs = [abs(alvo[j] - atual.get(j, 0.0)) for j in JUNTAS_TM]
        maior = max(diffs) if diffs else 0.0
        if maior < math.radians(0.5):
            return True
        dt = 0.04
        # Velocidade articular proporcional ao vel_scaling
        t = 0.0
        while t < 1.0:
            if self._tm_cancel.is_set() or self.emergencia:
                return False
            with self.lock:
                vel_sc = max(0.08, self.tm["vel_scaling"])
            passo = (1.6 * vel_sc / max(0.15, maior)) * dt
            t = min(1.0, t + passo)
            interp = dict((j, atual.get(j, 0.0) + (alvo[j] - atual.get(j, 0.0)) * t) for j in JUNTAS_TM)
            with self.lock:
                self.tm["juntas_rad"] = interp
            time.sleep(dt)
        return True

    def _sim_ciclo_tm(self, peca, destino, ev_liberacao=None):
        self._tm_livre.clear()
        self._tm_cancel.clear()
        try:
            for tipo, valor in seg.roteiro_transferencia(destino):
                if self._tm_cancel.is_set() or self.emergencia:
                    return False
                if tipo == "etapa":
                    with self.lock:
                        self.tm["etapa"] = valor
                        self.tm["acao"] = "Etapa %s (%s -> %s)" % (valor, peca, destino)
                        if valor == "PICK_STARTED":
                            self.pioneer["peca_carregada"] = ""
                            self.tm["peca_em_garra"] = peca
                        elif valor == "PLACING":
                            self.tm["peca_em_garra"] = ""
                    self.registrar_evento("TM", "info", "Etapa: %s (%s -> %s)" % (valor, peca, destino))
                    if valor == "PICK_CLEAR" and ev_liberacao is not None:
                        ev_liberacao.set()
                elif tipo == "garra":
                    with self.lock:
                        self.tm["garra"] = "aberta" if valor == "abrir" else "fechada"
                        self.tm["acao"] = "%s garra" % ("Abrindo" if valor == "abrir" else "Fechando")
                    time.sleep(0.4)
                else:
                    if not self._sim_mover_tm_pose(valor):
                        return False
            with self.lock:
                self.tm["estado"] = "HOME"
                self.tm["etapa"] = "IDLE"
                self.tm["acao"] = "Aguardando em Home"
                self.tm["pose_alvo"] = "home"
            self.registrar_evento("TM", "ok", "Peca %s depositada na mesa %s; braco em Home" % (peca, destino))
            return True
        finally:
            if ev_liberacao is not None:
                ev_liberacao.set()
            self._tm_livre.set()

    # ---- execucoes chamadas pelas threads de comando
    def _exec_pioneer_goto(self, local, validar_c4):
        ok = self._sim_navegar_pioneer(local, validar_c4=validar_c4)
        self._finalizar_tarefa("Pioneer em %s" % local if ok else "Navegacao interrompida")

    def _exec_tm_transfer(self, peca, destino, exigir_c4):
        if exigir_c4:
            with self.lock:
                p = self.pioneer["pose"]
            e_pos, e_ang, _, _ = cu.erro_pose(self.locais["C4"], (p["x"], p["y"], p["theta_rad"]))
            if e_pos > 0.12 or abs(e_ang) > math.radians(10.0):
                msg = "Pioneer fora de C4 (erro %.2fm / %.1f deg). Leve-o a C4 ou desmarque a trava." % (
                    e_pos, math.degrees(e_ang))
                self.registrar_evento("TM", "aviso", msg)
                self._finalizar_tarefa(msg)
                return
        ok = self._sim_ciclo_tm(peca, destino)
        self._finalizar_tarefa("Transferencia concluida" if ok else "Transferencia interrompida")

    def _exec_tm_home(self):
        self._tm_cancel.clear()
        with self.lock:
            atual = dict(self.tm["juntas_rad"])
            self.tm["etapa"] = "RESET_HOME"
            self.tm["acao"] = "Retornando para Home"
        seq = seg.saida_segura_home(atual, self.poses_tm)
        ok = True
        for pose in seq:
            if not self._sim_mover_tm_pose(pose):
                ok = False
                break
        with self.lock:
            if ok:
                self.tm["estado"] = "HOME"
                self.tm["etapa"] = "IDLE"
                self.tm["acao"] = "Aguardando em Home"
        if ok:
            self.registrar_evento("TM", "ok", "Braco posicionado em Home")
        self._finalizar_tarefa("Braco em Home" if ok else "Retorno a Home interrompido")

    def _exec_uma_missao_interna(self, peca, origem, destino):
        info = self.catalogo[peca]
        # 1) Coleta
        self.definir_velocidades(pioneer_vel=0.35)
        if not self._sim_navegar_pioneer(origem, validar_c4=False):
            return False
        # 2) Carga
        with self.lock:
            self.pioneer["estado"] = "CARREGANDO"
            self.pioneer["acao"] = "Carregando peca %s em %s (3.0s)" % (peca, origem)
        self.registrar_evento("PIONEER", "info", "Carregando %s em %s..." % (peca, origem))
        t_fim = time.time() + 2.0
        while time.time() < t_fim:
            if self.cancelar_worker.is_set() or self.emergencia:
                return False
            time.sleep(0.1)
        with self.lock:
            self.pioneer["peca_carregada"] = peca

        # 3) Espera TM livre e em Home antes de ir para C4
        if not self._tm_livre.is_set():
            with self.lock:
                self.pioneer["estado"] = "ESPERA_TM"
                self.pioneer["acao"] = "Aguardando braco TM terminar peca anterior"
            while not self._tm_livre.wait(0.1):
                if self.cancelar_worker.is_set() or self.emergencia:
                    return False

        # 4) Entrega em C4 na velocidade da peca + validacao fina
        self.definir_velocidades(pioneer_vel=info["max_vel"])
        if not self._sim_navegar_pioneer("C4", validar_c4=True):
            return False

        # 5) Handshake concorrente com o TM
        ev_lib = threading.Event()
        t_tm = threading.Thread(target=self._sim_ciclo_tm, args=(peca, destino, ev_lib))
        t_tm.daemon = True
        t_tm.start()
        self._tm_thread = t_tm
        with self.lock:
            self.pioneer["acao"] = "Em C4 aguardando pega do TM (PICK_CLEAR)"
        while not ev_lib.wait(0.1):
            if self.cancelar_worker.is_set() or self.emergencia:
                return False
        self.registrar_evento("MAESTRO", "ok", "PICK_CLEAR confirmado: Pioneer liberado em paralelo!")
        return True

    def _exec_missao_completa(self, peca, origem, destino):
        self.registrar_evento("MAESTRO", "info", "Iniciando missao: %s em %s -> mesa %s" % (peca, origem, destino))
        ok = self._exec_uma_missao_interna(peca, origem, destino)
        if ok:
            self._tm_livre.wait(60.0)
        self._finalizar_tarefa("Missao concluida com sucesso" if ok else "Missao interrompida")

    def _exec_plano_completo(self):
        with self.lock:
            self.maestro_status["ativo"] = True
            self.maestro_status["status_itens"] = ["pendente"] * len(self.fila_ordenada)
        self.registrar_evento("MAESTRO", "info", "Iniciando plano ordenado (%d missoes)" % len(self.fila_ordenada))
        ok_geral = True
        for idx, item in enumerate(self.fila_ordenada):
            if self.cancelar_worker.is_set() or self.emergencia:
                ok_geral = False
                break
            peca, origem = item["peca"], item["origem"]
            destino = self.catalogo[peca]["destino_tm"]
            with self.lock:
                self.maestro_status["missao"] = idx
                self.maestro_status["peca"] = peca
                self.maestro_status["origem"] = origem
                self.maestro_status["estado"] = "EM_EXECUCAO"
                self.maestro_status["status_itens"][idx] = "executando"
            ok = self._exec_uma_missao_interna(peca, origem, destino)
            with self.lock:
                self.maestro_status["status_itens"][idx] = "concluida" if ok else "falha"
            if not ok:
                ok_geral = False
                break
        if ok_geral:
            self._tm_livre.wait(60.0)
            self.definir_velocidades(pioneer_vel=0.35)
        with self.lock:
            self.maestro_status["ativo"] = False
            self.maestro_status["estado"] = "CONCLUIDO" if ok_geral else "INTERROMPIDO"
        self._finalizar_tarefa("Plano de producao concluido" if ok_geral else "Plano interrompido")

    def _exec_reset(self):
        self.registrar_evento("IHM", "info", "Executando Reset: TM -> Home e Pioneer -> C4 (origem)")
        with self.lock:
            self.pioneer["peca_carregada"] = ""
            self.tm["peca_em_garra"] = ""
            self.tm["garra"] = "aberta"
        self._tm_cancel.clear()
        with self.lock:
            atual = dict(self.tm["juntas_rad"])
            self.tm["etapa"] = "RESET_HOME"
            self.tm["acao"] = "Reset: retornando para Home"
        for pose in seg.saida_segura_home(atual, self.poses_tm):
            if not self._sim_mover_tm_pose(pose):
                self._finalizar_tarefa("Reset interrompido no TM")
                return
        with self.lock:
            self.tm["estado"] = "HOME"
            self.tm["etapa"] = "IDLE"
            self.tm["acao"] = "Aguardando em Home"
        self.definir_velocidades(pioneer_vel=0.35)
        ok = self._sim_navegar_pioneer("C4", validar_c4=True)
        if ok:
            self.registrar_evento("IHM", "ok", "Reset concluido: Pioneer em C4 e TM em Home.")
        self._finalizar_tarefa("Celula pronta (Pioneer em C4, TM em Home)" if ok else "Reset interrompido")


# ============================================================ ROS 1 Backend
class RosCelulaBackend(CelulaBackendBase):
    """Ponte ROS 1 real para o Pioneer 3DX, TM5X-900 e Maestro."""

    def __init__(self, plano_path, poses_tm_path, poses_grav_path, mapa_yaml_path, dwa_ns):
        super(RosCelulaBackend, self).__init__(
            plano_path, poses_tm_path, poses_grav_path, mapa_yaml_path, "ros"
        )
        import actionlib
        import rospy
        import tf.transformations as tft
        from actionlib_msgs.msg import GoalID, GoalStatus, GoalStatusArray
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
        from nav_msgs.msg import Odometry, Path
        from sensor_msgs.msg import JointState, LaserScan
        from std_msgs.msg import Bool, Float32, String
        from std_srvs.srv import Empty, Trigger
        from celula_integrada.msg import (
            TransferPieceAction,
            TransferPieceActionFeedback,
            TransferPieceGoal,
        )

        self.rospy = rospy
        self.tft = tft
        self.GoalID = GoalID
        self.GoalStatus = GoalStatus
        self.MoveBaseGoal = MoveBaseGoal
        self.PoseWithCovarianceStamped = PoseWithCovarianceStamped
        self.Twist = Twist
        self.Bool = Bool
        self.Float32 = Float32
        self.TransferPieceGoal = TransferPieceGoal

        self.dwa_ns = dwa_ns
        self.odom_pose = None
        self.amcl_msg = None
        self.amcl_cont = 0
        self._tm_livre = threading.Event()
        self._tm_livre.set()

        with self.lock:
            self.conexoes["ros_ok"] = True

        # Publishers
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.emergencia_pub = rospy.Publisher("/celula/emergencia", Bool, queue_size=1)
        self.mb_cancel_pub = rospy.Publisher("/move_base/cancel", GoalID, queue_size=1)
        self.tm_cancel_pub = rospy.Publisher("/transfer_piece/cancel", GoalID, queue_size=1)
        self.mg_cancel_pub = rospy.Publisher("/move_group/cancel", GoalID, queue_size=1)
        self.initpose_pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        self.tm_vel_pub = rospy.Publisher("/tm_node/set_vel_scaling", Float32, queue_size=1)

        # Action clients e servicos
        self.mb = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.tm_ac = actionlib.SimpleActionClient("transfer_piece", TransferPieceAction)
        self.srv_amcl_nomotion = rospy.ServiceProxy("request_nomotion_update", Empty)
        self.srv_tm_home = rospy.ServiceProxy("/tm_node/ir_home", Trigger)
        self.srv_maestro_iniciar = rospy.ServiceProxy("/maestro/iniciar", Trigger)
        # mesmo limite de covariancia do Maestro na validacao de C4 (m^2)
        self.cov_max_validacao = float(rospy.get_param("~cov_max_validacao", 0.05))
        # Sem o Maestro no ar, o 'Plano completo' so roda pela propria IHM se permitido
        # (ihm.launch isolada). Na estacao do Maestro isso esconderia falhas (ex.: tm_node
        # fora do ar) e geraria uma bateria SEM o CSV do Maestro.
        self.permitir_plano_sem_maestro = bool(rospy.get_param("~permitir_plano_sem_maestro", False))

        self.dwa = None
        self.chaves_vel = []
        t_dwa = threading.Thread(target=self._conectar_dwa)
        t_dwa.daemon = True
        t_dwa.start()

        # Subscribers
        rospy.Subscriber("/odom", Odometry, self._odom_cb, queue_size=1)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self._amcl_cb, queue_size=5)
        rospy.Subscriber("/scan", LaserScan, self._scan_cb, queue_size=1)
        rospy.Subscriber("/move_base/NavfnROS/plan", Path, self._gplan_cb, queue_size=1)
        rospy.Subscriber("/move_base/DWAPlannerROS/local_plan", Path, self._lplan_cb, queue_size=1)
        rospy.Subscriber("/move_base/status", GoalStatusArray, self._mb_status_cb, queue_size=1)
        rospy.Subscriber("/joint_states", JointState, self._js_cb, queue_size=1)
        rospy.Subscriber("/tm_node/estado", String, self._tm_estado_cb, queue_size=1)
        rospy.Subscriber("/tm_node/telemetria", String, self._tm_tele_cb, queue_size=1)
        rospy.Subscriber("/transfer_piece/feedback", TransferPieceActionFeedback, self._tm_fb_topic_cb, queue_size=5)
        rospy.Subscriber("/maestro/status", String, self._maestro_cb, queue_size=5)

        try:
            from tm_msgs.msg import FeedbackState
            rospy.Subscriber("/feedback_states", FeedbackState, self._tm_driver_fb_cb, queue_size=1)
        except ImportError:
            pass

        rospy.Timer(rospy.Duration(1.0), self._checar_servidores)

    def _conectar_dwa(self):
        try:
            from dynamic_reconfigure.client import Client
            while not self.rospy.is_shutdown():
                try:
                    cli = Client(self.dwa_ns, timeout=5)
                    cfg_at = cli.get_configuration(timeout=3) or {}
                    chaves = [k for k in CHAVES_VEL_DWA if k in cfg_at]
                    with self.lock:
                        self.dwa = cli
                        self.chaves_vel = chaves
                        if chaves:
                            v = float(cfg_at.get(chaves[0], 0.35))
                            self.pioneer["max_vel_aplicada"] = round(v, 2)
                            self.pioneer["max_vel_solicitada"] = round(v, 2)
                    self.registrar_evento("PIONEER", "info", "DWA conectado (%s)" % ", ".join(chaves))
                    return
                except Exception:
                    time.sleep(3.0)
        except ImportError:
            pass

    def _checar_servidores(self, _ev=None):
        mb_ok = self.mb.wait_for_server(self.rospy.Duration(0.05))
        tm_ok = self.tm_ac.wait_for_server(self.rospy.Duration(0.05))
        with self.lock:
            self.conexoes["ros_ok"] = not self.rospy.is_shutdown()
            self.conexoes["move_base_ok"] = bool(mb_ok)
            self.conexoes["tm_action_ok"] = bool(tm_ok)

    # ---- callbacks ROS
    def _yaw(self, q):
        return self.tft.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

    def _odom_cb(self, m):
        p = m.pose.pose
        yaw = self._yaw(p.orientation)
        self.odom_pose = (p.position.x, p.position.y, yaw)
        with self.lock:
            self.conexoes["pioneer_ok"] = True
            self.pioneer["vel_linear"] = round(float(m.twist.twist.linear.x), 3)
            self.pioneer["vel_angular"] = round(float(m.twist.twist.angular.z), 3)
            if self.amcl_msg is None:
                self.pioneer["pose"] = {
                    "x": round(p.position.x, 4),
                    "y": round(p.position.y, 4),
                    "theta_rad": round(yaw, 4),
                    "theta_deg": round(math.degrees(yaw), 1),
                }

    def _amcl_cb(self, m):
        p = m.pose.pose
        yaw = self._yaw(p.orientation)
        with self.lock:
            self.amcl_msg = m
            self.amcl_cont += 1
            self.conexoes["pioneer_ok"] = True
            self.pioneer["pose"] = {
                "x": round(p.position.x, 4),
                "y": round(p.position.y, 4),
                "theta_rad": round(yaw, 4),
                "theta_deg": round(math.degrees(yaw), 1),
            }

    def _scan_cb(self, m):
        with self.lock:
            pose = self.pioneer["pose"]
            rx, ry, rth = pose["x"], pose["y"], pose["theta_rad"]
        lx = rx + LASER_X * math.cos(rth) - LASER_Y * math.sin(rth)
        ly = ry + LASER_X * math.sin(rth) + LASER_Y * math.cos(rth)
        n = len(m.ranges)
        passo = max(1, n // 150)
        pts = []
        for i in range(0, n, passo):
            r = m.ranges[i]
            if not (m.range_min < r < min(m.range_max, 5.5)) or math.isnan(r) or math.isinf(r):
                continue
            ang = rth + m.angle_min + i * m.angle_increment
            pts.append([round(lx + r * math.cos(ang), 3), round(ly + r * math.sin(ang), 3)])
        with self.lock:
            self.pioneer["scan"] = pts

    def _gplan_cb(self, m):
        n = len(m.poses)
        passo = max(1, n // 80)
        pts = [[round(m.poses[i].pose.position.x, 3), round(m.poses[i].pose.position.y, 3)]
               for i in range(0, n, passo)]
        if n > 0:
            ult = m.poses[-1].pose.position
            pts.append([round(ult.x, 3), round(ult.y, 3)])
        with self.lock:
            self.pioneer["global_plan"] = pts

    def _lplan_cb(self, m):
        pts = [[round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)] for ps in m.poses[::2]]
        with self.lock:
            self.pioneer["local_plan"] = pts

    def _mb_status_cb(self, m):
        ativo = any(s.status in (self.GoalStatus.PENDING, self.GoalStatus.ACTIVE) for s in m.status_list)
        with self.lock:
            if not ativo and self.pioneer["estado"] == "NAVEGANDO" and not self.ctrl_ocupado:
                self.pioneer["estado"] = "IDLE"
                self.pioneer["global_plan"] = []
                self.pioneer["local_plan"] = []

    def _js_cb(self, m):
        lidas = dict(zip(m.name, m.position))
        if not any(j in lidas for j in JUNTAS_TM):
            return
        with self.lock:
            for j in JUNTAS_TM:
                if j in lidas:
                    self.tm["juntas_rad"][j] = float(lidas[j])

    def _tm_estado_cb(self, m):
        with self.lock:
            self.tm["estado"] = m.data

    def _tm_tele_cb(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        with self.lock:
            for k in ("estado", "etapa", "acao", "pose_alvo", "garra", "modo"):
                if k in d:
                    self.tm[k] = d[k]
            if "vel_scaling" in d:
                self.tm["vel_scaling"] = float(d["vel_scaling"])

    def _tm_fb_topic_cb(self, m):
        etapa = m.feedback.etapa
        with self.lock:
            self.tm["etapa"] = etapa
            self.tm["acao"] = "Etapa %s" % etapa
            if etapa == "PICK_STARTED":
                if self.pioneer["peca_carregada"]:
                    self.tm["peca_em_garra"] = self.pioneer["peca_carregada"]
                    self.pioneer["peca_carregada"] = ""
            elif etapa == "PLACING":
                self.tm["peca_em_garra"] = ""

    def _tm_driver_fb_cb(self, m):
        with self.lock:
            self.conexoes["tm_5891_svr"] = bool(getattr(m, "is_svr_connected", False))
            self.conexoes["tm_5890_link"] = bool(getattr(m, "robot_link", False))
            self.conexoes["tm_erro"] = bool(getattr(m, "robot_error", False))

    def _maestro_cb(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        with self.lock:
            self.maestro_status.update(d)
            est = d.get("estado", "")
            ev = d.get("evento", "")
            det = d.get("detalhe", "")
            peca = d.get("peca", "-")
            org = d.get("origem", "-")
            if est in ("IR_COLETA", "IR_ENTREGA", "RETORNO"):
                self.pioneer["estado"] = "NAVEGANDO"
                self.pioneer["acao"] = "Maestro (%s): %s %s" % (est, ev, det)
            elif est == "CARREGANDO":
                self.pioneer["estado"] = "CARREGANDO"
                self.pioneer["acao"] = "Maestro: carregando %s em %s" % (peca, org)
                if ev == "fim":
                    self.pioneer["peca_carregada"] = peca
            elif est == "VALIDA_POSE":
                self.pioneer["estado"] = "VALIDA_POSE"
                self.pioneer["acao"] = "Maestro: validando pose em C4 (%s)" % ev
            elif est == "BATERIA" and ev in ("fim", "ABORTADA"):
                self.pioneer["estado"] = "IDLE"
                self.pioneer["acao"] = "Bateria do Maestro finalizada (%s)" % ev
            elif est == "BATERIA" and ev == "aguardando_inicio":
                self.pioneer["acao"] = "Maestro pronto: prepare a celula (Reset) e clique em 'Plano completo'"
        self.registrar_evento("MAESTRO", "info", "[%s/%s] %s" % (
            d.get("estado", ""), d.get("evento", ""), d.get("detalhe", "")))

    # ---- comandos diretos ROS
    def definir_velocidades(self, pioneer_vel=None, tm_vel_scaling=None):
        msgs = []
        if pioneer_vel is not None:
            v = cu.clip(float(pioneer_vel), 0.05, 0.60)
            aplicada = None
            with self.lock:
                self.pioneer["max_vel_solicitada"] = round(v, 2)
                dwa, chaves = self.dwa, list(self.chaves_vel)
            if dwa is not None and chaves:
                try:
                    novo = dwa.update_configuration(dict((k, v) for k in chaves))
                    aplicada = float(novo.get(chaves[0], v)) if novo else v
                except Exception as e:
                    self.registrar_evento("PIONEER", "aviso", "Falha no dynamic_reconfigure: %s" % e)
            with self.lock:
                if aplicada is not None:
                    self.pioneer["max_vel_aplicada"] = round(aplicada, 2)
            msgs.append("Pioneer max_vel=%.2f m/s" % (aplicada if aplicada is not None else v))
            self.registrar_evento("PIONEER", "info", msgs[-1])

        if tm_vel_scaling is not None:
            s = cu.clip(float(tm_vel_scaling), 0.05, 1.00)
            self.tm_vel_pub.publish(self.Float32(s))
            with self.lock:
                self.tm["vel_scaling"] = round(s, 2)
            msgs.append("TM vel_scaling=%.0f%%" % (s * 100))
            self.registrar_evento("TM", "info", msgs[-1])

        return True, "; ".join(msgs) or "ok"

    def definir_pose_inicial(self, x, y, theta):
        msg = self.PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.rospy.Time(0)
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        q = self.tft.quaternion_from_euler(0, 0, float(theta))
        o = msg.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        msg.pose.covariance[0] = 0.08
        msg.pose.covariance[7] = 0.08
        msg.pose.covariance[35] = 0.06
        self.initpose_pub.publish(msg)
        self.registrar_evento("PIONEER", "info", "2D Pose Estimate publicado em (%.2f, %.2f, %.0f deg)" % (
            x, y, math.degrees(theta)))
        return True, "Pose inicial enviada ao AMCL"

    def acionar_emergencia(self):
        with self.lock:
            self.emergencia = True
            self.cancelar_worker.set()
            self.ctrl_ocupado = False
            self.ctrl_modo = "EMERGENCIA"
            self.ctrl_descricao = "PARADA DE EMERGENCIA ATIVA"
            self.pioneer["estado"] = "EMERGENCIA"
            self.pioneer["acao"] = "PARADO (EMERGENCIA)"
            self.pioneer["global_plan"] = []
            self.pioneer["local_plan"] = []
        try:
            self.emergencia_pub.publish(self.Bool(True))
            self.mb.cancel_all_goals()
            self.tm_ac.cancel_all_goals()
            gid = self.GoalID()
            self.mb_cancel_pub.publish(gid)
            self.tm_cancel_pub.publish(gid)
            self.mg_cancel_pub.publish(gid)
            for _ in range(5):
                self.cmd_vel_pub.publish(self.Twist())
                time.sleep(0.03)
        except Exception as e:
            self.registrar_evento("EMERGENCIA", "erro", "Aviso ao cancelar metas: %s" % e)
        self.registrar_evento("EMERGENCIA", "erro", "PARADA DE EMERGENCIA ACIONADA!")
        return True, "Parada de emergencia enviada a todos os nos"

    # ---- primitivas de navegacao e correcao fina (mesma regra do Maestro)
    def _goal_mb(self, nome):
        x, y, th = self.locais[nome]
        g = self.MoveBaseGoal()
        g.target_pose.header.frame_id = "map"
        g.target_pose.header.stamp = self.rospy.Time(0)
        g.target_pose.pose.position.x = x
        g.target_pose.pose.position.y = y
        q = self.tft.quaternion_from_euler(0, 0, th)
        o = g.target_pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return g

    def _ros_navegar(self, nome):
        if not self.mb.wait_for_server(self.rospy.Duration(5.0)):
            self.registrar_evento("PIONEER", "erro", "Action server move_base indisponivel!")
            return False
        with self.lock:
            self.pioneer["estado"] = "NAVEGANDO"
            self.pioneer["destino"] = nome
            self.pioneer["acao"] = "Navegando para %s" % nome
        self.registrar_evento("PIONEER", "info", "Enviando meta move_base -> %s" % nome)
        self.mb.send_goal(self._goal_mb(nome))
        t0 = time.time()
        while not self.rospy.is_shutdown() and time.time() - t0 < 120.0:
            if self.cancelar_worker.is_set() or self.emergencia:
                self.mb.cancel_goal()
                return False
            if self.mb.wait_for_result(self.rospy.Duration(0.2)):
                st = self.mb.get_state()
                ok = st == self.GoalStatus.SUCCEEDED
                with self.lock:
                    self.pioneer["estado"] = "IDLE" if ok else "ERRO"
                    self.pioneer["destino"] = ""
                    self.pioneer["global_plan"] = []
                    self.pioneer["local_plan"] = []
                    self.pioneer["acao"] = "Chegou em %s" % nome if ok else "Falha ao ir para %s" % nome
                self.registrar_evento("PIONEER", "ok" if ok else "erro",
                                      "Chegada em %s" % nome if ok else "move_base falhou para %s" % nome)
                return ok
        self.mb.cancel_goal()
        self.registrar_evento("PIONEER", "erro", "Timeout navegando para %s" % nome)
        return False

    def _medir_amcl(self, n_amostras=5, com_cov=False):
        xs, ys, yaws, covs = [], [], [], []
        for _ in range(n_amostras):
            with self.lock:
                antes = self.amcl_cont
            try:
                self.srv_amcl_nomotion()
            except Exception:
                pass
            fim = time.time() + 1.5
            while time.time() < fim:
                with self.lock:
                    if self.amcl_cont > antes:
                        break
                time.sleep(0.05)
            with self.lock:
                m = self.amcl_msg
            if m is None:
                return None
            p = m.pose.pose
            xs.append(p.position.x)
            ys.append(p.position.y)
            yaws.append(self._yaw(p.orientation))
            covs.append(max(m.pose.covariance[0], m.pose.covariance[7]))
        pose = (cu.mediana(xs), cu.mediana(ys), cu.media_circular(yaws))
        return (pose, max(covs)) if com_cov else pose

    def _girar_odom(self, delta):
        if self.odom_pose is None or abs(delta) < math.radians(0.3):
            return
        alvo = cu.wrap(self.odom_pose[2] + delta)
        r, t0 = self.rospy.Rate(20), time.time()
        while not self.rospy.is_shutdown() and not self.emergencia and not self.cancelar_worker.is_set() and time.time() - t0 < 15.0:
            err = cu.wrap(alvo - self.odom_pose[2])
            if abs(err) < math.radians(0.4):
                break
            w = cu.clip(1.0 * err, -0.3, 0.3)
            if abs(w) < 0.06:
                w = math.copysign(0.06, err)
            tw = self.Twist()
            tw.angular.z = w
            self.cmd_vel_pub.publish(tw)
            r.sleep()
        self.cmd_vel_pub.publish(self.Twist())

    def _andar_odom(self, dist):
        if self.odom_pose is None or abs(dist) < 0.005:
            return
        x0, y0 = self.odom_pose[0], self.odom_pose[1]
        sinal = 1.0 if dist > 0 else -1.0
        r, t0 = self.rospy.Rate(20), time.time()
        while not self.rospy.is_shutdown() and not self.emergencia and not self.cancelar_worker.is_set() and time.time() - t0 < 15.0:
            falta = abs(dist) - math.hypot(self.odom_pose[0] - x0, self.odom_pose[1] - y0)
            if falta < 0.004:
                break
            tw = self.Twist()
            tw.linear.x = sinal * cu.clip(0.8 * falta, 0.03, 0.08)
            self.cmd_vel_pub.publish(tw)
            r.sleep()
        self.cmd_vel_pub.publish(self.Twist())

    def _validar_corrigir_c4(self):
        alvo = self.locais["C4"]
        with self.lock:
            self.pioneer["estado"] = "VALIDA_POSE"
            self.pioneer["acao"] = "Validando pose fina em C4 (<5cm, <3 deg)"
        it, remedicoes = 0, 0
        while it < 7:
            if self.emergencia or self.cancelar_worker.is_set():
                return False
            time.sleep(0.5)
            medida = self._medir_amcl(com_cov=True)
            if medida is None:
                self.registrar_evento("PIONEER", "erro", "Sem /amcl_pose para validar C4")
                return False
            pose, cov = medida
            e, dth, _, _ = cu.erro_pose(alvo, pose)
            sit = cu.avaliar_validacao(alvo, pose, cov, 0.05, math.radians(3.0), self.cov_max_validacao)
            if sit == "covariancia_alta":
                remedicoes += 1
                self.registrar_evento("PIONEER", "aviso", "AMCL incerto em C4 (cov %.3f > %.3f): medindo de novo (%d/5)" % (
                    cov, self.cov_max_validacao, remedicoes))
                if remedicoes >= 5:
                    self.registrar_evento("PIONEER", "erro", "Covariancia do AMCL nao baixou: validacao de C4 recusada")
                    return False
                time.sleep(1.0)
                continue
            if sit == "ok":
                with self.lock:
                    self.pioneer["estado"] = "IDLE"
                    self.pioneer["acao"] = "Alinhado em C4 (erro %.1fcm, %.1f deg)" % (e * 100, math.degrees(dth))
                self.registrar_evento("PIONEER", "ok", "C4 validado (%.1fcm, %.1f deg)" % (e * 100, math.degrees(dth)))
                return True
            if it == 6:
                break
            it += 1
            passos = cu.plano_correcao(alvo, pose, 0.05)
            self.registrar_evento("PIONEER", "info", "Correcao fina iter %d (erro %.1fcm, %.1f deg)" % (
                it, e * 100, math.degrees(dth)))
            for tipo, val in passos:
                (self._girar_odom if tipo == "girar" else self._andar_odom)(val)
        self.registrar_evento("PIONEER", "erro", "Nao convergiu em C4 apos 6 correcoes")
        return False

    # ---- trava de seguranca: o Pioneer so anda com o braco em HOME
    def _braco_libera_pioneer(self, esperar_s=0.0):
        """True se o braco esta em HOME (ou se o tm_node nao esta na rede). Espera ate esperar_s."""
        fim = time.time() + esperar_s
        while True:
            with self.lock:
                tm_on = bool(self.conexoes.get("tm_action_ok"))
                est = self.tm.get("estado")
            if not tm_on or est == "HOME":
                return True
            if time.time() >= fim or self.emergencia or self.cancelar_worker.is_set():
                self.registrar_evento("PIONEER", "aviso",
                                      "Pioneer bloqueado: braco TM fora de HOME (estado %s). Use 'TM -> Home'." % est)
                return False
            time.sleep(0.2)

    # ---- execucoes chamadas pelas threads de comando
    def _exec_pioneer_goto(self, local, validar_c4):
        if not self._braco_libera_pioneer():
            self._finalizar_tarefa("Bloqueado: braco TM fora de HOME")
            return
        ok = self._ros_navegar(local)
        if ok and validar_c4 and local == "C4":
            ok = self._validar_corrigir_c4()
        self._finalizar_tarefa("Pioneer em %s" % local if ok else "Falha na navegacao")

    def _exec_tm_transfer(self, peca, destino, exigir_c4):
        if exigir_c4 and self.amcl_msg is not None:
            with self.lock:
                p = self.pioneer["pose"]
            e, dth, _, _ = cu.erro_pose(self.locais["C4"], (p["x"], p["y"], p["theta_rad"]))
            if e > 0.08 or abs(dth) > math.radians(5.0):
                msg = "Pioneer fora de C4 (%.1fcm / %.1f deg). Alinhe em C4 ou desative a trava." % (
                    e * 100, math.degrees(dth))
                self.registrar_evento("TM", "aviso", msg)
                self._finalizar_tarefa(msg)
                return
        if not self.tm_ac.wait_for_server(self.rospy.Duration(5.0)):
            self.registrar_evento("TM", "erro", "Action server transfer_piece indisponivel!")
            self._finalizar_tarefa("tm_node desconectado")
            return
        self.registrar_evento("TM", "info", "Enviando peca %s para mesa %s" % (peca, destino))
        self._tm_livre.clear()
        self.tm_ac.send_goal(self.TransferPieceGoal(peca=peca, destino=destino))
        while not self.rospy.is_shutdown():
            if self.cancelar_worker.is_set() or self.emergencia:
                self.tm_ac.cancel_goal()
                self._tm_livre.set()
                self._finalizar_tarefa("Transferencia cancelada")
                return
            if self.tm_ac.wait_for_result(self.rospy.Duration(0.2)):
                break
        self._tm_livre.set()
        res = self.tm_ac.get_result()
        ok = self.tm_ac.get_state() == self.GoalStatus.SUCCEEDED and res is not None and res.success
        self.registrar_evento("TM", "ok" if ok else "erro",
                              res.message if res else "Falha na action transfer_piece")
        self._finalizar_tarefa("Transferencia concluida" if ok else "Falha no TM")

    def _chamar_ir_home_tm(self):
        try:
            self.rospy.wait_for_service("/tm_node/ir_home", timeout=3.0)
            resp = self.srv_tm_home()
            self.registrar_evento("TM", "ok" if resp.success else "erro", resp.message)
            return bool(resp.success)
        except Exception as e:
            self.registrar_evento("TM", "erro", "Servico /tm_node/ir_home indisponivel: %s" % e)
            return False

    def _exec_tm_home(self):
        ok = self._chamar_ir_home_tm()
        self._finalizar_tarefa("Braco TM em Home" if ok else "Falha ao levar TM para Home")

    def _exec_uma_missao_ros(self, peca, origem, destino):
        info = self.catalogo[peca]
        if not self._braco_libera_pioneer(esperar_s=60.0):
            return False
        self.definir_velocidades(pioneer_vel=0.35)
        if not self._ros_navegar(origem):
            return False
        with self.lock:
            self.pioneer["estado"] = "CARREGANDO"
            self.pioneer["acao"] = "Carregando %s em %s (3.0s)" % (peca, origem)
        t_fim = time.time() + 3.0
        while time.time() < t_fim:
            if self.cancelar_worker.is_set() or self.emergencia:
                return False
            time.sleep(0.1)
        with self.lock:
            self.pioneer["peca_carregada"] = peca

        # Aguarda TM livre e em HOME antes de entrar em C4
        while not self._tm_livre.wait(0.2):
            if self.cancelar_worker.is_set() or self.emergencia:
                return False
        t_esp = time.time()
        while time.time() - t_esp < 60.0:
            with self.lock:
                est_tm = self.tm["estado"]
            if est_tm == "HOME":
                break
            if self.cancelar_worker.is_set() or self.emergencia:
                return False
            with self.lock:
                self.pioneer["estado"] = "ESPERA_TM"
                self.pioneer["acao"] = "Aguardando braco TM em HOME (atual: %s)" % est_tm
            time.sleep(0.2)

        self.definir_velocidades(pioneer_vel=info["max_vel"])
        if not self._ros_navegar("C4"):
            return False
        if not self._validar_corrigir_c4():
            return False

        if not self.tm_ac.wait_for_server(self.rospy.Duration(5.0)):
            self.registrar_evento("TM", "erro", "tm_node indisponivel para handshake")
            return False
        ev_liberado = threading.Event()
        tm_falhou = [False]
        self._tm_livre.clear()

        def _fb(fb):
            if fb.etapa == "PICK_CLEAR":
                ev_liberado.set()

        def _done(st, res):
            ok_tm = st == self.GoalStatus.SUCCEEDED and res is not None and res.success
            tm_falhou[0] = not ok_tm
            ev_liberado.set()
            self._tm_livre.set()
            self.registrar_evento("TM", "ok" if ok_tm else "erro",
                                  res.message if res else "TM finalizado (%s)" % st)

        self.tm_ac.send_goal(self.TransferPieceGoal(peca=peca, destino=destino),
                             done_cb=_done, feedback_cb=_fb)
        t0 = time.time()
        while not ev_liberado.wait(0.2):
            if self.cancelar_worker.is_set() or self.emergencia or time.time() - t0 > 90.0:
                self.tm_ac.cancel_goal()
                self._tm_livre.set()
                return False
        if tm_falhou[0]:
            return False
        self.registrar_evento("MAESTRO", "ok", "PICK_CLEAR confirmado: Pioneer liberado!")
        return True

    def cmd_plano_completo(self):
        """Com o Maestro no ar (estacao_maestro.launch), dispara a bateria NELE: ele aplica
        todas as regras e gera o execucao_celula.csv. Sem Maestro, a IHM executa sozinha."""
        with self.lock:
            if self.emergencia:
                return False, "Emergencia ativa! Clique em 'Resetar Celula' antes."
            if self.ctrl_ocupado:
                return False, "Ja existe um comando da IHM em andamento (%s)." % self.ctrl_modo
        try:
            self.rospy.wait_for_service("/maestro/iniciar", timeout=1.0)
        except Exception:
            if not self.permitir_plano_sem_maestro:
                with self.lock:
                    tm_ok = bool(self.conexoes.get("tm_action_ok"))
                    mb_ok = bool(self.conexoes.get("move_base_ok"))
                faltando = [n for n, ok in (("tm_node (transfer_piece)", tm_ok), ("move_base", mb_ok)) if not ok]
                msg = ("Maestro nao esta pronto (/maestro/iniciar indisponivel). " +
                       ("Fora do ar: %s. " % ", ".join(faltando) if faltando else "") +
                       "O Maestro so fica pronto depois de conectar ao move_base e ao tm_node.")
                self.registrar_evento("MAESTRO", "erro", msg)
                return False, msg
            self.registrar_evento("IHM", "aviso",
                                  "Maestro nao encontrado: executando o plano pela propria IHM (SEM o CSV do Maestro)")
            return CelulaBackendBase.cmd_plano_completo(self)
        try:
            resp = self.srv_maestro_iniciar()
        except Exception as e:
            return False, "Falha ao chamar /maestro/iniciar: %s" % e
        self.registrar_evento("MAESTRO", "ok" if resp.success else "aviso", resp.message)
        return bool(resp.success), resp.message

    def _exec_missao_completa(self, peca, origem, destino):
        ok = self._exec_uma_missao_ros(peca, origem, destino)
        if ok:
            self._tm_livre.wait(120.0)
        self._finalizar_tarefa("Missao completa concluida" if ok else "Falha/cancelamento na missao")

    def _exec_plano_completo(self):
        with self.lock:
            self.maestro_status["ativo"] = True
            self.maestro_status["status_itens"] = ["pendente"] * len(self.fila_ordenada)
        ok_geral = True
        for idx, item in enumerate(self.fila_ordenada):
            if self.cancelar_worker.is_set() or self.emergencia:
                ok_geral = False
                break
            peca, origem = item["peca"], item["origem"]
            destino = self.catalogo[peca]["destino_tm"]
            with self.lock:
                self.maestro_status["missao"] = idx
                self.maestro_status["peca"] = peca
                self.maestro_status["origem"] = origem
                self.maestro_status["estado"] = "EM_EXECUCAO"
                self.maestro_status["status_itens"][idx] = "executando"
            ok = self._exec_uma_missao_ros(peca, origem, destino)
            with self.lock:
                self.maestro_status["status_itens"][idx] = "concluida" if ok else "falha"
            if not ok:
                ok_geral = False
                break
        if ok_geral:
            self._tm_livre.wait(120.0)
            self.definir_velocidades(pioneer_vel=0.35)
        with self.lock:
            self.maestro_status["ativo"] = False
            self.maestro_status["estado"] = "CONCLUIDO" if ok_geral else "INTERROMPIDO"
        self._finalizar_tarefa("Plano completo concluido" if ok_geral else "Plano interrompido")

    def _exec_reset(self):
        self.emergencia_pub.publish(self.Bool(False))
        try:
            self.mb.cancel_all_goals()
            self.tm_ac.cancel_all_goals()
        except Exception:
            pass
        time.sleep(0.5)
        self.registrar_evento("IHM", "info", "Reset: levando TM para Home e Pioneer para C4...")
        with self.lock:
            self.pioneer["peca_carregada"] = ""
            self.tm["peca_em_garra"] = ""
        # 1) Primeiro garante que o braco suba/volte para Home antes do Pioneer entrar em C4
        if self.conexoes.get("tm_action_ok"):
            self._chamar_ir_home_tm()
        # 2) Navega o Pioneer ate C4 (origem) e alinha fino -- so com o braco em HOME
        ok_nav = True
        if not self._braco_libera_pioneer(esperar_s=5.0):
            self._finalizar_tarefa("Reset parcial: braco fora de HOME, Pioneer nao foi movido")
            return
        if self.conexoes.get("move_base_ok"):
            self.definir_velocidades(pioneer_vel=0.35)
            ok_nav = self._ros_navegar("C4")
            if ok_nav and self.amcl_msg is not None:
                self._validar_corrigir_c4()
        self._finalizar_tarefa("Reset concluido" if ok_nav else "Reset concluido parcialmente")


# ============================================================ HTTP + SSE Server
class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address):
        # Navegador que parou de ler o stream (aba em segundo plano, celular bloqueado,
        # Wi-Fi caiu) gera timeout / broken pipe nessa conexao. E normal e so afeta esse
        # cliente: nao imprime o traceback que poluia o terminal do Maestro.
        tipo = sys.exc_info()[0]
        if tipo is not None and issubclass(tipo, (socket.timeout, socket.error, IOError)):
            return
        HTTPServer.handle_error(self, request, client_address)


def criar_handler(backend, pasta_web):
    class IHMHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            # Silencia polling de alta frequencia no terminal
            pass

        def _responder_json(self, dados, codigo=200):
            corpo = json.dumps(dados).encode("utf-8")
            self.send_response(codigo)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(corpo)))
            self.end_headers()
            self.wfile.write(corpo)

        def _ler_json(self):
            tam = int(self.headers.get("Content-Length", "0") or "0")
            if tam <= 0:
                return {}
            bruto = self.rfile.read(tam)
            if isinstance(bruto, bytes):
                bruto = bruto.decode("utf-8")
            return json.loads(bruto or "{}")

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()

        def do_GET(self):
            parsed = urlparse(self.path)
            rota = parsed.path

            if rota == "/api/config":
                return self._responder_json(backend.config_estatica())

            if rota == "/api/state":
                return self._responder_json(backend.snapshot())

            if rota == "/api/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        msg = ("data: " + json.dumps(backend.snapshot()) + "\n\n").encode("utf-8")
                        self.wfile.write(msg)
                        self.wfile.flush()
                        time.sleep(0.12)
                except Exception:
                    return

            # Arquivos estaticos em web/
            rel = "index.html" if rota in ("", "/") else rota.lstrip("/")
            caminho = os.path.abspath(os.path.join(pasta_web, rel))
            if not caminho.startswith(os.path.abspath(pasta_web)) or not os.path.isfile(caminho):
                self.send_error(404, "Arquivo nao encontrado")
                return
            tipo, _ = mimetypes.guess_type(caminho)
            with open(caminho, "rb") as f:
                conteudo = f.read()
            self.send_response(200)
            self.send_header("Content-Type", (tipo or "application/octet-stream") + "; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(conteudo)))
            self.end_headers()
            self.wfile.write(conteudo)

        def do_POST(self):
            rota = urlparse(self.path).path
            try:
                dados = self._ler_json()
            except Exception as e:
                return self._responder_json({"ok": False, "message": "JSON invalido: %s" % e}, 400)

            if rota == "/api/emergency":
                ok, msg = backend.acionar_emergencia()
                return self._responder_json({"ok": ok, "message": msg})

            if rota == "/api/reset":
                ok, msg = backend.cmd_reset()
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            if rota == "/api/velocity":
                ok, msg = backend.definir_velocidades(
                    pioneer_vel=dados.get("pioneer_max_vel"),
                    tm_vel_scaling=dados.get("tm_vel_scaling"),
                )
                return self._responder_json({"ok": ok, "message": msg})

            if rota == "/api/pioneer/goto":
                ok, msg = backend.cmd_pioneer_goto(
                    str(dados.get("local", "")),
                    validar_c4=dados.get("validar_c4", True),
                )
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            if rota == "/api/pioneer/initialpose":
                loc = dados.get("local")
                if loc and loc in backend.locais:
                    x, y, th = backend.locais[loc]
                else:
                    x = float(dados.get("x", 0.0))
                    y = float(dados.get("y", 0.0))
                    th = float(dados.get("theta", 0.0))
                ok, msg = backend.definir_pose_inicial(x, y, th)
                return self._responder_json({"ok": ok, "message": msg})

            if rota == "/api/tm/transfer":
                ok, msg = backend.cmd_tm_transfer(
                    str(dados.get("peca", "P1")),
                    str(dados.get("destino", "")),
                    exigir_c4=dados.get("exigir_c4", True),
                )
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            if rota == "/api/tm/home":
                ok, msg = backend.cmd_tm_home()
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            if rota == "/api/mission/run":
                ok, msg = backend.cmd_missao_completa(
                    str(dados.get("peca", "P1")),
                    str(dados.get("origem", "C1")),
                    str(dados.get("destino", "")),
                )
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            if rota == "/api/plan/run":
                ok, msg = backend.cmd_plano_completo()
                return self._responder_json({"ok": ok, "message": msg}, 200 if ok else 409)

            return self._responder_json({"ok": False, "message": "Rota desconhecida: %s" % rota}, 404)

    return IHMHandler


def main():
    ap = argparse.ArgumentParser(description="Servidor Web da IHM da Celula Integrada")
    ap.add_argument("--mock", action="store_true", help="Modo simulado sem ROS (testes offline)")
    ap.add_argument("--host", default="0.0.0.0", help="Interface de rede (padrao: 0.0.0.0 = Wi-Fi local)")
    ap.add_argument("--porta", type=int, default=8080, help="Porta HTTP (padrao: 8080)")
    ap.add_argument("--plano", default=os.path.join(RAIZ_PACOTE, "config", "plano_producao.yaml"))
    ap.add_argument("--poses-tm", default=os.path.join(RAIZ_PACOTE, "config", "poses_tm.yaml"))
    ap.add_argument("--poses-gravadas", default=os.path.join(RAIZ_PACOTE, "config", "poses_gravadas.yaml"))
    ap.add_argument("--mapa", default=os.path.join(RAIZ_PACOTE, "maps", "arena.yaml"))
    ap.add_argument("--web", default=os.path.join(RAIZ_PACOTE, "web"))

    # Filtra argumentos __name:= / _param:= injetados pelo roslaunch
    argv_limpo = [a for a in sys.argv[1:] if not a.startswith("__") and ":=" not in a]
    args = ap.parse_args(argv_limpo)

    if args.mock:
        backend = MockCelulaBackend(args.plano, args.poses_tm, args.poses_gravadas, args.mapa)
        host, porta, pasta_web = args.host, args.porta, args.web
    else:
        import rospy
        rospy.init_node("ihm_server", anonymous=False)
        host = rospy.get_param("~host", args.host)
        porta = int(rospy.get_param("~porta", args.porta))
        plano = rospy.get_param("~plano", args.plano)
        poses_tm = rospy.get_param("~poses_tm", args.poses_tm)
        poses_grav = rospy.get_param("~poses_gravadas", args.poses_gravadas)
        mapa = rospy.get_param("~mapa", args.mapa)
        pasta_web = rospy.get_param("~web", args.web)
        dwa_ns = rospy.get_param("~dwa_ns", "/move_base/DWAPlannerROS")
        modo_param = str(rospy.get_param("~modo", "ros")).lower()
        if modo_param == "mock":
            backend = MockCelulaBackend(plano, poses_tm, poses_grav, mapa)
        else:
            backend = RosCelulaBackend(plano, poses_tm, poses_grav, mapa, dwa_ns)

    servidor = ThreadingHTTPServer((host, porta), criar_handler(backend, pasta_web))
    ips = descobrir_ips_locais()
    print("=" * 68)
    print("  IHM ONLINE - CELULA DE MANUFATURA FLEXIVEL (%s)" % backend.modo_backend.upper())
    print("  Acesse pelo navegador no Wi-Fi local:")
    for ip in ips:
        print("    -> http://%s:%d" % (ip, porta))
    print("    -> http://localhost:%d" % porta)
    print("=" * 68)
    sys.stdout.flush()

    if args.mock:
        try:
            servidor.serve_forever()
        except KeyboardInterrupt:
            servidor.shutdown()
    else:
        import rospy
        t_http = threading.Thread(target=servidor.serve_forever)
        t_http.daemon = True
        t_http.start()
        rospy.on_shutdown(servidor.shutdown)
        rospy.spin()


if __name__ == "__main__":
    main()
