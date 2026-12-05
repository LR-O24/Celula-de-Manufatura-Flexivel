#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Funcoes puras do Maestro (geometria da validacao de pose e log CSV).

Sem dependencia de ROS para poderem ser testadas offline (test/). Python 2.7 e 3.
"""
import csv
import math
import os
import sys
import threading
from datetime import datetime


# ------------------------------------------------------------------ geometria
def wrap(a):
    """Normaliza angulo para (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


def mediana(vals):
    s = sorted(vals)
    n = len(s)
    if n == 0:
        raise ValueError("mediana de lista vazia")
    m = n // 2
    return s[m] if n % 2 else 0.5 * (s[m - 1] + s[m])


def media_circular(angs):
    return math.atan2(sum(math.sin(a) for a in angs) / len(angs),
                      sum(math.cos(a) for a in angs) / len(angs))


def erro_pose(alvo, pose):
    """Retorna (erro_pos [m], erro_ang [rad, com sinal], dx, dy) de pose -> alvo."""
    dx, dy = alvo[0] - pose[0], alvo[1] - pose[1]
    return math.hypot(dx, dy), wrap(alvo[2] - pose[2]), dx, dy


def dentro_tolerancia(alvo, pose, tol_pos, tol_ang):
    e, dth, _, _ = erro_pose(alvo, pose)
    return e < tol_pos and abs(dth) < tol_ang


def avaliar_validacao(alvo, pose, cov, tol_pos, tol_ang, cov_max):
    """Resultado de uma medicao em C4: 'ok' | 'covariancia_alta' | 'fora_tolerancia'.

    Com a covariancia do AMCL acima de cov_max a estimativa nao e confiavel: nem aprova
    nem corrige (corrigir a partir de uma pose incerta pode piorar). Mede de novo."""
    if cov_max is not None and cov > cov_max:
        return "covariancia_alta"
    return "ok" if dentro_tolerancia(alvo, pose, tol_pos, tol_ang) else "fora_tolerancia"


def plano_correcao(alvo, pose, tol_pos):
    """Manobra para robo diferencial: [('girar', rad), ('andar', m), ('girar', rad)].

    - Se o erro de posicao for relevante (> 60% da tolerancia), gira para o alvo,
      anda a distancia e gira para o yaw final.
    - Se o alvo estiver atras do robo, anda de re (evita giro de ~180 graus em
      espaco apertado ao lado do TM).
    - Caso contrario, so corrige o yaw.
    """
    e, _, dx, dy = erro_pose(alvo, pose)
    yaw = pose[2]
    passos = []
    if e > tol_pos * 0.6:
        rumo = math.atan2(dy, dx)
        frente = abs(wrap(rumo - yaw)) <= math.pi / 2
        if not frente:
            rumo = wrap(rumo + math.pi)
        passos.append(("girar", wrap(rumo - yaw)))
        passos.append(("andar", e if frente else -e))
        yaw = rumo
    passos.append(("girar", wrap(alvo[2] - yaw)))
    return passos


def aplicar_plano(pose, passos):
    """Simula a execucao ideal de plano_correcao (usado nos testes)."""
    x, y, th = pose
    for tipo, v in passos:
        if tipo == "girar":
            th = wrap(th + v)
        else:
            x += v * math.cos(th)
            y += v * math.sin(th)
    return x, y, th


# ------------------------------------------------------------------------ CSV
class LogCSV(object):
    """Log estruturado de rastreabilidade (execucao_celula.csv).

    Uma linha por transicao/evento, com flush imediato (sobrevive a Ctrl+C).
    Thread-safe: callbacks do action client do TM escrevem em paralelo
    com o laco principal do Maestro. Todos os carimbos vem do relogio do
    Maestro, entao a linha do tempo e consistente mesmo entre PCs.
    """
    CAMPOS = ["timestamp_ros", "timestamp_iso", "missao", "peca", "origem",
              "estado", "evento", "detalhe"]

    def __init__(self, caminho, relogio, eco=None):
        self.caminho = os.path.abspath(os.path.expanduser(caminho))
        pasta = os.path.dirname(self.caminho)
        if pasta and not os.path.isdir(pasta):
            os.makedirs(pasta)
        if sys.version_info[0] >= 3:
            self.f = open(self.caminho, "w", newline="")
        else:
            self.f = open(self.caminho, "wb")
        self.w = csv.writer(self.f)
        self.relogio = relogio          # funcao -> segundos (ex.: rospy.Time.now().to_sec)
        self.eco = eco                  # funcao(str) opcional (ex.: rospy.loginfo)
        self.lock = threading.Lock()
        self.linhas = []                # copia em memoria para o resumo final
        self.w.writerow(self.CAMPOS)
        self.f.flush()

    def __call__(self, missao, peca, origem, estado, evento, detalhe=""):
        agora = datetime.now()
        iso = agora.strftime("%Y-%m-%dT%H:%M:%S.") + "%03d" % (agora.microsecond // 1000)
        linha = ["%.3f" % self.relogio(), iso, missao, peca, origem, estado, evento, detalhe]
        with self.lock:
            if not self.f.closed:
                self.w.writerow(linha)
                self.f.flush()
            self.linhas.append(linha)
        if self.eco:
            self.eco("[m%s %s@%s] %s/%s %s" % (missao, peca, origem, estado, evento, detalhe))

    def fechar(self):
        with self.lock:
            if not self.f.closed:
                self.f.close()


# ------------------------------------------------------------------- mapa
class Mapa(object):
    """Mapa de ocupacao do map_server (arena.yaml + .pgm P5), sem ROS.

    Usado para conferir se C1..C4 estao em area livre e com folga das paredes."""

    def __init__(self, caminho_yaml):
        import yaml
        with open(caminho_yaml) as f:
            meta = yaml.safe_load(f)
        img = meta["image"]
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(os.path.abspath(caminho_yaml)), img)
        with open(img, "rb") as f:
            d = f.read()
        tok, i = [], 0
        while len(tok) < 4:                      # cabecalho P5 (pode ter comentarios)
            while d[i:i + 1].isspace():
                i += 1
            if d[i:i + 1] == b"#":
                i = d.index(b"\n", i) + 1
                continue
            j = i
            while not d[j:j + 1].isspace():
                j += 1
            tok.append(d[i:j])
            i = j
        self.w, self.h = int(tok[1]), int(tok[2])
        px = bytearray(d[i + 1:])
        if tok[0] != b"P5" or len(px) != self.w * self.h:
            raise ValueError("%s nao e um PGM P5 valido" % img)
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        negate = bool(meta.get("negate", 0))
        self.livres, self.ocupadas = set(), []
        for r in range(self.h):
            for c in range(self.w):
                v = px[r * self.w + c]
                p = v / 255.0 if negate else (255 - v) / 255.0
                if p > meta["occupied_thresh"]:
                    self.ocupadas.append((c, r))
                elif p < meta["free_thresh"]:
                    self.livres.add((c, r))

    def celula(self, x, y):
        return int((x - self.ox) / self.res), self.h - 1 - int((y - self.oy) / self.res)

    def livre(self, x, y):
        return self.celula(x, y) in self.livres

    def folga(self, x, y):
        """Distancia (m) do ponto ate a celula ocupada mais proxima."""
        c, r = self.celula(x, y)
        return min(math.hypot(c - oc, r - orr) for oc, orr in self.ocupadas) * self.res


# ------------------------------------------------------------- tempos de ciclo
def tempos_por_missao(linhas):
    """Calcula tempos de ciclo a partir das linhas do CSV (listas ou dicts).

    Retorna lista de dicts ordenada pela ordem de execucao (missao)."""
    ev = {}
    for r in linhas:
        if isinstance(r, dict):
            r = [r[c] for c in LogCSV.CAMPOS]
        ts, _, missao, peca, origem, estado, evento, _ = r
        if missao in ("-", "", None):
            continue
        ev.setdefault(int(missao), []).append((float(ts), peca, origem, estado, evento))

    def t(lst, estado, evento, ultimo=False):
        c = [e[0] for e in lst if e[3] == estado and e[4] == evento]
        if not c:
            return None
        return c[-1] if ultimo else c[0]

    def d(a, b):
        return None if a is None or b is None else b - a

    out = []
    for m in sorted(ev):
        lst = ev[m]
        ini = t(lst, "MISSAO", "inicio")
        lib = t(lst, "LIBERADO", "pioneer_livre")
        out.append({
            "missao": m,
            "peca": lst[0][1],
            "origem": lst[0][2],
            "nav_coleta": d(t(lst, "IR_COLETA", "inicio_navegacao"), t(lst, "IR_COLETA", "chegada", True)),
            "carga": d(t(lst, "CARREGANDO", "inicio"), t(lst, "CARREGANDO", "fim")),
            "espera_tm": d(t(lst, "ESPERA_TM", "inicio"), t(lst, "ESPERA_TM", "fim", True)),
            "nav_entrega": d(t(lst, "IR_ENTREGA", "inicio_navegacao"), t(lst, "IR_ENTREGA", "chegada", True)),
            "validacao": d(t(lst, "VALIDA_POSE", "inicio"), t(lst, "VALIDA_POSE", "ok")),
            "handshake_ate_liberacao": d(t(lst, "HANDSHAKE", "inicio"), lib),
            "tm_total": d(t(lst, "HANDSHAKE", "inicio"), t(lst, "TM", "conclusao")),
            "ciclo_pioneer": d(ini, lib),
            "paralelismo": d(lib, t(lst, "TM", "conclusao")),
        })
    return out
