#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Testes sem ROS: ordenacao, geometria da validacao de pose e log/tempos de ciclo.

Rodar:  python test/test_offline.py      (Python 2.7 ou 3)
"""
import csv
import math
import os
import random
import shutil
import sys
import tempfile
import unittest

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, "..", "scripts"))
import celula_util as cu  # noqa: E402
import ordenacao  # noqa: E402

PLANO = os.path.join(AQUI, "..", "config", "plano_producao.yaml")
MAPA_YAML = os.path.join(AQUI, "..", "maps", "arena.yaml")
FOLGA_MIN = 0.45   # m


def ler_mapa():
    """Le maps/arena.{yaml,pgm} (P5 do map_saver). Retorna (livres, ocupadas, conv)."""
    import yaml
    with open(MAPA_YAML) as f:
        meta = yaml.safe_load(f)
    with open(os.path.join(os.path.dirname(MAPA_YAML), meta["image"]), "rb") as f:
        d = f.read()
    tok, i = [], 0
    while len(tok) < 4:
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
    w, h = int(tok[1]), int(tok[2])
    px = bytearray(d[i + 1:])
    assert tok[0] == b"P5" and len(px) == w * h, "PGM invalido"
    res, ox, oy = float(meta["resolution"]), meta["origin"][0], meta["origin"][1]
    livres, ocupadas = set(), []
    for r in range(h):
        for c in range(w):
            p = (255 - px[r * w + c]) / 255.0 if not meta.get("negate", 0) else px[r * w + c] / 255.0
            if p > meta["occupied_thresh"]:
                ocupadas.append((c, r))
            elif p < meta["free_thresh"]:
                livres.add((c, r))

    def conv(x, y):
        return int((x - ox) / res), h - 1 - int((y - oy) / res)
    conv.res = res
    return livres, ocupadas, conv


class TestOrdenacao(unittest.TestCase):
    def test_plano_do_enunciado(self):
        cfg = ordenacao.carregar(PLANO)
        fila = ordenacao.ordenar(cfg)
        self.assertEqual([(m["peca"], m["origem"]) for m in fila],
                         [("P1", "C1"), ("P1", "C3"), ("P2", "C1"), ("P3", "C2")])
        self.assertEqual([m["idx_original"] for m in fila], [1, 3, 2, 0])

    def test_empate_preserva_ordem_do_arquivo(self):
        cfg = {"locais": {"C1": [0, 0, 0], "C2": [1, 0, 0], "C4": [2, 0, 0]},
               "catalogo_pecas": {"A": {"max_vel": .3, "destino_tm": "direita", "prioridade": 2},
                                  "B": {"max_vel": .3, "destino_tm": "esquerda", "prioridade": 2}},
               "plano": [{"peca": "B", "origem": "C2"}, {"peca": "A", "origem": "C1"},
                         {"peca": "B", "origem": "C1"}]}
        ordenacao.validar(cfg)
        self.assertEqual([m["idx_original"] for m in ordenacao.ordenar(cfg)], [0, 1, 2])

    def test_validacao_rejeita_erros(self):
        base = ordenacao.carregar(PLANO)
        ruins = []
        c = dict(base); c["locais"] = {k: v for k, v in base["locais"].items() if k != "C4"}; ruins.append(c)
        c = dict(base); c["plano"] = [{"peca": "PX", "origem": "C1"}]; ruins.append(c)
        c = dict(base); c["plano"] = [{"peca": "P1", "origem": "C4"}]; ruins.append(c)
        c = dict(base); c["catalogo_pecas"] = {"P1": {"max_vel": .5, "destino_tm": "cima", "prioridade": 1}}
        c["plano"] = [{"peca": "P1", "origem": "C1"}]; ruins.append(c)
        for c in ruins:
            self.assertRaises(ValueError, ordenacao.validar, c)

    def test_locais_livres_no_mapa(self):
        """Cada C1..C4 cai em celula livre do maps/arena.pgm e com folga para o
        Pioneer girar no lugar (raio circunscrito 0.34 m + margem)."""
        livres, ocupadas, conv = ler_mapa()
        for nome, (x, y, _) in ordenacao.carregar(PLANO)["locais"].items():
            c, r = conv(x, y)
            self.assertTrue((c, r) in livres,"%s (%.2f, %.2f) fora da area livre do mapa" % (nome, x, y))
            folga = min(math.hypot(c - oc, r - orr) for oc, orr in ocupadas) * conv.res
            self.assertGreaterEqual(folga, FOLGA_MIN, "%s: folga de %.2f m < %.2f m" % (nome, folga, FOLGA_MIN))


class TestGeometria(unittest.TestCase):
    def test_wrap(self):
        self.assertAlmostEqual(cu.wrap(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(cu.wrap(-3 * math.pi / 2), math.pi / 2)

    def test_media_circular_na_descontinuidade(self):
        m = cu.media_circular([math.pi - 0.01, -math.pi + 0.01])
        self.assertAlmostEqual(abs(m), math.pi, places=6)

    def test_mediana(self):
        self.assertEqual(cu.mediana([3, 1, 2]), 2)
        self.assertEqual(cu.mediana([4, 1, 2, 3]), 2.5)

    def test_tolerancia(self):
        alvo = (1.0, 1.0, 0.0)
        self.assertTrue(cu.dentro_tolerancia(alvo, (1.03, 0.98, math.radians(2.9)), 0.05, math.radians(3)))
        self.assertFalse(cu.dentro_tolerancia(alvo, (1.05, 1.0, 0.0), 0.05, math.radians(3)))
        self.assertFalse(cu.dentro_tolerancia(alvo, (1.0, 1.0, math.radians(3.1)), 0.05, math.radians(3)))

    def test_correcao_converge_para_qualquer_erro(self):
        rnd = random.Random(42)
        for _ in range(500):
            alvo = (rnd.uniform(-3, 3), rnd.uniform(-1.5, 1.5), rnd.uniform(-math.pi, math.pi))
            pose = (alvo[0] + rnd.uniform(-.3, .3), alvo[1] + rnd.uniform(-.3, .3),
                    alvo[2] + rnd.uniform(-.5, .5))
            final = cu.aplicar_plano(pose, cu.plano_correcao(alvo, pose, 0.05))
            self.assertTrue(cu.dentro_tolerancia(alvo, final, 0.031, math.radians(0.1)),
                            (alvo, pose, final))

    def test_alvo_atras_usa_re(self):
        passos = cu.plano_correcao((0.0, 0.0, 0.0), (0.2, 0.0, 0.0), 0.05)
        self.assertEqual(passos[1][0], "andar")
        self.assertLess(passos[1][1], 0)
        self.assertLess(abs(passos[0][1]), 1e-9)

    def test_so_yaw_quando_posicao_ok(self):
        passos = cu.plano_correcao((0, 0, 0.1), (0.01, 0, 0), 0.05)
        self.assertEqual(len(passos), 1)
        self.assertAlmostEqual(passos[0][1], 0.1)


class TestLog(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.dir)

    def test_csv_e_tempos_com_concorrencia(self):
        relogio = [100.0]
        caminho = os.path.join(self.dir, "sub", "execucao_celula.csv")
        log = cu.LogCSV(caminho, lambda: relogio[0])

        def ev(dt, *a):
            relogio[0] += dt
            log(*a)

        ev(0, "-", "-", "-", "BATERIA", "inicio")
        ev(0, 0, "P1", "C1", "MISSAO", "inicio")
        ev(0, 0, "P1", "C1", "IR_COLETA", "inicio_navegacao")
        ev(10, 0, "P1", "C1", "IR_COLETA", "chegada")
        ev(0, 0, "P1", "C1", "CARREGANDO", "inicio")
        ev(3, 0, "P1", "C1", "CARREGANDO", "fim")
        ev(0, 0, "P1", "C1", "IR_ENTREGA", "inicio_navegacao")
        ev(12, 0, "P1", "C1", "IR_ENTREGA", "chegada")
        ev(0, 0, "P1", "C1", "VALIDA_POSE", "inicio")
        ev(4, 0, "P1", "C1", "VALIDA_POSE", "ok")
        ev(0, 0, "P1", "C1", "HANDSHAKE", "inicio")
        ev(5, 0, "P1", "C1", "HANDSHAKE", "pega_iniciada")
        ev(2, 0, "P1", "C1", "LIBERADO", "pioneer_livre")
        ev(0, 1, "P2", "C1", "MISSAO", "inicio")
        ev(1, 1, "P2", "C1", "IR_COLETA", "inicio_navegacao")
        ev(7, 0, "P1", "C1", "TM", "conclusao")   # TM termina com o Pioneer ja na missao 1
        log.fechar()

        with open(caminho) as f:
            linhas = list(csv.DictReader(f))
        self.assertEqual(len(linhas), 16)
        self.assertEqual(list(linhas[0].keys()), cu.LogCSV.CAMPOS)

        t = cu.tempos_por_missao(linhas)[0]
        self.assertAlmostEqual(t["nav_coleta"], 10)
        self.assertAlmostEqual(t["nav_entrega"], 12)
        self.assertAlmostEqual(t["validacao"], 4)
        self.assertAlmostEqual(t["ciclo_pioneer"], 36)
        self.assertAlmostEqual(t["tm_total"], 15)
        self.assertAlmostEqual(t["paralelismo"], 8)   # TM trabalhou 8 s em paralelo


if __name__ == "__main__":
    unittest.main(verbosity=2)
