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


class TestOrdenacao(unittest.TestCase):
    def test_plano_do_enunciado(self):
        cfg = ordenacao.carregar(PLANO)
        fila = ordenacao.ordenar(cfg)
        self.assertEqual([(m["peca"], m["origem"]) for m in fila],
                         [("P1", "C1"), ("P1", "C3"), ("P2", "C1"), ("P3", "C2")])
        self.assertEqual([m["idx_original"] for m in fila], [1, 3, 2, 0])

    def test_peca_e_lado_conforme_enunciado(self):
        """Enunciado: P1 -> esquerda (prioridade 1), P2 -> direita (2), P3 -> esquerda (3)."""
        cat = ordenacao.carregar(PLANO)["catalogo_pecas"]
        self.assertEqual({p: (c["destino_tm"], c["prioridade"], c["max_vel"]) for p, c in cat.items()},
                         {"P1": ("esquerda", 1, 0.5), "P2": ("direita", 2, 0.3),
                          "P3": ("esquerda", 3, 0.4)})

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
        mapa = cu.Mapa(MAPA_YAML)
        for nome, (x, y, _) in ordenacao.carregar(PLANO)["locais"].items():
            self.assertTrue(mapa.livre(x, y), "%s (%.2f, %.2f) fora da area livre do mapa" % (nome, x, y))
            folga = mapa.folga(x, y)
            self.assertGreaterEqual(folga, FOLGA_MIN, "%s: folga de %.2f m < %.2f m" % (nome, folga, FOLGA_MIN))


class TestAreaDeTrabalhoTM(unittest.TestCase):
    """Limite de J1 em [-90, 90] graus (config/poses_tm.yaml)."""

    def setUp(self):
        import yaml
        import tm_seguranca
        self.seg = tm_seguranca
        cfg_dir = os.path.join(AQUI, "..", "config")
        with open(os.path.join(cfg_dir, "poses_tm.yaml")) as f:
            self.limites = tm_seguranca.limites_rad(yaml.safe_load(f))
        with open(os.path.join(cfg_dir, "poses_gravadas.yaml")) as f:
            self.gravadas = (yaml.safe_load(f) or {}).get("poses") or {}

    def test_limite_j1_configurado(self):
        lo, hi = self.limites["shoulder_1_joint"]
        self.assertAlmostEqual(math.degrees(lo), -90)
        self.assertAlmostEqual(math.degrees(hi), 90)

    def test_poses_gravadas_dentro_da_area(self):
        for nome, pose in self.gravadas.items():
            self.assertEqual(self.seg.violacoes(pose, self.limites), [], nome)

    def test_violacoes_bordas(self):
        lim = self.limites
        self.assertEqual(self.seg.violacoes({"shoulder_1_joint": math.radians(89.99)}, lim), [])
        self.assertEqual(self.seg.violacoes({"shoulder_1_joint": math.radians(-90)}, lim), [])
        self.assertEqual(len(self.seg.violacoes({"shoulder_1_joint": math.radians(90.02)}, lim)), 1)
        self.assertEqual(len(self.seg.violacoes({"shoulder_1_joint": math.radians(-135)}, lim)), 1)
        self.assertEqual(self.seg.violacoes({"elbow_joint": 3.0}, lim), [])   # junta sem limite

    def test_trajetoria_que_passa_por_tras_e_recusada(self):
        nomes = ["shoulder_1_joint", "elbow_joint"]
        # de -72 graus ate +90 dando a volta por -180 (passando pelos monitores)
        ruim = [[math.radians(a), 1.0] for a in (-72, -120, -180, -240, -270)]
        boa = [[math.radians(a), 1.0] for a in (-72, -30, 0, 45, 89.9)]
        self.assertEqual(len(self.seg.violacoes_trajetoria(nomes, ruim, self.limites)), 1)
        self.assertEqual(self.seg.violacoes_trajetoria(nomes, boa, self.limites), [])

    def test_todas_as_poses_do_ciclo_existem(self):
        for nome in ("home", "pre_pick", "pick", "pre_place_esquerda", "place_esquerda",
                     "pre_place_direita", "place_direita"):
            self.assertIn(nome, self.gravadas, nome)

    def test_ptp_entre_poses_do_ciclo_fica_na_area(self):
        """Cada trecho do ciclo, interpolado em linha reta, respeita J1 em [-90, 90]."""
        nomes = ["shoulder_1_joint", "shoulder_2_joint", "elbow_joint",
                 "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
        g = self.gravadas
        for lado in ("esquerda", "direita"):
            seq = ["home", "pre_pick", "pick", "pre_pick", "pre_place_" + lado,
                   "place_" + lado, "pre_place_" + lado, "home"]
            for a, b in zip(seq, seq[1:]):
                pontos = self.seg.interpolar(g[a], g[b], nomes)
                self.assertEqual(self.seg.violacoes_trajetoria(nomes, pontos, self.limites), [],
                                 "%s -> %s" % (a, b))

    def test_interpolacao_linear(self):
        nomes = ["a", "b"]
        pts = self.seg.interpolar({"a": 0.0, "b": 1.0}, {"a": 0.2, "b": 0.0}, nomes,
                                  passo_max=math.radians(2))
        self.assertEqual(pts[0], [0.0, 1.0])
        self.assertAlmostEqual(pts[-1][0], 0.2)
        self.assertAlmostEqual(pts[-1][1], 0.0)
        passos = [max(abs(p[i] - q[i]) for i in range(2)) for p, q in zip(pts, pts[1:])]
        self.assertTrue(max(passos) <= math.radians(2) + 1e-9)
        # monotono: sem "zigue-zague"
        self.assertTrue(all(q[1] <= p[1] for p, q in zip(pts, pts[1:])))
        self.assertTrue(self.seg.ja_na_pose({"a": 0.0}, {"a": math.radians(0.1)}, ["a"]))
        self.assertFalse(self.seg.ja_na_pose({"a": 0.0}, {"a": math.radians(1)}, ["a"]))

    def test_roteiro_do_braco_passa_pelas_pre_poses(self):
        for lado in ("esquerda", "direita"):
            r = self.seg.roteiro_transferencia(lado)
            movs = [v for k, v in r if k == "mover"]
            self.assertEqual(movs, ["pre_pick", "pick", "pre_pick", "pre_place_" + lado,
                                    "place_" + lado, "pre_place_" + lado, "home"])
            etapas = [v for k, v in r if k == "etapa"]
            self.assertEqual(etapas, ["IR_PRE_PICK", "PICK_STARTED", "PICK_CLEAR",
                                      "IR_PLACE", "PLACING", "HOME"])
            # garra fecha na peca (em pick) e abre na mesa (em place)
            i_pick, i_place = r.index(("mover", "pick")), r.index(("mover", "place_" + lado))
            self.assertIn(("garra", "fechar"), r[i_pick:i_pick + 3])
            self.assertIn(("garra", "abrir"), r[i_place:i_place + 3])
            # liberacao do Pioneer (PICK_CLEAR) so depois de sair de cima dele (pre_pick)
            self.assertLess(r.index(("mover", "pre_pick"), i_pick), r.index(("etapa", "PICK_CLEAR")))
            self.assertEqual(r[-1], ("mover", "home"))
            for pose in self.seg.poses_do_roteiro(lado):
                self.assertIn(pose, self.gravadas, pose)

    def test_acompanhamento_espera_chegar_e_parar(self):
        """Caso do log: o driver 'concluiu' mas o J1 ainda girava (0.61 -> 0.54 -> ... -> 0.04)."""
        alvo = {"j1": 0.04189}
        a = self.seg.Acompanhamento(alvo, estavel_s=0.5)
        t, q = 0.0, 0.61317
        concluiu_em = None
        while t < 30.0:
            if a.atualizar({"j1": q}, t) and concluiu_em is None:
                concluiu_em = (t, q)
            q = max(alvo["j1"], q - 0.07 * 0.1)   # ~4 graus/s ate o alvo
            t += 0.1
        self.assertIsNotNone(concluiu_em)
        t_fim, q_fim = concluiu_em
        self.assertLess(abs(q_fim - alvo["j1"]), math.radians(0.5))   # so conclui NO alvo
        self.assertGreater(t_fim, 8.0)                                 # ...e depois de parar

    def test_acompanhamento_nao_conclui_parado_fora_do_alvo(self):
        a = self.seg.Acompanhamento({"j1": 0.0}, estavel_s=0.5)
        self.assertFalse(any(a.atualizar({"j1": 0.3}, 0.1 * i) for i in range(50)))
        # sem alvo: basta estar parado por 0.5 s
        b = self.seg.Acompanhamento(None, estavel_s=0.5)
        self.assertTrue(any(b.atualizar({"j1": 0.3}, 0.1 * i) for i in range(10)))

    def test_em_home(self):
        home = self.gravadas["home"]
        quase = dict((j, v + math.radians(1.0)) for j, v in home.items())
        longe = dict(home, shoulder_1_joint=home["shoulder_1_joint"] - math.radians(10))
        self.assertTrue(self.seg.em_home(home, home))
        self.assertTrue(self.seg.em_home(quase, home))
        self.assertFalse(self.seg.em_home(longe, home))

    def test_saida_segura_home_no_reset(self):
        g = self.gravadas
        self.assertEqual(self.seg.saida_segura_home(g["home"], g), [])
        self.assertEqual(self.seg.saida_segura_home(g["pick"], g), ["pre_pick", "home"])
        self.assertEqual(self.seg.saida_segura_home(g["place_direita"], g),
                         ["pre_place_direita", "home"])
        # pre_place_esquerda == home, entao basta subir direto para home
        self.assertEqual(self.seg.saida_segura_home(g["place_esquerda"], g), ["home"])

    def test_restricao_simetrica(self):
        lo, hi = self.limites["shoulder_1_joint"]
        centro, meia = 0.5 * (lo + hi), 0.5 * (hi - lo)
        self.assertAlmostEqual(centro - meia, lo)
        self.assertAlmostEqual(centro + meia, hi)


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

    def test_validacao_exige_amcl_confiante(self):
        """Casos reais da bateria 1 (alvo C4 = origem)."""
        c4, tp, ta, cmax = (0.0, 0.0, 0.0), 0.05, math.radians(3), 0.05
        # m2: erro 1.2 cm / -0.35 graus, mas covariancia 0.737 -> NAO aprova
        m2 = (0.0124, 0.0, math.radians(-0.35))
        self.assertEqual(cu.avaliar_validacao(c4, m2, 0.73736, tp, ta, cmax), "covariancia_alta")
        # m1: 0.8 cm / -0.10 graus com covariancia 0.006 -> aprova
        m1 = (0.0084, 0.0, math.radians(-0.10))
        self.assertEqual(cu.avaliar_validacao(c4, m1, 0.00611, tp, ta, cmax), "ok")
        # m0 (antes da correcao): 11.9 cm com covariancia normal -> corrige
        m0 = (0.1191, 0.0, math.radians(3.47))
        self.assertEqual(cu.avaliar_validacao(c4, m0, 0.00813, tp, ta, cmax), "fora_tolerancia")
        # covariancia alta tem prioridade: nem corrige a partir de pose incerta
        self.assertEqual(cu.avaliar_validacao(c4, m0, 0.5, tp, ta, cmax), "covariancia_alta")
        # cov_max None desliga a verificacao
        self.assertEqual(cu.avaliar_validacao(c4, m2, 0.73736, tp, ta, None), "ok")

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


class TestIHMOnline(unittest.TestCase):
    """Valida o servidor HTTP + API REST da IHM em modo mock (sem ROS)."""

    def setUp(self):
        import json as _json
        import threading as _th
        try:
            from urllib.request import Request, urlopen
            from urllib.error import HTTPError
        except ImportError:
            from urllib2 import Request, urlopen, HTTPError  # type: ignore
        import ihm_server

        self._json = _json
        self.Request = Request
        self.urlopen = urlopen
        self.HTTPError = HTTPError
        raiz = os.path.abspath(os.path.join(AQUI, ".."))
        self.backend = ihm_server.MockCelulaBackend(
            os.path.join(raiz, "config", "plano_producao.yaml"),
            os.path.join(raiz, "config", "poses_tm.yaml"),
            os.path.join(raiz, "config", "poses_gravadas.yaml"),
            os.path.join(raiz, "maps", "arena.yaml"),
        )
        self.srv = ihm_server.ThreadingHTTPServer(
            ("127.0.0.1", 0),
            ihm_server.criar_handler(self.backend, os.path.join(raiz, "web")),
        )
        self.porta = self.srv.server_address[1]
        self.t = _th.Thread(target=self.srv.serve_forever)
        self.t.daemon = True
        self.t.start()

    def tearDown(self):
        self.srv.shutdown()
        self.srv.server_close()

    def _get(self, rota):
        r = self.urlopen("http://127.0.0.1:%d%s" % (self.porta, rota), timeout=5)
        return r.read().decode("utf-8")

    def _post(self, rota, payload):
        dados = self._json.dumps(payload).encode("utf-8")
        req = self.Request(
            "http://127.0.0.1:%d%s" % (self.porta, rota),
            data=dados,
            headers={"Content-Type": "application/json"},
        )
        try:
            r = self.urlopen(req, timeout=5)
            return r.getcode(), self._json.loads(r.read().decode("utf-8"))
        except self.HTTPError as e:
            return e.code, self._json.loads(e.read().decode("utf-8"))

    def test_arquivos_estaticos_e_mapa(self):
        html = self._get("/")
        self.assertIn("canvas2d", html)
        self.assertIn("canvas3d", html)
        cfg = self._json.loads(self._get("/api/config"))
        self.assertIn("C4", cfg["locais"])
        self.assertGreater(len(cfg["mapa"]["walls_3d"]), 50)

    def test_velocidade_emergencia_e_reset(self):
        import time as _time
        code, resp = self._post("/api/velocity", {"pioneer_max_vel": 0.45, "tm_vel_scaling": 0.35})
        self.assertEqual(code, 200)
        self.assertTrue(resp["ok"])
        st = self._json.loads(self._get("/api/state"))
        self.assertAlmostEqual(st["pioneer"]["max_vel_aplicada"], 0.45)
        self.assertAlmostEqual(st["tm"]["vel_scaling"], 0.35)

        # Inicia navegacao para C1 e aciona emergencia imediata
        code, _ = self._post("/api/pioneer/goto", {"local": "C1"})
        self.assertEqual(code, 200)
        _time.sleep(0.15)
        code, _ = self._post("/api/emergency", {})
        self.assertEqual(code, 200)
        st = self._json.loads(self._get("/api/state"))
        self.assertTrue(st["emergencia"])
        self.assertEqual(st["pioneer"]["estado"], "EMERGENCIA")

        # Comando comum deve ser bloqueado enquanto emergencia estiver ativa
        code_blk, _ = self._post("/api/pioneer/goto", {"local": "C2"})
        self.assertEqual(code_blk, 409)

        # Reset destrava emergencia, leva TM para Home e Pioneer de volta para C4
        code_rst, _ = self._post("/api/reset", {})
        self.assertEqual(code_rst, 200)
        t0 = _time.time()
        while _time.time() - t0 < 8.0:
            st = self._json.loads(self._get("/api/state"))
            if not st["controlador"]["ocupado"]:
                break
            _time.sleep(0.1)
        self.assertFalse(st["emergencia"])
        self.assertTrue(st["pioneer"]["erro_c4"]["ok"])
        self.assertEqual(st["tm"]["estado"], "HOME")


if __name__ == "__main__":
    unittest.main(verbosity=2)
