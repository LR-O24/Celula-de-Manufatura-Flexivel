#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Confere os locais C1..C4 do plano contra o mapa (sem ROS).

Uso (na raiz do pacote):
    python scripts/verificar_locais.py [plano.yaml] [arena.yaml]

Para cada local mostra se esta em area livre e a folga ate a parede mais proxima.
O Pioneer precisa de >= 0.45 m para girar no lugar (raio circunscrito 0.34 m + margem).
Sai com codigo 1 se algum local estiver inviavel.
"""
from __future__ import print_function

import math
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import celula_util as cu  # noqa: E402
import ordenacao  # noqa: E402

FOLGA_MIN = 0.45   # m
FOLGA_ALERTA = 0.30


def verificar(plano, mapa_yaml):
    cfg = ordenacao.carregar(plano)
    mapa = cu.Mapa(mapa_yaml)
    ok = True
    print("%-5s %7s %7s %12s  %-8s %s" % ("local", "x", "y", "theta(graus)", "folga", "situacao"))
    for nome in sorted(cfg["locais"]):
        x, y, th = [float(v) for v in cfg["locais"][nome]]
        if not mapa.livre(x, y):
            situacao, folga = "FORA DA AREA LIVRE (parede ou area desconhecida)", float("nan")
            ok = False
        else:
            folga = mapa.folga(x, y)
            if folga >= FOLGA_MIN:
                situacao = "ok"
            elif folga >= FOLGA_ALERTA:
                situacao = "APERTADO: o robo pode bater ao girar (< %.2f m)" % FOLGA_MIN
                ok = False
            else:
                situacao = "INVIAVEL: perto demais da parede"
                ok = False
        print("%-5s %7.2f %7.2f %12.0f  %-8s %s" % (nome, x, y, math.degrees(th),
                                                   "%.2f m" % folga if folga == folga else "-",
                                                   situacao))
    return ok


if __name__ == "__main__":
    raiz = os.path.join(AQUI, "..")
    plano = sys.argv[1] if len(sys.argv) > 1 else os.path.join(raiz, "config", "plano_producao.yaml")
    mapa = sys.argv[2] if len(sys.argv) > 2 else os.path.join(raiz, "maps", "arena.yaml")
    sys.exit(0 if verificar(plano, mapa) else 1)
