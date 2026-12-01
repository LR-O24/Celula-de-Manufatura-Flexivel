#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Analise do execucao_celula.csv: tempos de ciclo por missao (para a apresentacao).

Uso: python analisar_log.py execucao_celula.csv [--plot]
Sem dependencia de ROS (matplotlib so com --plot).
"""
from __future__ import print_function

import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import celula_util as cu  # noqa: E402

COLUNAS = ("missao", "peca", "origem", "nav_coleta", "carga", "espera_tm", "nav_entrega",
           "validacao", "handshake_ate_liberacao", "ciclo_pioneer", "tm_total", "paralelismo")


def fmt(v):
    return "" if v is None else ("%.2f" % v if isinstance(v, float) else str(v))


def main(caminho, plot=False):
    with open(caminho) as f:
        linhas = list(csv.DictReader(f))
    tempos = cu.tempos_por_missao(linhas)
    print(",".join(COLUNAS))
    for t in tempos:
        print(",".join(fmt(t[c]) for c in COLUNAS))

    ciclos = [t["ciclo_pioneer"] for t in tempos if t["ciclo_pioneer"] is not None]
    par = [t["paralelismo"] for t in tempos if t["paralelismo"] is not None]
    if ciclos:
        print("\nCiclo medio do Pioneer: %.2f s (n=%d)" % (sum(ciclos) / len(ciclos), len(ciclos)))
    if par:
        print("Tempo medio ganho com concorrencia (TM trabalhando com o Pioneer ja liberado): "
              "%.2f s/missao" % (sum(par) / len(par)))
    fila = [r["detalhe"] for r in linhas if r["estado"] == "INIT" and r["evento"] == "fila_ordenada"]
    if fila:
        print("Fila ordenada: %s" % fila[0])

    if plot and tempos:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        etapas = ("nav_coleta", "carga", "espera_tm", "nav_entrega", "validacao", "handshake_ate_liberacao")
        x = ["%d:%s@%s" % (t["missao"], t["peca"], t["origem"]) for t in tempos]
        base = [0.0] * len(tempos)
        fig, ax = plt.subplots(figsize=(9, 4.5))
        for e in etapas:
            vals = [t[e] or 0.0 for t in tempos]
            ax.bar(x, vals, bottom=base, label=e)
            base = [b + v for b, v in zip(base, vals)]
        ax.plot(x, [t["paralelismo"] or 0.0 for t in tempos], "k^", label="TM em paralelo (s)")
        ax.set_ylabel("s")
        ax.set_title("Tempos de ciclo por missao (ordem de execucao)")
        ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig("tempos_ciclo.png", dpi=150)
        print("Grafico salvo em tempos_ciclo.png")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1], "--plot" in sys.argv)
