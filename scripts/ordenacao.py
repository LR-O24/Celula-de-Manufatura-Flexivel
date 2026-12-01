#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Leitura/validacao do plano_producao.yaml e ordenacao da fila por prioridade.

Sem dependencia de ROS (Python 2.7 e 3). Teste standalone:
    python ordenacao.py ../config/plano_producao.yaml
"""
from __future__ import print_function

import sys

import yaml

DESTINOS_TM = ("esquerda", "direita")
LOCAL_ENTREGA = "C4"


def carregar(caminho):
    with open(caminho, "r") as f:
        cfg = yaml.safe_load(f)
    validar(cfg)
    return cfg


def validar(cfg):
    if not isinstance(cfg, dict):
        raise ValueError("YAML vazio ou mal formatado")
    for chave in ("locais", "catalogo_pecas", "plano"):
        if chave not in cfg or not cfg[chave]:
            raise ValueError("YAML sem a chave obrigatoria '%s'" % chave)
    if LOCAL_ENTREGA not in cfg["locais"]:
        raise ValueError("Local %s (entrega/TM) nao definido" % LOCAL_ENTREGA)
    for nome, loc in cfg["locais"].items():
        if not isinstance(loc, (list, tuple)) or len(loc) != 3:
            raise ValueError("Local %s deve ser [x, y, th]" % nome)
        try:
            [float(v) for v in loc]
        except (TypeError, ValueError):
            raise ValueError("Local %s: valores precisam ser numeros" % nome)
    for peca, info in cfg["catalogo_pecas"].items():
        for k in ("max_vel", "destino_tm", "prioridade"):
            if k not in info:
                raise ValueError("Peca %s sem o campo '%s'" % (peca, k))
        if info["destino_tm"] not in DESTINOS_TM:
            raise ValueError("Peca %s: destino_tm '%s' invalido (use %s)"
                             % (peca, info["destino_tm"], DESTINOS_TM))
        if float(info["max_vel"]) <= 0:
            raise ValueError("Peca %s: max_vel deve ser > 0" % peca)
        if int(info["prioridade"]) != info["prioridade"]:
            raise ValueError("Peca %s: prioridade deve ser inteira" % peca)
    for i, m in enumerate(cfg["plano"]):
        if "peca" not in m or "origem" not in m:
            raise ValueError("Missao %d: use { peca: .., origem: .. }" % i)
        if m["peca"] not in cfg["catalogo_pecas"]:
            raise ValueError("Missao %d: peca '%s' nao esta no catalogo" % (i, m["peca"]))
        if m["origem"] not in cfg["locais"] or m["origem"] == LOCAL_ENTREGA:
            raise ValueError("Missao %d: origem '%s' invalida" % (i, m["origem"]))


def ordenar(cfg):
    """Fila de execucao: menor numero de prioridade = mais urgente.

    sorted() e estavel: empates preservam a ordem original do arquivo.
    Cada item recebe 'idx_original' para rastreabilidade no log."""
    cat = cfg["catalogo_pecas"]
    fila = []
    for i, m in enumerate(cfg["plano"]):
        item = dict(m)
        item["idx_original"] = i
        fila.append(item)
    return sorted(fila, key=lambda m: int(cat[m["peca"]]["prioridade"]))


def descrever(fila, cat):
    return ["%s@%s(p%d)" % (m["peca"], m["origem"], cat[m["peca"]]["prioridade"])
            for m in fila]


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Uso: python ordenacao.py plano_producao.yaml")
        sys.exit(1)
    c = carregar(sys.argv[1])
    cat = c["catalogo_pecas"]
    print("Ordem do arquivo:", descrever(c["plano"], cat))
    print("Fila do Maestro :", descrever(ordenar(c), cat))
