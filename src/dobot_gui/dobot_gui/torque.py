"""Torque esperado de cada junta (J1, J2, J3) e o limite de torque calculado para
um campo e uma velocidade (aba Campo do Experimento).

O torque que o robô real mede numa junta que se move tem três partes:

  peso       segurar o braço contra a gravidade: depende da posição. Calculado pelo
             modelo do CR10A (massas e centros de massa do URDF, o mesmo do Robô 3D)
             e multiplicado por um fator ajustado nos testes (o braço real pesa mais
             do que diz o URDF).
  atrito     um valor fixo da junta.
  velocidade cresce com a % de velocidade/aceleração do movimento.

    torque = fator × peso pelo modelo + atrito + k × %

Os números (fator, atrito, k) são ajustados, por mínimos quadrados, nos testes
estáveis da aba Velocidade e Estabilidade (torque máximo medido em cada teste), e
mudam sozinhos quando entram testes novos. A J1 gira em volta do eixo vertical: o
peso não entra, só atrito e velocidade. A J3 só foi testada numa posição, então
usa o fator de peso da J2 e ajusta só o atrito e o k.

Validação com os testes de 05/12/2026 (deixando cada posição de fora do ajuste):
a J2 prevista errou no máximo 5 N·m (medidos de 66 a 174 N·m).

O limite de um campo é o maior torque esperado nas posições do campo (os pontos
medidos do campo de trabalho que ficam dentro do desenho), na velocidade escolhida,
mais uma folga (MARGEM).
"""
import math

import numpy as np

from .esforco import CM_CELULA_MM, MASSA_CELULA_KG, _inerciais
from .seguranca import caminho_urdf

JUNTAS_TORQUE = 3          # J1, J2 e J3: as juntas testadas no vaivém
MARGEM = 0.15              # folga sobre o torque esperado (o modelo erra ~5 N·m)
GRAVIDADE = np.array([0.0, 0.0, -9.81])
SEQUENCIA = ('base_link', 'Link1', 'Link2', 'Link3', 'Link4', 'Link5', 'Link6')


class ModeloTorque:
    """Peso pelo modelo e o ajuste nos testes."""

    def __init__(self, modelo, com_celula=False, ferramenta=None):
        """`ferramenta`: a da ponta ({massa_kg, cm_z_mm, ...}, da aba Ferramentas);
        entra como uma massa no eixo do flange. Sem ela, `com_celula` põe a célula."""
        self.modelo = modelo
        self.inerciais = _inerciais(caminho_urdf())
        # Os testes de estabilidade foram feitos sem ferramenta: o ajuste usa o braço
        # sozinho; o torque esperado soma a ferramenta da ponta.
        self.inerciais_testes = dict(self.inerciais)
        if ferramenta is not None:
            massa, cm_mm = float(ferramenta.get('massa_kg') or 0), float(ferramenta.get('cm_z_mm') or 0)
        else:
            massa, cm_mm = (MASSA_CELULA_KG, CM_CELULA_MM) if com_celula else (0.0, 0.0)
        if massa > 0:
            self.inerciais['__ferramenta'] = (massa, np.array([0, 0, cm_mm / 1000]),
                                              np.zeros((3, 3)))
        self.eixos = {o[0]: (o[3], o[5]) for o in modelo.ordem}
        self.params = None         # {junta: (fator, atrito, k)}
        self.n_testes = 0

    def peso(self, qs, inerciais=None):
        """|torque da gravidade| (N·m) pelo modelo em cada junta J1..J3: (N, 3).
        `inerciais`: as peças que pesam (padrão: o braço com a ferramenta)."""
        inerciais = self.inerciais if inerciais is None else inerciais
        qs = np.atleast_2d(np.asarray(qs, float))
        T = self.modelo.transformacoes(qs)
        saida = np.zeros((len(qs), JUNTAS_TORQUE))
        for j in range(1, JUNTAS_TORQUE):          # J1: eixo vertical, a gravidade não pesa
            link, eixo = self.eixos[f'joint{j + 1}']
            p = T[link][:, :3, 3]
            a = np.einsum('nij,j->ni', T[link][:, :3, :3], eixo)
            for nome, (massa, cm, _ten) in inerciais.items():
                peca = 'Link6' if nome == '__ferramenta' else nome
                if peca not in SEQUENCIA or SEQUENCIA.index(peca) < SEQUENCIA.index(link):
                    continue
                c = np.einsum('nij,j->ni', T[peca][:, :3, :3], cm) + T[peca][:, :3, 3]
                saida[:, j] += np.einsum('ni,ni->n', np.cross(c - p, massa * GRAVIDADE), a)
        return np.abs(saida)

    def _peso_no_vaivem(self, q0, junta, amplitude):
        """Maior peso da junta ao longo do vaivém do teste (graus)."""
        qs = np.repeat(np.atleast_2d(np.asarray(q0, float)), 21, axis=0)
        qs[:, junta] += np.linspace(-float(amplitude), float(amplitude), 21)
        return float(self.peso(qs, self.inerciais_testes)[:, junta].max())

    def ajustar(self, posicoes):
        """Ajusta (fator, atrito, k) de cada junta nos testes estáveis com torque
        medido. `posicoes`: as da aba Velocidade e Estabilidade. True se deu."""
        linhas = {j: [] for j in range(JUNTAS_TORQUE)}
        for pos in posicoes or []:
            for t in pos.get('testes') or []:
                j = t.get('junta')
                tor = t.get('torque_max') or []
                if (j not in linhas or t.get('resposta') != 'estavel' or len(tor) <= j
                        or not isinstance(tor[j], (int, float)) or not math.isfinite(tor[j])):
                    continue
                pct = max(int(t.get('velocidade') or 0), int(t.get('aceleracao') or 0))
                g = self._peso_no_vaivem(pos['juntas'], j, t.get('amplitude') or 0) if j else 0.0
                linhas[j].append((g, pct, float(tor[j]), pos.get('nome', '')))
        params = {}
        # J2: fator de peso, atrito e k (precisa de 2 posições e 2 velocidades).
        l2 = linhas[1]
        if len({n for *_r, n in l2}) >= 2 and len({p for _g, p, *_r in l2}) >= 2:
            X = np.array([[g, 1.0, p] for g, p, _t, _n in l2])
            y = np.array([t for _g, _p, t, _n in l2])
            fator, atrito, k = np.linalg.lstsq(X, y, rcond=None)[0]
            if fator > 0:
                params[1] = (float(fator), float(atrito), float(k))
        fator = params[1][0] if 1 in params else None
        # J1: sem peso. J3: o fator de peso da J2.
        for j in (0, 2):
            lj = linhas[j]
            if len({p for _g, p, *_r in lj}) < 2 or (j and fator is None):
                continue
            f = 0.0 if j == 0 else fator
            X = np.array([[1.0, p] for _g, p, _t, _n in lj])
            y = np.array([t - f * g for g, _p, t, _n in lj])
            atrito, k = np.linalg.lstsq(X, y, rcond=None)[0]
            params[j] = (f, float(atrito), float(k))
        self.params = params
        self.n_testes = sum(len(v) for v in linhas.values())
        return bool(params)

    def esperado(self, qs, pct):
        """Torque esperado (N·m) em cada posição e junta, movendo a `pct`%:
        (N, 3), NaN nas juntas sem ajuste."""
        g = self.peso(qs)
        saida = np.full(g.shape, np.nan)
        for j, (fator, atrito, k) in (self.params or {}).items():
            saida[:, j] = fator * g[:, j] + atrito + k * pct
        return saida

    def limite(self, qs, pct):
        """[J1, J2, J3] limite de torque (N·m, arredondado para cima) nas posições
        qs a `pct`%: o maior esperado + MARGEM. None nas juntas sem ajuste."""
        if not len(qs):
            return [None] * JUNTAS_TORQUE
        esp = self.esperado(qs, pct)
        maior = [np.nanmax(esp[:, j]) if np.isfinite(esp[:, j]).any() else np.nan
                 for j in range(JUNTAS_TORQUE)]
        return [None if not math.isfinite(v) else float(math.ceil(v * (1 + MARGEM)))
                for v in maior]
