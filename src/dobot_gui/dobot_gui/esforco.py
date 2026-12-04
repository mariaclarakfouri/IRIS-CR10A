"""Esforço que cada posição do robô faz sobre a mesa, e as posições sugeridas
para os testes de estabilidade (aba Velocidade e Estabilidade).

O que balança a mesa num vaivém é a INÉRCIA que a junta testada acelera: quanto
mais massa longe do eixo da junta, mais o robô empurra a mesa ao arrancar e frear
(torque = inércia × aceleração). Para cada posição:

  esforço J1   inércia de tudo que gira com a junta 1, em volta do eixo vertical;
  esforço J2   inércia do braço em volta do eixo do ombro (junta 2).

Pelas massas, centros de massa e inércias de cada peça do modelo do CR10A (o
mesmo URDF do Robô 3D), em kg·m². Com a célula, ela entra como uma massa na ponta.

As posições sugeridas partem dos pontos medidos do campo (onde o robô já esteve
com segurança), puxados para dentro para o vaivém caber, e escolhem: o maior
esforço da J1, o maior da J2, o menor (a referência) e três de esforço médio em
direções bem diferentes (a mesa pode balançar diferente conforme o lado).
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from .campo import eh_referencia
from .seguranca import caminho_urdf

FRACAO_PARA_DENTRO = 0.8        # os pontos medidos são puxados para 80% da distância
VAIVEM_SUGERIDO = 20            # graus: o vaivém precisa caber (J1 e J2) na posição
MASSA_CELULA_KG = 0.384
CM_CELULA_MM = 19.5


def _inerciais(urdf_caminho):
    """{link: (massa kg, centro de massa (3,) m, inércia (3,3) kg·m², no frame do link)}."""
    raiz = ET.parse(urdf_caminho).getroot()
    saida = {}
    for link in raiz.findall('link'):
        i = link.find('inertial')
        if i is None:
            continue
        m = float(i.find('mass').get('value'))
        o = i.find('origin')
        xyz = np.array([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()])
        rpy = [float(v) for v in (o.get('rpy') if o is not None and o.get('rpy') else '0 0 0').split()]
        I = i.find('inertia')
        ten = np.array([[float(I.get('ixx')), float(I.get('ixy')), float(I.get('ixz'))],
                        [float(I.get('ixy')), float(I.get('iyy')), float(I.get('iyz'))],
                        [float(I.get('ixz')), float(I.get('iyz')), float(I.get('izz'))]])
        if any(rpy):
            cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
            cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
            cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
            R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                          [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                          [-sp, cp * sr, cp * cr]])
            ten = R @ ten @ R.T
        saida[link.get('name')] = (m, xyz, ten)
    return saida


class Esforco:
    """Esforço J1 e J2 (kg·m²) em qualquer posição."""

    MOVEM_COM_J1 = ('Link1', 'Link2', 'Link3', 'Link4', 'Link5', 'Link6')
    MOVEM_COM_J2 = ('Link2', 'Link3', 'Link4', 'Link5', 'Link6')

    def __init__(self, modelo, com_celula=False):
        self.modelo = modelo
        self.inerciais = _inerciais(caminho_urdf())
        if com_celula:
            self.inerciais['__celula'] = (MASSA_CELULA_KG, np.array([0, 0, CM_CELULA_MM / 1000]),
                                          np.zeros((3, 3)))
        eixo = {j[0]: j[5] for j in modelo.ordem}
        self.eixo_j2 = eixo.get('joint2', np.array([0.0, 0.0, 1.0]))

    def calcular(self, qs):
        """(esforço J1 (N,), esforço J2 (N,)) em kg·m² para N posições (graus)."""
        qs = np.atleast_2d(np.asarray(qs, float))
        T = self.modelo.transformacoes(qs)
        n = len(qs)
        j1, j2 = np.zeros(n), np.zeros(n)
        z = np.array([0.0, 0.0, 1.0])
        p2 = T['Link2'][:, :3, 3]                                  # ponto no eixo do ombro
        a2 = np.einsum('nij,j->ni', T['Link2'][:, :3, :3], self.eixo_j2)
        for nome, (m, cm, ten) in self.inerciais.items():
            link = 'Link6' if nome == '__celula' else nome
            if link not in self.MOVEM_COM_J1:
                continue
            R = T[link][:, :3, :3]
            c = np.einsum('nij,j->ni', R, cm) + T[link][:, :3, 3]   # centro de massa no mundo
            Iw = np.einsum('nij,jk,nlk->nil', R, ten, R)            # inércia no mundo
            # J1: eixo vertical pela base.
            j1 += np.einsum('i,nij,j->n', z, Iw, z) + m * (c[:, 0] ** 2 + c[:, 1] ** 2)
            if link in self.MOVEM_COM_J2:
                d = c - p2
                perp = d - np.einsum('ni,ni->n', d, a2)[:, None] * a2
                j2 += np.einsum('ni,nij,nj->n', a2, Iw, a2) + m * (perp ** 2).sum(axis=1)
        return j1, j2


def _para_dentro(modelo, q, fracao):
    """Ângulos que levam o flange para `fracao` da distância ao eixo (mesma altura,
    mesma direção, mesma inclinação da ponta), partindo de q. None se não der."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation as Rot

    def T(qq):
        return modelo.transformacoes([qq])['Link6'][0]
    q0 = np.asarray(q, float)
    A = T(q0)
    alvo = A[:3, 3].copy()
    alvo[:2] *= fracao
    R0 = A[:3, :3]

    def erro(qq):
        B = T(qq)
        return np.r_[(B[:3, 3] - alvo) * 1000, Rot.from_matrix(R0.T @ B[:3, :3]).as_rotvec() * 500]
    s = least_squares(erro, q0, x_scale=10, max_nfev=200)
    if np.abs(erro(s.x)[:3]).max() > 1.0:
        return None
    return [round(float(v), 3) for v in s.x]


def _cabe_vaivem(verificador, q, amplitude=VAIVEM_SUGERIDO):
    """True se o vaivém de ±amplitude da J1 e da J2 é seguro em q."""
    for j in (0, 1):
        mais, menos = list(q), list(q)
        mais[j] += amplitude
        menos[j] -= amplitude
        for x, y in ((q, mais), (mais, menos), (menos, q)):
            if not verificador.verificar(x, y)[0]:
                return False
    return True


def posicoes_sugeridas(verificador, pontos, com_celula=False, ao_progresso=None):
    """As 6 posições sugeridas para testar: [{'nome', 'juntas', 'motivo',
    'esforco_j1', 'esforco_j2'}]. `pontos`: [(nome, 6 graus)] do campo."""
    modelo = verificador.fk
    esf = Esforco(modelo, com_celula)
    # Candidatas: os pontos medidos (sem as referências), puxados para dentro.
    cand = []
    medidos = [(n, q) for n, q in pontos if not eh_referencia(n)]
    for k, (nome, q) in enumerate(medidos):
        if ao_progresso:
            ao_progresso(k, len(medidos))
        qq = _para_dentro(modelo, q, FRACAO_PARA_DENTRO)
        if qq is not None:
            # Uma volta inteira na J1 deixa o braço no mesmo lugar: usa o ângulo mais
            # perto de 0°, longe do limite da junta (±360°), para o vaivém caber.
            qq[0] = round(((qq[0] + 180.0) % 360.0) - 180.0, 3)
        if qq is not None and verificador.verificar(qq, qq)[0]:
            cand.append((nome, qq))
    if not cand:
        return []
    qs = np.array([q for _n, q in cand])
    j1, j2 = esf.calcular(qs)
    flange = modelo.flange(qs)[0]
    ang = np.degrees(np.arctan2(flange[:, 1], flange[:, 0]))
    altura = flange[:, 2]
    escolhidas, usados = [], set()

    def pegar(ordem, nome, motivo):
        """A primeira candidata da ordem que ainda não foi usada e onde o vaivém cabe."""
        for i in ordem:
            if i in usados:
                continue
            if any(abs((ang[i] - ang[k] + 180) % 360 - 180) < 25 and abs(altura[i] - altura[k]) < 150
                   for k in usados):
                continue                        # muito perto de uma já escolhida
            if not _cabe_vaivem(verificador, cand[i][1]):
                continue
            usados.add(i)
            escolhidas.append({
                'nome': nome, 'juntas': cand[i][1], 'motivo': motivo.format(
                    j1=j1[i], j2=j2[i], ang=ang[i], z=altura[i], perto=cand[i][0]),
                'esforco_j1': float(j1[i]), 'esforco_j2': float(j2[i])})
            return True
        return False

    pegar(np.argsort(-j1), 'Sugerida 1 · mais esforço para a J1',
          'O braço mais esticado para longe do eixo: maior inércia para a J1 girar ({j1:.1f} kg·m²). É o '
          'pior caso da J1. Perto do ponto “{perto}”, a {z:.0f} mm de altura.')
    pegar(np.argsort(-j2), 'Sugerida 2 · mais esforço para a J2',
          'Maior inércia em volta do ombro ({j2:.1f} kg·m²) num lugar diferente da sugerida 1 '
          '(que também é pesada para a J2): o pior caso da J2 em outro lado do campo. Perto do '
          'ponto “{perto}”, a {z:.0f} mm de altura.')
    pegar(np.argsort(j1 + j2), 'Sugerida 3 · menos esforço (recolhida)',
          'O braço mais recolhido: menor inércia (J1 {j1:.1f}, J2 {j2:.1f} kg·m²). É a '
          'referência: deve ser a mais estável. Perto do ponto “{perto}”.')
    # Esforço médio em três direções bem diferentes.
    soma = j1 / j1.max() + j2 / j2.max()
    mediana = np.median(soma)
    for k in range(3):
        if not escolhidas:
            break
        dirs = [math.radians(e_ang) for e_ang in
                (ang[[i for i in usados]] if usados else [])]

        def distancia_angular(i):
            if not dirs:
                return 180.0
            return min(abs((ang[i] - math.degrees(d) + 180) % 360 - 180) for d in dirs)
        # Perto da mediana do esforço e o mais longe possível (em direção) das escolhidas.
        ordem = sorted(range(len(cand)),
                       key=lambda i: (abs(soma[i] - mediana) > 0.35 * mediana,
                                      -distancia_angular(i)))
        pegar(ordem, f'Sugerida {4 + k} · esforço médio, outra direção',
              'Esforço médio (J1 {j1:.1f}, J2 {j2:.1f} kg·m²) numa direção diferente das '
              'outras ({ang:.0f}° em volta do robô): a mesa pode balançar diferente conforme o '
              'lado. Perto do ponto “{perto}”.')
    return escolhidas
