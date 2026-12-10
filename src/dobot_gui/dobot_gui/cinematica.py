"""Cinemática inversa do CR10A para arrastar a ponta do robô-alvo no Robô 3D.

Dado onde o flange deve ir (posição) e para onde deve apontar (orientação),
acha os 6 ângulos partindo dos ângulos atuais, em pequenos passos (mínimos
quadrados amortecidos com a jacobiana numérica). Partindo de perto, a solução
continua a mesma "configuração" do braço (cotovelo, punho), sem pulos.

Só serve ao desenho: nada daqui vai para o robô. Sem Qt nem ROS.
"""
import math

import numpy as np

PASSO_JACOBIANA_GRAUS = 0.05
PESO_ORIENTACAO_M = 0.25        # 1 rad de erro de orientação "vale" 25 cm de posição
AMORTECIMENTO = 0.003
PASSO_MAXIMO_GRAUS = 6.0        # por iteração, em cada junta
ERRO_POSICAO_M = 0.0005        # meio milímetro basta para o desenho
ERRO_ORIENTACAO_RAD = 0.004


def _rotacao_como_vetor(R):
    """Matriz de rotação -> vetor de rotação (eixo × ângulo, rad)."""
    cos = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    angulo = math.acos(cos)
    if angulo < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = math.sin(angulo)
    if s < 1e-6:            # ~180°: eixo pela diagonal
        eixo = np.sqrt(np.maximum(np.diag(R) + 1.0, 0.0) / 2.0)
        return eixo * angulo
    return v / (2.0 * s) * angulo


def _residuos(T, posicao, R_alvo, peso_rot):
    """(N, 6): erro de posição (m) e de orientação (rad × peso) de cada pose."""
    erro_p = T[:, :3, 3] - posicao
    erro_r = np.array([_rotacao_como_vetor(t[:3, :3] @ R_alvo.T) for t in T]) * peso_rot
    return np.c_[erro_p, erro_r]


def flange(modelo, q):
    """Pose do flange (4×4, metros) para os ângulos q (graus, convenção Dobot)."""
    return modelo.transformacoes([q])['Link6'][0]


def resolver(modelo, q0, posicao, R_alvo, limites=(-360.0, 360.0), iteracoes=12,
             peso_rot=PESO_ORIENTACAO_M):
    """Ângulos (graus) que levam o flange a `posicao` (m) com a orientação `R_alvo`,
    partindo de `q0`. Devolve (q, erro de posição em m). Se o ponto não dá, para o
    mais perto que conseguir."""
    q = np.asarray(q0, float).copy()
    posicao = np.asarray(posicao, float)
    h = PASSO_JACOBIANA_GRAUS
    vizinhos = np.eye(6) * h
    lam2 = AMORTECIMENTO ** 2
    erro_p = float('inf')
    for _ in range(iteracoes):
        Q = np.vstack([q, q + vizinhos])
        T = modelo.transformacoes(Q)['Link6']
        r = _residuos(T, posicao, R_alvo, peso_rot)
        r0 = r[0]
        erro_p = float(np.linalg.norm(r0[:3]))
        if erro_p < ERRO_POSICAO_M and np.linalg.norm(r0[3:]) < ERRO_ORIENTACAO_RAD * peso_rot:
            break
        J = ((r[1:] - r0) / h).T                     # (6 resíduos, 6 juntas)
        dq = -J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), r0)
        maior = float(np.max(np.abs(dq)))
        if maior > PASSO_MAXIMO_GRAUS:
            dq *= PASSO_MAXIMO_GRAUS / maior
        q = np.clip(q + dq, limites[0], limites[1])
    return q, erro_p
