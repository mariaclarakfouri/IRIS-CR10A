"""Segurança dos movimentos: nada sai do campo de trabalho CALCULADO.

O campo é o da aba Campo de Trabalho, "Campo calculado pela base"
(campo.CampoDaBase): paredes imaginárias verticais subindo do contorno dos pontos
da base, cortadas por até onde o braço chega com a ponta para baixo, sem nunca
passar do campo medido ponto a ponto. Ele é montado com os pontos gravados em
PONTOS_PATH (os mesmos da aba, que vêm de todos os computadores) e é montado de
novo sozinho sempre que esse arquivo muda.

Como cada movimento é conferido (VerificadorCampo.verificar):
  * o robô move as juntas com MovJ: todas as juntas andam juntas, em linha reta
    nos ângulos, da posição de partida até o destino. O caminho é dividido em
    passos de no máximo PASSO_GRAUS em cada junta;
  * em cada passo, a cinemática direta (o modelo do CR10A, o mesmo do Robô 3D)
    dá a posição do flange e, com uma ferramenta, a da ponta dela (no eixo do
    flange, `ferramenta_mm` à frente);
  * se o flange ou a ponta saem do campo em QUALQUER passo, o movimento é
    recusado inteiro, antes de ir para o robô;
  * com o robô já fora do campo (por exemplo, depois de mover com a mão), só
    vale um movimento que volte para dentro e não saia mais.

Os OBSTÁCULOS são conferidos com o robô INTEIRO: em cada passo, nenhuma peça
(braço, cotovelo, antebraço, punho, flange e a ferramenta) pode descer abaixo do
tampo da mesa, passar das paredes retas criadas no campo (PAREDES: computador e
lado esquerdo) nem subir acima do teto (TETO_MM). Paredes e teto ficam onde o
corpo do robô chegou na medição sem bater. A
altura do tampo sai do ponto "mesa": é a parte mais baixa do robô naquela posição
(o flange estava encostado no tampo). As peças são as malhas 3D do modelo; de cada
uma só o casco de fora (a envoltória convexa), que dá o mesmo ponto mais baixo.
A base e a junta 1 só giram em volta do eixo vertical e não descem: ficam de fora.
O tampo vale como um plano sem fim (o "chão imaginário" continua além da mesa).

O campo de trabalho (a borda medida) é conferido com o flange e a ponta da
ferramenta (ele foi medido com o flange); os obstáculos, com o robô inteiro.

Sem Qt: usado pelo servidor de movimento (dobot_control).
"""
import csv
import json
import math
import os
import threading
import xml.etree.ElementTree as ET

import numpy as np

from .campo import Campo, CampoDaBase, eh_referencia
from .constantes import SETTINGS_PATH, VELOCIDADE_MAXIMA_PERMITIDA
from .robot3d_scene import parse_urdf

PONTOS_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'pontos_campo.csv')
# Cortes do campo de trabalho por experimento (aba Campo do Experimento): cada
# experimento pode usar só uma parte do campo geral. O campo geral não muda.
CORTES_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'campos_experimentos.json')
# Experimentos que podem ter um corte: (chave enviada pela aba, nome mostrado).
EXPERIMENTOS = (
    ('controle_juntas', 'Controle das Juntas'),
)
NOME_EXPERIMENTO = dict(EXPERIMENTOS)
# Limites escolhidos para cada experimento (aba Campo do Experimento), dentro do
# que foi testado: velocidade e aceleração (%) e torque de cada junta (N·m).
LIMITES_EXP_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'limites_experimentos.json')
PASSO_GRAUS = 0.5          # o caminho é conferido a cada passo deste tamanho (por junta)
TOLERANCIA_MM = 1.0        # arredondamento: até isto além da borda ainda conta como dentro
# Limite de cada junta do CR10A (graus, convenção Dobot), com uma pequena folga:
# um MovJ além disso o controlador recusa e pode entrar em alarme.
LIMITES_JUNTA = (359.0, 359.0, 160.0, 359.0, 359.0, 359.0)
COMPRIMENTO_CELULA_MM = 67.7   # célula de carga FA7155 (valor com a ponteira, por folga)
RAIO_CELULA_MM = 44.0          # raio da célula (para a mesa: a ferramenta é um cilindro)
# A ferramenta na ponta do robô: escolhida na aba Campo do Experimento (junto com o
# experimento e o campo). A interface, o servidor de movimento e o gêmeo leem daqui.
FERRAMENTA_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'ferramenta_na_ponta.json')
# Experimentos registrados com um nome (aba Campo do Experimento): cada um guarda a
# combinação inteira (tipo de experimento, ferramenta, corte do campo e limites).
REGISTROS_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'experimentos_registrados.json')
NOME_NADA = 'Nada (flange)'
NOME_CELULA = 'Célula de carga FA7155'
# --- Célula de carga na ponta: a MESA é achada pela força (como no cr10twin) ---
# Com a célula na ponta, o plano da mesa deixa de parar a ferramenta: a partir dele
# o robô desce bem devagar e quem para é a célula, ao sentir a mesa (a ponta que
# estiver no acoplador encosta). O resto do robô continua parando no plano da mesa.
# 11/12/2026, medido por ela com paquímetro: com a célula SEM ponta, parada onde o
# plano da mesa a parava, a base do acoplador ficava a 28,19 mm do vidro.
ACOPLADOR_ATE_VIDRO_MM = 28.19
FOLGA_ACOPLADOR_MM = 2.0       # a ferramenta para antes de o acoplador encostar no vidro
DESCIDA_CELULA_MM = ACOPLADOR_ATE_VIDRO_MM - FOLGA_ACOPLADOR_MM
# Duas faixas antes da mesa, como a descida do cr10twin (freia antes, rasteja no fim),
# com a força vigiada nas duas: assim uma ponteira de até ~60 mm, de qualquer
# tamanho, encosta devagar sem precisar medir (decisão dela, 11/12/2026).
#   acoplador a mais de ACOPLADOR_ZONA_MEDIA_MM do vidro   velocidade normal
#   de ACOPLADOR_ZONA_MEDIA_MM até ACOPLADOR_ATE_VIDRO_MM  VEL_ZONA_MEDIA_MM_S
#   abaixo disso (o plano da mesa de antes)               VEL_ZONA_LENTA_MM_S
ACOPLADOR_ZONA_MEDIA_MM = 60.0
ZONA_MEDIA_ACIMA_MM = ACOPLADOR_ZONA_MEDIA_MM - ACOPLADOR_ATE_VIDRO_MM   # acima do plano
VEL_ZONA_MEDIA_MM_S = 2.0      # toque de ponteira rígida a ~5–6 N (< 15 N)
# Números do cr10twin (touch_pack: constants.py e explorer_constants.py):
VEL_ZONA_LENTA_MM_S = 0.5      # _DESCEND_CONTACT_V_MAX_MS: teto da aproximação até o contato
CONTATO_N = 0.12               # CONTACT_ON_N: acima disto (|força| desde a entrada na zona) = tocou
FORCA_ABORTA_N = 15.0          # FORCE_ABORT_LIMIT_N: acima disto, para e cancela
CONTATO_AMOSTRAS = 3           # _CONTACT_ON_SAMPLES: leituras para confirmar, já parado
CONTATO_CONFIRMA_S = 1.0       # _CONTACT_CONFIRM_S: espera máxima por elas
CONTATO_FALSOS_MAX = 8         # _CONTACT_FALSE_MAX: falsos toques antes de desistir
NOME_MAO_COVVI = 'Mão COVVI (prótese)'
# Obstáculos do laboratório para o robô INTEIRO: as duas paredes retas criadas
# no campo de trabalho e o teto. Ficam onde o CORPO do robô chegou na medição sem
# bater em nada (o ponto mais longe de qualquer peça, nos pontos medidos que
# ficam dentro do campo), não onde o centro do flange encostou: assim o robô
# inteiro nunca vai além de onde já esteve. Calculados em 23/11/2026.
# Parede: (nome, direção para fora (x, y) no referencial do robô, distância do
# eixo da junta 1 em mm).
PAREDES = (
    ('da esquerda', (-1.0, 0.0), 641.8),     # 591,8 + 5 cm (pedido em 26/11/2026)
    ('do computador', (0.0, -1.0), 724.6),
)
TETO_MM = 1370.7
# Áreas do campo com velocidade máxima menor, pelos testes de estabilidade no
# laboratório (aba Velocidade e Estabilidade). Área: (nome, direção (x, y) no
# referencial do robô, distância do eixo da junta 1 em mm, velocidade máxima %):
# a ponta está na área quando (x, y)·direção > distância. Vale para velocidade e
# aceleração, e para o movimento inteiro se qualquer parte do caminho passar pela área.
# 09/12/2026: do lado da Sugerida 2 (a metade do campo do outro lado da base em
# relação à parede da esquerda) a J1 balançou a mesa a 40% e 50%; ela decidiu
# 30% para tudo nesse lado.
AREAS_VELOCIDADE = (
    ('do lado da Sugerida 2', (1.0, 0.0), 0.0, 30),
)
# Peças que só giram em volta do eixo vertical (base, junta 1): não descem.
PECAS_FIXAS_NA_ALTURA = ('base_link', 'Link1', 'ring_j1', 'cap_j1')
NOME_DA_PECA = {
    'Link2': 'o braço', 'ring_j2': 'o braço', 'cap_j2': 'o braço',
    'ring_j3': 'o cotovelo', 'cap_j3': 'o cotovelo', 'Link3': 'o antebraço',
    'Link4': 'o punho', 'ring_j4': 'o punho', 'cap_j4': 'o punho',
    'Link5': 'o punho', 'ring_j5': 'o punho', 'cap_j5': 'o punho',
    'Link6': 'o flange', 'ring_j6': 'o flange', 'cap_j6': 'o flange',
    'ferramenta': 'a ferramenta',
}
# Mesma convenção do Robô 3D (robot_view.DOBOT_TO_URDF_SIGN): só a junta 1 tem
# o sinal invertido entre o modelo e os ângulos que o Dobot reporta.
DOBOT_TO_URDF_SIGN = np.array([-1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
JUNTAS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')


def caminho_urdf():
    """cr10.urdf do pacote dobot_gui (instalado ou na pasta do código)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('dobot_gui'), 'robot3d', 'cr10.urdf')
        if os.path.isfile(p):
            return p
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        'robot3d', 'cr10.urdf')


class ModeloRobo:
    """O CR10A do URDF (o mesmo do Robô 3D): cinemática direta de TODAS as peças
    para muitas posições de uma vez, e o casco de cada peça (mm, no frame dela)."""

    def __init__(self, urdf_caminho):
        with open(urdf_caminho, encoding='utf-8') as f:
            texto = f.read()
        pasta = os.path.dirname(urdf_caminho)
        texto = texto.replace('filename="meshes/', f'filename="{pasta}/meshes/')
        cena = parse_urdf(texto, triangle_budget=None)
        # Juntas da base_link para baixo, na ordem (pai antes do filho).
        por_pai = {}
        for j in cena.joints:
            por_pai.setdefault(j.parent, []).append(j)
        self.ordem, fila = [], ['base_link']
        while fila:
            pai = fila.pop(0)
            for j in por_pai.get(pai, ()):
                eixo = np.asarray(j.axis, float)
                self.ordem.append((j.name, j.jtype, pai, j.child, j.origin,
                                   eixo / (np.linalg.norm(eixo) or 1.0)))
                fila.append(j.child)
        # Cascos (envoltória convexa) de cada peça que pode descer, em mm.
        from scipy.spatial import ConvexHull
        cascos = {}
        for parte in cena.parts:
            if parte.link in PECAS_FIXAS_NA_ALTURA:
                continue
            v = np.unique(np.round(parte.tris.reshape(-1, 3) * 1000.0, 2), axis=0)
            try:
                v = v[ConvexHull(v).vertices]
            except Exception:
                pass
            cascos.setdefault(parte.link, []).append(v)
        self.cascos = {k: np.vstack(v) for k, v in cascos.items()}

    def transformacoes(self, q_dobot_graus):
        """{link: (N,4,4)} (metros) para N posições (graus, convenção Dobot)."""
        q = np.atleast_2d(np.asarray(q_dobot_graus, float))
        rad = np.radians(q * DOBOT_TO_URDF_SIGN)
        n = q.shape[0]
        T = {'base_link': np.broadcast_to(np.eye(4), (n, 4, 4))}
        for nome, tipo, pai, filho, origem, eixo in self.ordem:
            M = T[pai] @ origem
            if tipo in ('revolute', 'continuous') and nome in JUNTAS:
                R = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                R[:, :3, :3] = _rotacoes(eixo, rad[:, JUNTAS.index(nome)])
                M = M @ R
            T[filho] = M
        return T

    def flange(self, q_dobot_graus):
        """(N,6) graus → (posições do flange (N,3) mm, eixo z do flange (N,3))."""
        T = self.transformacoes(q_dobot_graus)['Link6']
        return T[:, :3, 3] * 1000.0, T[:, :3, 2]

    def cascos_com_ferramenta(self, ferramenta_mm=0.0, raio_ferramenta_mm=0.0):
        """Cascos das peças (mm, no frame de cada uma) e, com ferramenta, um
        cilindro no eixo do flange (peça 'ferramenta', presa ao Link6)."""
        cascos = dict(self.cascos)
        if ferramenta_mm > 0:
            ang = np.linspace(0, 2 * math.pi, 24, endpoint=False)
            aro = np.c_[raio_ferramenta_mm * np.cos(ang), raio_ferramenta_mm * np.sin(ang)]
            cascos['ferramenta'] = np.vstack([np.c_[aro, np.zeros(24)],
                                              np.c_[aro, np.full(24, ferramenta_mm)]])
        return cascos

    def pontos_no_mundo(self, q_dobot_graus, ferramenta_mm=0.0, raio_ferramenta_mm=0.0):
        """{peça: (N, M, 3) mm}: os pontos do casco de cada peça em cada posição."""
        T = self.transformacoes(q_dobot_graus)
        saida = {}
        for link, pts in self.cascos_com_ferramenta(ferramenta_mm, raio_ferramenta_mm).items():
            M = T['Link6' if link == 'ferramenta' else link]
            saida[link] = (np.einsum('nij,mj->nmi', M[:, :3, :3], pts)
                           + M[:, None, :3, 3] * 1000.0)
        return saida

    def mais_baixo(self, q_dobot_graus, ferramenta_mm=0.0, raio_ferramenta_mm=0.0):
        """Para cada posição: (altura do ponto mais baixo do robô (N,) mm, nome da
        peça (N,)). Com ferramenta: um cilindro no eixo do flange."""
        T = self.transformacoes(q_dobot_graus)
        n = next(iter(T.values())).shape[0]
        menor = np.full(n, np.inf)
        quem = np.full(n, '', dtype=object)
        cascos = self.cascos_com_ferramenta(ferramenta_mm, raio_ferramenta_mm)
        for link, pts in cascos.items():
            M = T['Link6' if link == 'ferramenta' else link]
            # Só a altura: linha z da rotação · ponto + z da posição.
            z = np.einsum('nj,mj->nm', M[:, 2, :3], pts) + M[:, 2, 3][:, None] * 1000.0
            zmin = z.min(axis=1)
            melhor = zmin < menor
            menor[melhor] = zmin[melhor]
            quem[melhor] = link
        return menor, quem


def _rotacoes(eixo, angulos):
    """Rodrigues para muitos ângulos em volta do mesmo eixo → (N,3,3)."""
    x, y, z = eixo
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    s, c = np.sin(angulos)[:, None, None], np.cos(angulos)[:, None, None]
    return np.eye(3) + s * K + (1 - c) * (K @ K)


def ler_pontos(caminho=PONTOS_PATH):
    """[(nome, [6 graus])] do arquivo de pontos do Campo de Trabalho."""
    pontos = []
    with open(caminho, encoding='utf-8', newline='') as f:
        for linha in csv.DictReader(f):
            try:
                q = [float(linha[f'J{k}_graus']) for k in range(1, 7)]
            except (KeyError, TypeError, ValueError):
                continue
            pontos.append((linha.get('nome') or '', q))
    return pontos


class VerificadorCampo:
    """Confere movimentos contra o campo calculado. Seguro para várias threads."""

    def __init__(self, ferramenta_mm=0.0, arquivo=PONTOS_PATH, urdf=None,
                 arquivo_cortes=CORTES_PATH, arquivo_limites=LIMITES_EXP_PATH,
                 raio_ferramenta_mm=None, celula=False):
        self.arquivo_limites = arquivo_limites
        # Célula de carga na ponta: a ferramenta pode descer até DESCIDA_CELULA_MM
        # abaixo do plano da mesa (quem para antes é a força: dobot_action_server).
        self.celula = bool(celula) and float(ferramenta_mm) > 0
        self._marca_limites = None
        self._limites = {}
        self.ferramenta_mm = max(0.0, float(ferramenta_mm))
        # Raio da ferramenta (cilindro em volta do eixo do flange). Sem dizer: o da
        # célula de carga, a única ferramenta usada antes de existir a escolha.
        if raio_ferramenta_mm is None:
            raio_ferramenta_mm = RAIO_CELULA_MM if self.ferramenta_mm > 0 else 0.0
        self.raio_ferramenta_mm = max(0.0, float(raio_ferramenta_mm))
        self.arquivo = arquivo
        self.arquivo_cortes = arquivo_cortes
        self.fk = ModeloRobo(urdf) if urdf else modelo_robo()
        self._trava = threading.Lock()
        self._marca = None          # (mtime, tamanho) do arquivo do campo em uso
        self._campo = None
        self._marca_cortes = None   # (mtime, tamanho) do arquivo de cortes em uso
        self._cortes = {}
        self.mesa_z = None          # altura do tampo (mm), pelo ponto "mesa"
        self._erro = 'campo de trabalho ainda não montado'

    def campo(self):
        """O campo calculado em uso (montado de novo se o arquivo mudou), ou None.
        Devolve (campo, motivo se None)."""
        with self._trava:
            try:
                st = os.stat(self.arquivo)
                marca = (st.st_mtime_ns, st.st_size)
            except OSError:
                self._campo, self._marca = None, None
                self._erro = (f'não há pontos do campo de trabalho ({self.arquivo} não '
                              'existe)')
                return None, self._erro
            if marca != self._marca:
                self._marca = marca
                try:
                    (self._campo, self.mesa_z), self._erro = self._montar(), ''
                except (OSError, ValueError) as e:
                    self._campo, self.mesa_z = None, None
                    self._erro = f'não deu para montar o campo de trabalho ({e})'
            return self._campo, self._erro

    def cortes(self):
        """{experimento: corte} salvos (lidos de novo se o arquivo mudou)."""
        with self._trava:
            try:
                st = os.stat(self.arquivo_cortes)
                marca = (st.st_mtime_ns, st.st_size)
            except OSError:
                self._cortes, self._marca_cortes = {}, None
                return {}
            if marca != self._marca_cortes:
                self._marca_cortes = marca
                self._cortes = ler_cortes(self.arquivo_cortes)
            return dict(self._cortes)

    def limites(self, experimento=''):
        """Limites escolhidos para o experimento (lidos de novo se o arquivo mudou):
        {'velocidade', 'aceleracao', 'torque_nm'}, ou {} sem limites."""
        if not experimento:
            return {}
        with self._trava:
            try:
                st = os.stat(self.arquivo_limites)
                marca = (st.st_mtime_ns, st.st_size)
            except OSError:
                self._limites, self._marca_limites = {}, None
                return {}
            if marca != self._marca_limites:
                self._marca_limites = marca
                self._limites = ler_limites_experimentos(self.arquivo_limites)
            return dict(self._limites.get(experimento) or {})

    def limite_do_movimento(self, inicio, alvo, experimento=''):
        """(velocidade máx. % ou None, aceleração máx. % ou None, de onde vem) do MovJ:
        a menor entre a área por onde o caminho passa (AREAS_VELOCIDADE) e o limite
        escolhido para o experimento. None: sem limite além do escolhido na barra."""
        v_area, area = self.velocidade_maxima(inicio, alvo)
        lim = self.limites(experimento)
        nome_exp = NOME_EXPERIMENTO.get(experimento, experimento)
        v, a, motivos = v_area, v_area, []
        if v_area is not None:
            motivos.append(f'o caminho passa pela área {area}, onde o máximo é {v_area}%')
        for chave, rotulo in (('velocidade', 'velocidade'), ('aceleracao', 'aceleração')):
            x = lim.get(chave)
            if x is None:
                continue
            atual = v if chave == 'velocidade' else a
            if atual is None or x < atual:
                if chave == 'velocidade':
                    v = x
                else:
                    a = x
                motivos.append(f'o limite de {rotulo} do experimento {nome_exp} é {x}%')
        return v, a, '; '.join(motivos)

    def _montar(self):
        pontos = ler_pontos(self.arquivo)
        borda = [q for nome, q in pontos if not eh_referencia(nome)]
        refs = [q for nome, q in pontos if eh_referencia(nome)]
        if len(borda) < 3:
            raise ValueError('menos de 3 pontos da base')
        b_mm = self.fk.flange(borda)[0]
        r_mm = self.fk.flange(refs)[0] if refs else np.zeros((0, 3))
        try:
            medido = Campo(b_mm, r_mm)
        except ValueError:
            medido = None
        campo = CampoDaBase(b_mm, r_mm, limite=medido)
        return campo, altura_da_mesa(self.fk, pontos)

    def caminho(self, inicio, alvo):
        """Posições (N,6) do MovJ de `inicio` até `alvo`, a cada PASSO_GRAUS."""
        a, b = np.asarray(inicio, float), np.asarray(alvo, float)
        n = max(2, int(math.ceil(np.abs(b - a).max() / PASSO_GRAUS)) + 1)
        t = np.linspace(0.0, 1.0, n)[:, None]
        return a + (b - a) * t

    def velocidade_maxima(self, inicio, alvo):
        """(velocidade máxima % ou None, nome da área) do MovJ de `inicio` até `alvo`:
        a menor entre as AREAS_VELOCIDADE por onde a ponta (flange ou ferramenta)
        passa em qualquer momento do caminho. None: nenhuma área, vale a escolhida."""
        qs = self.caminho(inicio, alvo)
        flange, eixo = self.fk.flange(qs)
        pontas = [flange[:, :2]]
        if self.ferramenta_mm > 0:
            pontas.append((flange + eixo * self.ferramenta_mm)[:, :2])
        menor, nome = None, ''
        for n, direcao, dist, vmax in AREAS_VELOCIDADE:
            passa = any((xy @ np.asarray(direcao, float) > dist).any() for xy in pontas)
            if passa and (menor is None or vmax < menor):
                menor, nome = vmax, n
        return menor, nome

    def verificar(self, inicio, alvo, experimento=''):
        """(ok, motivo). `inicio` e `alvo`: 6 ângulos (graus, convenção Dobot).
        Com `experimento` (ex.: 'controle_juntas') que tenha um corte salvo, a ponta
        também precisa ficar dentro do corte desse experimento."""
        campo, erro = self.campo()
        if campo is None:
            return False, (f'NÃO É SEGURO: {erro}. Sem o campo de trabalho não dá para '
                           'conferir o movimento, então ele foi recusado.')
        # O limite de cada junta (o caminho do MovJ é reto nos ângulos: basta o destino).
        for j, (v, lim) in enumerate(zip(alvo, LIMITES_JUNTA)):
            if abs(float(v)) > lim:
                return False, (f'NÃO É SEGURO ir para esse ponto: a J{j + 1} iria a {float(v):.1f}°, '
                               f'além do limite da junta (±{lim:.0f}°). O robô recusaria o '
                               'movimento e poderia entrar em alarme. Movimento recusado; o robô '
                               'não se mexeu.')
        qs = self.caminho(inicio, alvo)
        fora, quem, pecas = self._avaliar(campo, qs, experimento)
        dentro = fora <= TOLERANCIA_MM
        if dentro.all():
            return True, ''
        fim = '. Movimento recusado; o robô não se mexeu.'
        if not dentro[-1]:
            return False, ('NÃO É SEGURO ir para esse ponto: no destino, '
                           + self._onde(campo, quem[-1], pecas, len(qs) - 1, fora) + fim)
        primeiro = 0
        if not dentro[0]:
            # Já está fora: vale só voltar para dentro e não sair mais.
            primeiro = int(np.argmax(dentro))
            if dentro[primeiro:].all():
                return True, ''
        sai = primeiro + int(np.argmin(dentro[primeiro:]))       # onde sai do campo
        pior = primeiro + int(np.argmax(fora[primeiro:]))        # onde fica mais longe
        pct = 100.0 * sai / (len(qs) - 1)
        return False, ('NÃO É SEGURO ir para esse ponto: no caminho até ele, a partir de '
                       f'{pct:.0f}% do movimento, '
                       + self._onde(campo, quem[pior], pecas, pior, fora)
                       + ' (o destino é seguro, mas o caminho do robô até ele não)' + fim)

    def _avaliar(self, campo, qs, experimento='', mundo=None):
        """Para cada posição qs (N, 6): quanto (mm) ela está fora (o pior entre a
        ponta no campo, o robô inteiro nos obstáculos e o corte do experimento) e
        de quem. Devolve (fora (N,), quem [N], pecas)."""
        flange, eixo = self.fk.flange(qs)
        pecas = [('o flange', flange)]
        if self.ferramenta_mm > 0:
            pecas.append(('a ponta da ferramenta', flange + eixo * self.ferramenta_mm))
        # Quanto cada passo está fora (o pior entre flange e ponta) e de quem.
        fora = np.full(len(qs), -np.inf)
        quem = [''] * len(qs)
        for nome, pts in pecas:
            celula = self.celula and nome == 'a ponta da ferramenta'
            for i, p in enumerate(pts):
                if celula and p[2] < campo.chao_z:
                    # Abaixo do chão do campo, a ponta da célula pode ir até
                    # DESCIDA_CELULA_MM (as paredes valem na altura do chão).
                    d = max(_fora_mm(campo, (p[0], p[1], campo.chao_z)),
                            campo.chao_z - DESCIDA_CELULA_MM - p[2])
                else:
                    d = _fora_mm(campo, p)
                if d > fora[i]:
                    fora[i], quem[i] = d, nome
        # O robô INTEIRO contra os obstáculos: a mesa, as paredes retas criadas
        # no campo e o teto. Cada ponto do casco de cada peça (e da ferramenta).
        raio_f = self.raio_ferramenta_mm if self.ferramenta_mm > 0 else 0.0
        if mundo is None:
            mundo = self.fk.pontos_no_mundo(qs, self.ferramenta_mm, raio_f)
        for link, W in mundo.items():
            peca = NOME_DA_PECA.get(link, 'o robô')
            limites = [(f'bateria na parede {nome}|além dela', W[..., :2] @ np.asarray(n) - d)
                       for nome, n, d in PAREDES]
            limites.append(('bateria no teto|acima dele', W[..., 2] - TETO_MM))
            if self.mesa_z is not None:
                piso = self.mesa_z
                if self.celula and link == 'ferramenta':
                    piso -= DESCIDA_CELULA_MM        # a célula acha a mesa pela força
                limites.append(('bateria na mesa|abaixo do tampo', piso - W[..., 2]))
            for oque, excesso in limites:                    # (N, M)
                dmax = excesso.max(axis=1)
                for i in np.flatnonzero(dmax > fora):
                    fora[i] = dmax[i]
                    quem[i] = f'obst:{peca}|{oque}'
        # O corte do experimento (se houver): a ponta também precisa ficar nele.
        corte = self.cortes().get(experimento) if experimento else None
        if corte is not None:
            nome_exp = NOME_EXPERIMENTO.get(experimento, experimento)
            for nome, pts in pecas:
                d = fora_do_corte(corte, pts)
                for i in np.flatnonzero(d > fora):
                    fora[i] = d[i]
                    quem[i] = f'corte:{nome}|{nome_exp}'
        return fora, quem, pecas

    def avaliar_no_3d(self, qs):
        """[(mm fora, texto)] como avaliar_posicoes, e também o robô INTEIRO dentro
        do campo (corpo_fora_do_campo): o que vale para o robô-alvo do Robô 3D.
        A cinemática de cada posição é feita uma vez só para as duas contas."""
        campo, erro = self.campo()
        qs = np.atleast_2d(np.asarray(qs, float))
        if campo is None:
            return [(float('inf'), erro)] * len(qs)
        raio_f = self.raio_ferramenta_mm if self.ferramenta_mm > 0 else 0.0
        mundo = self.fk.pontos_no_mundo(qs, self.ferramenta_mm, raio_f)
        fora, quem, pecas = self._avaliar(campo, qs, mundo=mundo)
        corpo = self.corpo_fora_do_campo(qs, mundo=mundo)
        saida = []
        for i in range(len(qs)):
            c, peca = corpo[i]
            if c > fora[i] and c > TOLERANCIA_MM:
                saida.append((c, f'{peca} passaria do campo de trabalho ({c:.0f} mm)'))
            else:
                saida.append((float(fora[i]),
                              self._onde(campo, quem[i], pecas, i, fora) if quem[i] else ''))
        return saida

    def profundidade_zona(self, qs):
        """(N,) mm: quanto a ferramenta está ABAIXO de onde o plano da mesa a
        pararia sem a célula (o chão do campo para a ponta, o tampo para o corpo
        dela). > 0 = dentro da zona lenta, onde só a força para a célula."""
        qs = np.atleast_2d(np.asarray(qs, float))
        campo, _erro = self.campo()
        if campo is None or self.ferramenta_mm <= 0:
            return np.full(len(qs), -np.inf)
        flange, eixo = self.fk.flange(qs)
        ponta = flange + eixo * self.ferramenta_mm
        prof = campo.chao_z - ponta[:, 2]
        if self.mesa_z is not None:
            W = self.fk.pontos_no_mundo(qs, self.ferramenta_mm,
                                        self.raio_ferramenta_mm)['ferramenta']
            prof = np.maximum(prof, self.mesa_z - W[..., 2].min(axis=1))
        return prof

    def corpo_fora_do_campo(self, qs, mundo=None):
        """Para cada posição (graus): quanto (mm) a peça do robô que mais passa
        do campo de trabalho passa dele, e o nome dela. Confere o robô INTEIRO
        (cada ponto do casco de cada peça e da ferramenta) contra o campo, não só
        o flange: usado no Robô 3D, para o robô-alvo arrastado não passar do campo
        desenhado. A segurança do movimento continua com avaliar_posicoes."""
        campo, _erro = self.campo()
        qs = np.atleast_2d(np.asarray(qs, float))
        if campo is None:
            return [(float('inf'), 'sem campo')] * len(qs)
        tabela = self._tabela_raios(campo)
        if mundo is None:
            raio_f = self.raio_ferramenta_mm if self.ferramenta_mm > 0 else 0.0
            mundo = self.fk.pontos_no_mundo(qs, self.ferramenta_mm, raio_f)
        fora = np.full(len(qs), -np.inf)
        quem = [''] * len(qs)
        for link, W in mundo.items():
            if self.celula and link == 'ferramenta':
                # Abaixo do chão, a célula pode descer até DESCIDA_CELULA_MM.
                Wc = W.copy()
                Wc[..., 2] = np.maximum(W[..., 2], campo.chao_z)
                d = np.maximum(_fora_tabela(campo, tabela, Wc),
                               campo.chao_z - DESCIDA_CELULA_MM - W[..., 2]).max(axis=1)
            else:
                d = _fora_tabela(campo, tabela, W).max(axis=1)
            for i in np.flatnonzero(d > fora):
                fora[i], quem[i] = d[i], NOME_DA_PECA.get(link, 'o robô')
        return [(float(fora[i]), quem[i]) for i in range(len(qs))]

    def _tabela_raios(self, campo):
        """Raio do campo a cada PASSO_TABELA_GRAUS e PASSO_TABELA_MM de altura
        (refeita quando o campo muda)."""
        guardada = getattr(self, '_tabela', None)
        if guardada is None or guardada[0] is not campo:
            angs = np.radians(np.arange(-180.0, 180.0, PASSO_TABELA_GRAUS))
            zs = np.arange(campo.chao_z, campo.teto_z + PASSO_TABELA_MM, PASSO_TABELA_MM)
            guardada = self._tabela = (campo, campo.raios_grade(angs, zs).T)
        return guardada[1]

    def avaliar_posicoes(self, qs):
        """[(mm fora, texto)] para cada posição (graus): 0 ou menos = segura. Usado
        no drag mode, para travar o robô antes de sair do campo."""
        campo, erro = self.campo()
        if campo is None:
            return [(float('inf'), erro)] * len(qs)
        qs = np.atleast_2d(np.asarray(qs, float))
        fora, quem, pecas = self._avaliar(campo, qs)
        return [(float(fora[i]), self._onde(campo, quem[i], pecas, i, fora) if quem[i] else '')
                for i in range(len(qs))]

    @staticmethod
    def _onde(campo, quem, pecas, i, fora):
        """Texto de onde a peça sai do campo (ou bate num obstáculo)."""
        if quem.startswith('corte:'):
            peca, exp = quem[6:].split('|', 1)
            return (f'{peca} sairia do campo do experimento “{exp}” '
                    f'({fora[i]:.0f} mm além do corte)')
        if quem.startswith('obst:'):
            peca, oque, onde = quem[5:].split('|', 2)
            return f'{peca} {oque} ({fora[i]:.0f} mm {onde})'
        x, y, z = dict(pecas)[quem][i]
        if z < campo.chao_z - TOLERANCIA_MM:
            return f'{quem} ficaria {campo.chao_z - z:.0f} mm abaixo do chão (a mesa)'
        if z > campo.teto_z + TOLERANCIA_MM:
            return f'{quem} ficaria {z - campo.teto_z:.0f} mm acima do topo do campo'
        return (f'{quem} sairia do campo de trabalho ({_fora_mm(campo, (x, y, z)):.0f} mm '
                f'além da parede, a {z:.0f} mm de altura)')


# --- cortes por experimento ---------------------------------------------------
#
# Um corte é um polígono visto de cima (x, y em mm, no referencial do robô) e uma
# faixa de alturas (z_min..z_max mm). O campo do experimento é o campo geral
# DENTRO do corte: a ponta precisa estar no campo geral E no corte. Um corte
# nunca aumenta o campo.

def poligono_simples(pts):
    """True se o polígono (lista de (x, y)) não cruza a si mesmo."""
    n = len(pts)

    def cruza(a, b, c, d):
        def lado(p, q, r):
            return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        d1, d2 = lado(c, d, a), lado(c, d, b)
        d3, d4 = lado(a, b, c), lado(a, b, d)
        return d1 * d2 < 0 and d3 * d4 < 0
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or j == (i + 1) % n:
                continue                       # lados vizinhos
            if cruza(a, b, pts[j], pts[(j + 1) % n]):
                return False
    return True


def area_poligono(pts):
    """Área (mm²) do polígono."""
    p = np.asarray(pts, float)
    x, y = p[:, 0], p[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def validar_corte(corte):
    """(ok, motivo). Um corte precisa de 3 ou mais cantos, não cruzar a si mesmo,
    ter área e uma faixa de alturas com mínimo abaixo do máximo."""
    try:
        pts = [(float(x), float(y)) for x, y in corte['poligono_mm']]
        z0, z1 = float(corte['z_min_mm']), float(corte['z_max_mm'])
    except (KeyError, TypeError, ValueError):
        return False, 'corte incompleto'
    if len(pts) < 3:
        return False, 'o corte precisa de pelo menos 3 cantos'
    if not poligono_simples(pts):
        return False, 'o desenho do corte cruza a si mesmo'
    if area_poligono(pts) < 100.0:
        return False, 'o corte não tem área'
    if not z0 < z1:
        return False, 'a altura mínima precisa ser menor que a máxima'
    return True, ''


def ler_cortes(caminho=CORTES_PATH):
    """{chave do experimento: corte} dos cortes salvos e válidos ({} se nenhum)."""
    try:
        with open(caminho, encoding='utf-8') as f:
            dados = json.load(f)
    except (OSError, ValueError):
        return {}
    cortes = {}
    for chave, corte in (dados.get('experimentos') or {}).items():
        if chave in NOME_EXPERIMENTO and isinstance(corte, dict) and validar_corte(corte)[0]:
            cortes[chave] = corte
    return cortes


def salvar_cortes(cortes, caminho=CORTES_PATH):
    """Grava {chave: corte} (sem cortar o arquivo pela metade)."""
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    tmp = caminho + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump({'versao': 1, 'experimentos': cortes}, f, ensure_ascii=False, indent=1)
    os.replace(tmp, caminho)


def _limite_ok(v, maximo):
    """v (%), inteiro entre 1 e maximo, ou None (sem limite próprio)."""
    try:
        v = int(v)
    except (TypeError, ValueError):
        return None
    return v if 1 <= v <= maximo else None


def ler_limites_experimentos(caminho=LIMITES_EXP_PATH):
    """{chave do experimento: {'velocidade': % ou None, 'aceleracao': % ou None,
    'torque_nm': [6 × N·m ou None], 'ferramenta': {nome, medidas} ou None}}
    ({} se nenhum)."""
    try:
        with open(caminho, encoding='utf-8') as f:
            dados = json.load(f)
    except (OSError, ValueError):
        return {}
    saida = {}
    for chave, lim in (dados.get('experimentos') or {}).items():
        if chave not in NOME_EXPERIMENTO or not isinstance(lim, dict):
            continue
        torque = list(lim.get('torque_nm') or [])[:6]
        torque += [None] * (6 - len(torque))
        torque = [float(t) if isinstance(t, (int, float)) and t > 0 else None for t in torque]
        saida[chave] = {'velocidade': _limite_ok(lim.get('velocidade'), VELOCIDADE_MAXIMA_PERMITIDA),
                        'aceleracao': _limite_ok(lim.get('aceleracao'), VELOCIDADE_MAXIMA_PERMITIDA),
                        'torque_nm': torque,
                        'ferramenta': _ferramenta_ok(lim.get('ferramenta'))}
    return saida


CAMPOS_FERRAMENTA = ('comprimento_mm', 'desvio_x_mm', 'desvio_y_mm', 'raio_mm', 'massa_kg',
                     'cm_z_mm')


def _ferramenta_ok(f):
    """A ferramenta guardada para um experimento (nome e medidas), ou None."""
    if not isinstance(f, dict) or not f.get('nome'):
        return None
    try:
        saida = {'nome': str(f['nome'])}
        for chave in CAMPOS_FERRAMENTA:
            v = float(f.get(chave) or 0.0)
            if not math.isfinite(v):
                return None
            saida[chave] = v
    except (TypeError, ValueError):
        return None
    return saida


def eh_celula(f):
    """True se a ferramenta `f` é a célula de carga (a mesa é achada pela força)."""
    return bool(f) and f.get('nome') == NOME_CELULA


def medidas_da_ferramenta(f):
    """(comprimento mm, raio mm) que a segurança usa para a ferramenta `f`: o raio
    cobre também a ponta deslocada para o lado (desvio x, y)."""
    if not f:
        return 0.0, 0.0
    desvio = math.hypot(f.get('desvio_x_mm', 0.0), f.get('desvio_y_mm', 0.0))
    return max(0.0, f.get('comprimento_mm', 0.0)), max(f.get('raio_mm', 0.0), desvio)


def ler_ferramenta_na_ponta(caminho=FERRAMENTA_PATH):
    """A ferramenta na ponta agora ({nome, medidas}); sem arquivo: nada na ponta."""
    try:
        with open(caminho, encoding='utf-8') as f:
            ferramenta = _ferramenta_ok(json.load(f).get('ferramenta'))
    except (OSError, ValueError, AttributeError):
        ferramenta = None
    return ferramenta or _ferramenta_ok({'nome': NOME_NADA})


def _registro_ok(r):
    """Um registro válido (cópia arrumada) ou None."""
    if not isinstance(r, dict) or not str(r.get('nome') or '').strip():
        return None
    chave = r.get('experimento')
    if chave not in NOME_EXPERIMENTO:
        return None
    corte = r.get('corte')
    if corte is not None and not (isinstance(corte, dict) and validar_corte(corte)[0]):
        return None
    lim = r.get('limites') or {}
    torque = list(lim.get('torque_nm') or [])[:6]
    torque += [None] * (6 - len(torque))
    return {
        'nome': str(r['nome']).strip(),
        'registrado_em': str(r.get('registrado_em') or ''),
        'experimento': chave,
        'ferramenta': _ferramenta_ok(r.get('ferramenta')) or _ferramenta_ok({'nome': NOME_NADA}),
        'corte': ({'poligono_mm': [[float(x), float(y)] for x, y in corte['poligono_mm']],
                   'z_min_mm': float(corte['z_min_mm']), 'z_max_mm': float(corte['z_max_mm'])}
                  if corte else None),
        'limites': {
            'velocidade': _limite_ok(lim.get('velocidade'), VELOCIDADE_MAXIMA_PERMITIDA),
            'aceleracao': _limite_ok(lim.get('aceleracao'), VELOCIDADE_MAXIMA_PERMITIDA),
            'torque_nm': [float(t) if isinstance(t, (int, float)) and t > 0 else None
                          for t in torque]},
    }


def ler_registros(caminho=REGISTROS_PATH):
    """[registro] dos experimentos registrados, na ordem em que foram registrados."""
    try:
        with open(caminho, encoding='utf-8') as f:
            dados = json.load(f)
    except (OSError, ValueError):
        return []
    saida = []
    for r in dados.get('registros') or []:
        r = _registro_ok(r)
        if r is not None:
            saida.append(r)
    return saida


def salvar_registros(registros, caminho=REGISTROS_PATH):
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    tmp = caminho + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump({'versao': 1, 'registros': registros}, f, ensure_ascii=False, indent=1)
    os.replace(tmp, caminho)


def salvar_ferramenta_na_ponta(ferramenta, caminho=FERRAMENTA_PATH):
    f = _ferramenta_ok(ferramenta)
    if f is None:
        raise ValueError('ferramenta inválida')
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    tmp = caminho + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as arq:
        json.dump({'versao': 1, 'ferramenta': f}, arq, ensure_ascii=False, indent=1)
    os.replace(tmp, caminho)
    return f


def salvar_limites_experimentos(limites, caminho=LIMITES_EXP_PATH):
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    tmp = caminho + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump({'versao': 1, 'experimentos': limites}, f, ensure_ascii=False, indent=1)
    os.replace(tmp, caminho)


def areas_do_poligono(poligono_mm=None):
    """Que velocidades valem numa região vista de cima: (lista das áreas de
    AREAS_VELOCIDADE que ela toca [(nome, %)], True se uma parte dela fica fora de
    todas). Sem polígono: o campo inteiro (toca todas e tem parte fora)."""
    if poligono_mm is None or len(poligono_mm) < 3:
        return [(n, v) for n, _d, _x, v in AREAS_VELOCIDADE], True
    pts = np.asarray(poligono_mm, float)
    tocadas, fora = [], np.ones(len(pts), bool)
    for n, direcao, dist, vmax in AREAS_VELOCIDADE:
        dentro = pts @ np.asarray(direcao, float) > dist
        # Um polígono toca um semiplano se algum canto está nele.
        if dentro.any():
            tocadas.append((n, vmax))
        fora &= ~dentro
    return tocadas, bool(fora.any())


def maximos_testados(posicoes):
    """O maior torque (N·m) de cada junta visto nos testes de estabilidade que
    ficaram estáveis (só o robô real mede torque). `posicoes`: as da aba
    Velocidade e Estabilidade. [6 × N·m ou None]."""
    maior = [None] * 6
    for pos in posicoes or []:
        for t in pos.get('testes') or []:
            if t.get('resposta') != 'estavel':
                continue
            for j, v in enumerate((t.get('torque_max') or [])[:6]):
                if isinstance(v, (int, float)) and math.isfinite(v):
                    maior[j] = v if maior[j] is None else max(maior[j], v)
    return maior


def fora_do_corte(corte, pts):
    """Quanto (mm) cada ponto (N, 3) está fora do corte; 0 ou menos = dentro.
    Fora do polígono conta a distância até a borda dele; fora da faixa de alturas,
    a distância até ela (vale a maior das duas)."""
    pts = np.atleast_2d(np.asarray(pts, float))
    poli = np.asarray(corte['poligono_mm'], float)
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    a, b = poli, np.roll(poli, -1, axis=0)
    # Dentro do polígono (raio cruzando as bordas).
    cruza = ((a[None, :, 1] > y[:, None]) != (b[None, :, 1] > y[:, None]))
    dy = np.where(b[:, 1] - a[:, 1] == 0, 1e-12, b[:, 1] - a[:, 1])
    x_corte = a[None, :, 0] + (y[:, None] - a[None, :, 1]) * (b[:, 0] - a[:, 0])[None, :] / dy[None, :]
    dentro = (cruza & (x[:, None] < x_corte)).sum(axis=1) % 2 == 1
    # Distância até a borda.
    e = b - a
    t = ((x[:, None] - a[None, :, 0]) * e[None, :, 0] + (y[:, None] - a[None, :, 1]) * e[None, :, 1]) \
        / np.maximum((e ** 2).sum(axis=1), 1e-12)[None, :]
    t = np.clip(t, 0.0, 1.0)
    px = a[None, :, 0] + t * e[None, :, 0]
    py = a[None, :, 1] + t * e[None, :, 1]
    dist = np.hypot(x[:, None] - px, y[:, None] - py).min(axis=1)
    plano = np.where(dentro, -dist, dist)
    altura = np.maximum(float(corte['z_min_mm']) - z, z - float(corte['z_max_mm']))
    return np.maximum(plano, altura)


def altura_da_mesa(modelo, pontos):
    """Altura do tampo (mm): a parte mais baixa do robô (sem ferramenta) no ponto
    "mesa". Sem esse ponto, nos pontos mais baixos gravados (a mediana dos que
    estão a até 15 mm do mais baixo). None sem pontos. `pontos`: [(nome, q)]."""
    mesa = [q for nome, q in pontos if _normalizar(nome) == 'mesa']
    if not mesa:
        if not pontos:
            return None
        qs = [q for _n, q in pontos]
        z = modelo.flange(qs)[0][:, 2]
        mesa = [q for q, zz in zip(qs, z) if zz <= z.min() + 15.0]
    return float(np.median(modelo.mais_baixo(mesa)[0]))


_MODELO = None


def modelo_robo():
    """Um ModeloRobo só por processo (carregar leva ~0,1 s)."""
    global _MODELO
    if _MODELO is None:
        _MODELO = ModeloRobo(caminho_urdf())
    return _MODELO


def _normalizar(nome):
    import unicodedata
    n = unicodedata.normalize('NFKD', (nome or '').strip().lower())
    return ''.join(c for c in n if not unicodedata.combining(c))


PASSO_TABELA_GRAUS = 0.5
PASSO_TABELA_MM = 5.0


def _fora_tabela(campo, tabela, P):
    """Como _fora_mm, para muitos pontos P (..., 3) mm de uma vez, pela tabela de
    raios (vale o menor dos 4 vizinhos da tabela: o lado seguro)."""
    x, y, z = P[..., 0], P[..., 1], P[..., 2]
    n_ang, n_z = tabela.shape[1], tabela.shape[0]
    a = (np.degrees(np.arctan2(y, x)) + 180.0) / PASSO_TABELA_GRAUS
    i0 = np.floor(a).astype(int) % n_ang
    i1 = (i0 + 1) % n_ang
    k = np.clip((z - campo.chao_z) / PASSO_TABELA_MM, 0, n_z - 1)
    j0 = np.floor(k).astype(int)
    j1 = np.minimum(j0 + 1, n_z - 1)
    r = np.minimum(np.minimum(tabela[j0, i0], tabela[j0, i1]),
                   np.minimum(tabela[j1, i0], tabela[j1, i1]))
    d = np.hypot(x, y) - r
    return np.maximum(d, np.maximum(campo.chao_z - z, z - campo.teto_z))


def _fora_mm(campo, p):
    """Quanto (mm) o ponto está fora do campo; 0 ou menos = dentro. Abaixo do
    chão ou acima do topo conta a distância na altura; entre os dois, a
    distância além da parede (na altura do ponto, levada para dentro do campo
    se estiver só um pouco abaixo/acima)."""
    x, y, z = p
    if z < campo.chao_z:
        abaixo = campo.chao_z - z
        if abaixo > TOLERANCIA_MM:
            return abaixo
    if z > campo.teto_z:
        acima = z - campo.teto_z
        if acima > TOLERANCIA_MM:
            return acima
    z = min(max(z, campo.chao_z), campo.teto_z)
    return math.hypot(x, y) - campo.raio(math.atan2(y, x), z)
