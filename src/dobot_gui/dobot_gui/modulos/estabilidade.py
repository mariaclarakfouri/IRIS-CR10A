"""Módulo Velocidade e Estabilidade: calibrar no olhômetro quanto o robô pode
acelerar sem balançar a mesa.

Em uma posição de teste, o robô faz um vaivém de uma junta (2 idas e voltas) com
a velocidade e a aceleração que a pessoa escolhe; ela olha a mesa e responde
"estável" ou "balançou". O programa anota cada teste com o que o robô fez de
verdade (velocidade e aceleração da junta, calculadas pela leitura do robô, e o
maior torque de cada junta, só no robô real), mostra o limite de cada junta
naquela posição e sugere o próximo degrau. A pessoa decide.

Os testes ficam em CALIBRACAO_PATH. Os limites ainda NÃO valem na segurança: só
depois de os testes estarem bons.
"""
import datetime
import json
import math
import os
import threading
import time
import uuid

import numpy as np
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QAbstractItemView, QComboBox, QGridLayout, QHBoxLayout, QLineEdit,
                             QPushButton, QTableWidgetItem)

from ..constantes import JOINT_NAMES, SETTINGS_PATH, VELOCIDADE_MAXIMA_PERMITIDA
from ..esforco import posicoes_sugeridas
from ..seguranca import NOME_CELULA, VerificadorCampo, ler_pontos, medidas_da_ferramenta
from ..tema import COR
from ..widgets import Cartao, com_icone, rotulo
from .base import Modulo
from .tabelas import _tabela

CALIBRACAO_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'calibracao_estabilidade.json')
JUNTAS_TESTE = (0, 1, 2)                    # J1, J2, J3 (as que movem massa grande)
PASSO_PCT = 5
AMPLITUDES = (10, 15, 20, 30, 45, 60, 90)   # tamanho do vaivém (graus)
# Lado do vaivém: os dois (em volta da posição) ou só um (sai, vai até lá e volta).
LADOS = (('ambos', 'Os dois lados'), ('+', 'Só para o lado + (a junta aumenta)'),
         ('-', 'Só para o lado − (a junta diminui)'))
AMPLITUDE_PADRAO = 20
IDAS_E_VOLTAS = 2
NA_POSICAO_GRAUS = 1.0                      # o robô está "na posição" se todas as juntas a até isto
ESTAVEL, BALANCOU = 'estavel', 'balancou'
# Velocidade máxima de cada junta a 100% (°/s, ficha do CR10, a mesma do gêmeo): para
# saber se o vaivém chegou na velocidade pedida.
VEL_MAX_JUNTA = (120.0, 120.0, 150.0, 180.0, 180.0, 180.0)
CHEGOU_MINIMO = 0.8          # abaixo disto da velocidade pedida, o vaivém foi curto demais
NOME_RESPOSTA = {ESTAVEL: 'Estável', BALANCOU: 'Balançou', None: 'falta responder'}


# --- regras (sem tela) ---------------------------------------------------------

def _texto_vaivem(amp, lado):
    """±20° (os dois lados), +20° ou −20° (só um lado)."""
    if lado == '+':
        return f'+{amp}°'
    if lado == '-':
        return f'−{amp}°'
    return f'±{amp}°'

def _lado(t):
    """Lado do vaivém de um teste ('ambos', '+' ou '-'); os antigos eram dos dois lados."""
    return t.get('lado') or 'ambos'


NOME_LADO = {'ambos': 'dos dois lados', '+': 'lado +', '-': 'lado −'}


def _da_junta(testes, junta, so_acel_igual=True, lado='ambos'):
    """(velocidades estáveis, velocidades que balançaram) da junta, naquele lado do
    vaivém. Com so_acel_igual, só os testes com a aceleração igual à velocidade."""
    est, bal = [], []
    for t in testes:
        if t.get('junta') != junta or t.get('resposta') not in (ESTAVEL, BALANCOU):
            continue
        if _lado(t) != lado:
            continue
        if so_acel_igual and t.get('aceleracao') != t.get('velocidade'):
            continue
        (est if t['resposta'] == ESTAVEL else bal).append(int(t['velocidade']))
    return est, bal


def limite_da_junta(testes, junta, lado='ambos'):
    """(limite %, aviso). Limite = a maior velocidade estável abaixo da menor que
    balançou (ou a maior estável, se nada balançou). None se não há teste estável
    abaixo. aviso: texto quando as respostas se contradizem."""
    est, bal = _da_junta(testes, junta, lado=lado)
    aviso = ''
    if bal:
        menor_bal = min(bal)
        if any(v >= menor_bal for v in est):
            aviso = (f'Respostas contraditórias: estável em {max(est)}% mas balançou em '
                     f'{menor_bal}%. Vale o lado seguro (abaixo de {menor_bal}%).')
        abaixo = [v for v in est if v < menor_bal]
        return (max(abaixo) if abaixo else None), aviso
    return (max(est) if est else None), aviso


def sugestao(testes, junta, lado='ambos'):
    """(velocidade sugerida % ou None, texto), para aquele lado do vaivém."""
    est, bal = _da_junta(testes, junta, lado=lado)
    nome = f'{JOINT_NAMES[junta]} ({NOME_LADO[lado]})'

    if not est and not bal:
        return 10, f'{nome}: comece com 10%.'
    lim, _aviso = limite_da_junta(testes, junta, lado)
    if not bal:
        if lim >= VELOCIDADE_MAXIMA_PERMITIDA:
            return None, (f'{nome}: estável até o máximo permitido '
                          f'({VELOCIDADE_MAXIMA_PERMITIDA}%).')
        prox = min(VELOCIDADE_MAXIMA_PERMITIDA, lim + 10)
        return prox, f'{nome}: estável até {lim}%. Sugestão: testar {prox}%.'
    menor_bal = min(bal)
    lo = lim if lim is not None else 0
    if menor_bal - lo <= PASSO_PCT:
        if lim is None:
            return None, (f'{nome}: balançou já em {menor_bal}%. Teste uma velocidade menor, '
                          'ou a mesma com menos aceleração.')
        return None, (f'{nome}: limite encontrado, {lim}% (balançou em {menor_bal}%). Se '
                      'quiser, repita o que balançou com menos aceleração.')
    meio = int(round((lo + menor_bal) / 2 / PASSO_PCT) * PASSO_PCT)
    meio = max(PASSO_PCT, min(menor_bal - PASSO_PCT, meio))
    if meio <= lo:
        meio = lo + PASSO_PCT
    if lim is None:
        return meio, (f'{nome}: balançou em {menor_bal}% e nada abaixo ficou estável ainda. '
                      f'Sugestão: testar {meio}%.')
    return meio, (f'{nome}: estável até {lo}% e balançou em {menor_bal}%. Sugestão: '
                  f'testar {meio}%.')


def medir(amostras, junta):
    """Do que o robô informou durante o teste: (maior velocidade da junta °/s,
    maior aceleração da junta °/s², maior torque de cada junta N·m (ou None))."""
    if len(amostras) < 3:
        return None, None, [None] * 6
    t = np.array([a[0] for a in amostras])
    vel = np.array([a[1] for a in amostras])            # (N, 6) °/s
    tor = np.array([a[2] for a in amostras])            # (N, 6) N·m (NaN no gêmeo)
    v = vel[:, junta]
    dt = np.diff(t)
    ok = dt > 1e-3
    acel = np.abs(np.diff(v)[ok] / dt[ok]) if ok.any() else np.zeros(1)
    # Suaviza um pouco (3 amostras): a leitura tem ruído.
    if len(acel) >= 3:
        acel = np.convolve(acel, np.ones(3) / 3, mode='valid')
    torques = []
    for j in range(6):
        col = tor[:, j]
        col = col[np.isfinite(col)]
        torques.append(float(np.abs(col).max()) if len(col) else None)
    return float(np.abs(v).max()), float(acel.max()) if len(acel) else None, torques


def quanto_foi(amostras, junta, q0):
    """Até onde a junta foi de verdade no vaivém, pela leitura do robô: (graus para o
    lado +, graus para o lado −), os dois ≥ 0, a partir da posição q0. None sem leitura."""
    angs = [a[3][junta] for a in amostras if len(a) > 3 and a[3] is not None]
    if not angs:
        return None
    d = np.array(angs, float) - float(q0[junta])
    return round(float(max(d.max(), 0.0)), 1), round(float(max(-d.min(), 0.0)), 1)


def _texto_foi(t):
    """'+20,0° / −19,8°' (só os lados pedidos), ou '—' sem leitura."""
    foi = t.get('foi')
    if not foi:
        return '—'
    lado = t.get('lado') or 'ambos'
    partes = []
    if lado in ('ambos', '+'):
        partes.append(f'+{foi[0]:.0f}°')
    if lado in ('ambos', '-'):
        partes.append(f'−{foi[1]:.0f}°')
    return ' / '.join(partes)


def _faltou(t):
    """Texto se a junta foi bem menos do que o vaivém mandado (num dos lados), senão ''."""
    foi, amp = t.get('foi'), t.get('amplitude')
    if not foi or not amp:
        return ''
    lado = t.get('lado') or 'ambos'
    faltas = []
    if lado in ('ambos', '+') and foi[0] < 0.8 * amp:
        faltas.append(f'para o lado + foi só {foi[0]:.0f}° (mandado {amp}°)')
    if lado in ('ambos', '-') and foi[1] < 0.8 * amp:
        faltas.append(f'para o lado − foi só {foi[1]:.0f}° (mandado {amp}°)')
    return '; '.join(faltas)


def ler_calibracao(caminho=CALIBRACAO_PATH):
    try:
        with open(caminho, encoding='utf-8') as f:
            dados = json.load(f)
        return list(dados.get('posicoes') or [])
    except (OSError, ValueError):
        return []


def salvar_calibracao(posicoes, caminho=CALIBRACAO_PATH):
    os.makedirs(os.path.dirname(caminho), exist_ok=True)
    tmp = caminho + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump({'versao': 1, 'posicoes': posicoes}, f, ensure_ascii=False, indent=1)
    os.replace(tmp, caminho)


# --- a aba ---------------------------------------------------------------------

class Estabilidade(Modulo):
    NOME = 'Velocidade e Estabilidade'
    ICONE = 'chart'
    DESCRICAO = ('Calibre no olhômetro até que velocidade e aceleração o robô vai sem '
                 'balançar a mesa, em posições de teste.')

    estado_recebido = pyqtSignal(object)
    teste_terminou = pyqtSignal(bool, str)
    ida_terminou = pyqtSignal(bool, str)
    sugestoes_prontas = pyqtSignal(object)
    sugestoes_progresso = pyqtSignal(int, int)
    cabe_pronto = pyqtSignal(object, object, int)     # chave, {lado: amplitude} ou None, geração

    def construir(self):
        self.posicoes = ler_calibracao()
        # A J1 de cada posição com o ângulo equivalente mais perto de 0° (uma volta
        # inteira deixa o braço no mesmo lugar, e os testes continuam valendo): longe
        # do limite da junta (±360°), o vaivém cabe. Corrige posições antigas.
        mudou = False
        for pos in self.posicoes:
            j1 = float(pos['juntas'][0])
            certa = round(((j1 + 180.0) % 360.0) - 180.0, 3)
            if abs(certa - j1) > 1e-6:
                pos['juntas'][0] = certa
                mudou = True
        if mudou:
            try:
                salvar_calibracao(self.posicoes)
            except OSError:
                pass
        self._mov_habilitado = False
        self._ocupado = False
        self._gravando = False
        self._amostras = []
        self._teste_atual = None
        self._verificador = None
        # Até onde o vaivém cabe em cada posição: conta pesada (~1 s por posição), feita em
        # segundo plano e só com a aba aberta (não atrasa a abertura da interface).
        self._cabe_guardado = {}
        self._cabe_calculando = set()
        self._cabe_geracao = 0
        self.cabe_pronto.connect(self._ao_calcular_cabe)
        self.estado_recebido.connect(self._ao_receber_estado)
        self.teste_terminou.connect(self._ao_terminar_teste)
        self.ida_terminou.connect(self._ao_terminar_ida)
        self.sugestoes_prontas.connect(self._ao_receber_sugestoes)
        self.sugestoes_progresso.connect(
            lambda k, n: self.calcular_txt.setText(f'Calculando… {k + 1} de {n} pontos do campo.'))
        assinar = getattr(self.janela.ros_node, 'assinar_estado', None)
        if callable(assinar):
            assinar(lambda msg: self.estado_recebido.emit(
                (time.monotonic(), list(msg.velocidade_graus_s), list(msg.torque_nm),
                 list(msg.angulo_graus))))

        self.layout_modulo.addWidget(self._cartao_posicao())
        self.layout_modulo.addWidget(self._cartao_teste())
        self.layout_modulo.addWidget(self._cartao_resultados(), 1)
        self._preencher_posicoes()
        self._atualizar()

    # ------------------------------------------------------------------
    # Tela
    # ------------------------------------------------------------------

    def _cartao_posicao(self):
        c = Cartao('Posição de teste',
                   'Leve o robô até onde quer testar e grave a posição. Os testes de cada '
                   'posição ficam guardados com ela.')
        linha = QHBoxLayout()
        linha.setSpacing(10)
        linha.addWidget(rotulo('Posição'))
        self.posicao = QComboBox()
        self.posicao.setMinimumWidth(260)
        self.posicao.currentIndexChanged.connect(lambda _i: self._atualizar())
        linha.addWidget(self.posicao)
        self.ir_btn = com_icone(QPushButton('Levar o robô até a posição'), 'play')
        self.ir_btn.clicked.connect(self._ir_para_posicao)
        linha.addWidget(self.ir_btn)
        apagar = QPushButton('Apagar posição')
        apagar.setObjectName('discreto')
        apagar.clicked.connect(self._apagar_posicao)
        linha.addWidget(apagar)
        linha.addStretch(1)
        c.corpo.addLayout(linha)

        calc = QHBoxLayout()
        calc.setSpacing(10)
        self.calcular_btn = QPushButton('Calcular as 6 posições sugeridas')
        self.calcular_btn.setObjectName('secundario')
        self.calcular_btn.setToolTip('Escolhe, pelo campo de trabalho e pelas massas do robô, '
                                     'as posições que mais vale a pena testar.')
        self.calcular_btn.clicked.connect(self._calcular_sugestoes)
        calc.addWidget(self.calcular_btn)
        self.calcular_txt = rotulo('', 'cartaoTexto')
        self.calcular_txt.setWordWrap(True)
        calc.addWidget(self.calcular_txt, 1)
        c.corpo.addLayout(calc)

        nova = QHBoxLayout()
        nova.setSpacing(10)
        nova.addWidget(rotulo('Nome'))
        self.nome_edit = QLineEdit()
        self.nome_edit.setMaxLength(40)
        self.nome_edit.setPlaceholderText('ou grave uma posição sua: ex.: esticado do lado da janela')
        nova.addWidget(self.nome_edit, 1)
        self.gravar_btn = com_icone(QPushButton('Gravar a posição atual'), 'save')
        self.gravar_btn.clicked.connect(self._gravar_posicao)
        nova.addWidget(self.gravar_btn)
        c.corpo.addLayout(nova)
        self.posicao_txt = rotulo('', 'cartaoTexto')
        self.posicao_txt.setWordWrap(True)
        c.corpo.addWidget(self.posicao_txt)
        return c

    def _cartao_teste(self):
        c = Cartao('Teste',
                   f'O robô faz {IDAS_E_VOLTAS} idas e voltas da junta escolhida. Olhe a mesa '
                   'e responda. Velocidade e aceleração começam iguais; se balançar, dá para '
                   'repetir com a mesma velocidade e menos aceleração.')
        grade = QGridLayout()
        grade.setHorizontalSpacing(12)
        grade.setVerticalSpacing(8)
        self.junta = QComboBox()
        for j in JUNTAS_TESTE:
            self.junta.addItem(JOINT_NAMES[j], j)
        self.junta.currentIndexChanged.connect(lambda _i: self._atualizar())
        pcts = list(range(PASSO_PCT, VELOCIDADE_MAXIMA_PERMITIDA + 1, PASSO_PCT))
        self.velocidade = QComboBox()
        self.aceleracao = QComboBox()
        for p in pcts:
            self.velocidade.addItem(f'{p}%', p)
            self.aceleracao.addItem(f'{p}%', p)
        self.velocidade.setCurrentIndex(pcts.index(10))
        self.aceleracao.setCurrentIndex(pcts.index(10))
        # A aceleração acompanha a velocidade até a pessoa mudá-la.
        self.velocidade.currentIndexChanged.connect(self._velocidade_mudou)
        self.amplitude = QComboBox()
        for a in AMPLITUDES:
            self.amplitude.addItem(f'±{a}°', a)
        self.amplitude.setCurrentIndex(AMPLITUDES.index(AMPLITUDE_PADRAO))
        self.amplitude.currentIndexChanged.connect(lambda _i: self._atualizar())
        self.lado = QComboBox()
        for chave, nome in LADOS:
            self.lado.addItem(nome, chave)
        self.lado.currentIndexChanged.connect(lambda _i: self._atualizar())
        for col, (nome, w) in enumerate((('Junta', self.junta), ('Velocidade', self.velocidade),
                                         ('Aceleração', self.aceleracao),
                                         ('Vaivém', self.amplitude), ('Lado', self.lado))):
            grade.addWidget(rotulo(nome), 0, col)
            grade.addWidget(w, 1, col)
        self.testar_btn = com_icone(QPushButton('Testar'), 'play')
        self.testar_btn.clicked.connect(self._testar)
        grade.addWidget(self.testar_btn, 1, 5)
        grade.setColumnStretch(6, 1)
        c.corpo.addLayout(grade)

        self.cabe_txt = rotulo('', 'cartaoTexto')
        self.cabe_txt.setWordWrap(True)
        c.corpo.addWidget(self.cabe_txt)
        self.sugestao_txt = rotulo('', 'cartaoTexto')
        self.sugestao_txt.setWordWrap(True)
        c.corpo.addWidget(self.sugestao_txt)

        resposta = QHBoxLayout()
        resposta.setSpacing(10)
        self.pergunta_txt = rotulo('', 'cartaoTexto')
        self.pergunta_txt.setWordWrap(True)
        resposta.addWidget(self.pergunta_txt, 1)
        self.estavel_btn = QPushButton('Estável')
        self.estavel_btn.clicked.connect(lambda: self._responder(ESTAVEL))
        self.balancou_btn = QPushButton('Balançou')
        self.balancou_btn.setObjectName('secundario')
        self.balancou_btn.clicked.connect(lambda: self._responder(BALANCOU))
        resposta.addWidget(self.estavel_btn)
        resposta.addWidget(self.balancou_btn)
        c.corpo.addLayout(resposta)
        return c

    def _cartao_resultados(self):
        c = Cartao('Resultados desta posição',
                   'Velocidade e aceleração atingidas: o que a junta testada fez de verdade, '
                   'pela leitura do robô. Torque: o maior de cada junta durante o teste (só no '
                   'robô real).')
        self.limites_txt = rotulo('', 'cartaoTexto')
        self.limites_txt.setWordWrap(True)
        c.corpo.addWidget(self.limites_txt)
        self.tab = _tabela(['Junta', 'Velocidade', 'Aceleração', 'Vaivém', 'Resultado',
                            'Foi de verdade', 'Vel. atingida', 'Da pedida', 'Acel. atingida',
                            'Torque máx. (N·m)'], 0)
        self.tab.setSelectionMode(QAbstractItemView.SingleSelection)
        self.tab.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.tab.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.tab.setMinimumHeight(220)
        c.corpo.addWidget(self.tab, 1)
        botoes = QHBoxLayout()
        apagar = QPushButton('Apagar teste selecionado')
        apagar.setObjectName('discreto')
        apagar.clicked.connect(self._apagar_teste)
        botoes.addWidget(apagar)
        botoes.addStretch(1)
        apagar_pos = QPushButton('Apagar os testes desta posição')
        apagar_pos.setObjectName('discreto')
        apagar_pos.clicked.connect(lambda: self._apagar_varios(so_esta=True))
        apagar_todos = QPushButton('Apagar todos os testes')
        apagar_todos.setObjectName('discreto')
        apagar_todos.setToolTip('Apaga os testes de todas as posições; as posições ficam.')
        apagar_todos.clicked.connect(lambda: self._apagar_varios(so_esta=False))
        botoes.addWidget(apagar_pos)
        botoes.addWidget(apagar_todos)
        c.corpo.addLayout(botoes)
        return c

    # ------------------------------------------------------------------
    # Interface com a base
    # ------------------------------------------------------------------

    def widgets_de_movimento(self):
        return []                       # liberados em _atualizar (dependem de mais coisas)

    def definir_movimento_habilitado(self, habilitado):
        self._mov_habilitado = bool(habilitado)
        self._atualizar()

    def ao_mudar_ferramenta(self, _f):
        self._verificador = None        # o vaivém seguro muda com a ferramenta
        self._cabe_guardado = {}
        self._cabe_calculando = set()
        self._cabe_geracao += 1         # contas em andamento (ferramenta antiga) são jogadas fora
        if self.isVisible():
            self._atualizar()

    def showEvent(self, ev):
        super().showEvent(ev)
        self._atualizar()               # o "cabe" só é calculado com a aba à vista

    def _calcular_cabe(self, chave, q0, junta):
        """Calcula em segundo plano, com um verificador só desta conta."""
        if chave in self._cabe_calculando:
            return
        self._cabe_calculando.add(chave)
        geracao = self._cabe_geracao
        try:
            verificador = self._novo_verificador()
        except Exception:      # noqa: BLE001 — sem a conta, o teste confere na hora
            self._ao_calcular_cabe(chave, None, geracao)
            return

        def correr():
            try:
                cabe = {lado: self._amplitude_segura(q0, junta, max(AMPLITUDES), lado,
                                                     verificador)
                        for lado, _n in LADOS}
            except Exception:      # noqa: BLE001
                cabe = None
            self.cabe_pronto.emit(chave, cabe, geracao)
        threading.Thread(target=correr, daemon=True, name='vaivem-cabe').start()

    def _ao_calcular_cabe(self, chave, cabe, geracao):
        self._cabe_calculando.discard(chave)
        if geracao != self._cabe_geracao:
            return
        self._cabe_guardado[chave] = cabe
        if self.isVisible():
            self._atualizar()

    def ao_ler_juntas(self, juntas, robo_parado):
        self._juntas = list(juntas)
        self._parado = bool(robo_parado)
        self._atualizar_posicao_txt()

    # ------------------------------------------------------------------
    # Posições
    # ------------------------------------------------------------------

    def _pos(self):
        i = self.posicao.currentIndex()
        return self.posicoes[i] if 0 <= i < len(self.posicoes) else None

    def _preencher_posicoes(self, escolher_id=None):
        self.posicao.blockSignals(True)
        self.posicao.clear()
        for p in self.posicoes:
            self.posicao.addItem(p['nome'], p['id'])
        if escolher_id is not None:
            ids = [p['id'] for p in self.posicoes]
            if escolher_id in ids:
                self.posicao.setCurrentIndex(ids.index(escolher_id))
        self.posicao.blockSignals(False)

    def _salvar(self):
        try:
            salvar_calibracao(self.posicoes)
        except OSError as e:
            self.janela.alerta.mostrar(f'Não deu para salvar a calibração: {e}', 'erro')

    def _na_posicao(self):
        pos, q = self._pos(), getattr(self, '_juntas', None)
        if pos is None or q is None:
            return False
        return max(abs(a - b) for a, b in zip(q, pos['juntas'])) <= NA_POSICAO_GRAUS

    def _gravar_posicao(self):
        q = self.janela.ultimas_juntas()
        if not q:
            self.janela.alerta.mostrar('Ainda não há leitura do robô: conecte primeiro.', 'aviso')
            return
        nome = self.nome_edit.text().strip() or f'Posição {len(self.posicoes) + 1}'
        nova = {'id': uuid.uuid4().hex[:12], 'nome': nome,
                'juntas': [round(float(v), 3) for v in q],
                'criada_em': datetime.datetime.now().strftime('%d/%m/%Y %H:%M'), 'testes': []}
        self.posicoes.append(nova)
        self._salvar()
        self._preencher_posicoes(nova['id'])
        self.nome_edit.clear()
        self.janela.log(f'Posição de teste gravada: {nome}.')
        self._atualizar()

    def _calcular_sugestoes(self):
        """Calcula as 6 posições sugeridas (uns segundos, em segundo plano)."""
        self.calcular_btn.setEnabled(False)
        self.calcular_txt.setText('Calculando…')
        f = self.janela.ferramenta_na_ponta()

        def correr():
            try:
                comprimento, raio = medidas_da_ferramenta(f)
                v = VerificadorCampo(ferramenta_mm=comprimento, raio_ferramenta_mm=raio)
                sug = posicoes_sugeridas(v, ler_pontos(), com_celula=(f['nome'] == NOME_CELULA),
                                         ao_progresso=self.sugestoes_progresso.emit)
            except Exception as e:       # noqa: BLE001 — aparece na tela
                sug = e
            self.sugestoes_prontas.emit(sug)
        threading.Thread(target=correr, daemon=True).start()

    def _ao_receber_sugestoes(self, sug):
        self.calcular_btn.setEnabled(True)
        if isinstance(sug, Exception) or not sug:
            self.calcular_txt.setText(f'Não deu para calcular: {sug or "nenhuma posição cabe"}.')
            return
        # Troca as sugeridas antigas que ainda não têm testes; as testadas ficam (e a
        # nova de mesmo nome não entra, para não duplicar).
        self.posicoes = [p for p in self.posicoes if not p.get('sugerida') or p['testes']]
        testadas = {p['nome'] for p in self.posicoes if p.get('sugerida')}
        agora = datetime.datetime.now().strftime('%d/%m/%Y %H:%M')
        for s_ in sug:
            if s_['nome'] in testadas:
                continue
            self.posicoes.append({'id': uuid.uuid4().hex[:12], 'nome': s_['nome'],
                                  'juntas': s_['juntas'], 'criada_em': agora, 'testes': [],
                                  'sugerida': True, 'motivo': s_['motivo'],
                                  'esforco_j1': s_['esforco_j1'],
                                  'esforco_j2': s_['esforco_j2']})
        self._salvar()
        primeira = next((p['id'] for p in self.posicoes if p.get('sugerida') and not p['testes']),
                        self.posicoes[0]['id'] if self.posicoes else None)
        self._preencher_posicoes(primeira)
        self.calcular_txt.setText(f'{len(sug)} posições sugeridas, na lista “Posição”. Escolha '
                                  'uma e clique em “Levar o robô até a posição”.')
        self.janela.log(f'Calculadas {len(sug)} posições sugeridas para os testes de '
                        'estabilidade.')
        self._atualizar()

    def _apagar_posicao(self):
        pos = self._pos()
        if pos is None:
            return
        if not self.janela.confirmar('Apagar posição',
                                     f'Apagar a posição “{pos["nome"]}” e os '
                                     f'{len(pos["testes"])} testes dela?', 'Apagar'):
            return
        self.posicoes.remove(pos)
        self._salvar()
        self._preencher_posicoes()
        self._atualizar()

    def _ir_para_posicao(self):
        pos = self._pos()
        if pos is None or self._ocupado:
            return
        robo = 'gêmeo' if self.janela.sim_mode else 'robô'
        if not self.janela.confirmar(
                'Levar até a posição de teste',
                f'Levar o {robo} até “{pos["nome"]}”, na velocidade da barra '
                f'({self.janela.speed_slider.value()}%)?', f'Levar o {robo}'):
            return
        self._ocupado = True
        self._atualizar()
        self.janela.iniciar_acao(f'Indo até “{pos["nome"]}”',
                                 f'Levar até a posição de teste “{pos["nome"]}”.')

        def correr():
            ok, msg = False, 'Movimento não concluído.'
            try:
                ok, msg = self.janela.mover_e_esperar(pos['juntas'])
            finally:
                self.janela.terminar_acao(ok, f'Robô em “{pos["nome"]}”.' if ok else msg)
                self.ida_terminou.emit(ok, msg)
        threading.Thread(target=correr, daemon=True).start()

    def _ao_terminar_ida(self, _ok, _msg):
        self._ocupado = False
        self._atualizar()

    # ------------------------------------------------------------------
    # Teste
    # ------------------------------------------------------------------

    def _velocidade_mudou(self, _i):
        # A aceleração acompanha a velocidade (a pessoa pode mudar depois).
        self.aceleracao.setCurrentIndex(self.velocidade.currentIndex())
        self._atualizar()

    def _novo_verificador(self):
        comprimento, raio = medidas_da_ferramenta(self.janela.ferramenta_na_ponta())
        return VerificadorCampo(ferramenta_mm=comprimento, raio_ferramenta_mm=raio)

    def _amplitude_segura(self, q0, junta, pedida, lado='ambos', verificador=None):
        """Maior vaivém (≤ pedido, de 5 em 5°) cujo caminho inteiro é seguro, ou 0.
        lado 'ambos': ±a em volta da posição; '+' ou '-': só para aquele lado."""
        if verificador is None:
            if self._verificador is None:
                self._verificador = self._novo_verificador()
            verificador = self._verificador
        a = pedida
        while a >= 5:
            mais, menos = list(q0), list(q0)
            mais[junta] += a
            menos[junta] -= a
            if lado == '+':
                trechos = ((q0, mais), (mais, q0))
            elif lado == '-':
                trechos = ((q0, menos), (menos, q0))
            else:
                trechos = ((q0, mais), (mais, menos), (menos, q0))
            if all(verificador.verificar(x, y)[0] for x, y in trechos):
                return a
            a -= 5
        return 0

    def _maximo_da_area(self, q0, junta, amp, lado):
        """(velocidade máxima %, nome da área) se o vaivém passa por uma área de
        velocidade menor do campo (seguranca.AREAS_VELOCIDADE), senão (None, '')."""
        mais, menos = list(q0), list(q0)
        mais[junta] += amp
        menos[junta] -= amp
        trechos = {'+': ((q0, mais),), '-': ((q0, menos),)}.get(lado, ((mais, menos),))
        if self._verificador is None:
            self._verificador = self._novo_verificador()
        menor, nome = None, ''
        for x, y in trechos:
            m, n = self._verificador.velocidade_maxima(x, y)
            if m is not None and (menor is None or m < menor):
                menor, nome = m, n
        return menor, nome

    def _testar(self):
        pos = self._pos()
        if pos is None or self._ocupado or not self._na_posicao():
            return
        junta = self.junta.currentData()
        vel, acel = self.velocidade.currentData(), self.aceleracao.currentData()
        pedida = self.amplitude.currentData()
        q0 = list(pos['juntas'])
        lado = self.lado.currentData()
        amp = self._amplitude_segura(q0, junta, pedida, lado)
        if amp == 0:
            self.janela.avisar_inseguro(
                f'NÃO É SEGURO fazer o vaivém da {JOINT_NAMES[junta]} nesta posição: nem com '
                '±5° o caminho fica dentro do campo de trabalho e longe dos obstáculos. '
                'Escolha outra posição ou outra junta.')
            return
        maximo, area = self._maximo_da_area(q0, junta, amp, lado)
        if maximo is not None and max(vel, acel) > maximo:
            self.janela.alerta.mostrar(
                f'Esse vaivém passa pela área {area}, onde a segurança deixa no máximo '
                f'{maximo}% de velocidade e de aceleração. Escolha até {maximo}% (o teste a '
                f'{max(vel, acel)}% seria feito a {maximo}% e gravado errado).', 'aviso')
            return
        robo = 'gêmeo' if self.janela.sim_mode else 'robô'
        reduzido = (f'ATENÇÃO: o vaivém vai ser {_texto_vaivem(amp, lado)}, e não '
                    f'{_texto_vaivem(pedida, lado)}. Maior que isso, o caminho sairia do campo '
                    'de trabalho nesta posição.\n\n' if amp < pedida else '')
        real = ('' if self.janela.sim_mode else
                '\n\nRobô REAL: fique com a mão perto da EMERGÊNCIA e olhe a mesa.')
        if not self.janela.confirmar(
                'Testar estabilidade',
                f'{reduzido}O {robo} vai fazer {IDAS_E_VOLTAS} idas e voltas da '
                f'{JOINT_NAMES[junta]}, {_texto_vaivem(amp, lado)} a partir de “{pos["nome"]}”, '
                f'com velocidade {vel}% e aceleração {acel}%.{real}', 'Testar'):
            return
        self._teste_atual = {'junta': junta, 'velocidade': vel, 'aceleracao': acel,
                             'amplitude': amp, 'amplitude_pedida': pedida, 'lado': lado}
        self._amostras = []
        self._gravando = True
        self._ocupado = True
        self._atualizar()
        self.janela.iniciar_acao(
            f'Teste da {JOINT_NAMES[junta]} a {vel}%',
            f'Teste de estabilidade em “{pos["nome"]}”: {JOINT_NAMES[junta]} '
            f'{_texto_vaivem(amp, lado)}, '
            f'velocidade {vel}%, aceleração {acel}%.')
        alvos = []
        sinais = {'+': (1,), '-': (-1,)}.get(lado, (1, -1))
        for _ in range(IDAS_E_VOLTAS):
            for sinal in sinais:
                q = list(q0)
                q[junta] += sinal * amp
                alvos.append(q)
                if lado in ('+', '-'):
                    alvos.append(list(q0))         # só um lado: vai e volta à posição
        if lado not in ('+', '-'):
            alvos.append(list(q0))

        def correr():
            ok, msg = True, ''
            try:
                for alvo in alvos:
                    ok, msg = self.janela.mover_e_esperar(alvo, velocidade=vel, aceleracao=acel)
                    if not ok:
                        break
            finally:
                self.janela.terminar_acao(ok, 'Teste feito: responda se ficou estável.'
                                          if ok else msg)
                self.teste_terminou.emit(ok, msg)
        threading.Thread(target=correr, daemon=True).start()

    def _ao_receber_estado(self, amostra):
        if self._gravando:
            self._amostras.append(amostra)

    def _ao_terminar_teste(self, ok, _msg):
        self._gravando = False
        self._ocupado = False
        pos = self._pos()
        if ok and self._teste_atual is not None and pos is not None:
            t = dict(self._teste_atual)
            vmax, amax, torques = medir(self._amostras, t['junta'])
            t['foi'] = quanto_foi(self._amostras, t['junta'], pos['juntas'])
            if _faltou(t):
                self.janela.log(f'ATENÇÃO, teste da {JOINT_NAMES[t["junta"]]}: pela leitura do '
                                f'robô, {_faltou(t)}.', 'AVISO')
                self.janela.alerta.mostrar(
                    f'A {JOINT_NAMES[t["junta"]]} não foi até onde foi mandada: {_faltou(t)}. '
                    'Veja a coluna “Foi de verdade”.', 'aviso')
            t.update({'resposta': None, 'quando': datetime.datetime.now().isoformat(
                timespec='seconds'), 'vel_max': vmax, 'acel_max': amax, 'torque_max': torques})
            pos['testes'].append(t)
            self._salvar()
        else:
            self._teste_atual = None
        self._atualizar()

    def _pendente(self):
        pos = self._pos()
        if pos is None:
            return None
        for t in reversed(pos['testes']):
            if t.get('resposta') is None:
                return t
        return None

    def _responder(self, resposta):
        t = self._pendente()
        if t is None:
            return
        t['resposta'] = resposta
        self._salvar()
        self.janela.log(f'Teste da {JOINT_NAMES[t["junta"]]} a {t["velocidade"]}% (aceleração '
                        f'{t["aceleracao"]}%): {NOME_RESPOSTA[resposta].lower()}.')
        self._teste_atual = None
        # Já deixa escolhida a velocidade sugerida para o próximo teste.
        prox, _txt = sugestao(self._pos()['testes'], t['junta'], _lado(t))
        if prox is not None:
            self.velocidade.setCurrentIndex(self.velocidade.findData(prox))
        self._atualizar()

    def _apagar_varios(self, so_esta):
        """Apaga os testes desta posição (ou de todas), com confirmação e cópia de
        segurança do arquivo. As posições ficam."""
        alvo = [self._pos()] if so_esta else list(self.posicoes)
        alvo = [p for p in alvo if p is not None and p['testes']]
        n = sum(len(p['testes']) for p in alvo)
        if not n:
            return
        onde = f'da posição “{alvo[0]["nome"]}”' if so_esta else 'de todas as posições'
        if not self.janela.confirmar('Apagar testes',
                                     f'Apagar os {n} testes {onde}? As posições ficam. Uma cópia '
                                     'do arquivo antes de apagar fica guardada ao lado.',
                                     'Apagar'):
            return
        base = CALIBRACAO_PATH.replace('.json', datetime.datetime.now().strftime(
            '-antes-de-apagar-%Y%m%d-%H%M%S'))
        copia, k = base + '.json', 2
        while os.path.exists(copia):          # duas no mesmo segundo: não sobrescreve
            copia, k = f'{base}-{k}.json', k + 1
        try:
            salvar_calibracao(self.posicoes, copia)
        except OSError:
            pass
        for p in alvo:
            p['testes'] = []
        self._salvar()
        self.janela.log(f'{n} testes de estabilidade apagados ({onde}). Cópia em {copia}.')
        self._atualizar()

    def _apagar_teste(self):
        pos = self._pos()
        linhas = {i.row() for i in self.tab.selectedItems()}
        if pos is None or not linhas:
            return
        i = min(linhas)
        if 0 <= i < len(pos['testes']):
            del pos['testes'][i]
            self._salvar()
            self._atualizar()

    # ------------------------------------------------------------------
    # Atualização da tela
    # ------------------------------------------------------------------

    def _atualizar_cabe(self, pos, junta):
        """Mostra, antes do teste, o maior vaivém que cabe nesta posição para a junta
        escolhida: dos dois lados e só para cada lado (guardado por posição e junta)."""
        if pos is None or junta is None:
            self.cabe_txt.setText('')
            return
        pedida, lado = self.amplitude.currentData(), self.lado.currentData()
        guardadas = self._cabe_guardado
        chave = (pos['id'], tuple(pos['juntas']), junta)
        if chave not in guardadas:
            if self.isVisible():
                self._calcular_cabe(chave, list(pos['juntas']), junta)
                self.cabe_txt.setText('Calculando até onde o vaivém cabe nesta posição…')
                self.cabe_txt.setStyleSheet(f'color: {COR["texto_fraco"]};')
            else:
                self.cabe_txt.setText('')
            return
        cabe = guardadas[chave]
        if cabe is None:
            self.cabe_txt.setText('')
            return
        nome = JOINT_NAMES[junta]
        resumo = (f'Nesta posição, a {nome} cabe com: os dois lados até ±{cabe["ambos"]}°, '
                  f'só o lado + até {cabe["+"]}°, só o lado − até {cabe["-"]}°.')
        escolhido = cabe[lado]
        if escolhido:
            try:
                maximo, area = self._maximo_da_area(list(pos['juntas']), junta,
                                                    min(escolhido, pedida), lado)
            except Exception:      # noqa: BLE001
                maximo = None
            if maximo is not None:
                resumo += (f' Esse vaivém passa pela área {area}: velocidade e aceleração '
                           f'no máximo {maximo}%.')
        escolhido = cabe[lado]
        if escolhido == 0:
            self.cabe_txt.setText(resumo + ' Do jeito escolhido, nenhum vaivém cabe.')
            self.cabe_txt.setStyleSheet(f'color: {COR["aviso_texto"]};')
        elif escolhido < pedida:
            self.cabe_txt.setText(resumo + f' O teste vai ser feito com '
                                  f'{_texto_vaivem(escolhido, lado)}, e não '
                                  f'{_texto_vaivem(pedida, lado)}.')
            self.cabe_txt.setStyleSheet(f'color: {COR["aviso_texto"]};')
        else:
            self.cabe_txt.setText(resumo)
            self.cabe_txt.setStyleSheet(f'color: {COR["texto_fraco"]};')

    def _atualizar_posicao_txt(self):
        pos = self._pos()
        if pos is None:
            self.posicao_txt.setText('Nenhuma posição gravada ainda.')
            return
        juntas = '  '.join(f'{n} {v:.1f}°' for n, v in zip(JOINT_NAMES, pos['juntas']))
        onde = ('O robô está nesta posição.' if self._na_posicao()
                else 'O robô NÃO está nesta posição: leve-o até ela para testar.')
        motivo = f'Por que testar aqui: {pos["motivo"]}\n' if pos.get('motivo') else ''
        self.posicao_txt.setText(f'{motivo}{juntas} · gravada em {pos["criada_em"]}. {onde}')
        self.posicao_txt.setStyleSheet(
            f'color: {COR["texto_fraco"] if self._na_posicao() else COR["aviso_texto"]};')
        self._atualizar_botoes()

    def _atualizar_botoes(self):
        pos = self._pos()
        livre = self._mov_habilitado and not self._ocupado
        pendente = self._pendente() is not None
        self.ir_btn.setEnabled(livre and pos is not None and not self._na_posicao())
        self.gravar_btn.setEnabled(livre)
        self.testar_btn.setEnabled(livre and pos is not None and self._na_posicao()
                                   and not pendente)
        self.estavel_btn.setEnabled(pendente and not self._ocupado)
        self.balancou_btn.setEnabled(pendente and not self._ocupado)

    def _atualizar(self):
        pos = self._pos()
        self._atualizar_posicao_txt()
        testes = pos['testes'] if pos else []
        junta = self.junta.currentData()

        pendente = self._pendente()
        if self._ocupado and self._gravando:
            self.pergunta_txt.setText('Testando… olhe a mesa.')
        elif pendente is not None:
            self.pergunta_txt.setText(
                f'Como ficou a mesa no teste da {JOINT_NAMES[pendente["junta"]]} a '
                f'{pendente["velocidade"]}% (aceleração {pendente["aceleracao"]}%)?')
        else:
            self.pergunta_txt.setText('')
        self._atualizar_cabe(pos, junta)
        _prox, texto = (sugestao(testes, junta, self.lado.currentData()) if pos
                        else (None, 'Grave uma posição de teste.'))
        self.sugestao_txt.setText(texto)

        # Limites desta posição, por junta e lado do vaivém.
        partes = []
        for j in JUNTAS_TESTE:
            for lado, _nome in LADOS:
                lim, aviso = limite_da_junta(testes, j, lado)
                est, bal = _da_junta(testes, j, lado=lado)
                if not est and not bal:
                    continue
                rot = f'{JOINT_NAMES[j]} {NOME_LADO[lado]}'
                txt = f'{rot}: limite {lim}%' if lim is not None else \
                    f'{rot}: sem velocidade estável ainda'
                menos = [t for t in testes if t['junta'] == j and _lado(t) == lado and
                         t.get('aceleracao') != t.get('velocidade') and
                         t.get('resposta') == ESTAVEL]
                if menos:
                    txt += ' · estável com menos aceleração: ' + ', '.join(
                        f'{t["velocidade"]}% com aceleração {t["aceleracao"]}%' for t in menos)
                if aviso:
                    txt += f' · {aviso}'
                partes.append(txt)
        self.limites_txt.setText('Limites nesta posição (velocidade e aceleração iguais): '
                                 + ('; '.join(partes) if partes else 'nenhum teste respondido.'))
        curtos = [t for t in testes if t.get('vel_max') is not None and
                  t['vel_max'] < CHEGOU_MINIMO * VEL_MAX_JUNTA[t['junta']] * t['velocidade'] / 100]
        if curtos:
            t = curtos[-1]
            self.limites_txt.setText(
                self.limites_txt.text() + f' · ATENÇÃO: no teste da {JOINT_NAMES[t["junta"]]} a '
                f'{t["velocidade"]}%, a junta não chegou à velocidade pedida: o vaivém ficou curto. '
                'Se couber, use um vaivém maior para essa velocidade.')

        # Tabela.
        self.tab.setRowCount(len(testes))
        for i, t in enumerate(testes):
            torques = t.get('torque_max') or [None] * 6
            tor = ' · '.join(f'{JOINT_NAMES[j]} {v:.0f}' for j, v in enumerate(torques)
                             if v is not None and j < 3) or '— (gêmeo)'
            pedida = VEL_MAX_JUNTA[t['junta']] * t['velocidade'] / 100.0
            chegou = (t.get('vel_max') or 0.0) / pedida if pedida else 0.0
            valores = [JOINT_NAMES[t['junta']], f'{t["velocidade"]}%', f'{t["aceleracao"]}%',
                       (f'{_texto_vaivem(t["amplitude"], t.get("lado"))} (pediu '
                        f'{_texto_vaivem(t["amplitude_pedida"], t.get("lado"))})'
                        if t.get('amplitude_pedida', t['amplitude']) != t['amplitude']
                        else _texto_vaivem(t['amplitude'], t.get('lado'))),
                       NOME_RESPOSTA.get(t.get('resposta'), '?'),
                       _texto_foi(t),
                       '—' if t.get('vel_max') is None else f'{t["vel_max"]:.0f} °/s',
                       '—' if t.get('vel_max') is None else f'{100 * chegou:.0f}%',
                       '—' if t.get('acel_max') is None else f'{t["acel_max"]:.0f} °/s²', tor]
            for col, v in enumerate(valores):
                item = QTableWidgetItem(v)
                item.setTextAlignment(Qt.AlignCenter)
                self.tab.setItem(i, col, item)
        self._atualizar_botoes()
