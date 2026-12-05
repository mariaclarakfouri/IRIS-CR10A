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
from ..seguranca import COMPRIMENTO_CELULA_MM, VerificadorCampo, ler_pontos
from ..tema import COR
from ..widgets import Cartao, com_icone, rotulo
from .base import Modulo
from .tabelas import _tabela

CALIBRACAO_PATH = os.path.join(os.path.dirname(SETTINGS_PATH), 'calibracao_estabilidade.json')
JUNTAS_TESTE = (0, 1, 2)                    # J1, J2, J3 (as que movem massa grande)
PASSO_PCT = 5
AMPLITUDES = (10, 15, 20, 30)               # tamanho do vaivém (±graus)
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

def _da_junta(testes, junta, so_acel_igual=True):
    """(velocidades estáveis, velocidades que balançaram) da junta. Com
    so_acel_igual, só os testes com a aceleração igual à velocidade."""
    est, bal = [], []
    for t in testes:
        if t.get('junta') != junta or t.get('resposta') not in (ESTAVEL, BALANCOU):
            continue
        if so_acel_igual and t.get('aceleracao') != t.get('velocidade'):
            continue
        (est if t['resposta'] == ESTAVEL else bal).append(int(t['velocidade']))
    return est, bal


def limite_da_junta(testes, junta):
    """(limite %, aviso). Limite = a maior velocidade estável abaixo da menor que
    balançou (ou a maior estável, se nada balançou). None se não há teste estável
    abaixo. aviso: texto quando as respostas se contradizem."""
    est, bal = _da_junta(testes, junta)
    aviso = ''
    if bal:
        menor_bal = min(bal)
        if any(v >= menor_bal for v in est):
            aviso = (f'Respostas contraditórias: estável em {max(est)}% mas balançou em '
                     f'{menor_bal}%. Vale o lado seguro (abaixo de {menor_bal}%).')
        abaixo = [v for v in est if v < menor_bal]
        return (max(abaixo) if abaixo else None), aviso
    return (max(est) if est else None), aviso


def sugestao(testes, junta):
    """(velocidade sugerida % ou None, texto)."""
    est, bal = _da_junta(testes, junta)
    nome = JOINT_NAMES[junta]
    if not est and not bal:
        return 10, f'{nome}: comece com 10%.'
    lim, _aviso = limite_da_junta(testes, junta)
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
        self.estado_recebido.connect(self._ao_receber_estado)
        self.teste_terminou.connect(self._ao_terminar_teste)
        self.ida_terminou.connect(self._ao_terminar_ida)
        self.sugestoes_prontas.connect(self._ao_receber_sugestoes)
        self.sugestoes_progresso.connect(
            lambda k, n: self.calcular_txt.setText(f'Calculando… {k + 1} de {n} pontos do campo.'))
        assinar = getattr(self.janela.ros_node, 'assinar_estado', None)
        if callable(assinar):
            assinar(lambda msg: self.estado_recebido.emit(
                (time.monotonic(), list(msg.velocidade_graus_s), list(msg.torque_nm))))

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
        for col, (nome, w) in enumerate((('Junta', self.junta), ('Velocidade', self.velocidade),
                                         ('Aceleração', self.aceleracao),
                                         ('Vaivém', self.amplitude))):
            grade.addWidget(rotulo(nome), 0, col)
            grade.addWidget(w, 1, col)
        self.testar_btn = com_icone(QPushButton('Testar'), 'play')
        self.testar_btn.clicked.connect(self._testar)
        grade.addWidget(self.testar_btn, 1, 4)
        grade.setColumnStretch(5, 1)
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
                            'Vel. atingida', 'Da pedida', 'Acel. atingida',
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
        ponta = getattr(self.janela.ros_node, 'ponta', 'nada')

        def correr():
            try:
                v = VerificadorCampo(ferramenta_mm=COMPRIMENTO_CELULA_MM if ponta == 'celula'
                                     else 0.0)
                sug = posicoes_sugeridas(v, ler_pontos(), com_celula=(ponta == 'celula'),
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

    def _amplitude_segura(self, q0, junta, pedida):
        """Maior vaivém (≤ pedido, de 5 em 5°) cujo caminho inteiro é seguro, ou 0."""
        if self._verificador is None:
            ponta = getattr(self.janela.ros_node, 'ponta', 'nada')
            self._verificador = VerificadorCampo(
                ferramenta_mm=COMPRIMENTO_CELULA_MM if ponta == 'celula' else 0.0)
        a = pedida
        while a >= 5:
            mais, menos = list(q0), list(q0)
            mais[junta] += a
            menos[junta] -= a
            if all(self._verificador.verificar(x, y)[0]
                   for x, y in ((q0, mais), (mais, menos), (menos, q0))):
                return a
            a -= 5
        return 0

    def _testar(self):
        pos = self._pos()
        if pos is None or self._ocupado or not self._na_posicao():
            return
        junta = self.junta.currentData()
        vel, acel = self.velocidade.currentData(), self.aceleracao.currentData()
        pedida = self.amplitude.currentData()
        q0 = list(pos['juntas'])
        amp = self._amplitude_segura(q0, junta, pedida)
        if amp == 0:
            self.janela.avisar_inseguro(
                f'NÃO É SEGURO fazer o vaivém da {JOINT_NAMES[junta]} nesta posição: nem com '
                '±5° o caminho fica dentro do campo de trabalho e longe dos obstáculos. '
                'Escolha outra posição ou outra junta.')
            return
        robo = 'gêmeo' if self.janela.sim_mode else 'robô'
        reduzido = (f'ATENÇÃO: o vaivém vai ser ±{amp}°, e não ±{pedida}°. Maior que isso, '
                    'o caminho sairia do campo de trabalho nesta posição.\n\n'
                    if amp < pedida else '')
        real = ('' if self.janela.sim_mode else
                '\n\nRobô REAL: fique com a mão perto da EMERGÊNCIA e olhe a mesa.')
        if not self.janela.confirmar(
                'Testar estabilidade',
                f'{reduzido}O {robo} vai fazer {IDAS_E_VOLTAS} idas e voltas da '
                f'{JOINT_NAMES[junta]}, ±{amp}° em volta de “{pos["nome"]}”, com velocidade '
                f'{vel}% e aceleração {acel}%.{real}', 'Testar'):
            return
        self._teste_atual = {'junta': junta, 'velocidade': vel, 'aceleracao': acel,
                             'amplitude': amp, 'amplitude_pedida': pedida}
        self._amostras = []
        self._gravando = True
        self._ocupado = True
        self._atualizar()
        self.janela.iniciar_acao(
            f'Teste da {JOINT_NAMES[junta]} a {vel}%',
            f'Teste de estabilidade em “{pos["nome"]}”: {JOINT_NAMES[junta]} ±{amp}°, '
            f'velocidade {vel}%, aceleração {acel}%.')
        alvos = []
        for _ in range(IDAS_E_VOLTAS):
            for sinal in (1, -1):
                q = list(q0)
                q[junta] += sinal * amp
                alvos.append(q)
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
        prox, _txt = sugestao(self._pos()['testes'], t['junta'])
        if prox is not None:
            self.velocidade.setCurrentIndex(self.velocidade.findData(prox))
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
        escolhida (a conta é guardada por posição e junta)."""
        if pos is None or junta is None:
            self.cabe_txt.setText('')
            return
        pedida = self.amplitude.currentData()
        guardadas = self.__dict__.setdefault('_cabe_guardado', {})
        chave = (pos['id'], tuple(pos['juntas']), junta)
        if chave not in guardadas:
            try:
                guardadas[chave] = self._amplitude_segura(list(pos['juntas']), junta,
                                                          max(AMPLITUDES))
            except Exception:      # noqa: BLE001 — sem a conta, o teste confere na hora
                guardadas[chave] = None
        cabe = guardadas[chave]
        nome = JOINT_NAMES[junta]
        if cabe is None:
            self.cabe_txt.setText('')
        elif cabe == 0:
            self.cabe_txt.setText(f'Nesta posição, nenhum vaivém da {nome} cabe no campo de '
                                  'trabalho: escolha outra posição ou outra junta.')
            self.cabe_txt.setStyleSheet(f'color: {COR["aviso_texto"]};')
        elif cabe < pedida:
            self.cabe_txt.setText(f'Nesta posição, a {nome} só cabe com ±{cabe}°: o teste vai ser '
                                  f'feito com ±{cabe}°, e não ±{pedida}°.')
            self.cabe_txt.setStyleSheet(f'color: {COR["aviso_texto"]};')
        else:
            self.cabe_txt.setText(f'Nesta posição, a {nome} cabe com até ±{cabe}°.')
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
        _prox, texto = sugestao(testes, junta) if pos else (None, 'Grave uma posição de teste.')
        self.sugestao_txt.setText(texto)

        # Limites desta posição.
        partes = []
        for j in JUNTAS_TESTE:
            lim, aviso = limite_da_junta(testes, j)
            est, bal = _da_junta(testes, j)
            if not est and not bal:
                continue
            txt = f'{JOINT_NAMES[j]}: limite {lim}%' if lim is not None else \
                f'{JOINT_NAMES[j]}: sem velocidade estável ainda'
            menos = [t for t in testes if t['junta'] == j and t.get('aceleracao') !=
                     t.get('velocidade') and t.get('resposta') == ESTAVEL]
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
                       (f'±{t["amplitude"]}° (pediu ±{t["amplitude_pedida"]}°)'
                        if t.get('amplitude_pedida', t['amplitude']) != t['amplitude']
                        else f'±{t["amplitude"]}°'), NOME_RESPOSTA.get(t.get('resposta'), '?'),
                       '—' if t.get('vel_max') is None else f'{t["vel_max"]:.0f} °/s',
                       '—' if t.get('vel_max') is None else f'{100 * chegou:.0f}%',
                       '—' if t.get('acel_max') is None else f'{t["acel_max"]:.0f} °/s²', tor]
            for col, v in enumerate(valores):
                item = QTableWidgetItem(v)
                item.setTextAlignment(Qt.AlignCenter)
                self.tab.setItem(i, col, item)
        self._atualizar_botoes()
