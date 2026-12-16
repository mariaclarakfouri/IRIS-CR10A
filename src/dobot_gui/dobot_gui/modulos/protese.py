"""Módulo Prótese: a mão COVVI controlada pela interface.

Tudo o que o cr10twin faz com a mão real, na mesma ordem e com os mesmos
números (touch_pack/gui_hand.py, gui_constants.py e constants.py):

  Ferramenta  só conecta com a Mão COVVI escolhida como ferramenta na ponta;
              trocar de ferramenta com a mão conectada desliga a mão;
  Conexão     sobe o driver `covvi_hand_driver server <IP>` num processo à
              parte, liga o canal ECI e a energia da mão (o LED azul acende);
              um vigia confere o driver a cada 2 s e, se ele cair, tenta subir
              de novo depois de 15 s (o tempo que a caixa ECI leva para soltar
              a conexão quebrada);
  Desligar    corta a energia ESPERANDO a resposta (senão a mão fica ligada
              na bancada), encerra o driver (SIGINT, SIGTERM, SIGKILL) e
              espera 2 s para a caixa ECI liberar a sessão. Fechar a interface
              faz o mesmo;
  Dedos       polegar, indicador, médio, anelar, mínimo e rotação do polegar,
              em graus (0–90°, rotação 0–60°), enviados por SetDigitPosn 60 ms
              depois do último movimento da barra, com a velocidade da mão
              (15–100%; abaixo de 15 o firmware da COVVI sobe para 15);
  Posições    Abrir, Apontar e Fechar, e as 14 pegadas de fábrica da COVVI
              (SetCurrentGrip) mais os gestos do cr10twin;
  Sensores    posição medida de cada dedo, toque, corrente do motor, estado,
              pegada atual, temperatura, umidade, bateria e orientação.

A mais que o cr10twin: o botão "Parar dedos" (SetDigitPosnStop), que para os
dedos onde estiverem, e a Sequência de movimentos: posições gravadas (Mov 1,
Mov 2...) que a mão percorre na ordem, esperando chegar em cada uma.

Os pacotes da COVVI (covvi_interfaces e covvi_hand_driver) moram no workspace
do cr10twin (~/install); o abrir_interface.sh carrega só esses dois.
"""
import atexit
import ipaddress
import os
import signal
import subprocess
import threading
import time
from collections import deque

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QTableWidgetItem,
)

from ..constantes import SETTINGS_PATH
from ..seguranca import NOME_MAO_COVVI
from ..tema import COR
from ..widgets import Alerta, Cartao, Chip, barra_e_campo, rotulo
from .base import Modulo
from .tabelas import _ajustar_altura, _tabela

# --- números do cr10twin ----------------------------------------------------

# (chave do cr10twin, nome do campo nas mensagens da COVVI, nome na tela)
DEDOS = (
    ('Thumb', 'thumb', 'Polegar'),
    ('Index', 'index', 'Indicador'),
    ('Middle', 'middle', 'Médio'),
    ('Ring', 'ring', 'Anelar'),
    ('Little', 'little', 'Mínimo'),
    ('Rotate', 'rotate', 'Rotação do polegar'),
)
CHAVES = tuple(d[0] for d in DEDOS)
# Faixa de cada barra, em graus (gui_constants.HAND_LIMITS_DEG).
LIMITES_GRAUS = {'Thumb': (0, 90), 'Index': (0, 90), 'Middle': (0, 90),
                 'Ring': (0, 90), 'Little': (0, 90), 'Rotate': (0, 60)}
# Escala ECI medida na mão real (constants.ECI_POSN_OPEN/CLOSED, calibrada no
# cr10twin em 06/07/2026): aberto lê ~47 (rotação ~67), fechado ~198 (~197).
ECI_ABERTO = {'Thumb': 47, 'Index': 47, 'Middle': 47, 'Ring': 47, 'Little': 47, 'Rotate': 67}
ECI_FECHADO = {'Thumb': 198, 'Index': 198, 'Middle': 198, 'Ring': 198, 'Little': 198,
               'Rotate': 197}

IP_PADRAO = '192.168.5.105'          # gui_constants.ROBOT_CONFIG_DEFAULTS['hand_ip']
# Onde o cr10twin guarda o IP da mão que funcionou neste computador.
CONFIG_TWIN = os.path.expanduser('~/.config/touch_pack/robot.json')
PREFIXO_PADRAO = '/covvi/hand'       # eci_prefix do cr10twin
VEL_MIN, VEL_MAX, VEL_PADRAO = 15, 100, 15   # Speed.MIN / Speed.MAX da COVVI

ESPERA_ENVIO_MS = 60         # SetDigitPosn 60 ms depois do último movimento
# O driver só está conectado à caixa ECI e com a mão energizada quando escreve
# esta linha (cr10twin, gui_hand.HAND_READY_LINE). Processo vivo não prova nada:
# sem rota até a caixa, ele fica de pé, travado em eci.start(), para sempre.
LINHA_PRONTO = 'Spinning...'
PRONTO_LIMITE_S = 40.0       # 3 tentativas × 10 s da lib eci + ~7 s da energia, com folga
PRONTO_CONFERE_MS = 250
ESPERA_ENERGIA_MS = 800      # liga a energia 800 ms depois do canal ECI
TENTATIVAS_ENERGIA = 15
ESPERA_TEMPO_REAL_MS = 600   # pede as leituras ao vivo 600 ms depois da energia
TENTATIVAS_TEMPO_REAL = 20
VIGIA_MS = 2000
RECONECTA_MS = 15000
RESET_CAIXA_S = 2
DESLIGAR_ESPERA_S = 3.0
LEITURA_VELHA_S = 1.0
ATUALIZA_TELA_MS = 200
CONFERE_ENERGIA_MS = 1500    # depois de ligar a energia, pergunta à caixa ECI se ligou
CONFERE_LIMITE_MS = 5000     # sem resposta nesse tempo, avisa (em vez de esperar para sempre)
DIAGNOSTICO_LIMITE_MS = 6000

# Diagnóstico: (serviço, pergunta na tela, resposta boa). As de erro são boas
# quando False.
DIAGNOSTICO_SIM_NAO = (
    ('GetEciConnected', 'Driver conectado à caixa ECI', True),
    ('GetEciPowerOn', 'Caixa ECI ligada', True),
    ('GetEciError', 'Caixa ECI com erro', False),
    ('GetHandConnected', 'Mão conectada à caixa ECI', True),
    ('GetHandPowerOn', 'Energia da mão ligada (LED azul)', True),
    ('GetHandError', 'Mão com erro', False),
)
FALHAS_SISTEMA = (('bluetooth_fault', 'falha no bluetooth'), ('spi_error', 'erro SPI'),
                  ('gateway_error', 'erro no gateway'),
                  ('humidity_limit', 'umidade acima do limite'),
                  ('temperature_limit', 'temperatura acima do limite'))
FALHAS_DEDO = (('position', 'posição'), ('limits', 'limites'), ('motor', 'motor'),
               ('hall', 'sensor hall'))
# Tudo o que o driver escreve, da última conexão (para descobrir o que houve).
LOG_DRIVER = os.path.join(os.path.dirname(SETTINGS_PATH), 'covvi_driver.log')

# Sequência de movimentos gravados (só na interface; não existe no cr10twin).
SEQ_TICK_MS = 50
SEQ_TOL_GRAUS = 4.0          # chegou: todos os dedos a até 4° da posição gravada
SEQ_LIMITE_S = 8.0           # no máximo isso esperando um passo (ex.: dedo segurando algo)
SEQ_PAUSA_PADRAO_S = 0.5
SEQ_PAUSA_MAX_S = 60.0
SEQ_MAX_PASSOS = 50
SEQ_MAX_REPETICOES = 100

POSE_ABRIR = {k: 0 for k in CHAVES}
# constants.HAND_POINT_DEG (palpação com o indicador esticado)
POSE_APONTAR = {'Thumb': 30, 'Index': 0, 'Middle': 80, 'Ring': 80, 'Little': 80, 'Rotate': 0}
# palpation_gui.HAND_CLOSE_DEG
POSE_FECHAR = {'Thumb': 70, 'Index': 80, 'Middle': 80, 'Ring': 80, 'Little': 80, 'Rotate': 0}
# (botão, pose, id da pegada COVVI que vai junto, como no cr10twin)
POSES = (
    ('Abrir', POSE_ABRIR, 11),       # 11 = GLOVE
    ('Apontar', POSE_APONTAR, 7),    # 7 = FINGER (indicador esticado)
    ('Fechar', POSE_FECHAR, 2),      # 2 = POWER
)


def _pose(t, i, m, r, l, rot):
    return {'Thumb': t, 'Index': i, 'Middle': m, 'Ring': r, 'Little': l, 'Rotate': rot}


# Pegadas de fábrica da COVVI (CurrentGripID 1–14) e os gestos do cr10twin
# (gui_constants.COVVI_GRIPS). (nome na tela, nome COVVI, id ou None, pose em graus)
PEGADAS = (
    ('Tripé', 'Tripod', 1, _pose(56, 52, 52, 0, 0, 44)),
    ('Força', 'Power', 2, _pose(70, 74, 74, 72, 70, 12)),
    ('Gatilho', 'Trigger', 3, _pose(45, 0, 63, 63, 63, 21)),
    ('Precisão aberta', 'Prec. Open', 4, _pose(23, 23, 0, 0, 0, 47)),
    ('Precisão fechada', 'Prec. Closed', 5, _pose(47, 45, 0, 0, 0, 47)),
    ('Chave', 'Key', 6, _pose(52, 59, 59, 56, 52, 3)),
    ('Dedo (apontar)', 'Finger', 7, _pose(27, 0, 45, 45, 45, 18)),
    ('Cilindro', 'Cylinder', 8, _pose(59, 68, 70, 68, 63, 11)),
    ('Coluna', 'Column', 9, _pose(45, 63, 63, 63, 63, 24)),
    ('Relaxada', 'Relaxed', 10, _pose(9, 9, 9, 9, 9, 2)),
    ('Luva (aberta)', 'Glove', 11, _pose(0, 0, 0, 0, 0, 0)),
    ('Toque', 'Tap', 12, _pose(0, 0, 72, 72, 72, 15)),
    ('Agarrar', 'Grab', 13, _pose(74, 79, 79, 79, 77, 14)),
    ('Tripé aberto', 'Tripod Open', 14, _pose(27, 23, 23, 0, 0, 44)),
    # Gestos (sem pegada de fábrica: só as posições dos dedos)
    ('Rock', 'Rock', None, _pose(25, 0, 78, 78, 0, 8)),
    ('Telefone', 'Phone', None, _pose(0, 75, 75, 75, 0, 5)),
    ('Paz', 'Peace', None, _pose(45, 0, 0, 78, 78, 12)),
    ('Contar 3', 'Count 3', None, _pose(55, 0, 0, 0, 78, 8)),
    ('Contar 4', 'Count 4', None, _pose(55, 0, 0, 0, 0, 5)),
)
NOME_PEGADA = {p[2]: f'{p[0]} ({p[1]})' for p in PEGADAS if p[2] is not None}
NOME_PEGADA.update({15 + i: f'pegada do usuário GN{i}' for i in range(6)})

# Estado de cada dedo (DigitStatusAllMsg), na ordem em que aparece na tela.
ESTADOS = (('fault', 'FALHA'), ('stall', 'travado'), ('touch', 'tocando'),
           ('gripping', 'segurando'), ('at_open', 'aberto'), ('at_posn', 'na posição'),
           ('active', 'mexendo'), ('stopped', 'parado'))

# Leituras ao vivo pedidas ao driver (SetRealtimeCfg). O cr10twin liga posição,
# toque, ambiente e orientação; aqui também a corrente, o estado dos dedos e a
# pegada atual, que a tela mostra (o manual_control do cr10twin também os lê).
TEMPO_REAL = ('digit_posn', 'digit_touch', 'environmental', 'orientation',
              'motor_current', 'digit_status', 'current_grip')

SEM_PACOTES = ('Os pacotes da COVVI (covvi_interfaces e covvi_hand_driver) não foram '
               'encontrados. Eles ficam no workspace do cr10twin (~/install); abra a '
               'interface pelo comando iris, que os carrega.')


def graus_para_eci(chave, graus):
    """Grau da barra → posição ECI do SetDigitPosn (gui_hand._to_eci)."""
    maximo = 60.0 if chave == 'Rotate' else 90.0
    lo, hi = ECI_ABERTO[chave], ECI_FECHADO[chave]
    return max(0, min(255, int(round(lo + float(graus) / maximo * (hi - lo)))))


def eci_para_graus(chave, pos):
    """Posição medida (DigitPosnAll) → grau (constants.eci_posn_to_deg)."""
    curso = 60.0 if chave == 'Rotate' else 90.0
    lo, hi = ECI_ABERTO[chave], ECI_FECHADO[chave]
    return max(0.0, min(curso, (float(pos) - lo) / float(hi - lo) * curso))


def estado_do_dedo(msg, campo):
    """Texto do estado de um dedo a partir do DigitStatusAllMsg."""
    ligados = [txt for nome, txt in ESTADOS if getattr(msg, f'{campo}_{nome}', False)]
    return ', '.join(ligados[:3]) if ligados else '—'


def ip_do_twin(caminho=None):
    """O IP da mão que o cr10twin usa neste computador, ou None."""
    import json
    try:
        with open(caminho or CONFIG_TWIN, encoding='utf-8') as f:
            ip = json.load(f).get('hand_ip')
        ipaddress.ip_address(ip)
        return ip
    except (OSError, ValueError, TypeError, AttributeError):
        return None


def eh_mao_covvi(f):
    """True se a ferramenta `f` é a mão COVVI (a aba só conecta com ela na ponta)."""
    return bool(f) and f.get('nome') == NOME_MAO_COVVI


def _pasta_covvi():
    return os.path.expanduser(os.environ.get('IRIS_COVVI_WS', '~/install'))


def ambiente_covvi(base):
    """Ambiente do driver. Se a interface foi aberta sem o abrir_interface.sh,
    aponta direto para as pastas dos pacotes da COVVI (o mesmo que o script faz,
    sem depender dos scripts de ambiente do colcon)."""
    env = dict(base)
    if 'covvi_hand_driver' in env.get('AMENT_PREFIX_PATH', ''):
        return env
    import glob

    def antes(var, valor):
        env[var] = valor + (':' + env[var] if env.get(var) else '')

    for pacote in ('covvi_interfaces', 'covvi_hand_driver'):
        p = os.path.join(_pasta_covvi(), pacote)
        if not os.path.isdir(p):
            continue
        antes('AMENT_PREFIX_PATH', p)
        if os.path.isdir(os.path.join(p, 'lib')):
            antes('LD_LIBRARY_PATH', os.path.join(p, 'lib'))
        for py in (glob.glob(os.path.join(p, 'lib', 'python3*', 'site-packages'))
                   + glob.glob(os.path.join(p, 'local', 'lib', 'python3*', 'dist-packages'))):
            antes('PYTHONPATH', py)
    return env


def explicar_falha(motivo):
    """Texto para a tela a partir do motivo da falha do driver."""
    if "No module named 'eci'" in motivo:
        return ('Falta neste computador a biblioteca eci da COVVI, que o driver da mão usa '
                '(No module named \'eci\'). Ela precisa estar instalada no Python do sistema.')
    if 'No module named' in motivo:
        return f'Falta uma biblioteca Python que o driver da mão usa: {motivo}'
    return ('Confira o IP, se a caixa ECI está ligada e no mesmo cabo de rede'
            + (f'. Mensagem do driver: {motivo}' if motivo else '.'))


class DriverCovvi:
    """O processo do `covvi_hand_driver server <IP>` (sem nada de tela)."""

    def __init__(self):
        self.proc = None
        self.saida = deque(maxlen=40)    # últimas linhas do driver (para os avisos)
        self.pronto = threading.Event()  # o driver escreveu LINHA_PRONTO

    @staticmethod
    def comando(ip, prefixo):
        """Linha de comando do driver. O prefixo /covvi/hand vira o namespace
        /covvi e o nome hand, como no cr10twin."""
        partes = prefixo.strip('/').split('/')
        ns = '/' + partes[0]
        nome = partes[1] if len(partes) > 1 else 'server'
        cmd = ['ros2', 'run', 'covvi_hand_driver', 'server', ip, '--ros-args',
               '--remap', f'__ns:={ns}', '--remap', f'__name:={nome}']
        return cmd

    def iniciar(self, ip, prefixo):
        self.saida.clear()
        self.pronto.clear()
        try:
            os.makedirs(os.path.dirname(LOG_DRIVER), exist_ok=True)
            arquivo = open(LOG_DRIVER, 'w', encoding='utf-8')
            arquivo.write(f'--- driver da mão COVVI, IP {ip}, '
                          f'{time.strftime("%Y-%m-%d %H:%M:%S")}\n')
        except OSError:
            arquivo = None
        self.proc = subprocess.Popen(self.comando(ip, prefixo), stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, start_new_session=True,
                                     env=ambiente_covvi(os.environ))
        threading.Thread(target=self._ler_saida, args=(self.proc, arquivo), daemon=True,
                         name='covvi-driver-saida').start()

    def _ler_saida(self, proc, arquivo=None):
        try:
            for bruto in proc.stdout:
                linha = bruto.decode('utf-8', errors='replace').rstrip()
                if linha:
                    self.saida.append(linha)
                    if LINHA_PRONTO in linha:
                        self.pronto.set()
                    if arquivo is not None:
                        arquivo.write(linha + '\n')
                        arquivo.flush()
        finally:
            if arquivo is not None:
                arquivo.close()

    def vivo(self):
        return self.proc is not None and self.proc.poll() is None

    def ultima_linha(self):
        return self.saida[-1] if self.saida else ''

    def motivo(self):
        """A linha da saída do driver que explica o erro: a última com "Error"
        ou "Exception" (o fim do traceback), senão a última que não seja o aviso
        genérico do ros2 run."""
        linhas = list(self.saida)
        for linha in reversed(linhas):
            if 'Error' in linha or 'Exception' in linha:
                return linha.strip()
        for linha in reversed(linhas):
            if not linha.startswith('[ros2run]'):
                return linha.strip()
        return linhas[-1].strip() if linhas else ''


    def encerrar(self):
        """SIGINT (o driver corta a energia e solta a caixa ECI), depois
        SIGTERM e por último SIGKILL, como no cr10twin. Pode chamar de novo."""
        proc, self.proc = self.proc, None
        if proc is None or proc.poll() is not None:
            return
        for sinal, espera in ((signal.SIGINT, 2.0), (signal.SIGTERM, 2.0),
                              (signal.SIGKILL, 1.0)):
            try:
                os.killpg(os.getpgid(proc.pid), sinal)
            except (OSError, ProcessLookupError):
                return
            try:
                proc.wait(timeout=espera)
                return
            except subprocess.TimeoutExpired:
                continue


class Protese(Modulo):
    NOME = 'Prótese'
    ICONE = 'mao'
    DESCRICAO = ('Mão COVVI: conexão, energia, posição de cada dedo, pegadas e as leituras '
                 'dos sensores da mão, como no cr10twin.')

    mensagem = pyqtSignal(str, str)          # (texto, tipo do Alerta) de outras threads
    desligou = pyqtSignal()
    conferido = pyqtSignal(object)           # respostas da caixa ECI sobre a mão
    diagnosticado = pyqtSignal(object)       # respostas do Diagnóstico da mão

    def construir(self):
        self.driver = DriverCovvi()
        self._srv = None                     # covvi_interfaces.srv
        self._msg = None                     # covvi_interfaces.msg
        self._clientes = {}
        self._assinaturas = []
        self._prefixo_ros = None
        self._deve_estar_vivo = False        # o usuário pediu a mão conectada
        self._desligando = False
        self._eci = False
        self._energia = False
        self._tempo_real = False
        self._suprimir = False
        self._dados = {}                     # leituras: nome -> (msg, horário)
        self._seq = []                       # passos: {'nome', 'graus', 'pausa'}
        self._seq_rodando = False
        self._seq_montando = False
        self.mensagem.connect(self._mostrar)
        self.desligou.connect(self._terminou_de_desligar)
        self.conferido.connect(self._ao_conferir)
        self.diagnosticado.connect(self._ao_diagnosticar)
        self._conferencia = None             # o que a caixa ECI disse da mão (ou None)
        atexit.register(self._encerrar_no_fim)

        self._timer_envio = QTimer(self)
        self._timer_envio.setSingleShot(True)
        self._timer_envio.timeout.connect(self._enviar_posicao)
        self._vigia = QTimer(self)
        self._vigia.setInterval(VIGIA_MS)
        self._vigia.timeout.connect(self._vigiar)
        self._timer_reconecta = QTimer(self)
        self._timer_reconecta.setSingleShot(True)
        self._timer_reconecta.timeout.connect(self._reconectar)

        lay = self.layout_modulo
        barra = QHBoxLayout()
        self.chip = Chip()
        barra.addWidget(self.chip)
        barra.addStretch()
        lay.addLayout(barra)
        self.alerta = Alerta()
        lay.addWidget(self.alerta)

        lay.addWidget(self._cartao_conexao())
        meio = QHBoxLayout()
        meio.setSpacing(16)
        meio.addWidget(self._cartao_dedos(), 3)
        meio.addWidget(self._cartao_poses(), 2)
        lay.addLayout(meio)
        lay.addWidget(self._cartao_sequencia())
        lay.addWidget(self._cartao_sensores())
        lay.addStretch()

        self._timer_tela = QTimer(self)
        self._timer_tela.setInterval(ATUALIZA_TELA_MS)
        self._timer_tela.timeout.connect(self._atualizar_sensores)
        self._timer_tela.start()
        self._atualizar_estado()

    # ------------------------------------------------------------------
    # Montagem
    # ------------------------------------------------------------------

    def _cartao_conexao(self):
        c = Cartao('Conexão', 'Só conecta com a Mão COVVI escolhida como ferramenta na ponta '
                   '(aba Campo do Experimento), ou com "Mão na bancada" marcado; trocar de '
                   'ferramenta desliga a mão (fora do modo bancada). '
                   'A mão conversa com o computador pela caixa ECI da COVVI. '
                   '"Conectar" sobe o driver, liga o canal ECI e a energia da mão (o LED '
                   'azul acende). "Desconectar" corta a energia e encerra o driver.')
        linha = QHBoxLayout()
        linha.setSpacing(10)
        linha.addWidget(rotulo('IP da mão'))
        self.ip_edit = QLineEdit(ip_do_twin() or IP_PADRAO)
        self.ip_edit.setFixedWidth(150)
        linha.addWidget(self.ip_edit)
        self.conectar_btn = QPushButton('Conectar')
        self.conectar_btn.clicked.connect(self._alternar_conexao)
        linha.addWidget(self.conectar_btn)
        linha.addSpacing(12)
        self.eci_btn = QPushButton('Canal ECI')
        self.eci_btn.setObjectName('secundario')
        self.eci_btn.setToolTip('Liga ou desliga o canal de comandos da mão. Desligar '
                                'também corta a energia.')
        self.eci_btn.clicked.connect(self._alternar_eci)
        linha.addWidget(self.eci_btn)
        self.energia_btn = QPushButton('Energia')
        self.energia_btn.setObjectName('secundario')
        self.energia_btn.setToolTip('Liga ou desliga a energia da mão (LED azul).')
        self.energia_btn.clicked.connect(self._alternar_energia)
        linha.addWidget(self.energia_btn)
        linha.addStretch()
        c.corpo.addLayout(linha)

        linha2 = QHBoxLayout()
        self.bancada_chk = QCheckBox('Mão na bancada (fora do robô)')
        self.bancada_chk.setToolTip('Para testar a mão sozinha: conecta sem o robô e sem a mão '
                                    'escolhida como ferramenta na ponta. Desmarca sozinho ao '
                                    'fechar a interface.')
        self.bancada_chk.toggled.connect(self._alternar_bancada)
        linha2.addWidget(self.bancada_chk)
        linha2.addSpacing(16)
        self.diag_btn = QPushButton('Diagnóstico da mão')
        self.diag_btn.setObjectName('secundario')
        self.diag_btn.setToolTip('Pergunta à caixa ECI e à mão se estão conectadas, ligadas, '
                                 'com erro, a bateria e o erro de cada dedo.')
        self.diag_btn.clicked.connect(self._diagnosticar)
        linha2.addWidget(self.diag_btn)
        linha2.addStretch()
        c.corpo.addLayout(linha2)
        self.diag_txt = QLabel('')
        self.diag_txt.setObjectName('cartaoTexto')
        self.diag_txt.setWordWrap(True)
        self.diag_txt.setTextFormat(Qt.PlainText)
        self.diag_txt.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.diag_txt.hide()
        c.corpo.addWidget(self.diag_txt)
        return c

    def _cartao_dedos(self):
        c = Cartao('Dedos', 'Em graus: 0° é aberto. A mão recebe a posição logo depois que '
                   'a barra para de mexer (só com a mão conectada e o canal ECI ligado).')
        grade = QGridLayout()
        grade.setHorizontalSpacing(10)
        grade.setVerticalSpacing(8)
        self.barras = {}
        self.campos = {}
        self.medidos = {}
        for i, (chave, _campo, nome) in enumerate(DEDOS):
            lo, hi = LIMITES_GRAUS[chave]
            barra, campo = barra_e_campo(lo, hi, 0, '°')
            barra.valueChanged.connect(self._dedos_mudaram)
            campo.valueChanged.connect(self._dedos_mudaram)
            medido = rotulo('medido —', 'cartaoTexto')
            medido.setMinimumWidth(95)
            grade.addWidget(rotulo(nome), i, 0)
            grade.addWidget(barra, i, 1)
            grade.addWidget(campo, i, 2)
            grade.addWidget(medido, i, 3)
            self.barras[chave], self.campos[chave], self.medidos[chave] = barra, campo, medido
        grade.setColumnStretch(1, 1)
        c.corpo.addLayout(grade)

        vel = QHBoxLayout()
        vel.addWidget(rotulo('Velocidade da mão'))
        self.vel_barra, self.vel_campo = barra_e_campo(VEL_MIN, VEL_MAX, VEL_PADRAO, '%')
        self.vel_barra.setToolTip(f'{VEL_MIN}% a {VEL_MAX}%: abaixo de {VEL_MIN}% o firmware '
                                  f'da COVVI usa {VEL_MIN}% mesmo.')
        vel.addWidget(self.vel_barra, 1)
        vel.addWidget(self.vel_campo)
        c.corpo.addLayout(vel)

        botoes = QHBoxLayout()
        self.parar_btn = QPushButton('Parar dedos')
        self.parar_btn.setObjectName('parar')
        self.parar_btn.setToolTip('Para os dedos onde estiverem (SetDigitPosnStop).')
        self.parar_btn.clicked.connect(self._parar_dedos)
        botoes.addWidget(self.parar_btn)
        self.copiar_btn = QPushButton('Barras = posição medida')
        self.copiar_btn.setObjectName('discreto')
        self.copiar_btn.setToolTip('Põe nas barras a posição em que a mão está agora, sem '
                                   'mandar nada para ela.')
        self.copiar_btn.clicked.connect(self._copiar_medido)
        botoes.addWidget(self.copiar_btn)
        botoes.addStretch()
        c.corpo.addLayout(botoes)
        return c

    def _cartao_poses(self):
        c = Cartao('Posições e pegadas', 'Cada botão põe as barras na posição e manda para a '
                   'mão; as pegadas de fábrica também ativam a pegada na COVVI.')
        linha = QHBoxLayout()
        self.pose_btns = []
        for nome, pose, id_pegada in POSES:
            b = QPushButton(nome)
            b.setObjectName('secundario')
            b.clicked.connect(lambda _=False, p=pose, i=id_pegada, n=nome:
                              self._aplicar_pose(p, i, n))
            linha.addWidget(b)
            self.pose_btns.append(b)
        c.corpo.addLayout(linha)

        c.corpo.addWidget(rotulo('Pegada da COVVI'))
        linha2 = QHBoxLayout()
        self.pegada_combo = QComboBox()
        for nome, covvi, id_pegada, pose in PEGADAS:
            texto = (f'{id_pegada} · {nome} ({covvi})' if id_pegada is not None
                     else f'gesto · {nome}')
            self.pegada_combo.addItem(texto, (nome, id_pegada, pose))
        linha2.addWidget(self.pegada_combo, 1)
        self.pegada_btn = QPushButton('Aplicar')
        self.pegada_btn.clicked.connect(self._aplicar_pegada)
        linha2.addWidget(self.pegada_btn)
        c.corpo.addLayout(linha2)
        nota = rotulo('Os gestos não existem na COVVI: vão só as posições dos dedos.',
                      'cartaoTexto')
        nota.setWordWrap(True)
        c.corpo.addWidget(nota)
        c.corpo.addStretch()
        return c

    def _cartao_sensores(self):
        c = Cartao('Sensores da mão')
        self.tab = _tabela(['Dedo', 'Posição (°)', 'Contagem ECI', 'Toque (0–255)',
                            'Corrente (0–255)', 'Estado'], len(DEDOS))
        for i, (_c, _f, nome) in enumerate(DEDOS):
            self.tab.setItem(i, 0, QTableWidgetItem(nome))
            for col in range(1, 6):
                self.tab.setItem(i, col, QTableWidgetItem('—'))
        _ajustar_altura(self.tab)
        cab = self.tab.horizontalHeader()
        cab.setSectionResizeMode(QHeaderView.Stretch)
        cab.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        c.corpo.addWidget(self.tab)
        self.info = QLabel('—')
        self.info.setObjectName('cartaoTexto')
        self.info.setWordWrap(True)
        self.info.setTextFormat(Qt.PlainText)
        c.corpo.addWidget(self.info)
        return c

    # ------------------------------------------------------------------
    # Configuração salva
    # ------------------------------------------------------------------

    def carregar_config(self, dados):
        d = dados.get('protese')
        if not isinstance(d, dict):
            return
        ip = d.get('ip')
        # O IP padrão antigo (.105) só fica se o cr10twin não souber de outro.
        if isinstance(ip, str) and ip and not (ip == IP_PADRAO and ip_do_twin()):
            self.ip_edit.setText(ip)
        v = d.get('velocidade')
        if isinstance(v, (int, float)):
            self.vel_campo.setValue(int(max(VEL_MIN, min(VEL_MAX, v))))
        passos = []
        for p in d.get('sequencia') or []:
            try:
                graus = {k: int(round(max(LIMITES_GRAUS[k][0],
                                          min(LIMITES_GRAUS[k][1], float(p['graus'][k])))))
                         for k in CHAVES}
                passos.append({'nome': str(p.get('nome') or f'Mov {len(passos) + 1}'),
                               'graus': graus,
                               'pausa': max(0.0, min(SEQ_PAUSA_MAX_S, float(p.get('pausa', 0))))})
            except (KeyError, TypeError, ValueError, AttributeError):
                continue
        self._seq = passos[:SEQ_MAX_PASSOS]
        r = d.get('repeticoes')
        if isinstance(r, int):
            self.seq_reps.setValue(max(1, min(SEQ_MAX_REPETICOES, r)))
        self._seq_redesenhar()

    def salvar_config(self, dados):
        dados['protese'] = {'ip': self.ip_edit.text().strip(),
                            'velocidade': self.vel_campo.value(),
                            'sequencia': [dict(p, graus=dict(p['graus'])) for p in self._seq],
                            'repeticoes': self.seq_reps.value()}

    @staticmethod
    def _prefixo():
        # Endereço do driver no ROS: fixo, o mesmo do cr10twin.
        return PREFIXO_PADRAO

    def _mao_na_ponta(self):
        f = getattr(self.janela, 'ferramenta_na_ponta', None)
        f = f() if callable(f) else None
        return eh_mao_covvi(f)

    def _na_bancada(self):
        chk = getattr(self, 'bancada_chk', None)
        return chk is not None and chk.isChecked()

    def _pode_conectar(self):
        return self._na_bancada() or self._mao_na_ponta()

    def _alternar_bancada(self, marcado):
        if marcado:
            self._registrar('modo bancada: a mão conecta fora do robô.')
        elif (self.driver.vivo() or self._deve_estar_vivo) and not self._mao_na_ponta():
            self._registrar('modo bancada desmarcado e a mão não é a ferramenta na ponta: '
                            'desligando a mão.')
            self._desconectar()
        self._atualizar_estado()

    def ao_mudar_ferramenta(self, ferramenta):
        """Trocou a ferramenta na ponta: se a mão saiu, desliga a mão (menos na bancada)."""
        if (not eh_mao_covvi(ferramenta) and not self._na_bancada()
                and (self.driver.vivo() or self._deve_estar_vivo)):
            self._registrar('a Mão COVVI deixou de ser a ferramenta na ponta: desligando a mão.')
            self._desconectar()
        self._atualizar_estado()

    # ------------------------------------------------------------------
    # Estado na tela
    # ------------------------------------------------------------------

    def _mostrar(self, texto, tipo='info'):
        if texto:
            self.alerta.mostrar(texto, tipo)
        else:
            self.alerta.esconder()

    def _registrar(self, texto, nivel='INFO'):
        log = getattr(self.janela, 'log', None)
        if callable(log):
            log(f'Prótese: {texto}', nivel)

    def _atualizar_estado(self):
        vivo = self.driver.vivo()
        if self._desligando:
            texto, cor = 'Desconectando…', COR['aviso']
        elif self._timer_reconecta.isActive():
            texto, cor = 'Driver caiu: reconectando…', COR['aviso']
        elif not vivo and not self._deve_estar_vivo and not self._pode_conectar():
            texto, cor = 'A mão não é a ferramenta na ponta', COR['texto_fraco']
        elif not vivo:
            texto, cor = ('Iniciando o driver…', COR['aviso']) if self._deve_estar_vivo \
                else ('Desconectada', COR['texto_fraco'])
        elif not self._eci:
            texto, cor = 'Driver ligado, canal ECI desligado', COR['aviso']
        elif not self._energia:
            texto, cor = 'Canal ECI ligado, sem energia', COR['aviso']
        elif self._conferencia is None:
            texto, cor = 'Energia pedida: conferindo a mão…', COR['aviso']
        elif not all(self._conferencia.values()):
            texto, cor = 'A mão não ligou', COR['perigo']
        else:
            texto, cor = 'Conectada e ligada', COR['sucesso']
        self.chip.definir(texto, cor)
        ocupado = self._desligando or self._timer_reconecta.isActive()
        self.conectar_btn.setText('Desconectar' if (vivo or self._deve_estar_vivo)
                                  else 'Conectar')
        selecionada = self._pode_conectar()
        self.conectar_btn.setEnabled(not self._desligando
                                     and (selecionada or vivo or self._deve_estar_vivo))
        self.conectar_btn.setToolTip('' if selecionada else
                                     f'Escolha "{NOME_MAO_COVVI}" como ferramenta na ponta, na '
                                     'aba Campo do Experimento, ou marque "Mão na bancada" para '
                                     'conectar a mão.')
        self.diag_btn.setEnabled(vivo and not ocupado)
        self.ip_edit.setEnabled(not (vivo or self._deve_estar_vivo or ocupado))
        self.eci_btn.setEnabled(vivo and not ocupado)
        self.eci_btn.setText('Canal ECI: ligado' if self._eci else 'Canal ECI: desligado')
        self.energia_btn.setEnabled(vivo and self._eci and not ocupado)
        self.energia_btn.setText('Energia: ligada' if self._energia else 'Energia: desligada')
        comandos = vivo and self._eci and not ocupado
        self.parar_btn.setEnabled(comandos)
        self._seq_atualizar_botoes()

    # ------------------------------------------------------------------
    # ROS: clientes e leituras da COVVI
    # ------------------------------------------------------------------

    def _carregar_interfaces(self):
        if self._srv is not None:
            return True
        try:
            import covvi_interfaces.msg as m
            import covvi_interfaces.srv as s
        except ImportError:
            self._mostrar(SEM_PACOTES, 'erro')
            return False
        self._srv, self._msg = s, m
        return True

    def _preparar_ros(self):
        """Clientes dos serviços e assinaturas dos tópicos no prefixo atual."""
        prefixo = self._prefixo()
        if self._prefixo_ros == prefixo:
            return
        no = self.janela.ros_node
        for cli in self._clientes.values():
            no.destroy_client(cli)
        for sub in self._assinaturas:
            no.destroy_subscription(sub)
        self._clientes, self._assinaturas = {}, []
        s, m = self._srv, self._msg
        for nome in ('SetCurrentGrip', 'SetDigitPosn', 'SetDigitPosnStop', 'SetHandPowerOn',
                     'SetHandPowerOff', 'SetRealtimeCfg', 'GetEciConnected', 'GetHandConnected',
                     'GetHandPowerOn', 'GetEciPowerOn', 'GetEciError', 'GetHandError',
                     'GetSystemStatus', 'GetEnvironmental', 'GetDigitError'):
            self._clientes[nome] = no.create_client(getattr(s, nome), f'{prefixo}/{nome}')
        for nome in ('DigitPosnAllMsg', 'DigitTouchAllMsg', 'MotorCurrentAllMsg',
                     'DigitStatusAllMsg', 'CurrentGripMsg', 'EnvironmentalMsg',
                     'OrientationMsg'):
            self._assinaturas.append(no.create_subscription(
                getattr(m, nome), f'{prefixo}/{nome}',
                lambda msg, n=nome: self._dados.__setitem__(n, (msg, time.monotonic())), 10))
        self._prefixo_ros = prefixo

    def _cliente(self, nome):
        """O cliente, se o serviço já está pronto no driver; senão None."""
        cli = self._clientes.get(nome)
        return cli if cli is not None and cli.service_is_ready() else None

    def _chamar(self, nome, req, ao_terminar=None):
        cli = self._cliente(nome)
        if cli is None:
            return False
        futuro = cli.call_async(req)
        if ao_terminar is not None:
            futuro.add_done_callback(ao_terminar)
        return True

    # ------------------------------------------------------------------
    # Conexão (gui_hand._connect_real_hand e seguintes)
    # ------------------------------------------------------------------

    def _alternar_conexao(self):
        if self.driver.vivo() or self._deve_estar_vivo:
            self._desconectar()
        else:
            self._conectar()

    def _conectar(self):
        if not self._pode_conectar():
            self._mostrar(f'A ferramenta na ponta não é a "{NOME_MAO_COVVI}". Escolha a mão na '
                          'aba Campo do Experimento, ou marque "Mão na bancada" para testar a '
                          'mão fora do robô.', 'aviso')
            self._atualizar_estado()
            return
        ip = self.ip_edit.text().strip()
        try:
            ipaddress.ip_address(ip)
        except ValueError:
            self._mostrar(f'"{ip}" não é um IP válido. Exemplo: {IP_PADRAO}.', 'erro')
            return
        if not self._carregar_interfaces():
            return
        self._iniciar_driver()

    def _iniciar_driver(self):
        ip = self.ip_edit.text().strip()
        try:
            self.driver.iniciar(ip, self._prefixo())
        except FileNotFoundError:
            self._mostrar('O comando ros2 não foi encontrado: abra a interface pelo comando '
                          'iris.', 'erro')
            return
        self._deve_estar_vivo = True
        self._subindo = True             # até o driver ficar pronto, quem confere é _esperar_pronto
        self._dados.clear()
        self._vigia.start()
        self._pronto_ate = time.monotonic() + PRONTO_LIMITE_S
        self._pronto_proc = self.driver.proc
        self._mostrar(f'Conectando à mão em {ip}… (o driver pode levar até '
                      f'{PRONTO_LIMITE_S:.0f} s para falar com a caixa ECI)', 'info')
        self._registrar(f'iniciando o driver da mão COVVI em {ip}.')
        self._atualizar_estado()
        QTimer.singleShot(PRONTO_CONFERE_MS, self._esperar_pronto)

    def _esperar_pronto(self):
        """Espera o driver escrever LINHA_PRONTO (conectado e com a mão
        energizada), como o cr10twin. Sem isso no prazo, desiste e avisa."""
        if (not self._deve_estar_vivo or self._desligando
                or self.driver.proc is not self._pronto_proc):
            return                       # desconectou ou reconectou durante a espera
        if self.driver.pronto.is_set() or not self.driver.vivo():
            self._driver_subiu()
            return
        falta = self._pronto_ate - time.monotonic()
        if falta > 0:
            self.chip.definir(f'Conectando… ({falta:.0f} s)', COR['aviso'])
            QTimer.singleShot(PRONTO_CONFERE_MS, self._esperar_pronto)
            return
        ip = self.ip_edit.text().strip()
        twin = ip_do_twin()
        dica = (f' O cr10twin neste computador usa o IP {twin}: experimente esse.'
                if twin and twin != ip else
                ' Confira o IP, o cabo de rede e se a caixa ECI está ligada.')
        self._registrar(f'a mão não respondeu em {PRONTO_LIMITE_S:.0f} s no IP {ip}.', 'ERROR')
        falha = (f'A mão não respondeu em {PRONTO_LIMITE_S:.0f} s no IP {ip}: o driver não '
                 'conseguiu falar com a caixa ECI.' + dica)
        self._falha_conexao = falha
        self._desconectar()
        self._mostrar(falha, 'erro')

    def _driver_subiu(self):
        self._subindo = False
        if not self._deve_estar_vivo or self._desligando:
            return
        if not self.driver.vivo():
            motivo = self.driver.motivo()
            self._deve_estar_vivo = False
            self._vigia.stop()
            self._timer_reconecta.stop()
            self.driver.encerrar()
            self._mostrar('O driver da mão não subiu. ' + explicar_falha(motivo), 'erro')
            self._registrar(f'o driver da mão não subiu ({motivo or "sem mensagem"}).',
                            'ERROR')
            self._atualizar_estado()
            return
        janela_salvar = getattr(self.janela, 'salvar_config', None)
        if callable(janela_salvar):
            janela_salvar()                  # guarda o IP que funcionou
        self._ligar_eci()

    def _ligar_eci(self):
        if not self._carregar_interfaces():
            return
        self._preparar_ros()
        self._eci = True
        self._mostrar('Canal ECI ligado; esperando a mão para ligar a energia…', 'info')
        self._atualizar_estado()
        QTimer.singleShot(ESPERA_ENERGIA_MS, self._ligar_energia_auto)

    def _ligar_energia_auto(self, tentativa=0):
        if not self._eci or self._energia or not self.driver.vivo() or self._desligando:
            return
        if self._cliente('SetHandPowerOn') is None:
            if tentativa < TENTATIVAS_ENERGIA:
                QTimer.singleShot(ESPERA_ENERGIA_MS,
                                  lambda: self._ligar_energia_auto(tentativa + 1))
            else:
                self._mostrar('Canal ECI ligado, mas o serviço de energia não apareceu. '
                              'Confira o IP e o driver da mão.', 'aviso')
            return
        self._ligar_energia()

    def _ligar_energia(self):
        if not self._chamar('SetHandPowerOn', self._srv.SetHandPowerOn.Request()):
            self._mostrar('O serviço de energia ainda não está pronto; tente de novo.', 'aviso')
            return
        self._energia = True
        self._conferencia = None
        self._mostrar('Energia pedida à mão; conferindo com a caixa ECI se ela ligou…', 'info')
        self._atualizar_estado()
        QTimer.singleShot(ESPERA_TEMPO_REAL_MS, self._ligar_tempo_real)
        QTimer.singleShot(CONFERE_ENERGIA_MS, self._conferir_mao)

    def _conferir_mao(self):
        """Pergunta à caixa ECI se ela está conectada, se a mão está conectada a
        ela e se a energia da mão ligou (o pedido de energia não diz se deu certo)."""
        if not (self._eci and self._energia and self.driver.vivo()):
            return
        perguntas = ('GetEciConnected', 'GetHandConnected', 'GetHandPowerOn')
        respostas = {}
        trava = threading.Lock()
        avisado = []

        def anotar(nome, valor):
            # As respostas chegam pela thread do ROS: a trava garante um aviso só.
            with trava:
                respostas[nome] = valor
                if len(respostas) == len(perguntas) and not avisado:
                    avisado.append(True)
                    self.conferido.emit(dict(respostas))

        def resposta(nome, futuro):
            try:
                anotar(nome, bool(futuro.result().result))
            except Exception:
                anotar(nome, None)

        def sem_resposta():
            with trava:
                if avisado:
                    return
                avisado.append(True)
                faltam = {n: None for n in perguntas if n not in respostas}
            self.conferido.emit({**respostas, **faltam, 'sem_resposta': True})

        for nome in perguntas:
            req = getattr(self._srv, nome).Request()
            if not self._chamar(nome, req, lambda f, n=nome: resposta(n, f)):
                anotar(nome, None)
        QTimer.singleShot(CONFERE_LIMITE_MS, sem_resposta)

    def _ao_conferir(self, r):
        if not (self._eci and self._energia):
            return
        eci, mao, energia = (r.get('GetEciConnected'), r.get('GetHandConnected'),
                             r.get('GetHandPowerOn'))
        self._conferencia = {'eci': eci is not False, 'mao': mao is not False,
                             'energia': energia is not False}
        if eci is False:
            texto = ('O driver não está conectado à caixa ECI. Confira o IP e o cabo de rede da '
                     'caixa, e se ela está ligada.')
        elif mao is False:
            texto = ('A caixa ECI respondeu, mas diz que a MÃO NÃO ESTÁ CONECTADA a ela: confira '
                     'o cabo entre a mão e a caixa ECI e se a mão tem alimentação/bateria. Por '
                     'isso o LED azul não acende e a mão não obedece.')
        elif energia is False:
            texto = ('A mão está conectada à caixa ECI, mas a ENERGIA NÃO LIGOU. Tente "Energia: '
                     'desligada/ligada" de novo; se continuar, desconecte, desligue e ligue a '
                     'caixa ECI e conecte outra vez.')
        elif None in (eci, mao, energia):
            self._conferencia = {'eci': eci is True, 'mao': mao is True,
                                 'energia': energia is True}
            texto = (f'A caixa ECI não respondeu em {CONFERE_LIMITE_MS // 1000} s se a mão '
                     'ligou: o driver está conectado, mas a caixa ou a mão não estão respondendo. '
                     'Confira os LEDs da mão e da caixa; desconecte, desligue e ligue a caixa '
                     'ECI e conecte de novo.')
        else:
            self._mostrar('Mão conectada e ligada: a caixa ECI confirma (LED azul aceso).', 'ok')
            self._registrar('mão COVVI conectada e ligada (confirmado pela caixa ECI).')
            self._atualizar_estado()
            return
        self._mostrar(texto + f' (Mensagens do driver em {LOG_DRIVER}.)', 'erro')
        self._registrar(f'a mão não ligou: caixa ECI={eci}, mão conectada={mao}, '
                        f'energia={energia}.', 'ERROR')
        self._atualizar_estado()

    def _ligar_tempo_real(self, tentativa=0):
        """Pede ao driver as leituras ao vivo (posição, toque, corrente...)."""
        if not self._eci or not self.driver.vivo():
            return
        if self._cliente('SetRealtimeCfg') is None:
            if tentativa < TENTATIVAS_TEMPO_REAL:
                QTimer.singleShot(500, lambda: self._ligar_tempo_real(tentativa + 1))
            else:
                self._mostrar('O driver não aceitou o pedido de leituras ao vivo: a tabela de '
                              'sensores fica sem dados.', 'aviso')
            return
        req = self._srv.SetRealtimeCfg.Request()
        for campo in TEMPO_REAL:
            setattr(req, campo, True)
        self._chamar('SetRealtimeCfg', req)
        self._tempo_real = True

    def _alternar_eci(self):
        if self._eci:
            if self._energia:
                self._chamar('SetHandPowerOff', self._srv.SetHandPowerOff.Request())
            self._energia = False
            self._eci = False
            self._tempo_real = False
            self._mostrar('Canal ECI desligado e energia cortada.', 'info')
            self._registrar('canal ECI desligado (energia cortada).')
            self._atualizar_estado()
        else:
            self._ligar_eci()

    def _alternar_energia(self):
        if not self._eci:
            self._mostrar('Ligue o canal ECI antes da energia.', 'aviso')
            return
        if self._energia:
            if not self._chamar('SetHandPowerOff', self._srv.SetHandPowerOff.Request()):
                self._mostrar('O serviço de energia não está pronto.', 'aviso')
                return
            self._energia = False
            self._mostrar('Energia da mão desligada.', 'info')
            self._registrar('energia da mão desligada.')
            self._atualizar_estado()
        else:
            self._ligar_energia()

    def _desconectar(self):
        self._seq_parar()
        self._deve_estar_vivo = False
        self._vigia.stop()
        self._timer_reconecta.stop()
        self._timer_envio.stop()
        estava_eci = self._eci
        self._eci = self._energia = self._tempo_real = False
        self._desligando = True
        self._mostrar('Desligando a mão…', 'info')
        self._atualizar_estado()
        threading.Thread(target=self._desligar_em_fundo, args=(estava_eci,), daemon=True,
                         name='covvi-desligar').start()

    def _desligar_em_fundo(self, estava_eci):
        if estava_eci:
            self._desligar_energia_esperando(DESLIGAR_ESPERA_S)
        self.driver.encerrar()
        for falta in range(RESET_CAIXA_S, 0, -1):
            if not getattr(self, '_falha_conexao', None):
                self.mensagem.emit(f'Esperando a caixa ECI liberar a conexão: {falta} s…',
                                   'info')
            time.sleep(1.0)
        self.desligou.emit()

    def _terminou_de_desligar(self):
        self._desligando = False
        self._dados.clear()
        falha, self._falha_conexao = getattr(self, '_falha_conexao', None), None
        if falha:
            self._mostrar(falha, 'erro')
            self._atualizar_estado()
            return
        self._mostrar('Mão desconectada (LED apagado).', 'info')
        self._registrar('mão COVVI desconectada.')
        self._atualizar_estado()

    def _desligar_energia_esperando(self, limite_s):
        """Corta a energia e ESPERA a resposta (com limite): sem esperar, o
        driver pode ser encerrado antes de o comando sair e a mão fica ligada."""
        cli = self._cliente('SetHandPowerOff')
        if cli is None or self._srv is None:
            return False
        try:
            futuro = cli.call_async(self._srv.SetHandPowerOff.Request())
        except Exception:
            return False
        fim = time.monotonic() + limite_s
        while time.monotonic() < fim:
            if futuro.done():
                return True
            time.sleep(0.02)
        return False

    def _vigiar(self):
        if not self._deve_estar_vivo or self._desligando or getattr(self, '_subindo', False):
            return
        if self.driver.proc is not None and not self.driver.vivo():
            self._driver_caiu()

    def _driver_caiu(self):
        self._seq_parar()
        ultima = self.driver.motivo()
        self.driver.proc = None
        self._vigia.stop()
        self._eci = self._energia = self._tempo_real = False
        self._timer_reconecta.start(RECONECTA_MS)
        self._mostrar(f'O driver da mão caiu{f" ({ultima})" if ultima else ""}. Tentando de '
                      f'novo em {RECONECTA_MS // 1000} s (a caixa ECI precisa desse tempo para '
                      'soltar a conexão).', 'aviso')
        self._registrar(f'o driver da mão caiu ({ultima or "sem mensagem"}); reconectando.',
                        'WARN')
        self._atualizar_estado()

    def _reconectar(self):
        if self._deve_estar_vivo and not self._desligando:
            if not self._pode_conectar():
                self._deve_estar_vivo = False
                self._atualizar_estado()
                return
            self._iniciar_driver()

    def ao_fechar(self):
        """A interface está fechando: corta a energia e encerra o driver."""
        self._seq_parar()
        self._deve_estar_vivo = False
        self._vigia.stop()
        self._timer_reconecta.stop()
        self._timer_envio.stop()
        if self.driver.vivo():
            if self._eci:
                self._desligar_energia_esperando(2.0)
            self.driver.encerrar()
        self._eci = self._energia = False

    def _encerrar_no_fim(self):
        # Rede de segurança se o programa sair sem fechar a janela.
        try:
            self.driver.encerrar()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Dedos, posições e pegadas
    # ------------------------------------------------------------------

    def _graus_das_barras(self):
        return {k: float(self.campos[k].value()) for k in CHAVES}

    def _dedos_mudaram(self, *_):
        if not self._suprimir and self._eci:
            self._timer_envio.start(ESPERA_ENVIO_MS)

    def _enviar_posicao(self):
        if not self._eci or self._srv is None:
            return
        graus = self._graus_das_barras()
        req = self._srv.SetDigitPosn.Request()
        req.speed = self._msg.Speed()
        req.speed.value = max(VEL_MIN, min(VEL_MAX, int(self.vel_campo.value())))
        for chave, campo, _nome in DEDOS:
            setattr(req, campo, graus_para_eci(chave, graus[chave]))
        if not self._chamar('SetDigitPosn', req):
            self._mostrar('A mão ainda não está pronta para receber posições.', 'aviso')

    def _por_nas_barras(self, pose):
        self._suprimir = True
        try:
            for k in CHAVES:
                lo, hi = LIMITES_GRAUS[k]
                self.campos[k].setValue(int(round(max(lo, min(hi, pose.get(k, 0))))))
        finally:
            self._suprimir = False

    def _aplicar_pose(self, pose, id_pegada, nome):
        """Como o _apply_hand_preset do cr10twin: barras na pose, posição para a
        mão e, se houver, a pegada de fábrica correspondente."""
        self._por_nas_barras(pose)
        if not self._eci:
            self._mostrar(f'{nome}: barras ajustadas. Conecte a mão para ela se mexer.',
                          'info')
            return
        self._timer_envio.start(ESPERA_ENVIO_MS)
        if id_pegada is not None:
            self._enviar_pegada(id_pegada)
        self._mostrar(f'{nome} enviado para a mão'
                      + (f' (pegada {NOME_PEGADA.get(id_pegada, id_pegada)}).'
                         if id_pegada is not None else '.'), 'ok')

    def _aplicar_pegada(self):
        nome, id_pegada, pose = self.pegada_combo.currentData()
        self._aplicar_pose(pose, id_pegada, nome)

    def _enviar_pegada(self, id_pegada):
        req = self._srv.SetCurrentGrip.Request()
        req.grip_id = self._msg.CurrentGripID()
        req.grip_id.value = int(id_pegada)
        if not self._chamar('SetCurrentGrip', req):
            self._mostrar('O serviço de pegadas da mão ainda não está pronto.', 'aviso')

    def _parar_dedos(self):
        rodava = self._seq_rodando
        self._seq_parar()
        self._timer_envio.stop()
        if self._srv is None or not self._chamar('SetDigitPosnStop',
                                                 self._srv.SetDigitPosnStop.Request()):
            self._mostrar('A mão não respondeu ao Parar (o serviço não está pronto).', 'erro')
            return
        self._mostrar('Sequência parada; dedos parados.' if rodava else 'Dedos parados.', 'ok')

    def _copiar_medido(self):
        leitura = self._leitura('DigitPosnAllMsg')
        if leitura is None:
            self._mostrar('Sem leitura da posição da mão.', 'aviso')
            return
        self._por_nas_barras({k: eci_para_graus(k, getattr(leitura, f'{c}_pos'))
                              for k, c, _n in DEDOS})

    # ------------------------------------------------------------------
    # Diagnóstico da mão
    # ------------------------------------------------------------------

    def _diagnosticar(self):
        """Faz ao driver todas as perguntas de estado da caixa ECI e da mão, ao
        mesmo tempo, e mostra as respostas (ou "sem resposta" depois de 6 s)."""
        if not self.driver.vivo() or self._srv is None:
            self._mostrar('Conecte a mão (o driver) para fazer o diagnóstico.', 'aviso')
            return
        self._preparar_ros()
        perguntas = [(n, None) for n, _t, _b in DIAGNOSTICO_SIM_NAO]
        perguntas += [('GetSystemStatus', None), ('GetEnvironmental', None)]
        perguntas += [('GetDigitError', i) for i in range(len(DEDOS))]
        respostas = {}
        trava = threading.Lock()
        avisado = []

        def anotar(chave, valor):
            with trava:
                respostas[chave] = valor
                if len(respostas) == len(perguntas) and not avisado:
                    avisado.append(True)
                    self.diagnosticado.emit(dict(respostas))

        def resposta(chave, futuro):
            try:
                anotar(chave, futuro.result().result)
            except Exception as e:
                anotar(chave, e)

        def no_limite():
            with trava:
                if avisado:
                    return
                avisado.append(True)
                tudo = {k: respostas.get(k) for k in perguntas}
            self.diagnosticado.emit(tudo)

        for chave in perguntas:
            nome, dedo = chave
            req = getattr(self._srv, nome).Request()
            if dedo is not None:
                req.digit = self._msg.Digit()
                req.digit.value = dedo
            if not self._chamar(nome, req, lambda f, k=chave: resposta(k, f)):
                anotar(chave, 'serviço indisponível')
        self.diag_txt.setText('Perguntando à caixa ECI e à mão…')
        self.diag_txt.show()
        self.diag_btn.setEnabled(False)
        QTimer.singleShot(DIAGNOSTICO_LIMITE_MS, no_limite)

    def _ao_diagnosticar(self, r):
        linhas = []

        def texto_de(valor):
            if valor is None:
                return f'sem resposta em {DIAGNOSTICO_LIMITE_MS // 1000} s'
            if isinstance(valor, (str, Exception)):
                return f'não deu para perguntar ({valor})'
            return None

        problemas = 0
        for nome, pergunta, bom in DIAGNOSTICO_SIM_NAO:
            v = r.get((nome, None))
            falha = texto_de(v)
            if falha:
                linhas.append(f'?  {pergunta}: {falha}')
                problemas += 1
                continue
            v = bool(v)
            ok = v == bom
            problemas += not ok
            linhas.append(f'{"✓" if ok else "✗"}  {pergunta}: {"sim" if v else "não"}')
        st = r.get(('GetSystemStatus', None))
        falha = texto_de(st)
        if falha:
            linhas.append(f'?  Estado do sistema: {falha}')
        else:
            ligadas = [t for c, t in FALHAS_SISTEMA if getattr(st, c, False)]
            problemas += bool(ligadas)
            linhas.append(('✗  Estado do sistema: ' + ', '.join(ligadas)) if ligadas
                          else '✓  Estado do sistema: sem falhas')
        amb = r.get(('GetEnvironmental', None))
        falha = texto_de(amb)
        linhas.append(f'?  Bateria e temperatura: {falha}' if falha else
                      f'·  Bateria {amb.battery_voltage} mV · temperatura {amb.temperature} °C · '
                      f'umidade {amb.humidity}%')
        dedos = []
        for i, (_c, _f, nome) in enumerate(DEDOS):
            e = r.get(('GetDigitError', i))
            falha = texto_de(e)
            if falha:
                dedos.append(f'{nome}: {falha}')
                continue
            erros = [t for c, t in FALHAS_DEDO if getattr(e, c, False)]
            if erros:
                problemas += 1
                dedos.append(f'{nome}: erro de {", ".join(erros)}')
        linhas.append(('✗  Dedos: ' + '; '.join(dedos)) if dedos else '✓  Dedos: sem erros')
        texto = '\n'.join(linhas)
        self.diag_txt.setText(texto)
        self.diag_txt.show()
        self._registrar('diagnóstico da mão:\n' + texto, 'WARN' if problemas else 'INFO')
        self._atualizar_estado()

    # ------------------------------------------------------------------
    # Sequência de movimentos
    # ------------------------------------------------------------------

    def _cartao_sequencia(self):
        c = Cartao('Sequência de movimentos',
                   'Ponha a mão na posição (pelas barras, pelos botões ou por "Barras = posição '
                   'medida") e clique em Gravar posição; repita para cada movimento. Rodar leva '
                   'a mão de um a outro, na ordem: espera ela chegar em cada posição (até '
                   f'{SEQ_LIMITE_S:.0f} s, se um dedo estiver segurando algo) e depois a pausa '
                   'da linha. Nome e pausa se editam com dois cliques na tabela.')
        self.seq_tab = _tabela(['Nome'] + [d[2].replace('Rotação do polegar', 'Rotação')
                                           for d in DEDOS] + ['Pausa (s)'], 0)
        self.seq_tab.setSelectionMode(QAbstractItemView.SingleSelection)
        self.seq_tab.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.seq_tab.setFocusPolicy(Qt.StrongFocus)
        self.seq_tab.setEditTriggers(QAbstractItemView.DoubleClicked
                                     | QAbstractItemView.EditKeyPressed)
        cab = self.seq_tab.horizontalHeader()
        cab.setSectionResizeMode(QHeaderView.Stretch)
        cab.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.seq_tab.itemChanged.connect(self._seq_editou)
        self.seq_tab.itemSelectionChanged.connect(self._seq_atualizar_botoes)
        c.corpo.addWidget(self.seq_tab)
        self.seq_vazia = rotulo('Nenhuma posição gravada.', 'cartaoTexto')
        c.corpo.addWidget(self.seq_vazia)

        linha = QHBoxLayout()
        self.seq_gravar_btn = QPushButton('Gravar posição')
        self.seq_gravar_btn.setToolTip('Grava a posição das barras como o próximo movimento.')
        self.seq_gravar_btn.clicked.connect(self._seq_gravar)
        linha.addWidget(self.seq_gravar_btn)
        self.seq_regravar_btn = QPushButton('Regravar')
        self.seq_regravar_btn.setToolTip('Troca a posição da linha escolhida pela das barras.')
        self.seq_ir_btn = QPushButton('Ir para')
        self.seq_ir_btn.setToolTip('Leva a mão (e as barras) para a posição da linha escolhida.')
        self.seq_subir_btn = QPushButton('Subir')
        self.seq_descer_btn = QPushButton('Descer')
        self.seq_apagar_btn = QPushButton('Apagar')
        self.seq_limpar_btn = QPushButton('Apagar tudo')
        for b, f in ((self.seq_regravar_btn, self._seq_regravar), (self.seq_ir_btn, self._seq_ir_para),
                     (self.seq_subir_btn, lambda: self._seq_mover(-1)),
                     (self.seq_descer_btn, lambda: self._seq_mover(1)),
                     (self.seq_apagar_btn, self._seq_apagar),
                     (self.seq_limpar_btn, self._seq_limpar)):
            b.setObjectName('discreto' if b in (self.seq_apagar_btn, self.seq_limpar_btn)
                            else 'secundario')
            b.clicked.connect(f)
            linha.addWidget(b)
        linha.addStretch()
        c.corpo.addLayout(linha)

        linha2 = QHBoxLayout()
        linha2.addWidget(rotulo('Repetições'))
        self.seq_reps = QSpinBox()
        self.seq_reps.setRange(1, SEQ_MAX_REPETICOES)
        self.seq_reps.setValue(1)
        linha2.addWidget(self.seq_reps)
        self.seq_rodar_btn = QPushButton('Rodar sequência')
        self.seq_rodar_btn.clicked.connect(self._seq_rodar)
        linha2.addWidget(self.seq_rodar_btn)
        self.seq_parar_btn = QPushButton('Parar sequência')
        self.seq_parar_btn.setObjectName('parar')
        self.seq_parar_btn.setToolTip('Para a sequência e os dedos onde estiverem.')
        self.seq_parar_btn.clicked.connect(self._parar_dedos)
        linha2.addWidget(self.seq_parar_btn)
        self.seq_progresso = rotulo('', 'cartaoTexto')
        linha2.addWidget(self.seq_progresso, 1)
        c.corpo.addLayout(linha2)

        self._seq_timer = QTimer(self)
        self._seq_timer.setInterval(SEQ_TICK_MS)
        self._seq_timer.timeout.connect(self._seq_tick)
        self._seq_redesenhar()
        return c

    def _seq_redesenhar(self, selecionar=None):
        self._seq_montando = True
        try:
            self.seq_tab.setRowCount(len(self._seq))
            for i, p in enumerate(self._seq):
                valores = [p['nome']] + [str(p['graus'][k]) for k in CHAVES] + \
                    [f'{p["pausa"]:.1f}'.replace('.', ',')]
                for col, v in enumerate(valores):
                    item = QTableWidgetItem(v)
                    if 0 < col < len(valores) - 1:
                        item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                    self.seq_tab.setItem(i, col, item)
            _ajustar_altura(self.seq_tab)
            if selecionar is not None and 0 <= selecionar < len(self._seq):
                self.seq_tab.selectRow(selecionar)
        finally:
            self._seq_montando = False
        self.seq_tab.setVisible(bool(self._seq))
        self.seq_vazia.setVisible(not self._seq)
        self._seq_atualizar_botoes()

    def _seq_linha(self):
        linhas = self.seq_tab.selectionModel().selectedRows()
        return linhas[0].row() if linhas else None

    def _seq_atualizar_botoes(self):
        if not hasattr(self, 'seq_rodar_btn'):
            return
        rodando = self._seq_rodando
        linha = self._seq_linha()
        conectada = self.driver.vivo() and self._eci and not self._desligando
        self.seq_gravar_btn.setEnabled(not rodando and len(self._seq) < SEQ_MAX_PASSOS)
        self.seq_regravar_btn.setEnabled(not rodando and linha is not None)
        self.seq_ir_btn.setEnabled(not rodando and linha is not None)
        self.seq_subir_btn.setEnabled(not rodando and bool(linha))
        self.seq_descer_btn.setEnabled(not rodando and linha is not None
                                       and linha < len(self._seq) - 1)
        self.seq_apagar_btn.setEnabled(not rodando and linha is not None)
        self.seq_limpar_btn.setEnabled(not rodando and bool(self._seq))
        self.seq_rodar_btn.setEnabled(not rodando and conectada and bool(self._seq))
        self.seq_rodar_btn.setToolTip('' if conectada else 'Conecte a mão para rodar.')
        self.seq_parar_btn.setEnabled(rodando)
        self.seq_reps.setEnabled(not rodando)
        # Enquanto roda, nada mais mexe nos dedos (só a velocidade e os Parar).
        for w in (list(self.barras.values()) + list(self.campos.values()) + self.pose_btns
                  + [self.pegada_btn, self.copiar_btn]):
            w.setEnabled(not rodando)

    def _seq_salvar(self):
        salvar = getattr(self.janela, 'salvar_config', None)
        if callable(salvar):
            salvar()

    def _seq_proximo_nome(self):
        usados = {p['nome'] for p in self._seq}
        n = len(self._seq) + 1
        while f'Mov {n}' in usados:
            n += 1
        return f'Mov {n}'

    def _seq_gravar(self):
        if len(self._seq) >= SEQ_MAX_PASSOS:
            return
        nome = self._seq_proximo_nome()
        self._seq.append({'nome': nome,
                          'graus': {k: int(v) for k, v in self._graus_das_barras().items()},
                          'pausa': SEQ_PAUSA_PADRAO_S})
        self._seq_redesenhar(selecionar=len(self._seq) - 1)
        self._seq_salvar()
        self._mostrar(f'{nome} gravado.', 'ok')

    def _seq_regravar(self):
        i = self._seq_linha()
        if i is None:
            return
        self._seq[i]['graus'] = {k: int(v) for k, v in self._graus_das_barras().items()}
        self._seq_redesenhar(selecionar=i)
        self._seq_salvar()
        self._mostrar(f'{self._seq[i]["nome"]} regravado com a posição das barras.', 'ok')

    def _seq_ir_para(self):
        i = self._seq_linha()
        if i is not None:
            self._aplicar_pose(self._seq[i]['graus'], None, self._seq[i]['nome'])

    def _seq_mover(self, delta):
        i = self._seq_linha()
        if i is None or not 0 <= i + delta < len(self._seq):
            return
        self._seq[i], self._seq[i + delta] = self._seq[i + delta], self._seq[i]
        self._seq_redesenhar(selecionar=i + delta)
        self._seq_salvar()

    def _seq_apagar(self):
        i = self._seq_linha()
        if i is None:
            return
        nome = self._seq.pop(i)['nome']
        self._seq_redesenhar(selecionar=min(i, len(self._seq) - 1))
        self._seq_salvar()
        self._mostrar(f'{nome} apagado.', 'info')

    def _seq_limpar(self):
        if not self._seq:
            return
        from PyQt5.QtWidgets import QMessageBox
        if QMessageBox.question(self, 'Apagar a sequência',
                                f'Apagar as {len(self._seq)} posições gravadas?') \
                != QMessageBox.Yes:
            return
        self._seq = []
        self._seq_redesenhar()
        self._seq_salvar()

    def _seq_editou(self, item):
        if self._seq_montando:
            return
        i, col = item.row(), item.column()
        if not 0 <= i < len(self._seq):
            return
        if col == 0:
            nome = item.text().strip()
            if nome:
                self._seq[i]['nome'] = nome
        elif col == len(CHAVES) + 1:
            try:
                self._seq[i]['pausa'] = max(0.0, min(SEQ_PAUSA_MAX_S,
                                                     float(item.text().replace(',', '.'))))
            except ValueError:
                self._mostrar('Pausa em segundos, por exemplo 0,5.', 'aviso')
        else:
            return
        self._seq_redesenhar(selecionar=i)
        self._seq_salvar()

    def _seq_rodar(self):
        if self._seq_rodando or not self._seq:
            return
        if not (self.driver.vivo() and self._eci):
            self._mostrar('Conecte a mão para rodar a sequência.', 'aviso')
            return
        self._seq_rodando = True
        self._seq_reps_total = self.seq_reps.value()
        self._seq_rep = 1
        self._seq_nao_chegou = []
        self._registrar(f'sequência de {len(self._seq)} posições, '
                        f'{self._seq_reps_total}x, iniciada.')
        self._seq_atualizar_botoes()
        self._seq_ir(0)
        self._seq_timer.start()

    def _seq_tempo_estimado(self, de, para):
        """Sem leitura da posição: quanto esperar pelo movimento (a mão fecha
        inteira em menos de 1 s a 100%; mais devagar na proporção)."""
        maior = max(abs(para[k] - de.get(k, 0)) / (LIMITES_GRAUS[k][1] or 1) for k in CHAVES)
        vel = max(VEL_MIN, min(VEL_MAX, self.vel_campo.value()))
        return 0.3 + maior * (100.0 / vel) * 0.8

    def _seq_ir(self, i):
        self._seq_i = i
        passo = self._seq[i]
        antes = self._graus_das_barras()
        self._por_nas_barras(passo['graus'])
        self._timer_envio.stop()
        self._enviar_posicao()
        self._seq_fase = 'indo'
        self._seq_t0 = time.monotonic()
        self._seq_estimado = self._seq_tempo_estimado(antes, passo['graus'])
        self._seq_limite = max(SEQ_LIMITE_S, 2.0 * self._seq_estimado)
        self._seq_montando = True
        self.seq_tab.selectRow(i)
        self._seq_montando = False
        self._seq_mostrar_progresso()

    def _seq_mostrar_progresso(self):
        p = self._seq[self._seq_i]
        txt = f'{p["nome"]} ({self._seq_i + 1} de {len(self._seq)})'
        if self._seq_reps_total > 1:
            txt += f' · repetição {self._seq_rep} de {self._seq_reps_total}'
        self.seq_progresso.setText(txt + (' · pausa' if self._seq_fase == 'pausa' else ''))

    def _seq_chegou(self):
        """True/False pela posição medida; None se não há leitura."""
        posn = self._leitura('DigitPosnAllMsg')
        if posn is None:
            return None
        alvo = self._seq[self._seq_i]['graus']
        return all(abs(eci_para_graus(k, getattr(posn, f'{c}_pos')) - alvo[k]) <= SEQ_TOL_GRAUS
                   for k, c, _n in DEDOS)

    def _seq_tick(self):
        if not self._seq_rodando:
            return
        if not (self.driver.vivo() and self._eci):
            self._seq_parar('A sequência parou: a mão foi desconectada.', 'aviso')
            return
        agora = time.monotonic()
        if self._seq_fase == 'indo':
            dt = agora - self._seq_t0
            chegou = self._seq_chegou()
            if chegou or (chegou is None and dt >= self._seq_estimado) or dt >= self._seq_limite:
                if chegou is False:
                    self._seq_nao_chegou.append(self._seq[self._seq_i]['nome'])
                self._seq_fase = 'pausa'
                self._seq_fim_pausa = agora + self._seq[self._seq_i]['pausa']
                self._seq_mostrar_progresso()
        elif agora >= self._seq_fim_pausa:
            proximo = self._seq_i + 1
            if proximo >= len(self._seq):
                if self._seq_rep >= self._seq_reps_total:
                    self._seq_terminou()
                    return
                self._seq_rep += 1
                proximo = 0
            self._seq_ir(proximo)

    def _seq_terminou(self):
        faltou = sorted(set(self._seq_nao_chegou))
        self._seq_parar(
            'Sequência concluída.' + (
                f' Não chegou exatamente em: {", ".join(faltou)} (passou para o próximo depois '
                f'de {SEQ_LIMITE_S:.0f} s; pode ser um dedo segurando algo).' if faltou else ''),
            'aviso' if faltou else 'ok')

    def _seq_parar(self, texto=None, tipo='info'):
        if not getattr(self, '_seq_rodando', False):
            return
        self._seq_rodando = False
        self._seq_timer.stop()
        self.seq_progresso.setText('')
        self._registrar(texto or 'sequência interrompida.')
        if texto:
            self._mostrar(texto, tipo)
        self._seq_atualizar_botoes()

    # ------------------------------------------------------------------
    # Sensores
    # ------------------------------------------------------------------

    def _leitura(self, nome):
        d = self._dados.get(nome)
        if d is None or time.monotonic() - d[1] > LEITURA_VELHA_S:
            return None
        return d[0]

    def _celula(self, linha, coluna, texto):
        item = self.tab.item(linha, coluna)
        if item.text() != texto:
            item.setText(texto)

    def _atualizar_sensores(self):
        if not self.isVisible() and not self._dados:
            return
        posn = self._leitura('DigitPosnAllMsg')
        toque = self._leitura('DigitTouchAllMsg')
        corrente = self._leitura('MotorCurrentAllMsg')
        estado = self._leitura('DigitStatusAllMsg')
        for i, (chave, campo, _nome) in enumerate(DEDOS):
            if posn is not None:
                bruto = getattr(posn, f'{campo}_pos')
                graus = eci_para_graus(chave, bruto)
                self._celula(i, 1, f'{graus:.0f}')
                self._celula(i, 2, str(bruto))
                self.medidos[chave].setText(f'medido {graus:.0f}°')
            else:
                self._celula(i, 1, '—')
                self._celula(i, 2, '—')
                self.medidos[chave].setText('medido —')
            self._celula(i, 3, str(getattr(toque, f'{campo}_touch'))
                         if toque is not None and chave != 'Rotate' else '—')
            self._celula(i, 4, str(getattr(corrente, f'{campo}_current'))
                         if corrente is not None and chave != 'Rotate' else '—')
            self._celula(i, 5, estado_do_dedo(estado, campo) if estado is not None else '—')

        partes = []
        pegada = self._leitura('CurrentGripMsg')
        if pegada is not None:
            gid = int(pegada.grip_id.value)
            partes.append(f'Pegada atual: {NOME_PEGADA.get(gid, gid)}')
        amb = self._leitura('EnvironmentalMsg')
        if amb is not None:
            partes.append(f'Temperatura {amb.temperature} °C · umidade {amb.humidity}% · '
                          f'bateria {amb.battery_voltage} mV')
        ori = self._leitura('OrientationMsg')
        if ori is not None:
            partes.append(f'Orientação x {ori.x} · y {ori.y} · z {ori.z}')
        if not partes and posn is None:
            partes.append('Sem leituras da mão.' if not self.driver.vivo()
                          else 'Esperando as leituras da mão…')
        texto = '\n'.join(partes)
        if self.info.text() != texto:
            self.info.setText(texto)
