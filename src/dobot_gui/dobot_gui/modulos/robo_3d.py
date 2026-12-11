"""Módulo Robô 3D: modelo do CR10A espelhando a posição real do robô e, com o
botão "Comandar o real pelo 3D", um robô-alvo translúcido para mover o robô até ele.

Segurança (de propósito, em camadas):
  * mexer no alvo (arrastando no 3D ou digitando) NUNCA manda nada ao robô: só
    muda o desenho;
  * a cada mudança, o caminho do robô até o alvo é conferido aqui com o mesmo
    verificador do servidor (seguranca.VerificadorCampo, com a ferramenta na
    ponta) e o alvo fica verde, vermelho (com o motivo) ou amarelo (conferindo);
  * "Mover o robô até o alvo" só fica ativo com o alvo verde, verificado a partir
    da posição em que o robô está agora, com o robô parado e liberado pela janela
    e a velocidade até VELOCIDADE_MAX_3D;
  * antes de mover, pede confirmação (de onde, para onde, velocidade); o servidor
    confere tudo de novo antes de mandar o MovJ; Parar e EMERGÊNCIA continuam
    valendo durante o movimento.
"""
import threading
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
import os

from PyQt5.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QProgressBar,
    QPushButton,
    QSpinBox,
)

from .. import ferramenta_3d
from ..constantes import JOINT_MAX, JOINT_MIN, JOINT_NAMES
from ..robot_view import RobotView
from ..campo import eh_referencia
from ..seguranca import (LIMITES_JUNTA, PONTOS_PATH, TOLERANCIA_MM, VerificadorCampo,
                         altura_da_mesa, eh_celula, ler_pontos, medidas_da_ferramenta,
                         modelo_robo)
from ..torque import JUNTAS_TORQUE, MARGEM, ModeloTorque
from ..tema import COR, make_icon
from ..widgets import Cartao, rotulo
from .base import Modulo
from .estabilidade import ler_calibracao

# Velocidade máxima aceita para mover pelo 3D (%), abaixo do limite geral: o
# alvo é escolhido no olho, então o movimento vai devagar.
VELOCIDADE_MAX_3D = 30
# Espera depois da última mudança do alvo antes de conferir o caminho (ms).
ESPERA_VERIFICAR_MS = 350
FLUXO_MUDO_S = 1.0           # sem o tópico de estado por mais que isso, o desenho segue a leitura da janela
# Se o robô andar mais que isto (graus) depois da verificação, ela é refeita.
TOLERANCIA_POSICAO_GRAUS = 0.5
# Acima disto (graus, na junta que mais muda), a confirmação avisa.
MOVIMENTO_GRANDE_GRAUS = 90.0
# Simular torque: escala das barras (N·m) e velocidade inicial do cálculo (%).
TORQUE_ESCALA_NM = 250
VELOCIDADE_SIMULAR = 30


class Robo3D(Modulo):
    NOME = 'Robô 3D'
    ICONE = 'cube'
    DESCRICAO = ('Modelo 3D do CR10A espelhando a posição real do robô; com "Comandar o '
                 'real pelo 3D", move o robô até um alvo escolhido no próprio 3D.')

    caminho_verificado = pyqtSignal(bool, str, object)
    movimento_terminou = pyqtSignal()
    estado_recebido = pyqtSignal(object)   # ângulos do tópico de estado (vem da thread do ROS)

    def construir(self):
        self._real = None                 # última posição lida do robô (graus)
        self._verificado = None           # (alvo, posição do robô, seguro, mensagem)
        self._mov_habilitado = False
        self._movendo = False
        self._verificador = None          # (chave da ferramenta, VerificadorCampo)
        self._trava_verificador = threading.Lock()
        self.caminho_verificado.connect(self._ao_verificar)
        self.movimento_terminou.connect(self._ao_terminar_movimento)
        # O desenho segue o tópico de estado (~30 por segundo), não a leitura da janela
        # (a cada 0,4 s): é isso que deixa o movimento liso. A leitura da janela só move
        # o desenho se o tópico ficar mudo.
        self._ultimo_fluxo = 0.0
        self.estado_recebido.connect(self._ao_receber_estado)
        assinar = getattr(self.janela.ros_node, 'assinar_estado', None)
        if callable(assinar):
            assinar(lambda msg: self.estado_recebido.emit(list(msg.angulo_graus)))
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(ESPERA_VERIFICAR_MS)
        self._timer.timeout.connect(self._verificar)

        linha = QHBoxLayout()
        linha.setSpacing(16)

        cartao = Cartao(texto='Arraste para girar, use a roda para aproximar e o botão '
                              'direito para mover a vista.')
        topo = QHBoxLayout()
        topo.setSpacing(12)
        # O que desenhar no flange: a ferramenta na ponta (aba Campo do Experimento).
        self._ferramenta = self.janela.ferramenta_na_ponta()
        self.mostrar_sensor = QCheckBox('Mostrar a ferramenta no flange')
        self.mostrar_sensor.setChecked(True)
        self.mostrar_sensor.toggled.connect(self._alternar_sensor)
        self.mostrar_sensor.setVisible(bool(ferramenta_3d.pecas(self._ferramenta)))
        topo.addWidget(self.mostrar_sensor)
        self.mostrar_campo = QCheckBox('Mostrar o campo de trabalho')
        self.mostrar_campo.setChecked(True)
        self.mostrar_campo.setToolTip('O campo calculado pela base: o que vale na segurança '
                                      '(aba Gerenciamento → Campo de Trabalho).')
        self.mostrar_campo.toggled.connect(lambda _v: self._carregar_campo(forcar=True))
        topo.addWidget(self.mostrar_campo)
        topo.addStretch(1)
        self.simular = QPushButton()
        self.simular.setCheckable(True)
        self.simular.setObjectName('secundario')
        self.simular.setCursor(Qt.PointingHandCursor)
        self.simular.setToolTip('Arraste o robô-alvo dentro do campo e veja o torque de cada '
                                'junta. Nada se move.')
        self.simular.toggled.connect(self._alternar_simular)
        topo.addWidget(self.simular)
        # Botão que abre o comando pelo 3D (fica apertado enquanto comanda).
        self.comandar = QPushButton()
        self.comandar.setCheckable(True)
        self.comandar.setCursor(Qt.PointingHandCursor)
        self.comandar.setToolTip('Mostra um robô-alvo translúcido. Mexer nele não move nada: '
                                 f'o {self._robo()} só se mexe em "Mover o {self._robo()} até '
                                 'o alvo".')
        self.comandar.toggled.connect(self._alternar_comando)
        topo.addWidget(self.comandar)
        cartao.corpo.addLayout(topo)
        self.robot_view = RobotView(ferramenta=self._ferramenta)
        self.robot_view.setMinimumHeight(460)
        self.robot_view.ao_mudar_alvo.connect(self._alvo_mudou_no_3d)
        self.robot_view.ao_pegar_ponta = self._pegou_a_ponta
        self.robot_view.limites_por_junta = LIMITES_JUNTA     # ex.: J3 ±160°
        self._campo_marca = None
        cartao.corpo.addWidget(self.robot_view, 1)
        linha.addWidget(cartao, 1)
        self.cartao_comando = self._montar_comando()
        self.cartao_comando.hide()          # aparece no botão "Comandar o real pelo 3D"
        linha.addWidget(self.cartao_comando)
        self.cartao_torque = self._montar_torque()
        self.cartao_torque.hide()           # aparece no botão "Simular torque"
        linha.addWidget(self.cartao_torque)
        self._mod_torque = None
        self._sim_fora = 0.0
        self._cmd_fora = float('inf')
        self._sim_q = None
        # O painel de torque é redesenhado no máximo a cada 50 ms: as barras se
        # repintam na hora a cada valor e atrasariam o arrasto do robô-alvo.
        self._sim_painel = QTimer(self)
        self._sim_painel.setSingleShot(True)
        self._sim_painel.setInterval(50)
        self._sim_painel.timeout.connect(self._sim_mostrar)
        self._texto_comandar()
        self._texto_simular()
        self.layout_modulo.addLayout(linha, 1)
        velocidade = getattr(self.janela, 'speed_slider', None)
        if velocidade is not None and hasattr(velocidade, 'valueChanged'):
            velocidade.valueChanged.connect(lambda _v: self._atualizar_painel())
        self._atualizar_painel()

    def _robo(self):
        return 'gêmeo' if getattr(self.janela, 'sim_mode', False) is True else 'robô'

    def _montar_comando(self):
        c = Cartao('Comandar pelo 3D',
                   'Mexa no robô-alvo (arraste uma peça dele) ou digite os ângulos. '
                   'Nada se move até "Mover até o alvo".')
        c.setFixedWidth(300)

        grade = QGridLayout()
        grade.setHorizontalSpacing(8)
        grade.setVerticalSpacing(4)
        self.spins = []
        for i, nome in enumerate(JOINT_NAMES):
            grade.addWidget(rotulo(nome), i, 0)
            s = QDoubleSpinBox()
            s.setRange(JOINT_MIN, JOINT_MAX)
            s.setDecimals(1)
            s.setSingleStep(1.0)
            s.setSuffix(' °')
            s.setKeyboardTracking(False)
            s.valueChanged.connect(self._alvo_mudou_nos_campos)
            grade.addWidget(s, i, 1)
            self.spins.append(s)
        c.corpo.addLayout(grade)

        atalhos = QHBoxLayout()
        atalhos.setSpacing(6)
        self.copiar_btn = QPushButton('Posição atual')
        self.copiar_btn.setObjectName('discreto')
        self.copiar_btn.setToolTip('Põe o alvo onde o robô está agora.')
        self.copiar_btn.clicked.connect(self._alvo_na_posicao_atual)
        atalhos.addWidget(self.copiar_btn)
        self.home_alvo_btn = QPushButton('Home')
        self.home_alvo_btn.setObjectName('discreto')
        self.home_alvo_btn.setToolTip('Põe o alvo na posição home.')
        self.home_alvo_btn.setToolTip('Põe o alvo na Home da Rotação Inercial.')
        self.home_alvo_btn.clicked.connect(lambda: self._definir_alvo(self.janela.home_joints))
        atalhos.addWidget(self.home_alvo_btn)
        c.corpo.addLayout(atalhos)

        self.status = rotulo('', 'cartaoTexto')
        self.status.setWordWrap(True)
        c.corpo.addWidget(self.status)
        self.mover_btn = QPushButton(f'Mover o {self._robo()} até o alvo')
        self.mover_btn.setEnabled(False)
        self.mover_btn.clicked.connect(self._confirmar_e_mover)
        c.corpo.addWidget(self.mover_btn)
        self.dica = rotulo('', 'cartaoTexto')
        self.dica.setWordWrap(True)
        c.corpo.addWidget(self.dica)
        c.corpo.addStretch()
        return c

    # --- liga / desliga ---

    def _texto_comandar(self):
        ligado = self.comandar.isChecked()
        quem = 'gêmeo' if self._robo() == 'gêmeo' else 'real'
        self.comandar.setText('Parar de comandar pelo 3D' if ligado
                              else f'Comandar o {quem} pelo 3D')
        self.comandar.setIcon(make_icon('x' if ligado else 'play', '#ffffff'))

    def _alternar_comando(self, ligado):
        if ligado and self.simular.isChecked():
            self.simular.setChecked(False)          # um robô-alvo de cada vez
        self.cartao_comando.setVisible(ligado)
        self._texto_comandar()
        if ligado:
            inicio = self._real if self._real is not None else self.janela.home_joints
            self._cmd_fora = float('inf')
            # Arrastando no 3D, o alvo não sai do campo de trabalho (se começar fora,
            # só vai para mais perto dele). Digitando nas caixas, fica vermelho.
            self.robot_view.aceitar_alvo = self._cmd_aceitar
            self._definir_alvo(inicio)
        else:
            if not self.simular.isChecked():
                self.robot_view.aceitar_alvo = None
            self._timer.stop()
            self._verificado = None
            self.robot_view.definir_alvo(None)
        self._atualizar_painel()

    def _alvo(self):
        return [round(s.value(), 1) for s in self.spins]

    def _definir_alvo(self, juntas):
        for s, v in zip(self.spins, juntas):
            s.blockSignals(True)
            s.setValue(float(v))
            s.blockSignals(False)
        self._alvo_mudou()

    def _alvo_na_posicao_atual(self):
        if self._real is None:
            self.janela.alerta.mostrar(
                'Posição atual ainda desconhecida. Conecte ao robô primeiro.', 'aviso')
            return
        self._definir_alvo(self._real)

    def _alvo_mudou_no_3d(self, juntas):
        if self.simular.isChecked():
            self._sim_mudou(juntas)
            return
        for s, v in zip(self.spins, juntas):
            s.blockSignals(True)
            s.setValue(float(v))
            s.blockSignals(False)
        self._alvo_mudou(redesenhar=False)

    def _alvo_mudou_nos_campos(self, _valor=None):
        self._alvo_mudou()

    def _alvo_mudou(self, redesenhar=True):
        """Alvo novo: nada é enviado ao robô; só redesenha e confere de novo."""
        if not self.comandar.isChecked():
            return
        if redesenhar:
            self.robot_view.definir_alvo(self._alvo(), editavel=True,
                                         limites=(JOINT_MIN, JOINT_MAX))
        self._cmd_fora = self._fora(self._alvo())[0]
        self._verificado = None
        self.robot_view.definir_estado_alvo('conferindo')
        self._timer.start()
        self._atualizar_painel()

    # --- verificação ---

    def _verificar(self):
        """Confere o caminho da posição atual até o alvo, em segundo plano, com o
        mesmo verificador do servidor (campo, obstáculos, ferramenta na ponta). É só a
        prévia do desenho: ao mover, o servidor confere tudo de novo."""
        if not self.comandar.isChecked() or self._movendo:
            return
        alvo, real = self._alvo(), (list(self._real) if self._real is not None else None)
        if real is None:
            self.caminho_verificado.emit(
                False, f'Posição do {self._robo()} desconhecida: conecte primeiro.',
                (alvo, real))
            return
        ferramenta = self._ferramenta

        def correr():
            try:
                ok, msg = self._conferir(ferramenta, real, alvo)
            except Exception as e:      # noqa: BLE001 — sem a conta, não é seguro
                ok, msg = False, f'Não deu para conferir o caminho ({e}).'
            self.caminho_verificado.emit(ok, msg, (alvo, real))
        threading.Thread(target=correr, daemon=True, name='robo3d-verificar').start()

    def _verificador_para(self, ferramenta):
        """O verificador da segurança com esta ferramenta (refeito se ela mudar)."""
        with self._trava_verificador:
            chave = ferramenta_3d.chave(ferramenta)
            if self._verificador is None or self._verificador[0] != chave:
                comprimento, raio = medidas_da_ferramenta(ferramenta)
                # Com a célula de carga, como no servidor: a ferramenta pode descer
                # abaixo do plano da mesa (lá a mesa é achada pela força).
                self._verificador = (chave, VerificadorCampo(
                    ferramenta_mm=comprimento, raio_ferramenta_mm=raio,
                    celula=eh_celula(ferramenta)))
            return self._verificador[1]

    def _conferir(self, ferramenta, inicio, alvo):
        v = self._verificador_para(ferramenta)
        ok, motivo = v.verificar(inicio, alvo)
        if not ok:
            return False, motivo
        maximo, area = v.velocidade_maxima(inicio, alvo)
        if maximo is not None:
            return True, (f'caminho seguro · passa pela área {area}: vai com velocidade e '
                          f'aceleração de no máximo {maximo}%')
        return True, 'caminho seguro'

    def _ao_verificar(self, seguro, msg, contexto):
        alvo, real = contexto
        if not self.comandar.isChecked() or alvo != self._alvo():
            return                     # o alvo mudou enquanto conferia
        self._verificado = (alvo, real, bool(seguro), msg)
        self.robot_view.definir_estado_alvo('ok' if seguro else 'ruim')
        self._atualizar_painel()

    def _verificacao_vale(self):
        """True se a última verificação é deste alvo, a partir de onde o robô está."""
        v = self._verificado
        if v is None or v[0] != self._alvo() or v[1] is None or self._real is None:
            return False
        return max(abs(a - b) for a, b in zip(v[1], self._real)) <= TOLERANCIA_POSICAO_GRAUS

    # --- painel ---

    def definir_movimento_habilitado(self, habilitado):
        # Liberação da janela (conectado, sem ação em andamento, sem emergência).
        self._mov_habilitado = habilitado
        super().definir_movimento_habilitado(habilitado)
        self._atualizar_painel()

    def widgets_de_movimento(self):
        return [self.mover_btn]

    def _motivo_bloqueio(self):
        """Por que o botão de mover está desligado ('' = pode mover)."""
        if not self.comandar.isChecked():
            return 'Clique em "Comandar o real pelo 3D".'
        if self._movendo:
            return f'O {self._robo()} está indo até o alvo.'
        if not self._mov_habilitado:
            return f'O {self._robo()} não está pronto (conecte, ou espere a ação em andamento).'
        vel = self.janela.speed_slider.value()
        if vel > VELOCIDADE_MAX_3D:
            return (f'Velocidade em {vel}%: pelo 3D, o limite é {VELOCIDADE_MAX_3D}%. Baixe a '
                    'velocidade na barra do robô.')
        if self._real is not None and self._alvo() == [round(v, 1) for v in self._real]:
            return f'O alvo é a posição em que o {self._robo()} já está.'
        if not self._verificacao_vale():
            return 'Conferindo o caminho até o alvo…'
        return ''                      # se o caminho foi recusado, o motivo está no status

    def _atualizar_painel(self):
        ligado = self.comandar.isChecked()
        for w in self.spins + [self.copiar_btn, self.home_alvo_btn]:
            w.setEnabled(ligado and not self._movendo)
        v = self._verificado
        if not ligado:
            self.status.setStyleSheet('')
            self.status.setText('Desligado: o 3D só mostra onde o robô está.')
        elif v is not None and self._verificacao_vale():
            self.status.setStyleSheet(f'color: {COR["sucesso"] if v[2] else COR["perigo"]};')
            self.status.setText(('✔ ' if v[2] else '✖ ') + (v[3] or ('caminho seguro' if v[2]
                                                                    else 'caminho recusado')))
        else:
            self.status.setStyleSheet(f'color: {COR["aviso_texto"]};')
            self.status.setText('Conferindo o caminho até o alvo…')
        motivo = self._motivo_bloqueio()
        pode = (motivo == '' and v is not None and v[2] and self._verificacao_vale())
        self.mover_btn.setEnabled(pode)
        self.dica.setText(motivo)

    # --- mover ---

    def _confirmar_e_mover(self):
        j = self.janela
        if self._motivo_bloqueio() or not self._verificacao_vale() or not self._verificado[2]:
            self._atualizar_painel()
            return
        alvo, de = self._alvo(), self._real
        maior = max(abs(a - b) for a, b in zip(alvo, de))
        aviso = (f'\n\nATENÇÃO: movimento grande ({maior:.0f}° numa junta). Confira se não há '
                 'ninguém nem nada perto do robô.' if maior > MOVIMENTO_GRANDE_GRAUS else '')
        texto = ('De:  ' + ', '.join(f'{n} {v:.1f}°' for n, v in zip(JOINT_NAMES, de))
                 + '\nPara: ' + ', '.join(f'{n} {v:.1f}°' for n, v in zip(JOINT_NAMES, alvo))
                 + f'\n\nVelocidade: {j.speed_slider.value()}%' + aviso
                 + '\n\nO caminho é conferido de novo antes de sair do lugar. Parar e '
                   'EMERGÊNCIA continuam valendo durante o movimento.')
        if not j.confirmar('Mover pelo 3D', texto, f'Mover o {self._robo()}'):
            return
        if j._action_running or not self._mov_habilitado:
            return
        self._movendo = True
        self._atualizar_painel()
        j.iniciar_acao('Mover pelo 3D', 'Mover pelo 3D: destino '
                       + ', '.join(f'{n} {v:.1f}°' for n, v in zip(JOINT_NAMES, alvo)))
        threading.Thread(target=self._executar, args=(alvo,), daemon=True).start()

    def _executar(self, alvo):
        j = self.janela
        ok, msg = False, 'Movimento não concluído.'
        try:
            ok, msg = j.mover_e_esperar(alvo)
        finally:
            j.terminar_acao(ok, 'Movimento pelo 3D concluído.' if ok else msg)
            self.movimento_terminou.emit()

    def _ao_terminar_movimento(self):
        # Na thread da janela: a posição mudou, então confere o alvo de novo.
        self._movendo = False
        self._alvo_mudou(redesenhar=False)

    # --- leitura ---

    def _ao_receber_estado(self, q):
        if len(q) != 6:
            return
        self._ultimo_fluxo = time.monotonic()
        self.robot_view.seguir(q)

    def ao_ler_juntas(self, juntas, robo_parado):
        anterior = self._real
        self._real = list(juntas)
        if time.monotonic() - self._ultimo_fluxo > FLUXO_MUDO_S:
            self.robot_view.set_joints_deg(juntas)
        if not self.comandar.isChecked():
            # Desligado: os campos mostram onde o robô está (não ficam em 0,0°).
            for s, v in zip(self.spins, juntas):
                if abs(s.value() - float(v)) >= 0.05:
                    s.blockSignals(True)
                    s.setValue(float(v))
                    s.blockSignals(False)
            return
        if self._movendo:
            return
        # O robô andou (outra página, Home...): a verificação antiga não vale mais.
        if self._verificado is not None and not self._verificacao_vale():
            self._alvo_mudou(redesenhar=False)
        elif anterior is None:
            self._alvo_mudou(redesenhar=False)
        else:
            self._atualizar_painel()

    def _alternar_sensor(self, ligado):
        self.robot_view.definir_ferramenta(self._ferramenta if ligado else None)

    def ao_mudar_ferramenta(self, f):
        self._ferramenta = f
        self._mod_torque = None                     # o peso da ferramenta entra no torque
        if self.simular.isChecked():
            self._sim_definir(self.robot_view.alvo_deg or self._inicio_sim())
        if self.comandar.isChecked():
            self._alvo_mudou(redesenhar=False)      # o caminho seguro muda com a ferramenta
        self.mostrar_sensor.setVisible(bool(ferramenta_3d.pecas(f)))
        self._alternar_sensor(self.mostrar_sensor.isChecked())

    def carregar_config(self, dados):
        self.mostrar_sensor.setChecked(bool(dados.get('mostrar_sensor_3d', True)))

    def salvar_config(self, dados):
        dados['mostrar_sensor_3d'] = self.mostrar_sensor.isChecked()

    # ------------------------------------------------------------------
    # Campo de trabalho no 3D
    # ------------------------------------------------------------------

    def showEvent(self, ev):
        super().showEvent(ev)
        self._carregar_campo()          # os pontos podem ter mudado (outra aba, sincronia)

    def _carregar_campo(self, forcar=False):
        """Desenha o campo calculado pela base (o que vale na segurança) e a mesa."""
        try:
            st = os.stat(PONTOS_PATH)
            marca = (st.st_mtime_ns, st.st_size, self.mostrar_campo.isChecked())
        except OSError:
            marca = None
        if marca == self._campo_marca and not forcar:
            return
        self._campo_marca = marca
        try:
            pontos = ler_pontos()
        except OSError:
            pontos = []
        try:
            self.robot_view.definir_mesa(altura_da_mesa(modelo_robo(), pontos))
        except Exception:       # noqa: BLE001 — sem o ponto "mesa", sem tampo
            self.robot_view.definir_mesa(None)
        if not self.mostrar_campo.isChecked():
            self.robot_view.definir_campo([])
            return
        borda = [q for n, q in pontos if not eh_referencia(n)]
        refs = [q for n, q in pontos if eh_referencia(n)]
        self.robot_view.definir_campo(borda, refs, so_base=True)

    # ------------------------------------------------------------------
    # Simular torque: arrastar o robô-alvo dentro do campo e ver o torque
    # ------------------------------------------------------------------

    def _montar_torque(self):
        c = Cartao('Torque nas juntas',
                   'Arraste uma peça do robô-alvo: ele só anda dentro do campo de trabalho. '
                   'Nada se move no robô.')
        c.setFixedWidth(300)
        vel = QHBoxLayout()
        vel.addWidget(rotulo('Movendo a'))
        self.sim_vel = QSpinBox()
        self.sim_vel.setRange(5, 50)
        self.sim_vel.setSingleStep(5)
        self.sim_vel.setSuffix(' %')
        self.sim_vel.setValue(VELOCIDADE_SIMULAR)
        self.sim_vel.setToolTip('Velocidade e aceleração do movimento: o torque cresce com elas.')
        self.sim_vel.valueChanged.connect(lambda _v: self._sim_atualizar())
        vel.addWidget(self.sim_vel)
        vel.addStretch(1)
        c.corpo.addLayout(vel)

        grade = QGridLayout()
        grade.setHorizontalSpacing(10)
        grade.setVerticalSpacing(2)
        self.sim_valor, self.sim_barra, self.sim_maior = [], [], []
        for j in range(JUNTAS_TORQUE):
            linha = 3 * j
            grade.addWidget(rotulo(JOINT_NAMES[j], 'cartaoTitulo'), linha, 0)
            valor = rotulo('—', 'valorMono')
            valor.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            grade.addWidget(valor, linha, 1)
            barra = QProgressBar()
            barra.setRange(0, TORQUE_ESCALA_NM)
            barra.setTextVisible(False)
            grade.addWidget(barra, linha + 1, 0, 1, 2)
            maior = rotulo('', 'cartaoTexto')
            maior.setStyleSheet(f'color: {COR["texto_fraco"]};')
            grade.addWidget(maior, linha + 2, 0, 1, 2)
            self.sim_valor.append(valor)
            self.sim_barra.append(barra)
            self.sim_maior.append(maior)
        c.corpo.addLayout(grade)

        self.sim_status = rotulo('', 'cartaoTexto')
        self.sim_status.setWordWrap(True)
        c.corpo.addWidget(self.sim_status)
        botoes = QHBoxLayout()
        botoes.setSpacing(6)
        zerar = QPushButton('Zerar os maiores')
        zerar.setObjectName('discreto')
        zerar.clicked.connect(self._sim_zerar)
        botoes.addWidget(zerar)
        daqui = QPushButton('Posição atual')
        daqui.setObjectName('discreto')
        daqui.setToolTip(f'Põe o robô-alvo onde o {self._robo()} está agora.')
        daqui.clicked.connect(lambda: self._sim_definir(self._inicio_sim()))
        botoes.addWidget(daqui)
        c.corpo.addLayout(botoes)
        self.sim_nota = rotulo('', 'cartaoTexto')
        self.sim_nota.setWordWrap(True)
        self.sim_nota.setStyleSheet(f'color: {COR["texto_fraco"]};')
        c.corpo.addWidget(self.sim_nota)
        c.corpo.addStretch()
        return c

    def _texto_simular(self):
        ligado = self.simular.isChecked()
        self.simular.setText('Parar a simulação' if ligado else 'Simular torque')
        self.simular.setIcon(make_icon('x' if ligado else 'chart', COR['texto']))

    def _alternar_simular(self, ligado):
        if ligado and self.comandar.isChecked():
            self.comandar.setChecked(False)         # um robô-alvo de cada vez
        self.cartao_torque.setVisible(ligado)
        self._texto_simular()
        if ligado:
            self._sim_maiores = [0.0] * JUNTAS_TORQUE
            self._preparar_modelo()
            self.robot_view.aceitar_alvo = self._sim_aceitar
            self._sim_definir(self._inicio_sim())
        else:
            self.robot_view.aceitar_alvo = None
            if not self.comandar.isChecked():
                self.robot_view.definir_alvo(None)

    def _pegou_a_ponta(self):
        """Clicou na ponta do robô sem nenhum robô-alvo: liga o Simular torque e o
        arrasto começa nele (nada se move no robô)."""
        if self.comandar.isChecked() or self.simular.isChecked():
            return False
        self.simular.setChecked(True)
        return True

    def _inicio_sim(self):
        """De onde o robô-alvo começa: onde o robô está (ou o desenho, sem leitura),
        se for dentro do campo; senão a home."""
        candidatos = [self._real, self.robot_view.q_deg, self.janela.home_joints]
        for q in candidatos:
            if q is not None and self._fora(list(q))[0] <= TOLERANCIA_MM:
                return list(q)
        return list(self._real if self._real is not None else self.janela.home_joints)

    def _preparar_modelo(self):
        """Modelo de torque com a ferramenta na ponta, ajustado nos testes de agora."""
        if self._mod_torque is None:
            self._mod_torque = ModeloTorque(modelo_robo(), ferramenta=self._ferramenta)
        try:
            self._mod_torque.ajustar(ler_calibracao())
        except Exception:      # noqa: BLE001 — sem testes, sem torque
            self._mod_torque.params = None

    def _fora(self, q):
        """mm fora do campo (ou dentro de um obstáculo); <= tolerância = dentro.
        Guarda a última conta: arrastando, a mesma posição é conferida ao aceitar o
        passo e de novo ao mostrar."""
        chave = (ferramenta_3d.chave(self._ferramenta), tuple(round(float(x), 3) for x in q))
        guardado = getattr(self, '_fora_guardado', None)
        if guardado is not None and guardado[0] == chave:
            return guardado[1]
        try:
            # No 3D vale também o robô INTEIRO dentro do campo desenhado (a
            # segurança do movimento confere só o flange e a ponta da ferramenta
            # contra o campo): o robô-alvo nunca aparece passando dele.
            res = self._verificador_para(self._ferramenta).avaliar_no_3d([q])[0]
        except Exception as e:      # noqa: BLE001
            return float('inf'), str(e)
        self._fora_guardado = (chave, res)
        return res

    def _cmd_aceitar(self, q):
        """Comandar pelo 3D: o alvo arrastado só vai para dentro do campo."""
        fora, _t = self._fora(q)
        return fora <= TOLERANCIA_MM or fora < self._cmd_fora

    def _sim_aceitar(self, q):
        """O robô-alvo só vai para dentro do campo (ou, se já está fora, para mais perto)."""
        fora, _t = self._fora(q)
        return fora <= TOLERANCIA_MM or fora < self._sim_fora

    def _sim_definir(self, q):
        self.robot_view.definir_alvo(q, editavel=True, limites=(JOINT_MIN, JOINT_MAX))
        self._sim_mudou(q)

    def _sim_mudou(self, q):
        self._sim_fora, self._sim_texto = self._fora(q)
        self._sim_q = list(q)
        self.robot_view.definir_estado_alvo('ok' if self._sim_fora <= TOLERANCIA_MM else 'ruim')
        self._sim_atualizar()

    def _sim_zerar(self):
        self._sim_maiores = [0.0] * JUNTAS_TORQUE
        self._sim_atualizar()

    def _sim_atualizar(self, *_):
        """Torque na posição do robô-alvo: os maiores contam na hora; a tela, a cada
        50 ms (_sim_mostrar)."""
        if not self.simular.isChecked() or self._sim_q is None or self._mod_torque is None:
            return
        self._sim_esperado = self._mod_torque.esperado([self._sim_q], self.sim_vel.value())[0]
        if self._sim_fora <= TOLERANCIA_MM:         # o maior só conta posições dentro do campo
            for j, t in enumerate(self._sim_esperado):
                if t == t:
                    self._sim_maiores[j] = max(self._sim_maiores[j], float(t))
        if not self._sim_painel.isActive():
            self._sim_painel.start()

    def _sim_mostrar(self):
        if not self.simular.isChecked() or getattr(self, '_sim_esperado', None) is None:
            return
        if self._sim_fora <= TOLERANCIA_MM:
            self.sim_status.setText('Dentro do campo de trabalho.')
            self.sim_status.setStyleSheet(f'color: {COR["sucesso"]};')
        else:
            self.sim_status.setText(f'Fora do campo: {self._sim_texto}. Arraste para dentro.')
            self.sim_status.setStyleSheet(f'color: {COR["perigo"]};')
        for j in range(JUNTAS_TORQUE):
            t = float(self._sim_esperado[j])
            if t != t:          # NaN: junta sem testes para o ajuste
                self.sim_valor[j].setText('—')
                self.sim_barra[j].setValue(0)
                self.sim_maior[j].setText('sem testes para calcular')
                continue
            self.sim_valor[j].setText(f'{t:.0f} N·m')
            self.sim_barra[j].setValue(int(min(TORQUE_ESCALA_NM, max(0.0, t))))
            m = self._sim_maiores[j]
            self.sim_maior[j].setText(
                f'maior: {m:.0f} N·m · com folga ({MARGEM:.0%}): {m * (1 + MARGEM):.0f} N·m'
                if m else '')
            self.sim_maior[j].setToolTip('O maior torque desta junta nas posições por onde o '
                                         'robô-alvo passou (dentro do campo), nesta simulação.')
        n = self._mod_torque.n_testes
        self.sim_nota.setText(
            f'Torque esperado pelo modelo ajustado nos {n} testes estáveis (aba Velocidade '
            f'e Estabilidade), com a ferramenta na ponta ({self._ferramenta["nome"]}). '
            f'O limite do experimento usa o maior no campo + {MARGEM:.0%} de folga.'
            if n else 'Sem testes estáveis com torque medido: não dá para calcular.')
