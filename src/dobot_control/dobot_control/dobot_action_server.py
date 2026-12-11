"""Servidor de movimento do CR10A (IRIS).

Fala com o controlador do robô pela porta do dashboard (29999, TCP): conectar,
habilitar, velocidade, ler a posição, mover as juntas (MovJ), parar e
emergência. No modo simulação os mesmos comandos vão para o gêmeo virtual.

Segurança: todo movimento passa por `_verificar_movimento` antes de ir para o
robô. Ali o caminho inteiro do MovJ (da posição atual até o destino) é conferido
contra o campo de trabalho calculado (dobot_gui.seguranca): se o flange ou a
ponta da ferramenta sairiam do campo, ou qualquer peça do robô desceria abaixo
do tampo da mesa, em algum momento, o movimento é recusado e nada é enviado ao
robô. O drag mode (mover com a mão) não passa por aqui.

Célula de carga na ponta (como no cr10twin): o plano da mesa não para a
ferramenta. Um movimento que desce até perto dele vai normal até o acoplador
ficar a 60 mm do vidro e, dali, por ServoJ, vigiando a força da célula: a no
máximo 2 mm/s até 28,19 mm do vidro (o plano da mesa) e 0,5 mm/s abaixo. Na
primeira leitura acima de 0,12 N o robô para, confirma o toque parado e avisa
"mesa encontrada"; acima de 15 N cancela. Sem leitura da célula, não desce.
"""
import collections
import math
import os
import signal
import socket
import threading
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import String
import numpy as np
from std_srvs.srv import SetBool, Trigger

from dobot_gui.seguranca import (ACOPLADOR_ATE_VIDRO_MM, CONTATO_AMOSTRAS, CONTATO_CONFIRMA_S, CONTATO_FALSOS_MAX,
                                 CONTATO_N, DESCIDA_CELULA_MM, FERRAMENTA_PATH,
                                 FORCA_ABORTA_N, NOME_EXPERIMENTO, TOLERANCIA_MM,
                                 VEL_ZONA_LENTA_MM_S, VEL_ZONA_MEDIA_MM_S, VerificadorCampo,
                                 ZONA_MEDIA_ACIMA_MM, eh_celula,
                                 ler_ferramenta_na_ponta, medidas_da_ferramenta)
from dobot_interfaces.action import MoveJoint
from dobot_interfaces.msg import EstadoJuntas
from dobot_interfaces.srv import GetJoints, JogJoint, SetSpeed

TEMPO_MOVIMENTO = 8  # segundos de espera fixa após cada MovJ
VELOCIDADE_MAXIMA_PERMITIDA = 50  # limite de velocidade, em % da velocidade máxima do robô
SLEEP_STEP = 0.2  # granularidade da espera durante o movimento, pra poder abortar rápido
TOLERANCIA_GRAUS = 0.5  # o robô "chegou" quando todas as juntas estão a menos disso do destino
TEMPO_MAXIMO_MOVIMENTO = 180  # desiste de esperar o robô chegar depois disso (s)
COMMAND_TIMEOUT = 5.0  # segundos esperando a resposta do robô antes de considerar que ele parou de responder
MODO_DRAG = 6  # RobotMode do controlador Dobot com o drag mode ligado
MODO_MOVENDO = 7  # RobotMode do controlador Dobot com um movimento em andamento
# Drag mode vigiado: a cada leitura do estado (~25 por segundo), o robô é conferido
# na posição atual e na posição prevista daqui a ANTECIPAR_DRAG_S (pela velocidade
# das juntas), para travar ANTES de passar do campo, não depois.
ANTECIPAR_DRAG_S = 0.15
PIORA_PERMITIDA_MM = 5.0   # se já começou fora: pode voltar, mas não piorar mais que isto
SEM_LEITURA_DRAG_S = 0.5   # em drag sem receber a posição por isto: desliga o drag
TEMPO_PARADO_SEM_CHEGAR = 3.0  # se o robô fica parado esse tempo longe do destino, desiste (s)
# Zona lenta (célula de carga na ponta, abaixo do plano da mesa): ServoJ como no
# cr10twin (real_driver: 30 ms, aheadtime 20, gain 500). A ponta anda no máximo
# VEL_ZONA_LENTA_MM_S, e nenhuma junta mais que VEL_JUNTA_LENTA_GRAUS_S.
SERVOJ_PERIODO_S = 0.030
SERVOJ_AHEADTIME = 20
SERVOJ_GAIN = 500
VEL_JUNTA_LENTA_GRAUS_S = 2.0
VEL_SAINDO_ZONA_PCT = 1        # subir/andar de lado dentro da zona: MovJ a 1%
FORCA_VELHA_S = 0.25           # leitura da célula mais velha que isto = sem célula
JANELA_BASE_FORCA_S = 0.5      # média da força parada, antes de descer (a "tara" da descida)


class DobotActionServer(Node):

    def __init__(self):
        super().__init__('dobot_action_server')

        self.declare_parameter('robot_ip', '192.168.5.2')
        self.declare_parameter('dashboard_port', 29999)
        # 'real' = robô de verdade pela rede. 'sim' = gêmeo virtual no Gazebo
        # (pacote dobot_twin): os mesmos comandos vão para um dashboard
        # simulado, e o robô real não é tocado.
        self.declare_parameter('modo', 'real')
        self.modo = str(self.get_parameter('modo').value).strip().lower()
        self._sim_dashboard = None
        if self.modo == 'sim':
            from dobot_twin.sim_dashboard import SimDashboard
            self._sim_dashboard = SimDashboard(
                self, callback_group=MutuallyExclusiveCallbackGroup())
            self.get_logger().warn(
                'MODO SIMULAÇÃO: os comandos vão para o gêmeo virtual, NÃO para o robô real.')
        elif self.modo != 'real':
            raise ValueError(f"modo deve ser 'real' ou 'sim', não {self.modo!r}")

        # Último destino mandado ao robô (um MovJ novo entra na FILA do Dobot).
        self._ultimo_alvo = None
        # Velocidade pedida pela interface (%). É reenviada ao robô antes de cada
        # MovJ: o SpeedFactor é global e pode ser trocado por fora (tablet,
        # DobotStudio, religar o robô) sem o servidor ficar sabendo.
        self._velocidade_pct = None
        self._aviso_area = ''      # texto quando o último MovJ foi limitado por uma área
        # Limite de torque do experimento em andamento: ([6 × N·m ou None], nome) ou
        # None. Vigiado a cada estado do robô; passou, o movimento é parado.
        self._torque_limites = None
        self._motivo_parada = ''     # por que o último movimento foi parado sem o usuário
        # Célula de carga: leituras (instante, fx, fy, fz) de /celula/wrench (com a
        # tara da interface; a descida mede a força a partir da que havia ao começar).
        self._forcas = collections.deque(maxlen=600)
        self._trava_forca = threading.Lock()
        # Profundidade (mm abaixo do plano da mesa) em que a célula achou a mesa;
        # enquanto o robô não sobe dali, não aceita descer mais. None = sem toque.
        self._contato = None
        self._descida = None         # thread da descida lenta pedida pelo movimento manual
        self._inicio_verificado = None

        # Segurança: o campo de trabalho calculado (pontos da aba Campo de
        # Trabalho), conferido com a ferramenta na ponta (escolhida na aba Campo do
        # Experimento, em seguranca.FERRAMENTA_PATH): a ponta e o corpo dela também
        # não podem sair do campo nem bater. Trocou a ferramenta, o verificador é
        # refeito no próximo movimento. Sem o verificador, nenhum movimento é aceito.
        self._seguranca = None
        self._seguranca_drag = None     # com a célula: o drag mode segue parando no plano
        self._erro_seguranca = ''
        self._marca_ferramenta = None         # (mtime, tamanho) do arquivo da ferramenta
        self._verificadores_ferramenta = {}   # (comprimento, raio) da ferramenta → verificador
        self._conferir_ferramenta()

        self.dashboard = None
        self.emergency_stop_flag = False
        # Modo arrastar (StartDrag): o braço é guiado com a mão. Enquanto ligado,
        # nenhum movimento por comando é aceito.
        self._arrastando = False
        # "Parar movimento" (sem emergência): cada pedido incrementa este
        # contador. Um movimento guarda o valor de quando começou; se mudou,
        # ele foi parado.
        self._parada_geracao = 0
        # O robô só aceita UMA conexão na porta do dashboard, então todo mundo
        # (movimento, velocidade, leitura de posição, STOP) divide a mesma
        # conexão. Esse lock evita que dois comandos se atropelem nela.
        self.dashboard_lock = threading.Lock()

        # A emergência e o parar ficam em grupos próprios (outra thread), para
        # nunca esperarem atrás de um movimento em andamento.
        normal_group = MutuallyExclusiveCallbackGroup()
        emergency_group = MutuallyExclusiveCallbackGroup()
        jog_group = MutuallyExclusiveCallbackGroup()
        read_group = MutuallyExclusiveCallbackGroup()

        self.connect_service = self.create_service(
            Trigger, 'connect', self.connect_callback, callback_group=normal_group)
        self.disconnect_service = self.create_service(
            Trigger, 'disconnect', self.disconnect_callback, callback_group=normal_group)
        self.clear_alarm_service = self.create_service(
            Trigger, 'clear_alarm', self.clear_alarm_callback, callback_group=normal_group)
        self.set_speed_service = self.create_service(
            SetSpeed, 'set_speed', self.set_speed_callback, callback_group=normal_group)
        self.get_joints_service = self.create_service(
            GetJoints, 'get_joints', self.get_joints_callback, callback_group=read_group)
        self._action_server = ActionServer(
            self, MoveJoint, 'move_joint', execute_callback=self.execute_callback,
            callback_group=normal_group)
        self.jog_joint_service = self.create_service(
            JogJoint, 'jog_joint', self.jog_joint_callback, callback_group=jog_group)
        self.emergency_stop_service = self.create_service(
            Trigger, 'emergency_stop', self.emergency_stop_callback,
            callback_group=emergency_group)
        self.stop_motion_service = self.create_service(
            Trigger, 'stop_motion', self.stop_motion_callback,
            callback_group=MutuallyExclusiveCallbackGroup())
        # Modo arrastar (mover o robô com a mão): grupo próprio, para o
        # desligar nunca esperar atrás de outra coisa.
        self.arrastar_service = self.create_service(
            SetBool, 'arrastar', self.arrastar_callback,
            callback_group=MutuallyExclusiveCallbackGroup())

        # Drag mode vigiado: o robô é guiado com a mão, então não há comando para
        # recusar; o servidor acompanha a posição e, se o robô for sair do campo
        # de trabalho ou bater num obstáculo, desliga o drag (o robô trava).
        self._drag_melhor = None            # menor "fora" desde que o drag ligou (mm)
        self._drag_travado_em = 0.0
        self.aviso_pub = self.create_publisher(String, '/dobot/aviso', 10)
        grupo_drag = MutuallyExclusiveCallbackGroup()
        self._ultimo_estado = 0.0
        self.create_subscription(EstadoJuntas, '/dobot/estado_juntas', self._vigiar_drag, 10,
                                 callback_group=grupo_drag)
        # Sem leituras da posição, ninguém vigia o drag: ele é desligado.
        self.create_timer(0.2, self._drag_sem_leitura, callback_group=grupo_drag)
        self.create_subscription(WrenchStamped, '/celula/wrench', self._ao_receber_forca, 50,
                                 callback_group=MutuallyExclusiveCallbackGroup())

        self.get_logger().info('dobot_action_server pronto. Aguardando chamada em /connect.')

    # --- drag mode vigiado ---

    def _drag_sem_leitura(self):
        if (not self._arrastando or self.modo == 'sim' or self.dashboard is None
                or time.monotonic() - self._drag_travado_em < 1.0):
            return
        if time.monotonic() - self._ultimo_estado <= SEM_LEITURA_DRAG_S:
            return
        self._drag_travado_em = time.monotonic()
        self._drag_melhor = None
        ok, msg_stop = self._sair_do_arrastar()
        aviso = ('NÃO É SEGURO: drag mode desligado, o robô travou onde estava. A posição do '
                 'robô parou de chegar, e sem ela não dá para conferir o campo de trabalho.')
        if not ok:
            aviso += f' ATENÇÃO: o robô não confirmou a saída do drag ({msg_stop}).'
        self.get_logger().warn(aviso)
        self.aviso_pub.publish(String(data=aviso))

    def _armar_torque(self, experimento):
        """Antes de mandar um movimento: liga a vigia do torque com os limites do
        experimento (se ele tiver), ou desliga."""
        self._motivo_parada = ''
        lim = self._seguranca.limites(experimento) if (self._seguranca and experimento) else {}
        torque = lim.get('torque_nm') or []
        self._torque_limites = ((list(torque), experimento)
                                if any(t is not None for t in torque) else None)

    def _vigiar_torque(self, msg):
        """Com um movimento de experimento em andamento (robô real), se o torque de
        alguma junta passa do limite escolhido para o experimento, para o
        movimento (Stop, como o "Parar movimento") e avisa a interface."""
        armado = self._torque_limites
        if (armado is None or self.modo == 'sim' or self.dashboard is None
                or not getattr(msg, 'esforco_disponivel', False)
                or int(getattr(msg, 'modo_robo', -1)) != MODO_MOVENDO):
            return
        limites, experimento = armado
        for j, (t, lim) in enumerate(zip(msg.torque_nm, limites)):
            t = float(t)
            if lim is None or not math.isfinite(t) or abs(t) <= lim:
                continue
            self._torque_limites = None
            nome = NOME_EXPERIMENTO.get(experimento, experimento)
            aviso = (f'Movimento parado: o torque da J{j + 1} chegou a {abs(t):.0f} N·m, acima '
                     f'do limite de {lim:.0f} N·m escolhido para o experimento {nome}.')
            self._parada_geracao += 1
            self._ultimo_alvo = None
            self._motivo_parada = aviso
            for cmd in ('Stop()', 'Continue()'):
                try:
                    self._send(cmd, lock_timeout=3.0)
                except (TimeoutError, socket.error, OSError) as e:
                    aviso += f' ATENÇÃO: {cmd} falhou ({e}).'
            self.get_logger().warn(aviso)
            self.aviso_pub.publish(String(data=aviso))
            return

    def _vigiar_drag(self, msg):
        """A cada estado do robô: com o drag mode ligado, confere a posição atual e
        a prevista; se ela sair do campo (ou bater na mesa, paredes, teto), desliga o
        drag e avisa a interface."""
        self._ultimo_estado = time.monotonic()
        self._vigiar_torque(msg)
        em_drag = self._arrastando or int(getattr(msg, 'modo_robo', -1)) == MODO_DRAG
        if em_drag and time.monotonic() - getattr(self, '_ferramenta_conferida', 0.0) > 1.0:
            self._ferramenta_conferida = time.monotonic()
            self._conferir_ferramenta()
        if (not em_drag or self.modo == 'sim' or self.dashboard is None
                or self._seguranca is None or self.emergency_stop_flag):
            self._drag_melhor = None
            return
        if time.monotonic() - self._drag_travado_em < 1.0:
            return                          # acabou de travar: o robô ainda troca de modo
        q = [float(v) for v in msg.angulo_graus]
        vel = [float(v) for v in msg.velocidade_graus_s]
        if not all(map(math.isfinite, q)):
            return
        futuro = [a + (b if math.isfinite(b) else 0.0) * ANTECIPAR_DRAG_S for a, b in zip(q, vel)]
        try:
            v = self._seguranca_drag or self._seguranca
            (agora, texto_agora), (depois, texto_depois) = v.avaliar_posicoes([q, futuro])
        except Exception as e:            # sem conferir, o drag não continua
            agora, depois, texto_agora, texto_depois = float('inf'), 0.0, str(e), ''
        if self._drag_melhor is None or agora < self._drag_melhor:
            self._drag_melhor = agora
        # Dentro do campo: limite = a tolerância. Já começou fora: pode voltar para
        # dentro, mas não piorar.
        limite = (TOLERANCIA_MM if self._drag_melhor <= TOLERANCIA_MM
                  else self._drag_melhor + PIORA_PERMITIDA_MM)
        if max(agora, depois) <= limite:
            return
        texto = texto_agora if agora >= depois else texto_depois
        self._drag_travado_em = time.monotonic()
        self._drag_melhor = None
        ok, msg_stop = self._sair_do_arrastar()
        aviso = ('NÃO É SEGURO: drag mode desligado, o robô travou onde estava. Do jeito que '
                 f'estava indo, {texto}.')
        if not ok:
            aviso += f' ATENÇÃO: o robô não confirmou a saída do drag ({msg_stop}).'
        self.get_logger().warn(aviso)
        self.aviso_pub.publish(String(data=aviso))

    def _verificar_movimento(self, alvo, experimento=''):
        """Ponto único por onde todo movimento passa antes de ser enviado.

        Recusa: drag mode ligado, ou o caminho do MovJ (da partida até o
        `alvo`) saindo do campo de trabalho calculado em qualquer momento (ou do
        corte do `experimento`, se ele tiver um salvo na aba Campo do Experimento).
        Devolve (ok, motivo, (velocidade máx. %, aceleração máx. %, de onde vem)): se
        o caminho passa por uma área de velocidade menor (seguranca.AREAS_VELOCIDADE)
        ou o experimento tem limites escolhidos (aba Campo do Experimento), o
        movimento vai no máximo com eles (None: sem limite além da barra)."""
        sem_area = (None, None, '')
        bloqueio = self._bloqueio_arrastar()
        if bloqueio:
            return False, bloqueio, sem_area
        self._conferir_ferramenta()
        if self._seguranca is None:
            return False, ('NÃO É SEGURO: o verificador do campo de trabalho não carregou '
                           f'({self._erro_seguranca}). Movimento recusado.'), sem_area
        inicio = self._partida_do_movimento()
        if inicio is None:
            return False, ('Não deu para ler a posição atual do robô, e sem ela não dá para '
                           'conferir se o caminho é seguro. Movimento recusado.'), sem_area
        self._inicio_verificado = list(inicio)
        try:
            ok, motivo = self._seguranca.verificar(inicio, alvo, experimento)
            if ok:
                ok, motivo = self._verificar_com_ferramenta(inicio, alvo, experimento)
            if ok:
                ok, motivo = self._verificar_contato(inicio, alvo)
            area = (self._seguranca.limite_do_movimento(inicio, alvo, experimento) if ok
                    else sem_area)
        except Exception as e:
            ok, motivo = False, f'NÃO É SEGURO: erro ao conferir o caminho ({e}). Recusado.'
            area = sem_area
        if not ok:
            self.get_logger().warn(f'Movimento recusado para {alvo}: {motivo}')
        return ok, motivo, area

    def _verificar_contato(self, inicio, alvo):
        """Com a célula encostada na mesa (achada pela força), não deixa descer
        mais: só subir ou andar sem descer. Subiu 1 mm acima do toque: libera."""
        v = self._seguranca
        if self._contato is None or v is None or not v.celula:
            return True, ''
        prof = v.profundidade_zona(v.caminho(inicio, alvo))
        if prof[0] < self._contato - 1.0:
            self._contato = None
            return True, ''
        if prof.max() > prof[0] + 0.2:
            return False, ('NÃO É SEGURO descer mais: a célula de carga está encostada na mesa '
                           f'(acoplador a {ACOPLADOR_ATE_VIDRO_MM - self._contato:.1f} mm do '
                           'vidro). Suba o '
                           'robô antes de descer de novo. Movimento recusado; o robô não se '
                           'mexeu.')
        return True, ''

    # --- célula de carga: a mesa achada pela força (como no cr10twin) ---

    def _ao_receber_forca(self, msg):
        f = msg.wrench.force
        with self._trava_forca:
            self._forcas.append((time.monotonic(), float(f.x), float(f.y), float(f.z)))

    def _leituras_forca(self, desde):
        with self._trava_forca:
            return [x for x in self._forcas if x[0] > desde]

    def _forca_base(self):
        """Força média (fx, fy, fz) do último JANELA_BASE_FORCA_S, com a célula
        mandando leitura agora; None se não está (sem ela, não desce)."""
        agora = time.monotonic()
        janela = self._leituras_forca(agora - JANELA_BASE_FORCA_S)
        if len(janela) < 5 or agora - janela[-1][0] > FORCA_VELHA_S:
            return None
        return np.mean(np.array([x[1:] for x in janela]), axis=0)

    def _plano_zona(self, inicio, alvo):
        """Com a célula na ponta: None (movimento normal, fora da zona lenta),
        {'modo': 'sair'} (está na zona e não desce mais: MovJ a VEL_SAINDO_ZONA_PCT)
        ou {'modo': 'descer', 'qs': caminho, 'entra': índice de onde começa a descida
        lenta, 'q_entrada': ângulos no plano da mesa (None se já está abaixo)}."""
        v = self._seguranca
        if v is None or not v.celula or inicio is None:
            return None
        qs = np.asarray(v.caminho(inicio, alvo), float)
        # Zona = a faixa média e a lenta: o acoplador a menos de 60 mm do vidro.
        prof = v.profundidade_zona(qs) + ZONA_MEDIA_ACIMA_MM
        if not (prof > 0).any():
            return None
        if prof.max() <= max(prof[0], 0.0) + 0.2:
            return {'modo': 'sair'}
        i = int(np.argmax(prof > 0))
        if i == 0:
            return {'modo': 'descer', 'qs': qs, 'entra': 0, 'q_entrada': None}
        # Onde o caminho cruza o plano, entre as amostras i-1 (acima) e i (abaixo).
        a, b = qs[i - 1], qs[i]
        for _ in range(12):
            m = (a + b) / 2
            if v.profundidade_zona([m])[0] + ZONA_MEDIA_ACIMA_MM > 0:
                b = m
            else:
                a = m
        qs = np.vstack([a, qs[i:]])
        return {'modo': 'descer', 'qs': qs, 'entra': 0, 'q_entrada': [float(x) for x in a]}

    def _parar_descida_manual(self):
        """Um movimento novo: a descida lenta de um movimento manual anterior para."""
        t = self._descida
        if t is not None and t.is_alive():
            self._parada_geracao += 1
            t.join(timeout=2.0)
        self._descida = None

    def _executar_descida(self, alvo, plano, area, geracao, avisar):
        """Vai normal até o plano da mesa e desce devagar dali até `alvo`, vigiando
        a célula. `avisar(texto)`: progresso. Devolve (ok, mensagem)."""
        if plano['q_entrada'] is not None:
            avisar('Indo até perto da mesa...')
            cmd, motivo = self._movj(plano['q_entrada'], area=area)
            if cmd is None:
                return False, motivo
            res = self._send(cmd, lock_timeout=3.0)
            if not res.startswith('0,'):
                return False, f'Robô recusou: {res.strip()}'
            self._ultimo_alvo = plano['q_entrada']
            saida, faltam = self._wait_until_reached(plano['q_entrada'], None, None, geracao)
            if saida != 'ok':
                return False, {'estop': 'Movimento abortado: PARADA DE EMERGÊNCIA acionada.',
                               'parado': self._motivo_parada or 'Movimento parado pelo usuário.'
                               }.get(saida, f'O robô não chegou ao começo da descida lenta '
                                            f'(faltavam {faltam:.1f}°).')
            time.sleep(JANELA_BASE_FORCA_S)       # parado: a força de agora vira a base
        self._ultimo_alvo = None
        avisar(f'Descendo devagar ({VEL_ZONA_MEDIA_MM_S} e depois {VEL_ZONA_LENTA_MM_S} mm/s) '
               'procurando a mesa...')
        resultado, texto = self._descer_devagar(plano['qs'], geracao)
        if resultado == 'contato':
            q = self._read_angles()
            prof = (float(self._seguranca.profundidade_zona([q])[0]) if q is not None
                    else float('nan'))
            self._contato = prof if math.isfinite(prof) else 0.0
            # Do acoplador ao vidro = o tamanho da ponteira que encostou.
            ponteira = ACOPLADOR_ATE_VIDRO_MM - prof
            aviso = (f'Mesa encontrada: a célula de carga sentiu {texto} com o acoplador a '
                     f'{ponteira:.1f} mm do vidro (é o tamanho da ponteira, mais ou menos). O '
                     'robô parou ali; daqui ele só sobe ou anda sem descer.')
            self.get_logger().warn(aviso)
            self.aviso_pub.publish(String(data=aviso))
            return True, aviso
        if resultado == 'ok':
            return True, 'Movimento concluído (desceu devagar, sem encostar na mesa).'
        return False, texto

    def _descer_devagar(self, qs, geracao):
        """Percorre o caminho `qs` (ângulos, o mesmo do MovJ) por ServoJ, com a
        ferramenta a no máximo VEL_ZONA_MEDIA_MM_S acima do plano da mesa e
        VEL_ZONA_LENTA_MM_S abaixo dele, vigiando a célula a cada passo.
        Devolve (resultado, texto): 'ok', 'contato' (texto = a força), 'forca',
        'sem_celula', 'falsos', 'parado', 'estop' ou 'erro'."""
        v = self._seguranca
        qs = np.asarray(qs, float)
        if len(qs) < 2:
            return 'ok', ''
        # Tempo de cada trecho: o ponto da ferramenta (e o flange) que mais anda, a
        # VEL_ZONA_LENTA_MM_S, e a junta que mais gira, a VEL_JUNTA_LENTA_GRAUS_S.
        pts = v.fk.pontos_no_mundo(qs, v.ferramenta_mm, v.raio_ferramenta_mm)['ferramenta']
        flange = v.fk.flange(qs)[0]
        anda = np.maximum(np.linalg.norm(np.diff(pts, axis=0), axis=2).max(axis=1),
                          np.linalg.norm(np.diff(flange, axis=0), axis=1))
        gira = np.abs(np.diff(qs, axis=0)).max(axis=1)
        prof = v.profundidade_zona(qs)
        vel = np.where(np.maximum(prof[:-1], prof[1:]) > -0.5,
                       VEL_ZONA_LENTA_MM_S, VEL_ZONA_MEDIA_MM_S)
        t_acum = np.concatenate([[0.0], np.cumsum(np.maximum(
            anda / vel, gira / VEL_JUNTA_LENTA_GRAUS_S))])
        base = self._forca_base()
        if base is None:
            return 'sem_celula', ('NÃO É SEGURO descer perto da mesa: a célula de '
                                  'carga não está mandando leitura, e sem ela o robô não '
                                  'sente a mesa. Confira a célula (aba Célula de Carga). O '
                                  'robô parou com o acoplador a ~60 mm do vidro.')
        tempo, falsos = 0.0, 0
        proximo = time.monotonic()
        while True:
            if self.emergency_stop_flag:
                return 'estop', 'Movimento abortado: PARADA DE EMERGÊNCIA acionada.'
            if self._parada_geracao != geracao:
                return 'parado', self._motivo_parada or 'Movimento parado pelo usuário.'
            ultimas = self._leituras_forca(time.monotonic() - FORCA_VELHA_S)
            if not ultimas:
                return 'sem_celula', ('NÃO É SEGURO continuar descendo: a célula de carga '
                                      'parou de mandar leitura. O robô parou onde estava.')
            forca = float(np.linalg.norm(np.array(ultimas[-1][1:]) - base))
            if forca > FORCA_ABORTA_N:
                return 'forca', (f'NÃO É SEGURO: a célula de carga chegou a {forca:.1f} N '
                                 f'(limite {FORCA_ABORTA_N:.0f} N). Descida cancelada; o robô '
                                 'parou onde estava.')
            if forca > CONTATO_N:
                ok, forca = self._confirmar_contato(base, geracao)
                if ok:
                    return 'contato', f'{forca:.2f} N'
                if forca > FORCA_ABORTA_N:
                    return 'forca', (f'NÃO É SEGURO: a célula de carga chegou a {forca:.1f} N '
                                     f'(limite {FORCA_ABORTA_N:.0f} N). Descida cancelada.')
                falsos += 1
                if falsos > CONTATO_FALSOS_MAX:
                    return 'falsos', ('Descida cancelada: a célula acusou toque e não confirmou '
                                      f'{falsos} vezes (ruído?). Confira a tara da célula. O '
                                      'robô parou onde estava.')
                proximo = time.monotonic()
                continue
            tempo = min(tempo + SERVOJ_PERIODO_S, t_acum[-1])
            k = int(np.clip(np.searchsorted(t_acum, tempo), 1, len(qs) - 1))
            f = (tempo - t_acum[k - 1]) / max(t_acum[k] - t_acum[k - 1], 1e-9)
            q = qs[k - 1] + (qs[k] - qs[k - 1]) * min(max(f, 0.0), 1.0)
            cmd = ('ServoJ(' + ','.join(f'{x:.4f}' for x in q)
                   + f',t={SERVOJ_PERIODO_S:.3f},aheadtime={SERVOJ_AHEADTIME},'
                   f'gain={SERVOJ_GAIN})')
            try:
                res = self._send(cmd, lock_timeout=1.0, registrar=False)
            except (TimeoutError, socket.error, OSError) as e:
                return 'erro', f'Descida interrompida: sem resposta do robô ({e}).'
            if not res.startswith('0,'):
                return 'erro', f'Descida interrompida: o robô recusou o ServoJ ({res.strip()}).'
            if tempo >= t_acum[-1]:
                time.sleep(0.3)
                return 'ok', ''
            proximo += SERVOJ_PERIODO_S
            espera = proximo - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                proximo = time.monotonic()

    def _confirmar_contato(self, base, geracao):
        """Já parado (nenhum ServoJ novo): o toque vale se CONTATO_AMOSTRAS leituras
        novas seguidas passam de CONTATO_N, em até CONTATO_CONFIRMA_S (como o
        cr10twin: confirma depois de parar). Devolve (confirmou, maior força)."""
        desde = time.monotonic()
        seguidas, maior = 0, 0.0
        visto = desde
        while time.monotonic() - desde < CONTATO_CONFIRMA_S:
            if self.emergency_stop_flag or self._parada_geracao != geracao:
                return False, maior
            for t, *f in self._leituras_forca(visto):
                visto = t
                forca = float(np.linalg.norm(np.array(f) - base))
                maior = max(maior, forca)
                if forca > FORCA_ABORTA_N:
                    return False, forca
                seguidas = seguidas + 1 if forca > CONTATO_N else 0
                if seguidas >= CONTATO_AMOSTRAS:
                    return True, forca
            time.sleep(0.01)
        return False, maior

    def _conferir_ferramenta(self):
        """Se a ferramenta na ponta mudou (ou na primeira vez), refaz o verificador."""
        try:
            st = os.stat(FERRAMENTA_PATH)
            marca = (st.st_mtime_ns, st.st_size)
        except OSError:
            marca = None
        if marca == self._marca_ferramenta and (self._seguranca is not None
                                                or self._erro_seguranca):
            return
        self._marca_ferramenta = marca
        f = ler_ferramenta_na_ponta()
        comprimento, raio = medidas_da_ferramenta(f)
        self._contato = None
        try:
            novo = VerificadorCampo(ferramenta_mm=comprimento, raio_ferramenta_mm=raio,
                                    celula=eh_celula(f))
            campo, erro = novo.campo()
            # Drag mode (guiado com a mão, sem descida lenta): o plano da mesa vale.
            self._seguranca_drag = (VerificadorCampo(ferramenta_mm=comprimento,
                                                     raio_ferramenta_mm=raio)
                                    if novo.celula else None)
        except Exception as e:     # sem o verificador, nada se move
            self._seguranca = None
            self._seguranca_drag = None
            self._erro_seguranca = str(e) or e.__class__.__name__
            self.get_logger().error(f'Segurança: verificador não carregou ({self._erro_seguranca}).'
                                    ' Movimentos serão recusados.')
            return
        self._seguranca, self._erro_seguranca = novo, ''
        if campo is None:
            self.get_logger().warn(f'Segurança: {erro}. Movimentos serão recusados.')
        else:
            self.get_logger().info(
                f'Segurança: campo de trabalho calculado carregado (chão {campo.chao_z:.0f} mm, '
                f'topo {campo.teto_z:.0f} mm, mesa {novo.mesa_z:.1f} mm). Ferramenta na ponta: '
                f'{f["nome"]} ({comprimento:.1f} mm, raio {raio:.0f} mm).'
                + (f' Célula de carga: perto da mesa desce a {VEL_ZONA_MEDIA_MM_S} e depois '
                   f'{VEL_ZONA_LENTA_MM_S} mm/s (até {DESCIDA_CELULA_MM:.1f} mm abaixo do plano) '
                   'e para pela força.'
                   if novo.celula else ''))

    def _verificar_com_ferramenta(self, inicio, alvo, experimento):
        """Se o experimento tem uma ferramenta escolhida (aba Campo do Experimento),
        o caminho também precisa ser seguro com ela (ponta e corpo da ferramenta),
        além de com a ferramenta com que o IRIS foi aberto. (ok, motivo)."""
        f = (self._seguranca.limites(experimento) or {}).get('ferramenta') if experimento else None
        if not f:
            return True, ''
        comprimento, raio = medidas_da_ferramenta(f)
        base = (self._seguranca.ferramenta_mm, self._seguranca.raio_ferramenta_mm
                if self._seguranca.ferramenta_mm > 0 else 0.0)
        if (round(comprimento, 1), round(raio, 1)) == (round(base[0], 1), round(base[1], 1)):
            return True, ''
        chave = (round(comprimento, 1), round(raio, 1))
        v = self._verificadores_ferramenta.get(chave)
        if v is None:
            v = VerificadorCampo(ferramenta_mm=comprimento, raio_ferramenta_mm=raio,
                                 celula=eh_celula(f) and self._seguranca.celula)
            self._verificadores_ferramenta[chave] = v
        ok, motivo = v.verificar(inicio, alvo, experimento)
        if not ok:
            motivo += f' (Conferido com a ferramenta “{f["nome"]}” deste experimento.)'
        return ok, motivo

    def _partida_do_movimento(self):
        """De onde o próximo MovJ começa: a posição atual ou, se o robô ainda
        está indo para o destino anterior (o MovJ novo entra na FILA do Dobot),
        esse destino. None se não der para ler a posição."""
        atual = self._read_angles()
        if atual is None:
            return None
        ultimo = self._ultimo_alvo
        if ultimo is not None and \
                max(self._angle_diff(a, u) for a, u in zip(atual, ultimo)) > TOLERANCIA_GRAUS \
                and not self._robo_parado():
            return list(ultimo)
        return atual

    # --- modo arrastar (mover o robô com a mão) ---

    def _bloqueio_arrastar(self):
        """Mensagem de recusa enquanto o drag mode está ligado ('' se não). No
        robô real, confere no próprio controlador (RobotMode 6 = drag mode): ele
        pode ter entrado ou saído pelo botão do braço, sem passar pela interface."""
        if self.modo != 'sim':
            modo = self._modo_robo()
            if modo is not None:
                self._arrastando = (modo == MODO_DRAG)
        if self._arrastando:
            return ('O robô está em drag mode (sendo movido com a mão). Saia dele (botão '
                    'do robô ou "Desabilitar drag") antes de mandar um movimento.')
        return ''

    def _modo_robo(self):
        """RobotMode do controlador (int), ou None se não der para ler."""
        try:
            res = self._send('RobotMode()', lock_timeout=3.0)
            if not res.startswith('0,'):
                return None
            return int(res.split('{', 1)[1].split('}', 1)[0].strip())
        except (TimeoutError, socket.error, OSError, IndexError, ValueError):
            return None

    def _sair_do_arrastar(self):
        """StopDrag(). Devolve (ok, mensagem). Marca o modo como desligado mesmo
        se o comando falhar: na dúvida, nenhum movimento novo fica bloqueado à toa,
        e o robô fora do modo arrastar segura a posição."""
        self._arrastando = False
        self._ultimo_alvo = None
        try:
            res = self._send('StopDrag()', lock_timeout=3.0)
        except (TimeoutError, socket.error, OSError) as e:
            return False, f'StopDrag() falhou: {e}'
        self.get_logger().warn(f'[DRAG] StopDrag() -> {res.strip()}')
        if res.startswith('0,'):
            return True, 'Drag mode desligado: o robô voltou a segurar a posição.'
        return False, f'StopDrag() recusado pelo robô: {res.strip()}'

    def arrastar_callback(self, request, response):
        """Liga (data=True) ou desliga o modo arrastar do CR10A (StartDrag /
        StopDrag, TCP/IP Remote Control Interface Guide): com ele ligado, o braço é
        guiado com a mão, como pelo botão do próprio robô. Só no robô real, com o
        robô habilitado e parado."""
        if self.dashboard is None:
            response.success, response.message = False, 'Robô não conectado.'
            return response
        if not request.data:
            response.success, response.message = self._sair_do_arrastar()
            return response
        if self.modo == 'sim':
            response.success = False
            response.message = ('O drag mode só existe no robô real: o gêmeo virtual não '
                                'pode ser guiado com a mão.')
            return response
        if self.emergency_stop_flag:
            response.success = False
            response.message = 'Robô em PARADA DE EMERGÊNCIA. Limpe o alarme e reconecte.'
            return response
        if not self._robo_parado():
            response.success = False
            response.message = ('Para entrar em drag mode, o robô precisa estar habilitado '
                                'e parado, sem movimento nem alarme.')
            return response
        try:
            res = self._send('StartDrag()', lock_timeout=3.0)
        except (TimeoutError, socket.error, OSError) as e:
            response.success, response.message = False, f'Sem resposta do robô: {e}'
            return response
        self.get_logger().warn(f'[DRAG] StartDrag() -> {res.strip()}')
        if not res.startswith('0,'):
            erro = self._send('GetErrorID()')
            response.success = False
            response.message = (f'O robô recusou o drag mode: {res.strip()} | '
                                f'GetErrorID: {erro.strip()}')
            return response
        self._arrastando = True
        self._ultimo_alvo = None
        response.success = True
        response.message = 'Drag mode ligado: segure o braço e mova com a mão.'
        return response

    def _robo_parado(self):
        """True só se o robô confirma RobotMode 5 (habilitado, parado). Qualquer
        outra resposta ou falha conta como "pode estar se movendo"."""
        try:
            res = self._send('RobotMode()', lock_timeout=3.0)
            return res.startswith('0,') and res.split('{', 1)[1].split('}', 1)[0].strip() == '5'
        except (TimeoutError, socket.error, OSError, IndexError):
            return False

    def _open_dashboard(self):
        """Abre a conexão de comandos: o socket do robô real, ou o dashboard
        simulado do gêmeo no modo sim."""
        if self._sim_dashboard is not None:
            return self._sim_dashboard.open()
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5.0)
        sock.connect((self.get_parameter('robot_ip').value,
                      self.get_parameter('dashboard_port').value))
        sock.settimeout(COMMAND_TIMEOUT)
        return sock

    def _send(self, cmd, lock_timeout=None, registrar=True, antes_de_enviar=None):
        """Manda um comando e lê a resposta, com a conexão travada.
        `antes_de_enviar`: função chamada já com a conexão travada; se devolver
        um texto, o comando NÃO é enviado e esse texto vira um RuntimeError
        (usado pelo percurso contínuo para nunca mandar um ponto depois de um
        pedido de parada)."""
        acquired = self.dashboard_lock.acquire(timeout=lock_timeout if lock_timeout else -1)
        if not acquired:
            raise TimeoutError(f'Não consegui acesso à conexão do robô a tempo pra enviar: {cmd}')
        try:
            if self.dashboard is None:
                raise OSError('sem conexão com o robô')
            if antes_de_enviar is not None:
                motivo = antes_de_enviar()
                if motivo:
                    raise RuntimeError(motivo)
            self.dashboard.sendall((cmd + '\n').encode('ascii'))
            res = self.dashboard.recv(1024).decode('ascii')
            if registrar:
                self.get_logger().info(f'CMD: {cmd} | RES: {res.strip()}')
            return res
        except (socket.timeout, socket.error, OSError):
            # Uma resposta atrasada bagunçaria os próximos comandos: melhor
            # derrubar a conexão e deixar o usuário reconectar.
            try:
                if self.dashboard is not None:
                    self.dashboard.close()
            except OSError:
                pass
            self.dashboard = None
            raise
        finally:
            self.dashboard_lock.release()

    def connect_callback(self, request, response):
        recovering_from_estop = self.emergency_stop_flag

        if self.dashboard is not None and not recovering_from_estop:
            response.success = True
            response.message = 'Já estava conectado.'
            return response

        robot_ip = self.get_parameter('robot_ip').value
        dashboard_port = self.get_parameter('dashboard_port').value
        if self.modo == 'sim':
            robot_ip, dashboard_port = 'gêmeo virtual', 'simulação'

        try:
            if self.dashboard is None:
                self.dashboard = self._open_dashboard()

            self.emergency_stop_flag = False
            self._arrastando = False
            self._ultimo_alvo = None
            self._velocidade_pct = None       # a interface manda de novo ao conectar
            self._send('ClearError()')
            self._send('EnableRobot()')
            time.sleep(1)
            modo = self._send('RobotMode()')

            self.get_logger().info(f'Conectado ao robô em {robot_ip}:{dashboard_port}.')
            response.success = True
            response.message = f'Conectado com sucesso ({modo.strip()}).'
        except (socket.timeout, socket.error, OSError, TimeoutError, RuntimeError) as e:
            if self.dashboard is not None:
                try:
                    self.dashboard.close()
                except OSError:
                    pass
            self.dashboard = None
            response.success = False
            response.message = f'Falha ao conectar: {e}'

        return response

    def disconnect_callback(self, request, response):
        if self.dashboard is None:
            response.success = True
            response.message = 'Já estava desconectado.'
            return response

        if self._arrastando:
            self._sair_do_arrastar()
        disable_info = self._disable_and_close()

        self.get_logger().info('Desconectado do robô.')
        response.success = True
        response.message = f'Desconectado ({disable_info})'
        return response

    def clear_alarm_callback(self, request, response):
        """Limpa o alarme (ex.: depois do STOP de emergência). Abre a conexão se
        ainda não houver uma. Não reabilita o robô: depois disso, "Conectar"
        faz o ClearError + EnableRobot de novo."""
        try:
            if self.dashboard is None:
                self.dashboard = self._open_dashboard()
                # Mantém a flag de emergência até o próximo "Conectar" reabilitar o robô.
                self.emergency_stop_flag = True

            messages = []
            ok = False
            for cmd in ('EmergencyStop(0)', 'ClearError()'):
                res = self._send(cmd, lock_timeout=3.0)
                messages.append(f'{cmd} -> {res.strip()}')
                if cmd == 'ClearError()' and res.startswith('0,'):
                    ok = True
            response.success = ok
            response.message = ' | '.join(messages)
        except (TimeoutError, socket.error, OSError) as e:
            self.dashboard = None
            response.success = False
            response.message = f'Falha ao limpar alarme: {e}'

        return response

    def _disable_and_close(self):
        """Manda DisableRobot() (o inverso do EnableRobot() do conectar) e fecha a conexão."""
        info = ''
        try:
            res = self._send('DisableRobot()', lock_timeout=3.0)
            info = f'DisableRobot() -> {res.strip()}'
        except (TimeoutError, socket.error, OSError) as e:
            info = f'DisableRobot() falhou: {e}'
            self.get_logger().error(info)

        acquired = self.dashboard_lock.acquire(timeout=3.0)
        try:
            if self.dashboard is not None:
                self.dashboard.close()
                self.dashboard = None
        finally:
            if acquired:
                self.dashboard_lock.release()
        return info

    def set_speed_callback(self, request, response):
        if self.dashboard is None:
            response.success = False
            response.message = 'Robô não conectado. Clique em Conectar primeiro.'
            return response

        percent = request.percent
        if percent < 0 or percent > VELOCIDADE_MAXIMA_PERMITIDA:
            response.success = False
            response.message = (
                f'Velocidade {percent}% fora do limite permitido '
                f'(0 a {VELOCIDADE_MAXIMA_PERMITIDA}%).'
            )
            return response

        try:
            res = self._send(f'SpeedFactor({percent})')
        except (TimeoutError, socket.error, OSError) as e:
            response.success = False
            response.message = f'Sem resposta do robô: {e}'
            return response
        if not res.startswith('0,'):
            response.success = False
            response.message = f'Robô recusou o comando: {res.strip()}'
            return response

        self._velocidade_pct = int(percent)
        response.success = True
        response.message = f'Velocidade ajustada para {percent}%'
        return response

    def _movj(self, juntas, velocidade=0, aceleracao=0, area=(None, None, '')):
        """Reafirma a velocidade (SpeedFactor) e devolve o comando MovJ, com a
        aceleração limitada pela mesma porcentagem (pelo manual, a aceleração do
        MovJ NÃO é reduzida pela velocidade global, só pelo parâmetro `a`).
        `velocidade`/`aceleracao` > 0: só para este movimento (testes de
        estabilidade); nunca passam de VELOCIDADE_MAXIMA_PERMITIDA.
        `area`: (velocidade máx. %, aceleração máx. %, de onde vem), da área por
        onde o caminho passa e do experimento: a velocidade e a aceleração nunca
        passam deles.
        Devolve (comando, None) ou (None, motivo da recusa)."""
        p = int(velocidade) if velocidade and velocidade > 0 else self._velocidade_pct
        if p is None:
            return None, ('Velocidade ainda não confirmada pelo robô. Mexa no controle '
                          'de velocidade e tente de novo.')
        p = max(1, min(int(p), VELOCIDADE_MAXIMA_PERMITIDA))
        acel = max(1, min(int(aceleracao), VELOCIDADE_MAXIMA_PERMITIDA)) \
            if aceleracao and aceleracao > 0 else p
        v_max, a_max, motivo = area
        nova_p = min(p, int(v_max)) if v_max is not None else p
        nova_a = min(acel, int(a_max)) if a_max is not None else acel
        if (nova_p, nova_a) != (p, acel):
            self.get_logger().info(
                f'Velocidade {nova_p}% e aceleração {nova_a}% (pedido {p}% e {acel}%): {motivo}.')
            self._aviso_area = (f' (velocidade {nova_p}% e aceleração {nova_a}%, limitadas: '
                                f'{motivo})')
            p, acel = nova_p, nova_a
        else:
            self._aviso_area = ''
        res = self._send(f'SpeedFactor({p})', lock_timeout=3.0)
        if not res.startswith('0,'):
            return None, f'Robô não aceitou a velocidade {p}%: {res.strip()}'
        return 'MovJ(joint={' + ', '.join(str(j) for j in juntas) + f'}},a={acel})', None

    def _area_saindo(self, area):
        """Dentro da zona lenta sem descer (subindo ou de lado): MovJ a no máximo
        VEL_SAINDO_ZONA_PCT de velocidade e aceleração."""
        v_max, a_max, motivo = area
        v = VEL_SAINDO_ZONA_PCT if v_max is None else min(v_max, VEL_SAINDO_ZONA_PCT)
        a = VEL_SAINDO_ZONA_PCT if a_max is None else min(a_max, VEL_SAINDO_ZONA_PCT)
        texto = 'a célula de carga está perto da mesa (a menos de 60 mm)'
        return v, a, (f'{motivo}; {texto}' if motivo else texto)

    def get_joints_callback(self, request, response):
        if self.dashboard is None:
            response.success = False
            response.message = 'Robô não conectado. Clique em Conectar primeiro.'
            response.joints = [0.0] * 6
            response.modo_robo = -1
            return response

        try:
            res = self._send('GetAngle()')
        except (TimeoutError, socket.error, OSError) as e:
            response.success = False
            response.message = f'Sem resposta do robô: {e}'
            response.joints = [0.0] * 6
            response.modo_robo = -1
            return response
        try:
            if not res.startswith('0,'):
                raise ValueError(res.strip())
            inner = res.split('{', 1)[1].split('}', 1)[0]
            values = [float(v) for v in inner.split(',')]
            if len(values) != 6:
                raise ValueError(f'esperava 6 valores, recebeu {len(values)}')

            response.success = True
            response.message = 'ok'
            response.joints = values
        except (IndexError, ValueError) as e:
            response.success = False
            response.message = f'Erro ao ler GetAngle(): {e} | resposta: {res.strip()}'
            response.joints = [0.0] * 6
        # O modo do robô vai junto: a interface percebe o drag mode ligado ou
        # desligado pelo botão do braço (RobotMode 6).
        modo = self._modo_robo() if (response.success and self.modo != 'sim') else None
        response.modo_robo = -1 if modo is None else int(modo)
        if modo is not None:
            self._arrastando = (modo == MODO_DRAG)
        return response

    def stop_motion_callback(self, request, response):
        """Para o movimento SEM emergência: Stop() + Continue(), como o
        stop_motion do cr10twin. Stop() freia e limpa a fila de movimentos;
        Continue() deixa a fila pronta para o próximo comando. O robô continua
        habilitado e conectado — não precisa limpar alarme nem reconectar."""
        self._parada_geracao += 1
        self._ultimo_alvo = None
        self._torque_limites = None
        self._motivo_parada = ''

        if self.dashboard is None:
            response.success = False
            response.message = 'Robô não conectado.'
            return response

        mensagens = []
        ok = False
        if self._arrastando:
            mensagens.append(self._sair_do_arrastar()[1])
        for cmd in ('Stop()', 'Continue()'):
            try:
                res = self._send(cmd, lock_timeout=3.0)
                mensagens.append(f'{cmd} -> {res.strip()}')
                if cmd == 'Stop()' and res.startswith('0,'):
                    ok = True
            except (TimeoutError, socket.error, OSError) as e:
                mensagens.append(f'{cmd} -> falhou: {e}')
        self.get_logger().warn('[PARAR MOVIMENTO] ' + ' | '.join(mensagens))
        response.success = ok
        response.message = ('Movimento parado. ' if ok else 'Falha ao parar: ') + \
            ' | '.join(mensagens)
        return response

    def emergency_stop_callback(self, request, response):
        """Roda num grupo/thread dedicado, então esse callback em si nunca fica
        preso atrás de um movimento em andamento. O robô só aceita UMA conexão
        na porta do dashboard, então reaproveita a mesma (self.dashboard) —
        mas com um timeout curto pra não ficar refém se algo travar de vez."""
        self.emergency_stop_flag = True
        self._arrastando = False         # a emergência desabilita o robô
        self._ultimo_alvo = None

        if self.dashboard is None:
            response.success = False
            response.message = 'Robô não está com conexão aberta — use o botão físico de emergência.'
            return response

        messages = []
        ok_any = False
        estop_ok = False
        # EmergencyStop(1) é a sintaxe com parâmetro (aciona); a sem parâmetro fica
        # de fallback caso o firmware use essa. Stop() sempre vai por último.
        for cmd in ('EmergencyStop(1)', 'EmergencyStop()', 'Stop()'):
            if cmd == 'EmergencyStop()' and estop_ok:
                continue
            try:
                res = self._send(cmd, lock_timeout=3.0)
                self.get_logger().warn(f'[PARADA DE EMERGÊNCIA] CMD: {cmd} | RES: {res.strip()}')
                messages.append(f'{cmd} -> {res.strip() or "(sem resposta, conexão fechada pelo robô)"}')
                if res.startswith('0,'):
                    ok_any = True
                    if cmd.startswith('EmergencyStop'):
                        estop_ok = True
            except (TimeoutError, socket.error, OSError) as e:
                messages.append(f'{cmd} -> falhou: {e}')
                self.get_logger().error(f'[PARADA DE EMERGÊNCIA] Falha ao enviar {cmd}: {e}')

        # O robô derruba a conexão quando entra em emergência; fecha a nossa também,
        # assim o próximo "Conectar" abre uma conexão nova e limpa.
        acquired = self.dashboard_lock.acquire(timeout=1.0)
        try:
            if self.dashboard is not None:
                self.dashboard.close()
                self.dashboard = None
        finally:
            if acquired:
                self.dashboard_lock.release()

        response.success = ok_any
        response.message = ' | '.join(messages)
        return response

    def _read_angles(self):
        """Posição real das 6 juntas, ou None se a leitura falhar."""
        try:
            res = self._send('GetAngle()', lock_timeout=3.0)
            if not res.startswith('0,'):
                return None
            inner = res.split('{', 1)[1].split('}', 1)[0]
            values = [float(v) for v in inner.split(',')]
            return values if len(values) == 6 else None
        except (TimeoutError, socket.error, OSError, IndexError, ValueError):
            return None

    @staticmethod
    def _angle_diff(a, b):
        return abs((a - b + 180.0) % 360.0 - 180.0)

    def _wait_until_reached(self, target, goal_handle, feedback_msg, geracao):
        """Espera o robô CHEGAR no destino (lendo a posição real), em vez de um
        tempo fixo. Devolve (resultado, quanto faltava em graus):
        'ok', 'estop', 'stuck' (parou longe), 'timeout'.
        Se não der pra ler a posição, cai no tempo fixo antigo."""
        start = time.time()
        time.sleep(0.5)  # dá tempo do robô começar a andar
        last = None
        still_since = None
        failed_reads = 0
        faltam = 0.0
        while time.time() - start < TEMPO_MAXIMO_MOVIMENTO:
            if self.emergency_stop_flag:
                return 'estop', faltam
            if self._parada_geracao != geracao:
                return 'parado', faltam
            current = self._read_angles()
            if current is None:
                failed_reads += 1
                if failed_reads >= 3:
                    return self._fixed_wait(start, geracao), 0.0
                time.sleep(SLEEP_STEP)
                continue

            faltam = max(self._angle_diff(c, t) for c, t in zip(current, target))
            if goal_handle is not None:
                feedback_msg.status = f'Movendo... faltam {faltam:.1f}°'
                goal_handle.publish_feedback(feedback_msg)
            if faltam <= TOLERANCIA_GRAUS:
                return 'ok', faltam

            moved = last is None or any(abs(c - l) > 0.2 for c, l in zip(current, last))
            if moved:
                still_since = None
            elif still_since is None:
                still_since = time.time()
            elif time.time() - still_since > TEMPO_PARADO_SEM_CHEGAR:
                return 'stuck', faltam
            last = current
            time.sleep(SLEEP_STEP)
        return 'timeout', faltam

    def _fixed_wait(self, start, geracao):
        while time.time() - start < TEMPO_MOVIMENTO:
            if self.emergency_stop_flag:
                return 'estop'
            if self._parada_geracao != geracao:
                return 'parado'
            time.sleep(SLEEP_STEP)
        return 'ok'

    def jog_joint_callback(self, request, response):
        if self.dashboard is None:
            response.success = False
            response.message = 'Robô não conectado. Clique em Conectar primeiro.'
            return response

        if self.emergency_stop_flag:
            response.success = False
            response.message = 'Robô em PARADA DE EMERGÊNCIA. Limpe o alarme e reconecte.'
            return response

        alvo = [float(j) for j in request.joints]
        self._parar_descida_manual()
        ok, motivo, area = self._verificar_movimento(alvo, str(request.experimento or ''))
        if not ok:
            response.success = False
            response.message = motivo
            return response
        plano = self._plano_zona(self._inicio_verificado, alvo)
        if plano is not None and plano['modo'] == 'sair':
            area = self._area_saindo(area)
        elif plano is not None:
            # Abaixo do plano da mesa com a célula: a descida lenta leva até ~1 min,
            # então roda à parte; o resultado chega como aviso.
            geracao = self._parada_geracao
            self._armar_torque(str(request.experimento or ''))

            def descer():
                try:
                    ok, msg = self._executar_descida(alvo, plano, area, geracao, lambda _t: None)
                except (TimeoutError, socket.error, OSError) as e:
                    ok, msg = False, f'Descida interrompida: {e}'
                if not ok and self._parada_geracao == geracao:
                    self.get_logger().warn(msg)
                    self.aviso_pub.publish(String(data=msg))
            self._descida = threading.Thread(target=descer, daemon=True)
            self._descida.start()
            response.success = True
            response.message = (f'Perto da mesa: descendo devagar ({VEL_ZONA_MEDIA_MM_S} e '
                                f'depois {VEL_ZONA_LENTA_MM_S} mm/s) até a célula sentir '
                                'a mesa.')
            return response

        t0 = time.time()
        try:
            self._armar_torque(str(request.experimento or ''))
            cmd, motivo = self._movj(alvo, area=area)
            if cmd is None:
                response.success = False
                response.message = motivo
                return response
            res = self._send(cmd, lock_timeout=3.0)
        except (TimeoutError, socket.error, OSError) as e:
            response.success = False
            response.message = f'Falha ao enviar movimento: {e}'
            return response
        elapsed_ms = (time.time() - t0) * 1000

        response.success = res.startswith('0,')
        if response.success:
            self._ultimo_alvo = alvo
        response.message = (f'MovJ aceito pelo robô em {elapsed_ms:.0f} ms{self._aviso_area}'
                            if response.success else f'Robô recusou: {res.strip()}')
        return response

    def execute_callback(self, goal_handle):
        result = MoveJoint.Result()

        if self.dashboard is None:
            result.success = False
            result.message = 'Robô não conectado. Clique em Conectar primeiro.'
            goal_handle.abort()
            return result

        if self.emergency_stop_flag:
            result.success = False
            result.message = 'Robô em PARADA DE EMERGÊNCIA. Reconecte para liberar o movimento.'
            goal_handle.abort()
            return result

        self._parar_descida_manual()
        geracao = self._parada_geracao
        joints = [float(j) for j in goal_handle.request.joints]

        feedback_msg = MoveJoint.Feedback()
        ok, motivo, area = self._verificar_movimento(
            joints, str(goal_handle.request.experimento or ''))
        if not ok:
            result.success = False
            result.message = motivo
            goal_handle.abort()
            return result
        if self.emergency_stop_flag:
            result.success = False
            result.message = 'Movimento abortado: PARADA DE EMERGÊNCIA acionada.'
            goal_handle.abort()
            return result
        if self._parada_geracao != geracao:
            result.success = False
            result.message = 'Movimento parado pelo usuário (antes de começar).'
            goal_handle.abort()
            return result

        feedback_msg.status = 'Enviando movimento...'
        goal_handle.publish_feedback(feedback_msg)

        plano = self._plano_zona(self._inicio_verificado, joints)
        if plano is not None and plano['modo'] == 'sair':
            area = self._area_saindo(area)
        elif plano is not None:
            self._armar_torque(str(goal_handle.request.experimento or ''))

            def avisar(texto):
                feedback_msg.status = texto
                goal_handle.publish_feedback(feedback_msg)
            try:
                ok, msg = self._executar_descida(joints, plano, area, geracao, avisar)
            except (TimeoutError, socket.error, OSError) as e:
                ok, msg = False, f'Descida interrompida: {e}'
            result.success, result.message = ok, msg
            if ok:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result

        try:
            self._armar_torque(str(goal_handle.request.experimento or ''))
            cmd, motivo = self._movj(joints, int(goal_handle.request.velocidade_pct),
                                     int(goal_handle.request.aceleracao_pct), area)
            aviso_area = self._aviso_area
            if cmd is None:
                result.success = False
                result.message = motivo
                goal_handle.abort()
                return result
            res = self._send(cmd)
        except (TimeoutError, socket.error, OSError) as e:
            result.success = False
            result.message = f'Sem resposta do robô: {e}'
            goal_handle.abort()
            return result

        if res.startswith('0,'):
            self._ultimo_alvo = joints
        if not res.startswith('0,'):
            erro = self._send('GetErrorID()')
            result.success = False
            result.message = f'Comando falhou: {res.strip()} | GetErrorID: {erro.strip()}'
            goal_handle.abort()
            return result

        feedback_msg.status = 'Movendo...'
        goal_handle.publish_feedback(feedback_msg)

        outcome, faltam = self._wait_until_reached(joints, goal_handle, feedback_msg, geracao)

        if outcome == 'estop':
            result.success = False
            result.message = 'Movimento abortado: PARADA DE EMERGÊNCIA acionada.'
            goal_handle.abort()
            return result
        if outcome == 'parado':
            result.success = False
            result.message = self._motivo_parada or 'Movimento parado pelo usuário.'
            goal_handle.abort()
            return result
        if outcome in ('stuck', 'timeout'):
            result.success = False
            motivo = 'parou antes do destino' if outcome == 'stuck' else 'demorou demais'
            result.message = f'O robô {motivo} (faltavam {faltam:.1f}°).'
            goal_handle.abort()
            return result

        result.success = True
        result.message = 'Movimento concluído' + aviso_area
        goal_handle.succeed()
        return result

    def destroy(self):
        self.emergency_stop_flag = True
        if self.dashboard and self._arrastando:
            self._sair_do_arrastar()
        if self.dashboard:
            self._disable_and_close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DobotActionServer()

    # Dois backends ao mesmo tempo brigam pelo robô (um conecta, o outro responde
    # "não conectado"). Dá um tempinho pro ROS descobrir os outros nós e confere.
    end = time.time() + 1.5
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.get_node_names().count('dobot_action_server') > 1:
        node.get_logger().error(
            'Já existe outro dobot_action_server rodando! Feche o outro '
            '(pkill -f dobot_action_server) antes de abrir este.')
        node.destroy_node()
        rclpy.try_shutdown()
        return
    # 6 threads: movimento, jog, leitura, emergência e (no modo sim) a
    # assinatura de /joint_states do gêmeo, com folga.
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    def handle_sigint(signum, frame):
        # Aborta rápido qualquer movimento em andamento (mesmo mecanismo do
        # STOP de emergência), em vez de deixar o processo preso esperando o
        # sleep de até 8s do movimento atual terminar sozinho.
        # try_shutdown() é o que acorda o executor.spin() (só sinalizar não basta:
        # ele fica preso esperando evento e o Ctrl+C nunca terminava).
        node.emergency_stop_flag = True
        rclpy.try_shutdown()

    signal.signal(signal.SIGINT, handle_sigint)
    # Sem isso a thread principal fica presa numa espera em C e o Python nunca
    # chega a executar o handler acima; o timer acorda ela a cada 0,2s.
    node.create_timer(0.2, lambda: None)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

