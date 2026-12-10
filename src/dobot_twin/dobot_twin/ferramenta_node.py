"""Ferramenta na ponta do gêmeo (Gazebo).

A ferramenta é escolhida na aba Campo do Experimento da interface e fica em
seguranca.FERRAMENTA_PATH. Este nó confere o arquivo a cada segundo: mudou, ele
tira do Gazebo a ferramenta antiga e põe a nova (um modelo só com a parte visual,
desenhado por dobot_gui.ferramenta_3d, o mesmo desenho do Robô 3D da interface).

O robô do Gazebo é sempre o CR10 sem nada no flange; a ferramenta é um modelo à
parte, sem colisão nem gravidade, posto no lugar do flange (cr10::Link6) a cada
instante. Assim ela troca sem fechar o Gazebo.

Precisa do plugin gazebo_ros_state no mundo (/gazebo/get_entity_state e
/gazebo/set_entity_state): o laboratorio.world tem. No cenário vazio a ferramenta
não aparece no gêmeo.
"""
import os

import rclpy
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import DeleteEntity, GetEntityState, SetEntityState, SpawnEntity
from rclpy.node import Node

from dobot_gui import ferramenta_3d
from dobot_gui.seguranca import FERRAMENTA_PATH, ler_ferramenta_na_ponta

PREFIXO = 'iris_ferramenta'   # cada troca põe um modelo com nome novo (iris_ferramenta_N)
FLANGE = 'cr10::Link6'
SEGUIR_HZ = 30.0
CONFERIR_S = 0.25
DESISTIR_S = 10.0              # uma troca sem resposta por isto é abandonada e refeita
AVISAR_SEM_ESTADO_S = 30.0     # o Gazebo demora para subir: só avisa depois disto


class GemeoFerramenta(Node):

    def __init__(self):
        super().__init__('gemeo_ferramenta')
        self._spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self._apagar = self.create_client(DeleteEntity, '/delete_entity')
        self._ler = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self._por = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self._marca = 'nenhuma'        # (mtime, tamanho) do arquivo já tratado
        self._chave = None             # desenho que está no Gazebo (None = nada)
        self._modelo = None            # nome do modelo no Gazebo (None = nenhum)
        self._n = 0
        self._trocando_desde = None    # instante em que a troca começou (None = parada)
        self._seguindo_desde = None
        self._inicio = self.get_clock().now()
        self._avisou_sem_estado = False
        self.create_timer(CONFERIR_S, self._conferir)
        self.create_timer(1.0 / SEGUIR_HZ, self._seguir)

    def _agora(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _ocupado(self, desde):
        return desde is not None and self._agora() - desde < DESISTIR_S

    # --- trocar a ferramenta ---

    def _conferir(self):
        if self._ocupado(self._trocando_desde) or not (self._spawn.service_is_ready()
                                                       and self._apagar.service_is_ready()):
            return
        if self._trocando_desde is not None:       # a anterior travou: refaz do zero
            self.get_logger().warn('A troca de ferramenta no gêmeo não respondeu; tentando '
                                   'de novo.')
            self._trocando_desde = None
            self._marca = 'nenhuma'
        try:
            st = os.stat(FERRAMENTA_PATH)
            marca = (st.st_mtime_ns, st.st_size)
        except OSError:
            marca = None
        if marca == self._marca:
            return
        self._marca = marca
        f = ler_ferramenta_na_ponta()
        chave = ferramenta_3d.chave(f) if ferramenta_3d.pecas(f) else None
        if chave == self._chave:
            return
        self._trocando_desde = self._agora()
        self.get_logger().info(f'Ferramenta na ponta do gêmeo: {f["nome"]}.')
        antigo = self._modelo
        if chave is None:
            self._tirar(antigo)
            self._modelo, self._chave = None, None
            self._trocando_desde = None
            return
        # A nova entra já no lugar do flange, com nome novo (pôr de novo um nome que
        # acabou de ser apagado faz a janela do Gazebo às vezes não mostrar o
        # modelo); depois a antiga sai.
        req = GetEntityState.Request()
        req.name = FLANGE
        req.reference_frame = 'world'
        if self._ler.service_is_ready():
            self._ler.call_async(req).add_done_callback(
                lambda fut: self._colocar(f, chave, antigo, fut))
        else:
            self._colocar(f, chave, antigo, None)

    def _colocar(self, f, chave, antigo, fut_flange):
        self._n += 1
        nome = f'{PREFIXO}_{self._n}'
        req = SpawnEntity.Request()
        req.name = nome
        req.xml = ferramenta_3d.sdf(f, nome)
        req.reference_frame = 'world'
        try:
            resp = fut_flange.result() if fut_flange is not None else None
            if resp is not None and resp.success:
                req.initial_pose = resp.state.pose
        except Exception:       # noqa: BLE001 — nasce na origem e o seguir a leva
            pass

        def pronto(fut):
            try:
                ok = fut.result().success
                msg = fut.result().status_message
            except Exception as e:      # noqa: BLE001
                ok, msg = False, str(e)
            if ok:
                self._modelo, self._chave = nome, chave
                self._tirar(antigo)
            else:
                self.get_logger().warn(f'Não deu para pôr a ferramenta no gêmeo: {msg}')
                self._marca = 'nenhuma'          # tenta de novo na próxima conferida
            self._trocando_desde = None
        self._spawn.call_async(req).add_done_callback(pronto)

    def _tirar(self, nome):
        if not nome:
            return
        req = DeleteEntity.Request()
        req.name = nome
        self._apagar.call_async(req)

    # --- manter a ferramenta no flange ---

    def _seguir(self):
        modelo = self._modelo
        if modelo is None or self._ocupado(self._seguindo_desde):
            return
        if not (self._ler.service_is_ready() and self._por.service_is_ready()):
            espera = (self.get_clock().now() - self._inicio).nanoseconds / 1e9
            if not self._avisou_sem_estado and espera > AVISAR_SEM_ESTADO_S:
                self._avisou_sem_estado = True
                self.get_logger().warn('Sem /gazebo/get_entity_state: a ferramenta não segue '
                                       'o flange (o mundo precisa do plugin gazebo_ros_state).')
            return
        self._seguindo_desde = self._agora()
        req = GetEntityState.Request()
        req.name = FLANGE
        req.reference_frame = 'world'
        self._ler.call_async(req).add_done_callback(lambda fut: self._ao_ler_flange(fut, modelo))

    def _ao_ler_flange(self, fut, modelo):
        try:
            resp = fut.result()
        except Exception:       # noqa: BLE001
            resp = None
        if resp is None or not resp.success or modelo != self._modelo:
            self._seguindo_desde = None
            return
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = modelo
        req.state.pose = resp.state.pose
        req.state.reference_frame = 'world'

        def pronto(_fut):
            self._seguindo_desde = None
        self._por.call_async(req).add_done_callback(pronto)


def main(args=None):
    rclpy.init(args=args)
    node = GemeoFerramenta()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
