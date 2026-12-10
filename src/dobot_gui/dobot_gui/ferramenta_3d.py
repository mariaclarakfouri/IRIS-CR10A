"""Como cada ferramenta aparece nos robôs virtuais: o Robô 3D da interface e o
gêmeo no Gazebo usam as mesmas peças.

Cada peça: uma malha (STL) ou um cilindro/esfera, a posição dela no referencial do
flange (Link6, em metros) e a cor.

- Célula de carga FA7155: as malhas do modelo do gêmeo (flange fixo, célula,
  acoplador e ponteira), nas alturas de cr10_robot_com_celula.xacro.
- Mão COVVI: o acoplador e a mão (dedos abertos) já montados no flange
  (meshes/covvi, ver o NOTICE do dobot_twin).
- Outra ferramenta cadastrada: um cilindro com o comprimento e o raio dela e, se a
  ponta é deslocada para o lado, uma bolinha na ponta.
- Nada: nenhuma peça.

Sem Qt nem ROS aqui: o nó do gêmeo também importa este módulo.
"""
import os

from .seguranca import NOME_CELULA, NOME_MAO_COVVI

CINZA_ACO = (0.62, 0.63, 0.66, 1.0)
AZUL_IMPRESSO = (0.20, 0.42, 0.85, 1.0)
PRETO = (0.06, 0.06, 0.07, 1.0)
CINZA_MAO = (0.30, 0.31, 0.34, 1.0)
LARANJA = (0.95, 0.55, 0.20, 1.0)
VERMELHO = (0.90, 0.25, 0.25, 1.0)

# (arquivo em meshes/celula, altura da base da peça acima do flange em m, cor)
PECAS_CELULA = (
    ('fa7155_flange_fixo.stl', 0.0, CINZA_ACO),
    ('fa7155_sensor.stl', 0.0004, CINZA_ACO),
    ('acoplador_celula_hotswap.stl', 0.0372, AZUL_IMPRESSO),
    ('ponteira_F_retangular_15x17.stl', 0.0497, AZUL_IMPRESSO),
)
PECAS_MAO = (
    ('acoplador_protese.stl', PRETO),
    ('mao_covvi.stl', CINZA_MAO),
)
# No Robô 3D da interface a malha completa da mão (peças finas) se desmancha quando
# é simplificada. Lá vão envoltórios de cada peça (sólidos fechados, poucos
# triângulos), que o Robô 3D desenha sem simplificar: um para o robô parado e um
# mais leve para o robô andando.
PECAS_MAO_3D = {
    False: (('acoplador_protese_3d.stl', PRETO), ('mao_covvi_3d.stl', CINZA_MAO)),
    True: (('acoplador_protese_3d_leve.stl', PRETO), ('mao_covvi_3d_leve.stl', CINZA_MAO)),
}
RAIO_MINIMO_M = 0.010      # cilindro de uma ferramenta sem raio: aparece fininho
RAIO_PONTA_M = 0.008


def pasta_malhas():
    """meshes/ do dobot_twin (instalado ou, sem ele, no código)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        caminho = os.path.join(get_package_share_directory('dobot_twin'), 'meshes')
        if os.path.isdir(caminho):
            return caminho
    except Exception:       # noqa: BLE001
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(__file__))),
                        'dobot_twin', 'meshes')


def _malha(sub, arquivo, z, cor, pronta=False):
    return {'malha': os.path.join(pasta_malhas(), sub, arquivo), 'escala': 0.001,
            'xyz': (0.0, 0.0, z), 'cor': cor, 'pronta': pronta}


def pecas(ferramenta, robo_3d=None):
    """As peças da ferramenta ([] se nada na ponta). `robo_3d`: None para o gêmeo
    (malhas completas); False/True para o Robô 3D da interface parado/andando."""
    if not ferramenta:
        return []
    nome = ferramenta.get('nome')
    if nome == NOME_CELULA:
        if robo_3d is not None:
            # No Robô 3D: as mesmas peças já simplificadas (por quádricas, *_3d.stl).
            fim = '_3d_leve.stl' if robo_3d else '_3d.stl'
            return [_malha('celula', a[:-4] + fim, z, c, pronta=True)
                    for a, z, c in PECAS_CELULA]
        return [_malha('celula', a, z, c) for a, z, c in PECAS_CELULA]
    if nome == NOME_MAO_COVVI:
        if robo_3d is not None:
            return [_malha('covvi', a, 0.0, c, pronta=True) for a, c in PECAS_MAO_3D[robo_3d]]
        return [_malha('covvi', a, 0.0, c) for a, c in PECAS_MAO]
    comprimento = float(ferramenta.get('comprimento_mm') or 0) / 1000
    if comprimento <= 0:
        return []
    raio = max(float(ferramenta.get('raio_mm') or 0) / 1000, RAIO_MINIMO_M)
    saida = [{'cilindro': (raio, comprimento), 'xyz': (0.0, 0.0, comprimento / 2),
              'cor': LARANJA}]
    dx = float(ferramenta.get('desvio_x_mm') or 0) / 1000
    dy = float(ferramenta.get('desvio_y_mm') or 0) / 1000
    if dx or dy:
        saida.append({'esfera': RAIO_PONTA_M, 'xyz': (dx, dy, comprimento), 'cor': VERMELHO})
    return saida


def chave(ferramenta):
    """O que muda o desenho: para saber se precisa redesenhar."""
    if not ferramenta:
        return None
    return (ferramenta.get('nome'),) + tuple(
        round(float(ferramenta.get(k) or 0), 3)
        for k in ('comprimento_mm', 'raio_mm', 'desvio_x_mm', 'desvio_y_mm'))


def _geometria(p):
    if 'malha' in p:
        e = p['escala']
        return f'<mesh filename="file://{p["malha"]}" scale="{e} {e} {e}"/>'
    if 'cilindro' in p:
        r, h = p['cilindro']
        return f'<cylinder radius="{r}" length="{h}"/>'
    return f'<sphere radius="{p["esfera"]}"/>'


def urdf(ferramenta, pai='Link6', leve=False):
    """Pedaço de URDF com as peças presas ao flange (para o Robô 3D; `leve`: o
    modelo do robô andando). Peças 'ferramenta_pronta_*' não são simplificadas."""
    partes = []
    for i, p in enumerate(pecas(ferramenta, robo_3d=leve)):
        x, y, z = p['xyz']
        cor = ' '.join(f'{v:.3f}' for v in p['cor'])
        nome = f'ferramenta_pronta_{i}' if p.get('pronta') else f'ferramenta_{i}'
        partes.append(f'''
  <link name="{nome}">
    <visual>
      <geometry>{_geometria(p)}</geometry>
      <material name="ferramenta_cor_{i}"><color rgba="{cor}"/></material>
    </visual>
  </link>
  <joint name="ferramenta_junta_{i}" type="fixed">
    <origin xyz="{x} {y} {z}" rpy="0 0 0"/>
    <parent link="{pai}"/>
    <child link="{nome}"/>
  </joint>''')
    return '\n'.join(partes)


def sdf(ferramenta, nome_modelo='ferramenta'):
    """Modelo do Gazebo só com a parte visual (sem colisão, sem gravidade): ele é
    posto no flange do gêmeo a cada instante pelo nó gemeo_ferramenta."""
    visuais = []
    for i, p in enumerate(pecas(ferramenta)):
        x, y, z = p['xyz']
        cor = ' '.join(f'{v:.3f}' for v in p['cor'])
        if 'malha' in p:
            e = p['escala']
            geo = f'<mesh><uri>file://{p["malha"]}</uri><scale>{e} {e} {e}</scale></mesh>'
        elif 'cilindro' in p:
            r, h = p['cilindro']
            geo = f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'
        else:
            geo = f'<sphere><radius>{p["esfera"]}</radius></sphere>'
        visuais.append(f'''
      <visual name="peca_{i}">
        <pose>{x} {y} {z} 0 0 0</pose>
        <geometry>{geo}</geometry>
        <material><ambient>{cor}</ambient><diffuse>{cor}</diffuse>
          <specular>0.2 0.2 0.2 1</specular></material>
      </visual>''')
    return f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{nome_modelo}">
    <static>false</static>
    <link name="corpo">
      <gravity>false</gravity>
      <kinematic>true</kinematic>
      <inertial><mass>0.01</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>
      {''.join(visuais)}
    </link>
  </model>
</sdf>'''
