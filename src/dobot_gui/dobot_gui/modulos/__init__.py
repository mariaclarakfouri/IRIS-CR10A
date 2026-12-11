"""Módulos da plataforma, na ordem em que aparecem na barra lateral.

Para acrescentar um módulo, importe a classe e coloque-a nesta lista
(veja modulos/base.py).
"""
from .campo_experimento import CampoExperimento
from .campo_trabalho import CampoTrabalho
from .celula_carga import CelulaCarga
from .controle_juntas import ControleJuntas
from .estabilidade import Estabilidade
from .ferramentas import Ferramentas
from .protese import Protese
from .registro import Registro
from .robo_3d import Robo3D

MODULOS = [ControleJuntas, CelulaCarga, Protese, Ferramentas, CampoTrabalho, CampoExperimento,
           Estabilidade, Robo3D]

# Estes ficam dentro da aba Gerenciamento, que pede senha: mexem nos parâmetros
# de segurança (campo de trabalho, ferramentas, limites de velocidade).
MODULOS_GERENCIAMENTO = [CampoTrabalho, Ferramentas, Estabilidade]

# O Registro fica separado, no fim da barra lateral (é da plataforma, não um ensaio).
MODULO_REGISTRO = Registro
