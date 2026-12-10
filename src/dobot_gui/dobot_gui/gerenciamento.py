"""Aba Gerenciamento: a área dos parâmetros de segurança, protegida por senha.

Junta as abas Campo de Trabalho, Ferramentas e Velocidade e Estabilidade. Só
quem tem a senha entra. Depois de desbloqueada, a área fica aberta até o botão
"Bloquear" ou até fechar o programa (cada abertura começa trancada).

A senha não fica escrita no código: só um resumo dela (PBKDF2-SHA256 com sal).
Isto tranca a INTERFACE. Os arquivos em ~/.config/iris continuam podendo ser
editados por quem usa a conta do computador.
"""
import hashlib
import hmac

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QFrame,
    QGraphicsDropShadowEffect,
    QLabel,
    QHBoxLayout,
    QLineEdit,
    QPushButton,
    QStackedWidget,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from .tema import COR, make_icon
from .widgets import com_icone, rotulo

_SAL = bytes.fromhex('301571be4b7a25949d44efb67536b570')
_RESUMO = bytes.fromhex('e386fba436a891da4fa9accf7e28c942'
                        '16b7fce50fa235af300b36f423f88c73')
_VOLTAS = 200000

TENTATIVAS_ANTES_DE_ESPERAR = 3
ESPERA_APOS_ERROS_S = 10


def senha_confere(senha):
    if not isinstance(senha, str) or not senha:
        return False
    resumo = hashlib.pbkdf2_hmac('sha256', senha.encode('utf-8'), _SAL, _VOLTAS)
    return hmac.compare_digest(resumo, _RESUMO)


class AreaGerenciamento(QWidget):
    NOME = 'Gerenciamento'
    ICONE = 'cadeado'
    DESCRICAO = ('Parâmetros de segurança: campo de trabalho, ferramentas e limites de '
                 'velocidade.')

    def __init__(self, janela, modulos, embrulhar):
        """`modulos`: as abas que ficam aqui dentro. `embrulhar(modulo)` devolve
        a página com rolagem de cada uma (a mesma das outras abas)."""
        super().__init__()
        self.janela = janela
        self.modulos = list(modulos)
        self.desbloqueado = False
        self._erros = 0

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        self.telas = QStackedWidget()
        self.telas.addWidget(self._montar_tranca())
        self.telas.addWidget(self._montar_area(embrulhar))
        lay.addWidget(self.telas)

        self._espera = QTimer(self)
        self._espera.setSingleShot(True)
        self._espera.timeout.connect(self._fim_da_espera)
        self.bloquear(None)

    # ------------------------------------------------------------------
    def _montar_tranca(self):
        tela = QWidget()
        fora = QVBoxLayout(tela)
        fora.setContentsMargins(0, 40, 0, 0)
        linha = QHBoxLayout()
        linha.addStretch()
        c = QFrame()
        c.setObjectName('cartaoSenha')
        c.setFixedWidth(380)
        sombra = QGraphicsDropShadowEffect(c)
        sombra.setBlurRadius(28)
        sombra.setOffset(0, 4)
        sombra.setColor(QColor(15, 30, 40, 38))
        c.setGraphicsEffect(sombra)
        corpo = QVBoxLayout(c)
        corpo.setContentsMargins(36, 32, 36, 32)
        corpo.setSpacing(0)

        selo = QLabel()
        selo.setObjectName('senhaSelo')
        selo.setFixedSize(64, 64)
        selo.setAlignment(Qt.AlignCenter)
        selo.setPixmap(make_icon('cadeado', COR['primaria'], 30).pixmap(30, 30))
        corpo.addWidget(selo, 0, Qt.AlignHCenter)
        corpo.addSpacing(16)
        titulo = rotulo('Área restrita', 'senhaTitulo')
        titulo.setAlignment(Qt.AlignCenter)
        corpo.addWidget(titulo)
        corpo.addSpacing(24)

        self.senha = QLineEdit()
        self.senha.setEchoMode(QLineEdit.Password)
        self.senha.setPlaceholderText('Senha')
        self.senha.returnPressed.connect(self._tentar)
        self.senha.textEdited.connect(self._limpar_erro)
        self._ver_senha = self.senha.addAction(make_icon('olho', COR['texto_fraco'], 18),
                                               QLineEdit.TrailingPosition)
        self._ver_senha.setToolTip('Mostrar a senha')
        self._ver_senha.triggered.connect(self._alternar_ver_senha)
        corpo.addWidget(self.senha)
        corpo.addSpacing(6)
        self.erro_txt = rotulo(' ', 'senhaErro')
        self.erro_txt.setAlignment(Qt.AlignCenter)
        corpo.addWidget(self.erro_txt)          # sempre ocupa a linha: nada pula
        corpo.addSpacing(10)
        self.entrar_btn = QPushButton('Entrar')
        self.entrar_btn.setCursor(Qt.PointingHandCursor)
        self.entrar_btn.clicked.connect(self._tentar)
        corpo.addWidget(self.entrar_btn)

        linha.addWidget(c)
        linha.addStretch()
        fora.addLayout(linha)
        fora.addStretch()
        return tela

    def _alternar_ver_senha(self):
        ver = self.senha.echoMode() == QLineEdit.Password
        self.senha.setEchoMode(QLineEdit.Normal if ver else QLineEdit.Password)
        self._ver_senha.setIcon(make_icon('olho_fechado' if ver else 'olho',
                                          COR['texto_fraco'], 18))
        self._ver_senha.setToolTip('Esconder a senha' if ver else 'Mostrar a senha')

    def _mostrar_erro(self, texto):
        self.erro_txt.setText(texto)
        self.senha.setProperty('erro', True)
        self.senha.style().unpolish(self.senha)
        self.senha.style().polish(self.senha)

    def _limpar_erro(self, *_):
        if self.senha.property('erro'):
            self.erro_txt.setText(' ')
            self.senha.setProperty('erro', False)
            self.senha.style().unpolish(self.senha)
            self.senha.style().polish(self.senha)

    def _montar_area(self, embrulhar):
        area = QWidget()
        lay = QVBoxLayout(area)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        self.abas = QTabWidget()
        self.abas.setObjectName('subAbas')
        self.abas.setDocumentMode(True)
        self.abas.tabBar().setElideMode(Qt.ElideNone)
        for m in self.modulos:
            self.abas.addTab(embrulhar(m, titulo=False), m.NOME)
        self.abas.currentChanged.connect(self._pintar_icones)
        self._pintar_icones()

        # À direita das sub-abas: o selo de desbloqueada e o Bloquear.
        canto = QWidget()
        cl = QHBoxLayout(canto)
        cl.setContentsMargins(0, 4, 8, 6)
        cl.setSpacing(10)
        selo = QLabel()
        selo.setPixmap(make_icon('cadeado_aberto', COR['sucesso'], 14).pixmap(14, 14))
        cl.addWidget(selo)
        aberta = rotulo('Desbloqueado', 'seloAberto')
        aberta.setToolTip('Fica desbloqueado até clicar em Bloquear ou fechar o programa.')
        cl.addWidget(aberta)
        self.bloquear_btn = com_icone(QPushButton('Bloquear'), 'cadeado', COR['texto'])
        self.bloquear_btn.setObjectName('secundario')
        self.bloquear_btn.setProperty('compacto', True)
        self.bloquear_btn.setCursor(Qt.PointingHandCursor)
        self.bloquear_btn.clicked.connect(lambda: self.bloquear('botão'))
        cl.addWidget(self.bloquear_btn)
        self.abas.setCornerWidget(canto, Qt.TopRightCorner)
        lay.addWidget(self.abas, 1)
        return area

    def _pintar_icones(self, *_):
        atual = self.abas.currentIndex()
        for i, m in enumerate(self.modulos):
            self.abas.setTabIcon(i, make_icon(m.ICONE, COR['primaria'] if i == atual
                                              else COR['texto_fraco']))

    # ------------------------------------------------------------------
    def _tentar(self):
        if not self.entrar_btn.isEnabled():
            return
        senha = self.senha.text()
        self.senha.clear()
        if senha_confere(senha):
            self._erros = 0
            self._limpar_erro()
            self.desbloquear()
            return
        self._erros += 1
        self.janela.log('Gerenciamento: senha errada.')
        if self._erros >= TENTATIVAS_ANTES_DE_ESPERAR:
            self._erros = 0
            self.entrar_btn.setEnabled(False)
            self.senha.setEnabled(False)
            self._mostrar_erro(f'Senha errada. Espere {ESPERA_APOS_ERROS_S} s.')
            self._espera.start(ESPERA_APOS_ERROS_S * 1000)
        else:
            self._mostrar_erro('Senha errada.')

    def _fim_da_espera(self):
        self.entrar_btn.setEnabled(True)
        self.senha.setEnabled(True)
        self._limpar_erro()
        self.senha.setFocus()

    def desbloquear(self):
        self.desbloqueado = True
        self.telas.setCurrentIndex(1)
        self.janela.log('Gerenciamento desbloqueado.')

    def bloquear(self, motivo='botão'):
        """Volta para a tela da senha. `motivo` None: sem mensagem no registro."""
        estava = self.desbloqueado
        self.desbloqueado = False
        self.senha.clear()
        if self.senha.echoMode() != QLineEdit.Password:
            self._alternar_ver_senha()
        self.telas.setCurrentIndex(0)
        for m in self.modulos:
            recolher = getattr(m, 'ao_bloquear', None)
            if callable(recolher):
                recolher()
        if estava and motivo:
            self.janela.log('Gerenciamento trancado.')

    def mostrar_modulo(self, modulo):
        i = self.modulos.index(modulo)
        self.abas.setCurrentIndex(i)

    def showEvent(self, ev):
        super().showEvent(ev)
        if not self.desbloqueado and self.senha.isEnabled():
            QTimer.singleShot(0, self.senha.setFocus)
