<div align="center">

# IRIS CR10A

**Interface Robótica de Inspeção Sensorial** para o robô colaborativo Dobot CR10A.

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic%2011-FCBA28)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Robô Dobot CR10A](https://img.shields.io/badge/Rob%C3%B4-Dobot%20CR10A-2563EB)

</div>

---

## O que tem hoje

A base da interface:

- **Conexão** com o controlador do CR10A pela rede (TCP/IP): conectar, desconectar, limpar
  alarme.
- **Controle Juntas**: movimento de cada junta em tempo real e a **home** (com **Ir para a
  home** e **Alterar home**).
- **Velocidade** ajustável na barra do robô (até 50%).
- **Drag mode**: o braço fica solto para ser guiado com a mão. O botão funciona como o
  Conectar: liga e fica ligado (o estado mostra "Drag mode"); para sair, aperte o botão no
  robô ou clique em **Desabilitar drag**. A interface percebe quando o robô entra ou sai do
  drag mode pelo botão do braço. Fica na barra de cima e no cartão da home. Só no robô real.
- **Parar movimento** e **EMERGÊNCIA**.
- **Célula de Carga** (FA7155): força e momento ao vivo em gráfico e tara.
- **Prótese** (mão COVVI): tudo o que o cr10twin controla na mão real. Só conecta com a
  **Mão COVVI** escolhida como ferramenta na ponta (aba Campo do Experimento); trocar de
  ferramenta com a mão conectada desliga a mão. Para testar a mão sozinha, fora do robô,
  marque **Mão na bancada**: conecta sem o robô e sem escolher a ferramenta.
  **Diagnóstico da mão** pergunta à caixa ECI se ela e a mão estão conectadas, ligadas e
  com erro, a bateria e o erro de cada dedo; depois de ligar a energia, a aba confere com a
  caixa se a mão ligou de fato. As mensagens do driver ficam em
  `~/.config/iris/covvi_driver.log`. O IP da mão vem do que o cr10twin guardou neste
  computador (`~/.config/touch_pack/robot.json`), quando existe; e, como no cr10twin, a
  mão só conta como conectada quando o driver confirma (até 40 s). **Conectar** sobe o
  driver da COVVI (`covvi_hand_driver`) com o IP da mão, liga o canal ECI e a energia (LED
  azul); um vigia confere o driver a cada 2 s e, se ele cair, tenta de novo depois de 15 s.
  **Desconectar** (e fechar a interface) corta a energia esperando a resposta e encerra o
  driver. Barras dos cinco dedos e da rotação do polegar em graus (0–90°, rotação 0–60°),
  enviadas 60 ms depois de a barra parar, com a velocidade da mão (15–100%); **Abrir**,
  **Apontar** e **Fechar**; as 14 pegadas de fábrica da COVVI e os gestos do cr10twin;
  **Parar dedos**. **Sequência de movimentos**: grave a posição das barras como Mov 1,
  Mov 2, Mov 3… (nome e pausa editáveis, Subir/Descer, Regravar, Ir para, Apagar) e
  **Rodar sequência** leva a mão de uma a outra, na ordem, quantas repetições quiser: espera
  cada posição ser alcançada (a até 4°, pela posição medida; no máximo 8 s, para o caso de
  um dedo segurar algo) e depois a pausa da linha. **Parar sequência** para também os dedos;
  a sequência fica salva nas configurações. A tabela de sensores mostra, por dedo, a posição medida, o toque, a
  corrente do motor e o estado, e embaixo a pegada atual, temperatura, umidade, bateria e
  orientação. Os pacotes da COVVI ficam no workspace do cr10twin (`~/install`, ou a pasta
  em `IRIS_COVVI_WS`); o `abrir_interface.sh` carrega só esses dois.
- **Robô 3D**: o CR10A em 3D seguindo o robô em tempo real, com a ferramenta que estiver na
  ponta. O botão **Comandar o real pelo 3D** (no gêmeo: "Comandar o gêmeo pelo 3D") mostra um
  robô-alvo translúcido: arraste uma peça dele ou digite os ângulos. A cada mudança, o caminho
  da posição atual até o alvo é conferido com o mesmo verificador do servidor (campo,
  obstáculos e ferramenta na ponta): o alvo fica verde ou vermelho, com o motivo. Arrastado
  com o mouse, o alvo para na borda do campo de trabalho com o robô INTEIRO dentro do campo
  desenhado (`VerificadorCampo.avaliar_no_3d`: o casco de cada peça e da ferramenta, além
  de mesa, paredes e teto) e cada junta no limite do robô (J3 ±160°). Só digitando nas
  caixas ele pode ficar fora, e aí fica vermelho. A segurança do movimento (servidor) segue
  conferindo o flange e a ponta da ferramenta contra o campo, como antes. Mexer no
  alvo não move nada; **Mover o robô até o alvo** só funciona com o alvo verde, o robô parado
  e a velocidade até 30%, pede confirmação, e o servidor confere tudo de novo antes de mover.
  O 3D mostra o **campo de trabalho** calculado pela base (o que vale na segurança) e a mesa.
  **Simular torque**: um robô-alvo que se arrasta pelo 3D e só anda dentro do campo (para na
  borda). Pegando na ponta (punho, flange ou ferramenta, ou até ~45 px dela), o mouse leva a
  ponta e o braço acompanha, com a ferramenta sempre apontando para o mesmo lado (cinemática
  inversa, `dobot_gui/cinematica.py`; Shift = ajuste fino, Ctrl = girar só a junta da peça);
  pegando no braço ou na base, gira a junta dela. Pegar na ponta do robô sem nenhum modo
  ligado já liga o Simular torque; clicar longe do robô gira a câmera. Os movimentos do
  mouse que chegam enquanto um passo é calculado viram um passo só (o arrasto não acumula
  atraso), e um passo grande da ponta é conferido no campo a cada 3 cm. Com o robô-alvo
  na tela, o fundo, o campo e o robô de verdade ficam numa imagem pronta: arrastando, só o
  alvo é desenhado de novo. Ao lado, o torque esperado de J1, J2 e J3 naquela posição, na velocidade escolhida,
  e o maior de cada junta na simulação, com e sem a folga de 15%. É o mesmo modelo do limite
  de torque do Campo do Experimento (`dobot_gui/torque.py`). Nada se move no robô.
  O braço e a célula são desenhados com malhas já simplificadas por quádricas
  (`robot3d/meshes/cr10/*_3d*.stl` e `dobot_twin/meshes/celula/*_3d*.stl`), que mantêm a forma
  das peças também com o robô andando.
- **Gerenciamento** (com senha): junta as abas que mexem nos parâmetros de segurança,
  **Campo de Trabalho**, **Ferramentas** e **Velocidade e Estabilidade**, como sub-abas. Para
  entrar, a interface pede a senha de gerenciamento (a senha não fica no código, só um resumo
  dela). Depois de 3 senhas erradas, espera 10 s. Depois de desbloqueada, a área fica aberta
  (mesmo indo para outras abas) até clicar em **Bloquear** (ao lado das sub-abas) ou fechar o
  programa; cada abertura do programa começa trancada. É uma trava da interface: os arquivos em
  `~/.config/iris` continuam podendo ser editados por quem usa a conta do computador.
- **Ferramentas** (no Gerenciamento): as ferramentas cadastradas e as medidas de cada uma (comprimento,
  desvio, raio, massa). Já vêm cadastradas a célula de carga FA7155 e a mão COVVI (prótese):
  219 mm de comprimento e 118 mm de raio, medidos nas malhas da mão do projeto do gêmeo com os
  dedos abertos (o pior caso), e 0,65 kg (mão + acoplador, estimado; vale pesar).
- **Campo de Trabalho** (no Gerenciamento): grava os pontos medidos no laboratório (base e teto), cada um com
  nome, os 6 ângulos do robô e a ferramenta na ponta, em `~/.config/iris/pontos_campo.csv`.
  Os pontos são os mesmos em todos os computadores: vão e vêm sozinhos pelo GitHub, num ramo
  só deles (`pontos-campo`), sem levar código. Sem internet, ficam salvos e vão depois.
  A gravação e os pontos gravados (a tabela e o robô 3D do campo medido) ficam ocultos:
  aparecem nos botões **Gravar pontos** e **Mostrar pontos do campo de trabalho** e voltam a
  ficar ocultos quando a área é bloqueada.
  Com o robô 3D da aba: o campo de trabalho calculado em volta do robô (os pontos são
  juntados em planos pela altura; cada plano tem como borda o contorno dos pontos em volta,
  os pontos "mesa" e "começo …" só dão a altura do plano; entre dois planos a parede vai
  em linha reta de um contorno ao outro, sem passar do alcance do braço), clicar num ponto
  mostra ele em azul, e "Levar até o ponto" move o robô (ou o gêmeo) até lá.
  Um segundo robô 3D mostra o **campo calculado pela base**: paredes verticais subindo do
  contorno dos pontos da base, cortadas pelo alcance do braço com a ponta para baixo
  (cinemática inversa), sem passar do campo medido.
- **Campo do Experimento**: escolha um experimento (por enquanto, Controle das Juntas) e
  desenhe numa vista de cima da mesa o polígono onde ele pode trabalhar, com uma faixa de
  alturas. O campo do experimento é o campo de trabalho geral dentro desse corte (o corte só
  diminui, nunca aumenta), e o campo geral não muda. Os movimentos da aba do experimento são
  conferidos também contra o corte. Os cortes ficam em `~/.config/iris/campos_experimentos.json`.
  Na mesma aba, **velocidade, aceleração e torque do experimento**: a aba mostra o que foi
  testado e vale para o campo desenhado (velocidade e aceleração até o máximo das áreas que o
  desenho toca) e deixa escolher os limites do experimento dentro disso. O **torque** da J1, J2
  e J3 é calculado sozinho para o campo desenhado e a velocidade escolhida
  (`dobot_gui/torque.py`): torque esperado = fator × peso do braço pelo modelo do CR10A +
  atrito + k × %, com os números ajustados nos testes estáveis do robô real, no maior caso entre
  as posições do campo, mais 15% de folga. O servidor limita a velocidade e a aceleração dos
  movimentos do experimento e, no robô real, para o movimento se o torque de uma junta passar
  do limite. Ficam em `~/.config/iris/limites_experimentos.json`.
  **É aqui que se escolhe a ferramenta na ponta** (da lista da aba Ferramentas, ao lado do
  experimento): cada experimento guarda a sua, e escolher o experimento ou a ferramenta dele
  põe ela na ponta do IRIS inteiro (`~/.config/iris/ferramenta_na_ponta.json`). Na hora, sem
  fechar nada: o **gêmeo** (Gazebo) e os **robôs 3D** da interface passam a mostrar a
  ferramenta no flange, o **servidor** confere todos os movimentos com o comprimento e o raio
  dela, o torque calculado leva o peso dela (o ajuste continua nos testes, feitos sem
  ferramenta) e as posições do campo são conferidas com ela. As medidas ficam guardadas com o
  experimento: mudar ou apagar a ferramenta na aba Ferramentas não muda o experimento até ela
  ser escolhida de novo. No gêmeo, a ferramenta é um modelo à parte, sem colisão, posto no
  flange a cada instante (nó `gemeo_ferramenta`); a força simulada da célula não existe mais.
  **Registrar experimento** (botão no alto da aba): abre uma janela para dar um nome à
  combinação que está valendo (tipo de experimento, ferramenta, corte do campo, velocidade,
  aceleração e torque) e salvar. Ela aparece no fim da aba, em **Experimentos salvos**, de onde
  dá para carregar (põe tudo de volta de uma vez) ou apagar. O registro guarda o que está
  salvo: se o corte ou os limites da tela ainda não foram salvos, a aba pede para salvar antes.
  Ficam em `~/.config/iris/experimentos_registrados.json`.
- **Velocidade e Estabilidade** (no Gerenciamento): calibração no olhômetro. Em posições de teste, o robô faz
  um vaivém de uma junta (J1, J2 ou J3) com a velocidade e a aceleração escolhidas; a pessoa
  responde "estável" ou "balançou". Cada teste guarda o que o robô fez de verdade (até onde a
  junta foi para cada lado, com aviso se ela foi bem menos do que o mandado; velocidade
  e aceleração da junta, pela leitura do robô, e o maior torque de cada junta, só no robô real).
  O vaivém pode ir para os dois lados ou só para um (lado + ou lado −), em qualquer posição;
  a aba mostra o limite de cada junta em cada posição, separado por lado, e sugere o próximo
  degrau daquele lado. Dá para apagar os testes de uma posição ou de todas (as posições
  ficam, e uma cópia do arquivo de antes é guardada ao lado). O botão
  "Calcular as 6 posições sugeridas" escolhe, pelos pontos do campo e pelas massas do modelo
  (dobot_gui/esforco.py: inércia que a J1 e a J2 aceleram), o maior esforço da J1, o maior da
  J2, o menor (referência) e três de esforço médio em direções diferentes. Os testes
  ficam em `~/.config/iris/calibracao_estabilidade.json`; o limite de 30% do lado da
  Sugerida 2 já vale na segurança (ver abaixo).
- **Segurança dos movimentos**: todo movimento por comando (juntas, Home, Robô 3D, levar até
  um ponto) é conferido pelo servidor antes de ir para o robô. O caminho inteiro do MovJ é
  calculado (cinemática direta, a cada 0,5° nas juntas); se o flange, ou a ponta da
  ferramenta na ponta, sairia do campo calculado pela base em qualquer momento, o
  movimento é recusado e a interface avisa que o ponto não é seguro. Os **obstáculos** são
  conferidos com o robô inteiro (braço, cotovelo, antebraço, punho, flange e ferramenta, pelas
  malhas 3D): nenhuma peça pode descer abaixo do tampo da mesa (altura pelo ponto "mesa"),
  passar das paredes retas do computador e da esquerda, nem subir acima do teto. Paredes e
  teto ficam onde o corpo do robô chegou na medição (`PAREDES` e `TETO_MM` em
  `dobot_gui/seguranca.py`). No drag mode
  (guiar com a mão) não há comando para recusar: o servidor acompanha a posição do robô (~25
  vezes por segundo, olhando também 0,15 s à frente pela velocidade) e, se ele for sair do
  campo ou bater num obstáculo, desliga o drag e o robô trava onde está. Sem leitura da
  posição por mais de 0,5 s, o drag também desliga.
  **Velocidade por área:** do lado direito do campo, olhando de cima (do outro lado da base em
  relação à parede da esquerda, onde fica a Sugerida 2), a mesa balançou nos testes de
  estabilidade; ali a velocidade e a aceleração ficam em no máximo **30%**. Se qualquer parte
  do caminho passa por essa área, o movimento inteiro vai a 30%, e a interface avisa. As
  áreas ficam em `AREAS_VELOCIDADE` (`dobot_gui/seguranca.py`).
  **Célula de carga na ponta — a mesa achada pela força** (como no cr10twin): com a célula
  escolhida como ferramenta, o plano da mesa não para a ferramenta (o resto do robô continua
  parando nele). Um movimento que chega perto da mesa vai normal até o acoplador ficar a
  **60 mm** do vidro e, dali, o servidor manda o caminho aos poucos por ServoJ (30 ms),
  vigiando `/celula/wrench`: a no máximo **2 mm/s** até 28,19 mm do vidro (o plano da mesa) e
  **0,5 mm/s** abaixo, como a descida do cr10twin (freia antes, rasteja no fim). Assim qualquer
  ponteira de até ~60 mm encosta devagar, sem precisar medir. A força conta a partir da que
  havia ao começar a descer; na primeira leitura acima de **0,12 N** o robô para, confirma o
  toque parado (3 leituras em até 1 s) e avisa "Mesa encontrada" com a distância do acoplador
  ao vidro (o tamanho da ponteira); acima de **15 N** cancela. Daí ele só sobe ou anda sem
  descer (subir ou andar a menos de 60 mm do vidro vai a 1%); 1 mm acima do toque, libera.
  Ponteira com mais de 60 mm encostaria antes, na velocidade normal.
  A ferramenta desce no máximo **26,19 mm** abaixo do plano: com a célula sem ponta, no plano
  da mesa, o acoplador fica a 28,19 mm do vidro (medido em 11/12/2026), menos 2 mm de folga.
  Sem leitura da célula, para a 60 mm do vidro. No drag mode o plano continua parando a
  célula. Os números ficam em `dobot_gui/seguranca.py` (`ACOPLADOR_ATE_VIDRO_MM`,
  `ACOPLADOR_ZONA_MEDIA_MM`, `VEL_ZONA_MEDIA_MM_S`, `VEL_ZONA_LENTA_MM_S`, `CONTATO_N`,
  `FORCA_ABORTA_N`).
- **Registro** de tudo o que foi feito.
- **Gêmeo virtual** do CR10A no Gazebo: no modo simulação, os comandos movem só o gêmeo, e
  o robô real não é tocado; no modo real, o gêmeo segue o robô.

> [!WARNING]
> A segurança confere o campo de trabalho, os obstáculos e os limites medidos no laboratório,
> mas não substitui a atenção: teste primeiro no gêmeo virtual (`iris gemeo`) e, no robô real,
> fique com a mão perto da **EMERGÊNCIA**.

---

## Como usar

| Comando | O que faz |
|---|---|
| `iris` | Abre a interface com o **robô real**, com o gêmeo seguindo em tempo real |
| `iris gemeo` | Abre em **simulação**: só o gêmeo virtual se move |
| `iris sem-gemeo` | Robô real, sem abrir o gêmeo |
| `iris code` | Abre o código no VS Code |
| `iris mudancas` | Mostra o que mudou desde a última versão salva |
| `iris salvar "descrição"` | Salva as mudanças e envia para este repositório |
| `iris ajuda` | Lista os comandos |

A ferramenta na ponta não é opção do comando: escolha na aba **Campo do Experimento**.

Para fechar a interface: **Ctrl+C** no terminal.

O robô deve estar na mesma rede do computador, no IP `192.168.5.2` (padrão), com o
controlador em modo **remoto (TCP/IP)**.

---

## Instalação

**Requisitos:** Ubuntu 22.04, ROS 2 Humble e Gazebo Classic 11.

```bash
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
                 ros-humble-ros2-controllers ros-humble-xacro python3-colcon-common-extensions \
                 python3-pyqt5 python3-numpy python3-serial
sudo usermod -aG dialout $USER     # célula de carga pela USB (saia da sessão e entre de novo)

git clone https://github.com/mariaclarakfouri/IRIS-CR10A.git ~/iris
cd ~/iris
./instalar.sh
```

O `instalar.sh` cria o comando **`iris`** (em `~/.local/bin`) e confere o que o computador
precisa. Depois, num terminal novo:

```bash
iris gemeo     # abre no gêmeo virtual
```

Sem o comando, `./abrir_interface.sh gemeo` (na pasta do projeto) faz o mesmo.

A aba **Prótese** usa os pacotes `covvi_interfaces` e `covvi_hand_driver` da COVVI, que vêm
do workspace do cr10twin (`~/install`). Se estiverem em outra pasta, defina `IRIS_COVVI_WS`.
Sem eles, a interface abre normalmente e a aba avisa.

---

## Estrutura

```
src/
├── dobot_celula/       leitura da célula de carga FA7155 (RS-485)
├── dobot_control/      servidor que fala com o robô (conexão, movimento, parada, emergência)
├── dobot_gui/          interface gráfica (PyQt5)
│   └── dobot_gui/
│       ├── janela.py       base comum (conexão, velocidade, home, parar, emergência)
│       ├── modulos/        um arquivo por aba
│       ├── gerenciamento.py a aba Gerenciamento (senha e sub-abas de segurança)
│       ├── tema.py         cores, estilo e ícones
│       └── widgets.py      peças visuais reutilizáveis
├── dobot_interfaces/   mensagens ROS 2 (ação de movimento e serviços)
└── dobot_twin/         gêmeo virtual: modelo do CR10A, laboratório e espelho
iris                    o comando iris (instalado pelo instalar.sh)
instalar.sh             cria o comando iris e confere o computador
abrir_interface.sh      compila (só se algo mudou) e abre tudo
```

---

## Manuais oficiais

Os manuais da Dobot **não estão neste repositório** (a Dobot proíbe a reprodução sem
autorização por escrito). Baixe-os na
[Central de Downloads da Dobot](https://www.dobot-robots.com/service/download-center):

| Manual | Para que serve aqui |
|---|---|
| *Dobot CR A Series User Guide* | O robô: especificações, instalação, segurança e manutenção |
| *Dobot TCP/IP Remote Control Interface Guide* | Os comandos pela rede (porta 29999) e o *feedback* em tempo real (porta 30004) |

O manual da célula de carga FA7155 (protocolo Modbus RTU) vem com o sensor, do fabricante.

---

## Créditos

- **Gêmeo virtual** — modelo do CR10A (URDF e malhas), laboratório do Gazebo, conversão de
  ângulos e leitura do *feedback* do robô: baseados no projeto
  [cr10twin](https://github.com/Martins-Lucaas/cr10twin), de **Lucas Martins**
  ([@Martins-Lucaas](https://github.com/Martins-Lucaas)), licença Apache-2.0. O modelo do
  robô vem dos arquivos oficiais da Dobot
  ([DOBOT_6Axis_ROS2_V4](https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4)).
  Detalhes em [`src/dobot_twin/NOTICE.txt`](src/dobot_twin/NOTICE.txt).
- **Ferramentas** — a célula (célula, acoplador e ponteira) e a mão COVVI (acoplador e mão)
  no gêmeo e no Robô 3D, e a leitura do protocolo da FA7155: baseadas no mesmo
  [cr10twin](https://github.com/Martins-Lucaas/cr10twin). Detalhes em
  [`src/dobot_celula/NOTICE.txt`](src/dobot_celula/NOTICE.txt).
- **Prótese** — a conexão com a mão COVVI (driver, canal ECI, energia, vigia), a conversão
  de graus para a escala ECI, as poses e as pegadas: baseadas no mesmo
  [cr10twin](https://github.com/Martins-Lucaas/cr10twin) (`touch_pack/gui_hand.py`).

---

**Autora:** Maria Clara Almeida Kfouri Trazzi
