# Célula de Manufatura Flexível — Pioneer 3DX + TM orquestrados pelo "Maestro"

Pacote catkin **`celula_integrada`** (ROS 1). Um nó supervisor de alto nível, chamado **Maestro**, carrega o plano de
produção, organiza as missões conforme a prioridade e coordena um robô móvel (Pioneer 3DX com `move_base`) e um braço
manipulador (TM com MoveIt!), contando com verificação geométrica da pose no posto de entrega, handshake concorrente e
registro CSV para rastreabilidade.

> **Vai energizar a célula e executar um teste?** Consulte o **[guia de teste e apresentação](docs/GUIA_TESTE.md)**. Inicie a
> sessão no notebook/VM com:
> ```bash
> source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh <IP_DESTE_NOTEBOOK>
> ```

A navegação aproveita o trabalho anterior
([SLAM e navegação por waypoints multi-PC](https://github.com/LR-O24/SLAM-Mapeamento-F-sico-e-Navega-o-por-Waypoints-em-Arquitetura-Distribu-da-Multi-PC-)):
o footprint medido, as configurações do LMS291, do gmapping e do DWA, a rede multi-PC e o navegador de waypoints. Como a
arena foi alterada, o mapa em `maps/` foi refeito seguindo o mesmo procedimento.

## Cumprimento dos requisitos

| Requisito | Localização |
|---|---|
| Carregar `plano_producao.yaml` e organizar por prioridade (1 antes de 2 e 3, seja qual for a ordem no arquivo) | [`scripts/ordenacao.py`](scripts/ordenacao.py) (ordenação estável: em caso de empate, preserva-se a ordem do arquivo) |
| Deslocamento até a coleta (C1/C2/C3) através do `move_base` | `Maestro.navegar()` em [`scripts/maestro.py`](scripts/maestro.py) |
| Simulação do carregamento | estado `CARREGANDO` (`~tempo_carga`) |
| Ajustar o `max_vel` da peça e seguir até C4 | `Maestro.set_vel()`: `dynamic_reconfigure` do DWA, com o valor relido e gravado no log |
| Conferir a pose em C4 pelo `/amcl_pose` (< 5 cm, < 3°) e executar a correção fina | `Maestro.validar_e_corrigir()` + [`scripts/celula_util.py`](scripts/celula_util.py) |
| Acionar o TM por Action ("retire a peça e coloque na esquerda/direita") | action `transfer_piece` ([`action/TransferPiece.action`](action/TransferPiece.action)) |
| Soltar o Pioneer logo que o TM confirma a pega (concorrência) | feedback `PICK_STARTED`/`PICK_CLEAR` → estado `LIBERADO` |
| Nó do TM usando MoveIt!: pose de retirada → mesa da esquerda/direita → Home | [`scripts/tm_node.py`](scripts/tm_node.py) + [`config/poses_tm.yaml`](config/poses_tm.yaml) |
| Contorno de obstáculos dinâmicos | `obstacle_layer` nos costmaps global e local + replanejamento em 1 Hz ([`config/nav/`](config/nav)) |
| Registro `execucao_celula.csv` com marcação de tempo de cada transição | `LogCSV` em `celula_util.py`; avaliação em [`scripts/analisar_log.py`](scripts/analisar_log.py) |
| Mapa `.pgm` + `.yaml` verificados | [`maps/arena.pgm`](maps/arena.pgm), [`maps/arena.yaml`](maps/arena.yaml) |
| Launches distribuídos (Multi-PC) | [`launch/`](launch): `robo_*` (Pioneer), `estacao_maestro` (Notebook 1), `estacao_tm` (Notebook 2) |

## Arquitetura distribuída

| Computador | ROS | Nós | Launch |
|---|---|---|---|
| **PC embarcado do Pioneer** `192.168.1.100` (ROS Master) | Hydro (Ubuntu 12.04, Python 2) | `roscore`, `RosAria`, `sicklms`, `static_transform_publisher`, `map_server`, `amcl`, `move_base` | `robo_completo.launch` |
| **Notebook 1, Estação Maestro** | Melodic ou Noetic | `maestro`, `rviz` | `estacao_maestro.launch` |
| **Notebook 2, Estação TM** (preferencialmente conectado por cabo ao roteador) | Melodic ou Noetic + `tmr_ros1` | `tm_driver`, `move_group`, `tm_node` | `estacao_tm.launch` |

O braço **TM5X-900** (`192.168.1.50`, IP estático definido no TMflow) está conectado via cabo ao mesmo roteador da rede
192.168.1.x. Dessa forma, o Pioneer (`.100`), os notebooks e o braço se comunicam sem necessidade de rotas adicionais. O
`tm_driver` se comunica com o controlador através das portas TCP 5891 (*Ethernet Slave*) e 5890 (nó *Listen*).

Motivos dessa divisão:

- **A navegação roda embarcada no robô.** O ciclo sensor → costmap → `cmd_vel` não depende do Wi-Fi. Na Tarefa 3 constatamos que combinar `move_base`/`costmap_2d` de distros distintas entre PCs gera falhas.
- **O roscore roda no robô.** Ele é o único PC que precisa permanecer sempre ligado. Os notebooks podem ser reiniciados sem interromper a navegação.
- **O Maestro roda em um notebook diferente do TM.** O planejamento do MoveIt, que consome bastante CPU, não atrasa o Maestro. Toda a comunicação entre o Maestro e os robôs é feita por actions, que toleram latência e possibilitam cancelamento.
- **Um só relógio para o log.** Todas as marcações de tempo do CSV, incluindo os eventos do TM (recebidos via feedback/result da action), provêm do relógio do Maestro. Assim, a linha do tempo se mantém consistente mesmo com pequenas defasagens de relógio entre os PCs. Ainda assim, sincronize os relógios por causa do TF (consulte a seção "Execução").

```mermaid
flowchart LR
  subgraph R["PC do Pioneer (Hydro) — ROS Master"]
    RA[RosAria] -- /odom, TF odom→base_link --> MB
    SK[sicklms] -- /scan --> AM[amcl] & MB[move_base]
    MS[map_server] -- /map --> AM & MB
    AM -- /amcl_pose, TF map→odom --> MB
    MB -- /cmd_vel --> RA
  end
  subgraph N1["Notebook 1 — Maestro"]
    MA((maestro))
    RV[rviz]
  end
  subgraph N2["Notebook 2 — Estação TM"]
    TN[tm_node] -- MoveGroupCommander --> MG[move_group]
    MG -- trajetória --> TD[tm_driver] -- TCP/IP --> TM[(Braço TM)]
    TN -- tm_driver/set_io (gripper) --> TD
  end
  MA -- "action move_base (goal C1..C4)" --> MB
  MA -- "dynamic_reconfigure DWAPlannerROS (max_vel)" --> MB
  MA -- "srv request_nomotion_update" --> AM
  AM -- /amcl_pose --> MA
  RA -- /odom --> MA
  MA -- "/cmd_vel (apenas correção fina, move_base ocioso)" --> RA
  MA -- "action transfer_piece (peça, esquerda/direita)" --> TN
  TN -- "feedback: PICK_STARTED, PICK_CLEAR, ... / result" --> MA
```

### Interfaces

| Interface | Tipo | Produtor → Consumidor | Finalidade |
|---|---|---|---|
| `move_base` | action `move_base_msgs/MoveBase` | maestro → move_base | alvos C1..C4 |
| `/move_base/DWAPlannerROS/set_parameters` | dynamic_reconfigure | maestro → move_base | `max_vel_x` + `max_trans_vel` (Hydro) ou `max_vel_trans` (Kinetic+), identificados automaticamente |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | amcl → maestro | verificação em C4 (mediana de 5 leituras, média circular do yaw) |
| `request_nomotion_update` | `std_srvs/Empty` | maestro → amcl | obriga uma atualização do filtro com o robô imóvel (sem isso o AMCL não publica `/amcl_pose`) |
| `/odom` | `nav_msgs/Odometry` | RosAria → maestro | malha fechada da correção fina; velocidade registrada (máxima e média) em cada percurso |
| `/cmd_vel` | `geometry_msgs/Twist` | move_base / maestro → RosAria | o Maestro publica apenas durante a correção fina (move_base sem meta em andamento) |
| `transfer_piece` | action `celula_integrada/TransferPiece` | maestro → tm_node | goal `{peca, destino}`; feedback `etapa`; result `{success, message}` |
| `tm_driver/set_io` | srv `tm_msgs/SetIO` | tm_node → tm_driver | abertura/fechamento da garra |

## Máquina de estados do Maestro

```mermaid
stateDiagram-v2
  [*] --> ORDENA: carrega YAML, valida, ordena por prioridade
  ORDENA --> INICIO
  INICIO --> IR_COLETA: Pioneer em C4 (origem) e braço em HOME
  INICIO --> ABORTADA: Pioneer fora de C4
  IR_COLETA --> CARREGANDO: chegada (move_base SUCCEEDED)
  CARREGANDO --> ESPERA_TM: TM ainda colocando a peça anterior / braço fora de HOME
  CARREGANDO --> IR_ENTREGA: TM disponível (set max_vel da peça)
  ESPERA_TM --> IR_ENTREGA
  IR_ENTREGA --> VALIDA_POSE: chegada em C4
  VALIDA_POSE --> VALIDA_POSE: fora da tolerância → ajuste fino (gira, avança, gira)
  VALIDA_POSE --> HANDSHAKE: erro < 5 cm e < 3°
  HANDSHAKE --> LIBERADO: feedback do TM (gatilho de liberação)
  LIBERADO --> IR_COLETA: próxima missão (TM segue em paralelo)
  LIBERADO --> FIM: fila vazia → aguarda TM → resumo + CSV
  IR_COLETA --> FALHA: 3 tentativas sem sucesso
  VALIDA_POSE --> FALHA: 6 correções sem convergência (braço NÃO é acionado)
  FALHA --> IR_COLETA: missão seguinte
```

**Partida.** Todo teste se inicia com o **Pioneer em C4** (a origem do mapa; tolerância de 0,30 m e 20°) e o **braço em
`home`**. O Maestro obtém a pose pelo `/amcl_pose` e consulta `/tm_node/estado` (`HOME` / `OCUPADO` / `FORA_DE_HOME`,
publicado pelo `tm_node` a 2 Hz). O Pioneer só inicia o deslocamento com o braço em `HOME`. Caso o Pioneer não esteja em
C4, a bateria é cancelada (`INICIO FALHA` no CSV). Antes de cada retorno a C4, o Maestro também aguarda o braço concluir
e estar em `HOME`.

**Ciclo de uma peça (por exemplo: P1 de C1, mesa da esquerda):**

| # | Agente | Operação | Percurso |
|---|---|---|---|
| 1 | Pioneer | coleta | C4 → C1 (0,35 m/s) |
| 2 | Pioneer | carregamento simulado | 3 s em C1 |
| 3 | Pioneer | aguarda o braço concluir a peça anterior e estar em `home` | C1 |
| 4 | Pioneer | entrega | C1 → C4 (velocidade definida para a peça) |
| 5 | Pioneer | verificação de pose e ajuste fino | C4 (< 5 cm, < 3°) |
| 6 | Maestro | handshake: "retire a peça e coloque na esquerda" | action `transfer_piece` |
| 7 | Braço | aproximação | `home → pre_pick` |
| 8 | Braço | pega (garra se fecha) | `pre_pick → pick` (`PICK_STARTED`) |
| 9 | Braço | levanta a peça | `pick → pre_pick` (`PICK_CLEAR`) |
| 10 | Maestro | **libera o Pioneer** (braço já fora de cima dele) | o Pioneer parte para a coleta seguinte |
| 11 | Braço | transporta até a mesa (simultaneamente ao Pioneer) | `pre_pick → pre_place_esquerda → place_esquerda` |
| 12 | Braço | solta (garra se abre) e sobe | `place_esquerda → pre_place_esquerda` |
| 13 | Braço | encerramento do ciclo | `pre_place_esquerda → home` |

O braço **sempre transita pelas pre-poses** (todas são obrigatórias: sem elas, a solicitação é rejeitada). Caso a
solicitação seja cancelada, ele retorna para `home` saindo antes pela pre-pose em que se encontra.

**Sequência do TM (feedback `etapa`):** `IR_PRE_PICK → PICK_STARTED → PICK_CLEAR → IR_PLACE → PLACING → HOME`.

**Concorrência e segurança.** `PICK_STARTED` confirma o começo da pega: a garra já está na peça e iniciando o
fechamento. Por padrão, o Pioneer é liberado em `PICK_CLEAR`, alguns segundos depois, quando a peça já foi levantada
acima do robô. Partir em `PICK_STARTED` faria o robô arrastar a peça presa na garra. Para liberar exatamente em
`PICK_STARTED`, utilize `evento_liberacao:=PICK_STARTED`. Nos dois casos, o transporte até a mesa, a deposição e o
retorno para Home ocorrem **com o Pioneer já a caminho da próxima coleta**. Exclusão mútua: o Maestro não traz uma nova
peça a C4 nem envia uma nova meta ao TM enquanto o braço não concluir a anterior (`ESPERA_TM`).

**Validação de pose.** O `move_base` alcança C4 com tolerância ampla (12 cm / 8,6°, valores estáveis com o LMS291
operando a ~9 Hz). Na sequência, o Maestro mede a pose pelo `/amcl_pose` e, caso esteja além de 5 cm / 3°, realiza uma
manobra diferencial em malha fechada baseada na odometria: gira em direção ao alvo, avança (em marcha à ré se o alvo
estiver atrás) e gira até o yaw final. Em seguida, mede novamente. Cada iteração (erro, covariância, manobra) é
registrada no CSV. A medição só é considerada com o AMCL confiável: se a covariância (variância x/y) ultrapassar
`cov_max_validacao` (0,05 m²), o Maestro não aprova nem corrige, aguarda 1 s e mede outra vez (até 5 vezes). Se ela não
diminuir, a validação falha e o braço não é acionado.

## Plano de produção

[`config/plano_producao.yaml`](config/plano_producao.yaml) obedece ao formato do enunciado. Usando o plano de exemplo:

```
Ordem do arquivo: ['P3@C2(p3)', 'P1@C1(p1)', 'P2@C1(p2)', 'P1@C3(p1)']
Fila do Maestro : ['P1@C1(p1)', 'P1@C3(p1)', 'P2@C1(p2)', 'P3@C2(p3)']
```

A nova arena (mapa de 02/12/2026) possui um corredor à esquerda com cerca de 1,0 m de largura e uma sala à direita
(x 1,9..4,5 m, y −0,7..2,5 m). A pequena sala inferior esquerda é apertada demais para o Pioneer girar (folga ≤ 0,32 m).
Pontos vigentes (definidos pelo grupo no mapa):

| Local | x (m) | y (m) | θ | Função | Folga até a parede |
|---|---|---|---|---|---|
| C1 | 4,00 | 0,00 | 180° | coleta (sala da direita, parte de baixo) | 0,60 m |
| C2 | 4,00 | 2,00 | 180° | coleta (sala da direita, parte de cima) | 0,60 m |
| C3 | −1,70 | 0,00 | 0° | coleta (final do corredor) | 0,50 m |
| C4 | 0,00 | 0,00 | 0° | pick and place com o TM = origem do mapa; o robô também sai daqui | 0,50 m |

O C3 havia sido marcado em (−2,0; 0), porém ali restam apenas 0,30 m até a parede do fundo, e a traseira do Pioneer fica
a 0,28 m do centro. Por esse motivo, ele foi deslocado para −1,70.

### Como modificar os pontos

1. Altere apenas a linha do ponto em [`config/plano_producao.yaml`](config/plano_producao.yaml) (`[x, y, theta]`, theta
   em radianos: 0 = +x, 1,57 = +y, 3,14 = −x, −1,57 = −y).
2. Verifique em relação ao mapa: `python scripts/verificar_locais.py`. Ele exibe a folga de cada ponto e aponta pontos
   fora da área livre ou com folga inferior a 0,45 m (o mesmo critério usado em `test/test_offline.py`).
3. Não é necessário recompilar: o Maestro carrega o YAML na inicialização. Para testar um plano diferente sem alterar o
   padrão, utilize `roslaunch celula_integrada estacao_maestro.launch plano:=/caminho/outro_plano.yaml`.

Para medir um ponto em campo, posicione o robô sobre a marcação e execute `rosrun tf tf_echo map base_link`: x e y são
obtidos da *Translation* e o theta do 3º valor do *RPY (radian)*. O C4 deve ser ajustado com o robô parado na posição em
que o TM alcança a peça.

## Registro de rastreabilidade (`execucao_celula.csv`)

Colunas: `timestamp_ros, timestamp_iso, missao, peca, origem, estado, evento, detalhe`. O arquivo é descarregado (flush)
a cada linha, sobrescrito a cada bateria e recebe uma cópia com data em `~/celula_logs/baterias/`. Principais eventos:

| estado | eventos |
|---|---|
| `INIT` | `plano_arquivo`, `fila_ordenada` (evidência da ordenação) |
| `MISSAO` | `inicio` (prioridade e posição no arquivo), `fim` / `FALHA` |
| `IR_COLETA` / `IR_ENTREGA` | `velocidade_max` (pedida × aplicada), `inicio_navegacao`, `chegada` (com `vel_max_obs` e `vel_media` obtidas da odometria), `timeout_navegacao`, `navegacao_falhou` |
| `CARREGANDO` | `inicio`, `fim` |
| `ESPERA_TM` | `inicio`, `fim` |
| `VALIDA_POSE` | `inicio`, `fora_tolerancia`, `covariancia_alta`, `correcao_fina`, `ok` / `FALHA` (erro em m e em graus, covariância) |
| `HANDSHAKE` | `inicio`, `pega_iniciada`, `timeout_pega` |
| `LIBERADO` | `pioneer_livre` |
| `TM` | `feedback` (cada etapa), `conclusao` / `falha_tm` |
| `RESUMO` | `tempos_s` por missão: ciclo do Pioneer, navegação, validação, TM total, paralelismo |
| `BATERIA` | `inicio`, `fim` |

Análise para a apresentação: `python scripts/analisar_log.py ~/celula_logs/execucao_celula.csv --plot` produz a tabela
de tempos de ciclo e `tempos_ciclo.png`. A coluna `paralelismo` indica os segundos em que o TM operou com o Pioneer já
liberado.

## Resultados: bateria 1 (05/12/2026)

Execução integral no hardware real (Pioneer 3DX + TM5X-900 + Maestro). Arquivos:
[`resultados/execucao_celula_bateria1.csv`](resultados/execucao_celula_bateria1.csv) (log bruto) e
[`resultados/tempos_ciclo_bateria1.png`](resultados/tempos_ciclo_bateria1.png) (produzido por `analisar_log.py --plot`).

![Tempos de ciclo por missão](resultados/tempos_ciclo_bateria1.png)

**4 de 4 missões finalizadas, 0 falhas, 559,9 s no total** (≈ 140 s por peça). Partida confirmada: Pioneer a 3,3 cm e
−0,5° de C4, braço em `home`.

| Missão | Peça → mesa | Coleta | Ida até a coleta | Retorno a C4 | Validação | Handshake até liberar | Ciclo do Pioneer | Braço total | Braço em paralelo |
|---|---|---|---|---|---|---|---|---|---|
| 0 | P1 → esquerda | C1 | 48,9 s | 53,8 s | 21,5 s | 24,3 s | 151,9 s | 48,9 s | 24,6 s |
| 1 | P1 → esquerda | C3 | 31,5 s | 27,7 s | 15,7 s | 24,3 s | 102,5 s | 49,8 s | 25,5 s |
| 2 | P2 → direita | C1 | 38,2 s | 41,2 s | 40,3 s | 24,1 s | 147,0 s | 69,6 s | 45,5 s |
| 3 | P3 → esquerda | C2 | 45,3 s | 53,6 s | 7,1 s | 24,6 s | 133,9 s | 48,9 s | 24,4 s |
| **média** | | | 41,0 s | 44,1 s | 21,2 s | 24,3 s | **133,8 s** | 54,3 s | **30,0 s** |

**Evidências do atendimento aos requisitos:**

- **Ordenação por prioridade:** arquivo `P3@C2, P1@C1, P2@C1, P1@C3` → fila executada `P1@C1, P1@C3, P2@C1, P3@C2`.
- **Limites dinâmicos de velocidade** (máximo registrado na odometria × limite configurado):

  | Percurso | Limite | Máximo registrado |
  |---|---|---|
  | coleta (todas) | 0,35 m/s | 0,351–0,358 m/s |
  | entrega P1 (m0 / m1) | 0,50 m/s | 0,503 / 0,464 m/s |
  | entrega P2 | 0,30 m/s | 0,303 m/s |
  | entrega P3 | 0,40 m/s | 0,404 m/s |

  O excedente máximo foi de 2,3%, dentro do ruído da odometria e da aceleração do DWA.
- **Validação de pose em C4 (< 5 cm e < 3°):** 3 das 4 chegadas exigiram correção fina. Exemplos: m0 passou de
  11,9 cm / 3,5° para 3,4 cm / −2,9° com 1 correção; m1 passou de 3,6 cm / −4,1° para 0,8 cm / −0,1°; m3 chegou
  diretamente com 4,7 cm / 1,2°. Em todos os casos, o braço só foi acionado após o `VALIDA_POSE ok`.
- **Handshake concorrente:** o Pioneer é liberado em `PICK_CLEAR` (peça levantada) e o braço conclui o depósito com o
  robô já seguindo para a próxima coleta. Em média, houve **30 s de braço operando em paralelo por missão**. A coluna
  `espera_tm` permaneceu vazia: o braço sempre concluiu e retornou para `home` antes de o Pioneer voltar a C4.

**Análise dos tempos:**

- **A navegação predomina no ciclo** (≈ 85 s de 134 s). C3 (−1,7; 0) é o ponto de coleta mais próximo de C4 e resulta no
  ciclo mais curto (102 s). C1 e C2 ficam na sala da direita (~4 m de C4).
- **Handshake até liberar ≈ 24 s, invariável:** `home → pre_pick → pick → pre_pick` com o TMflow a 5% de velocidade.
  É o principal ganho possível no posto C4: aumentar o % de velocidade do TMflow diminui diretamente o ciclo do Pioneer.
- **P2 (direita) mantém o braço ocupado 20 s a mais** (69,6 × ~49 s), pois `pre_place_direita → home` é um movimento
  adicional. Na esquerda, a `pre_place` coincide com a `home`. Ainda assim, esse tempo fica oculto pela concorrência.
- **Validação de 40 s em m2:** ocorreram 2 correções. Cada correção diferencial gira até ~70° para avançar apenas 5 cm
  (gira → avança → gira), o que consome tempo quando os erros são pequenos.

**Pontos de atenção para as próximas baterias:**

- Em m2, o `VALIDA_POSE ok` foi emitido com **covariância do AMCL = 0,737 m²**, frente a ~0,008 nas outras. A estimativa
  de pose estava bastante incerta naquele momento, então o "ok" de 1,2 cm tinha pouca confiabilidade. **Ajustado após a
  bateria 1:** a validação passou a exigir covariância ≤ `cov_max_validacao` (0,05 m²). Acima desse valor, o Maestro não
  aprova nem corrige: aguarda o AMCL convergir e mede outra vez (até `max_remedicoes_cov` = 5 vezes; evento
  `covariancia_alta` no CSV).
- Para erros pequenos e laterais, uma correção apenas em ré/avanço + yaw dispensaria os giros grandes.

## Instalação

**Notebooks (Melodic ou Noetic):**
```bash
cd ~/catkin_ws/src
git clone https://github.com/LR-O24/Celula-de-Manufatura-Flexivel.git celula_integrada
# somente no Notebook 2 (TM): driver + MoveIt do TM
git clone -b melodic https://github.com/TechmanRobotInc/tmr_ros1.git   # Noetic: -b noetic
cd .. && rosdep install --from-paths src --ignore-src -y && catkin_make
```

**Robô (Hydro, sem acesso ao GitHub; mesmo procedimento usado na Tarefa 3):**
```bash
# no notebook
scp -r ~/catkin_ws/src/celula_integrada root@192.168.1.100:~/catkin_ws/src/
# no robô
cd ~/catkin_ws && catkin_make --pkg celula_integrada && source devel/setup.bash
```
O pacote foi desenvolvido para compilar no Hydro: `package.xml` no formato 1, sem `catkin_install_python` e scripts
compatíveis com Python 2.7 e 3. A action `TransferPiece` é gerada nos três computadores a partir do mesmo `.action`,
portanto o md5 é idêntico.

## Execução

| # | Computador | Comando |
|---|---|---|
| 0 | Robô (root) | `bash env/sync_clock_robot.sh`; nos notebooks: `sudo ntpdate -u a.st1.ntp.br` |
| 1 | Robô | `source env/env_robo.sh && roscore` |
| 2 | Robô | `roslaunch celula_integrada robo_completo.launch init_x:=.. init_y:=.. init_a:=..` |
| 3 | Notebook 1 | `source env/env_notebook.sh`; no RViz, **2D Pose Estimate** e aguardar a convergência do AMCL |
| 4 | Notebook 2 | TMflow com o nó *Listen* em execução; `source env/env_notebook.sh && roslaunch celula_integrada estacao_tm.launch` (valores padrão: `modelo:=tm5x-900`, `robot_ip:=192.168.1.50`; para apenas ler as juntas sem mover o braço: `tm_node:=false`) |
| 5 | Notebook 1 | `roslaunch celula_integrada estacao_maestro.launch` |

Parada de emergência do Pioneer: `rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID -- {}` e o botão físico.

### Teste pela IHM Online

O `estacao_maestro.launch` inicializa Maestro, RViz e IHM em conjunto (`ihm:=true`, padrão). Com a IHM, o Maestro **não
inicia por conta própria**: ele permanece em `BATERIA aguardando_inicio` até que alguém clique em **"Executar Plano
Completo"**, que chama `/maestro/iniciar`. A bateria é executada no Maestro, com as mesmas regras e o mesmo
`execucao_celula.csv`. Ao finalizar, o Maestro volta a aguardar o próximo clique. Cada bateria produz um CSV novo, e a
anterior é guardada em `~/celula_logs/baterias/`.

1. Acesse `http://<IP_DA_VM>:8080` de qualquer computador ou celular na rede `192.168.1.x`.
2. **"Resetar Célula"**: conduz o braço para `home` (saindo pela pre-pose) e só depois leva o Pioneer para C4.
3. **"Executar Plano Completo (YAML)"**: inicia a bateria no Maestro.

Regras de segurança da IHM no modo ROS:
- o Pioneer só se movimenta (comandos diretos, missão, reset) com o braço em `HOME`;
- comandos diretos permanecem bloqueados enquanto o Maestro executa uma bateria;
- a validação de C4 feita pela IHM usa o mesmo limite de covariância do Maestro;
- **Emergência**: cancela o `move_base`, detém o Pioneer (`/cmd_vel` zero) e envia **STOP** ao controlador do TM
  (`tm_driver/set_event`). O braço permanece parado onde estiver, sem retornar sozinho, até o **Reset**. Após uma
  emergência durante uma bateria, o Maestro interrompe a bateria e volta a aguardar. **A emergência da IHM é
  implementada por software: o botão físico do Pioneer e o do TM seguem sendo a proteção principal.**

Caso o Maestro não esteja em execução (por exemplo, `roslaunch celula_integrada ihm.launch` isolado), o botão de plano
completo roda pela própria IHM e alerta que **não produz o CSV do Maestro**.

### Testes por etapas

```bash
python test/test_offline.py                                    # sem ROS: ordenação, geometria, CSV, IHM
python scripts/ihm_server.py --mock --porta 8080                # IHM web simulada sem ROS (http://localhost:8080)
roslaunch celula_integrada ihm.launch                           # IHM web conectada aos robôs reais no Wi-Fi local
python scripts/ordenacao.py config/plano_producao.yaml         # mostra a fila ordenada
roslaunch celula_integrada estacao_tm.launch modo:=simulado     # Maestro + Pioneer reais, TM fictício
roslaunch celula_integrada estacao_tm.launch sim:=true          # MoveIt com fake controller (valida poses)
rosrun actionlib axclient.py /transfer_piece                   # TM isolado (Melodic: actionlib; Noetic: actionlib_tools)
```

## Calibração necessária antes da demonstração

- [ ] **C4**: medir com o robô parado ao lado do TM e ajustar o `theta` para que a peça fique ao alcance do braço.
- [ ] **Mapa**: caso a mesa do TM ou outros móveis fixos sejam reposicionados, refazer o mapa (`mapeamento.launch` + `teleop.launch`).
- [ ] **Poses do TM**: ensinar `home`, `pre_pick`, `pick`, `place_esquerda` e `place_direita` (veja a seguir). No braço real, o `tm_node` **rejeita** ir para uma pose que não tenha sido ensinada.
- [ ] Garra: verificar pino e lógica em `config/poses_tm.yaml` (`gripper`) e só depois usar `simular_gripper:=false`.
- [ ] Footprint, se a bandeja de peças sobre o Pioneer exceder a carenagem.

### Ensinar as poses do TM

Com o roscore em execução, o projeto `Listen_task` no TMflow e o driver ativo, **sem** o `tm_node`:
```bash
roslaunch celula_integrada estacao_tm.launch tm_node:=false
```
Para cada pose, conduza o braço até a posição pelo TMflow (jog ou botão FREE) e salve:
```bash
rosrun celula_integrada gravar_pose.py home        # e pre_pick, pick, place_esquerda, place_direita
rosrun celula_integrada gravar_pose.py --listar    # mostra as gravadas (em graus) e as que faltam
```
As poses são salvas em [`config/poses_gravadas.yaml`](config/poses_gravadas.yaml), com os ângulos em radianos e o nome
de cada junta. `pick` e `pre_pick` precisam ser gravadas com o Pioneer parado em C4 e uma peça sobre ele.
`pre_place_esquerda` e `pre_place_direita` são opcionais (aproximação das mesas). Gravar novamente um nome substitui a
pose anterior.

**Área de trabalho do braço.** Em [`config/poses_tm.yaml`](config/poses_tm.yaml), `limites_juntas_graus` restringe
**J1 a [−90°, 90°]**: o braço só opera no semicírculo frontal e jamais gira na direção dos monitores da bancada. O limite
é aplicado em três camadas: pose de destino rejeitada se estiver fora, MoveIt planejando com restrição de trajetória
(não pode "dar a volta por trás") e cada ponto da trajetória verificado antes da execução. O `gravar_pose.py` também se
recusa a gravar fora da faixa, e o `tm_node` e o `testar_pose.py` não movimentam o braço se ele já estiver fora: nesse
caso, traga-o para dentro pelo TMflow.

**Movimento PTP.** Com `modo_movimento: ptp` (padrão em `config/poses_tm.yaml`), cada trecho interpola as juntas de forma
linear entre duas poses, como o PTP do TMflow. O movimento se torna suave e previsível, sem o "zigue-zague" do
planejador baseado em amostragem do MoveIt (OMPL), e livre de singularidades, já que não há cálculo cartesiano no
percurso. Cada ponto intermediário é verificado quanto à área de trabalho e à colisão pelo MoveIt
(`/check_state_validity`). Caso esse serviço não esteja disponível, o nó recorre ao OMPL com a restrição de J1. Ciclo
completo do braço:
`pre_pick → pick → (fecha) → pre_pick → pre_place_X → place_X → (abre) → pre_place_X → home`.

**Primeiro movimento via ROS, uma pose de cada vez.** Com o `Listen_task` em Play (`is_sct_connected: True`):
```bash
rosrun celula_integrada testar_pose.py home          # planeja, mostra no RViz e pergunta antes de mover
rosrun celula_integrada testar_pose.py pre_pick --vel 0.05
```
Inicie por `home` (a mais próxima da posição de repouso), em seguida `pre_pick` → `pick` → `pre_pick` →
`place_esquerda` → `home` → `place_direita` → `home`, sempre com alguém junto ao botão de emergência. Somente depois
execute o ciclo completo com o `tm_node`.

## Roteiro do vídeo (até 4 min)

1. Terminal do Maestro exibindo `fila_ordenada` ao lado do YAML (ordenação por prioridade).
2. Percurso com P1 (0,5 m/s) e com P2 (0,3 m/s). Exibir no log `velocidade_max aplicada=` e `vel_max_obs=` na chegada.
3. Chegada em C4: linhas `VALIDA_POSE fora_tolerancia → correcao_fina → ok` (erro em cm e em graus).
4. Handshake: o Pioneer deixa C4 enquanto o braço transporta a peça até a mesa (`LIBERADO` e em seguida `TM conclusao`).
5. Uma pessoa se coloca à frente do Pioneer: costmap local no RViz e desvio. Faça isso **na sala da direita**; no
   corredor de ~1 m não há espaço para contornar, e o robô apenas para e aguarda.
6. Encerramento: `analisar_log.py --plot` com os tempos de ciclo.

## Estrutura

```
action/TransferPiece.action      interface Maestro ↔ TM
config/plano_producao.yaml       locais, catálogo de peças e plano
config/poses_tm.yaml             poses articulares do TM + garra
config/nav/                      move_base, costmaps, DWA, gmapping (Pioneer + LMS291)
env/                             rede (robô = master), configurar_sessao.sh (IP do notebook do dia) e relógio
docs/GUIA_TESTE.md               roteiro completo para ligar a célula e executar o teste pela IHM
launch/robo_*.launch             PC do Pioneer (bringup, navegação, completo)
launch/estacao_maestro.launch    Notebook 1 (Maestro + RViz + IHM)
launch/ihm.launch                IHM Online independente (supervisão e controle manual/missão)
launch/estacao_tm.launch         Notebook 2
launch/mapeamento.launch, teleop.launch
maps/arena.{pgm,yaml}            mapa da arena (gmapping, 02/12/2026)
rviz/nav.rviz
web/                             interface web 2D/3D da IHM Online (100% offline/Wi-Fi local)
scripts/maestro.py               nó Maestro
scripts/tm_node.py               action server do TM (MoveIt!)
scripts/ihm_server.py            servidor ROS + HTTP/SSE da IHM Online
scripts/ordenacao.py             leitura, verificação e ordenação do plano
scripts/celula_util.py           geometria da validação de pose + log CSV + tempos de ciclo
scripts/analisar_log.py          avaliação dos tempos de ciclo
test/test_offline.py             testes sem ROS
resultados/                      CSV e gráfico de tempos de ciclo das baterias reais
```
