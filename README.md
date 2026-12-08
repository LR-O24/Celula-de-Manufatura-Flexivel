# Célula de Manufatura Flexível — Pioneer 3DX + TM coordenados pelo "Maestro"

Pacote catkin **`celula_integrada`** (ROS 1). Um nó coordenador de alto nível, o **Maestro**, lê o plano de
produção, ordena as missões por prioridade e sincroniza um robô móvel (Pioneer 3DX com `move_base`) e um
manipulador (TM com MoveIt!), com validação geométrica da pose no posto de entrega, handshake concorrente e
log CSV de rastreabilidade.

> **Vai ligar a célula e rodar um teste?** Siga o **[guia de teste e apresentação](docs/GUIA_TESTE.md)**. Comece a
> sessão no notebook/VM com:
> ```bash
> source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh <IP_DESTE_NOTEBOOK>
> ```

A navegação reaproveita o trabalho anterior
([SLAM e navegação por waypoints multi-PC](https://github.com/LR-O24/SLAM-Mapeamento-F-sico-e-Navega-o-por-Waypoints-em-Arquitetura-Distribu-da-Multi-PC-)):
o footprint medido, a configuração do LMS291, do gmapping e do DWA, a rede multi-PC e o navegador de waypoints. A arena
mudou, então o mapa em `maps/` foi refeito com o mesmo procedimento.

## Atendimento aos requisitos

| Requisito | Onde |
|---|---|
| Ler `plano_producao.yaml` e ordenar por prioridade (1 antes de 2 e 3, independentemente da ordem do arquivo) | [`scripts/ordenacao.py`](scripts/ordenacao.py) (ordenação estável: empates mantêm a ordem do arquivo) |
| Navegação para a coleta (C1/C2/C3) via `move_base` | `Maestro.navegar()` em [`scripts/maestro.py`](scripts/maestro.py) |
| Simulação de carga | estado `CARREGANDO` (`~tempo_carga`) |
| Reconfigurar `max_vel` da peça e navegar até C4 | `Maestro.set_vel()`: `dynamic_reconfigure` do DWA, com o valor lido de volta e registrado no log |
| Validar a pose em C4 pelo `/amcl_pose` (< 5 cm, < 3°) e aplicar correção fina | `Maestro.validar_e_corrigir()` + [`scripts/celula_util.py`](scripts/celula_util.py) |
| Comandar o TM por Action ("retire a peça e coloque na esquerda/direita") | action `transfer_piece` ([`action/TransferPiece.action`](action/TransferPiece.action)) |
| Liberar o Pioneer assim que o TM confirma a pega (concorrência) | feedback `PICK_STARTED`/`PICK_CLEAR` → estado `LIBERADO` |
| Nó do TM com MoveIt!: pose de retirada → mesa esquerda/direita → Home | [`scripts/tm_node.py`](scripts/tm_node.py) + [`config/poses_tm.yaml`](config/poses_tm.yaml) |
| Desvio de obstáculos dinâmicos | `obstacle_layer` nos costmaps global e local + replanejamento a 1 Hz ([`config/nav/`](config/nav)) |
| Log `execucao_celula.csv` com timestamps de cada transição | `LogCSV` em `celula_util.py`; análise em [`scripts/analisar_log.py`](scripts/analisar_log.py) |
| Mapa `.pgm` + `.yaml` validados | [`maps/arena.pgm`](maps/arena.pgm), [`maps/arena.yaml`](maps/arena.yaml) |
| Launches distribuídos (Multi-PC) | [`launch/`](launch): `robo_*` (Pioneer), `estacao_maestro` (Notebook 1), `estacao_tm` (Notebook 2) |

## Arquitetura distribuída

| Máquina | ROS | Nós | Launch |
|---|---|---|---|
| **PC embarcado do Pioneer** `192.168.1.100` (ROS Master) | Hydro (Ubuntu 12.04, Python 2) | `roscore`, `RosAria`, `sicklms`, `static_transform_publisher`, `map_server`, `amcl`, `move_base` | `robo_completo.launch` |
| **Notebook 1, Estação Maestro** | Melodic ou Noetic | `maestro`, `rviz` | `estacao_maestro.launch` |
| **Notebook 2, Estação TM** (de preferência no cabo do roteador) | Melodic ou Noetic + `tmr_ros1` | `tm_driver`, `move_group`, `tm_node` | `estacao_tm.launch` |

O braço **TM5X-900** (`192.168.1.50`, IP fixo configurado no TMflow) está ligado por cabo ao mesmo roteador da rede
192.168.1.x. Assim o Pioneer (`.100`), os notebooks e o braço se enxergam sem rotas extras. O `tm_driver` conversa com
o controlador pelas portas TCP 5891 (*Ethernet Slave*) e 5890 (nó *Listen*).

Por que essa divisão:

- **A navegação fica a bordo do robô.** O laço sensor → costmap → `cmd_vel` não passa pelo Wi-Fi. Na Tarefa 3 vimos que misturar `move_base`/`costmap_2d` de distros diferentes entre PCs causa falhas.
- **O roscore fica no robô.** Ele é o único PC que precisa estar sempre ligado. Os notebooks podem reiniciar sem derrubar a navegação.
- **O Maestro fica num notebook separado do TM.** O planejamento do MoveIt, que pesa na CPU, não atrasa o Maestro. Toda a comunicação entre o Maestro e os robôs usa actions, que aguentam latência e permitem cancelar.
- **Um único relógio para o log.** Todos os timestamps do CSV, inclusive os eventos do TM (que chegam por feedback/result da action), vêm do relógio do Maestro. A linha do tempo fica coerente mesmo com pequenas diferenças de relógio entre os PCs. Mesmo assim, sincronize os relógios por causa do TF (veja a seção "Execução").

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
  MA -- "/cmd_vel (somente correção fina, move_base ocioso)" --> RA
  MA -- "action transfer_piece (peça, esquerda/direita)" --> TN
  TN -- "feedback: PICK_STARTED, PICK_CLEAR, ... / result" --> MA
```

### Interfaces

| Interface | Tipo | Produtor → Consumidor | Uso |
|---|---|---|---|
| `move_base` | action `move_base_msgs/MoveBase` | maestro → move_base | metas C1..C4 |
| `/move_base/DWAPlannerROS/set_parameters` | dynamic_reconfigure | maestro → move_base | `max_vel_x` + `max_trans_vel` (Hydro) ou `max_vel_trans` (Kinetic+), detectados automaticamente |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | amcl → maestro | validação em C4 (mediana de 5 amostras, média circular do yaw) |
| `request_nomotion_update` | `std_srvs/Empty` | maestro → amcl | força uma atualização do filtro com o robô parado (sem isso o AMCL não publica `/amcl_pose`) |
| `/odom` | `nav_msgs/Odometry` | RosAria → maestro | malha fechada da correção fina; velocidade observada (máxima e média) em cada trecho |
| `/cmd_vel` | `geometry_msgs/Twist` | move_base / maestro → RosAria | o Maestro só publica durante a correção fina (move_base sem meta ativa) |
| `transfer_piece` | action `celula_integrada/TransferPiece` | maestro → tm_node | goal `{peca, destino}`; feedback `etapa`; result `{success, message}` |
| `tm_driver/set_io` | srv `tm_msgs/SetIO` | tm_node → tm_driver | abrir/fechar a garra |

## Máquina de estados do Maestro

```mermaid
stateDiagram-v2
  [*] --> ORDENA: lê YAML, valida, ordena por prioridade
  ORDENA --> INICIO
  INICIO --> IR_COLETA: Pioneer em C4 (origem) e braço em HOME
  INICIO --> ABORTADA: Pioneer fora de C4
  IR_COLETA --> CARREGANDO: chegada (move_base SUCCEEDED)
  CARREGANDO --> ESPERA_TM: TM ainda depositando a peça anterior / braço fora de HOME
  CARREGANDO --> IR_ENTREGA: TM livre (set max_vel da peça)
  ESPERA_TM --> IR_ENTREGA
  IR_ENTREGA --> VALIDA_POSE: chegada em C4
  VALIDA_POSE --> VALIDA_POSE: fora da tolerância → correção fina (gira, anda, gira)
  VALIDA_POSE --> HANDSHAKE: erro < 5 cm e < 3°
  HANDSHAKE --> LIBERADO: feedback do TM (gatilho de liberação)
  LIBERADO --> IR_COLETA: próxima missão (TM continua em paralelo)
  LIBERADO --> FIM: fila vazia → espera TM → resumo + CSV
  IR_COLETA --> FALHA: 3 tentativas falharam
  VALIDA_POSE --> FALHA: 6 correções sem convergir (braço NÃO é acionado)
  FALHA --> IR_COLETA: próxima missão
```

**Partida.** Todo teste começa com o **Pioneer em C4** (a origem do mapa; tolerância de 0,30 m e 20°) e o **braço em
`home`**. O Maestro mede a pose pelo `/amcl_pose` e lê `/tm_node/estado` (`HOME` / `OCUPADO` / `FORA_DE_HOME`, publicado
pelo `tm_node` a 2 Hz). O Pioneer só começa a andar com o braço em `HOME`. Se o Pioneer não estiver em C4, a bateria é
abortada (`INICIO FALHA` no CSV). Antes de cada volta a C4, o Maestro também espera o braço terminar e estar em `HOME`.

**Ciclo de uma peça (ex.: P1 de C1, mesa da esquerda):**

| # | Quem | Operação | Trecho |
|---|---|---|---|
| 1 | Pioneer | coleta | C4 → C1 (0,35 m/s) |
| 2 | Pioneer | carga simulada | 3 s em C1 |
| 3 | Pioneer | espera o braço terminar a peça anterior e estar em `home` | C1 |
| 4 | Pioneer | entrega | C1 → C4 (velocidade da peça) |
| 5 | Pioneer | validação de pose e correção fina | C4 (< 5 cm, < 3°) |
| 6 | Maestro | handshake: "retire a peça e coloque na esquerda" | action `transfer_piece` |
| 7 | Braço | aproximação | `home → pre_pick` |
| 8 | Braço | pega (garra fecha) | `pre_pick → pick` (`PICK_STARTED`) |
| 9 | Braço | ergue a peça | `pick → pre_pick` (`PICK_CLEAR`) |
| 10 | Maestro | **libera o Pioneer** (braço fora de cima dele) | o Pioneer sai para a próxima coleta |
| 11 | Braço | leva até a mesa (em paralelo com o Pioneer) | `pre_pick → pre_place_esquerda → place_esquerda` |
| 12 | Braço | solta (garra abre) e sobe | `place_esquerda → pre_place_esquerda` |
| 13 | Braço | fim do ciclo | `pre_place_esquerda → home` |

O braço **sempre passa pelas pre-poses** (todas obrigatórias: sem elas o pedido é recusado). Se o pedido for cancelado,
ele volta para `home` saindo primeiro pela pre-pose em que estiver.

**Sequência do TM (feedback `etapa`):** `IR_PRE_PICK → PICK_STARTED → PICK_CLEAR → IR_PLACE → PLACING → HOME`.

**Concorrência e segurança.** `PICK_STARTED` é a confirmação do início da pega: a garra está na peça e
começando a fechar. Por padrão o Pioneer é liberado em `PICK_CLEAR`, poucos segundos depois, quando a peça já foi erguida
acima do robô. Sair em `PICK_STARTED` arrastaria a peça presa na garra. Para liberar exatamente no
`PICK_STARTED`, use `evento_liberacao:=PICK_STARTED`. Em ambos os casos, o transporte até a mesa, a deposição e
a volta para Home acontecem **com o Pioneer já indo para a próxima coleta**. Exclusão mútua: o Maestro não leva
uma nova peça a C4 nem envia nova meta ao TM enquanto o braço não terminar a anterior (`ESPERA_TM`).

**Validação de pose.** O `move_base` chega a C4 com tolerância grossa (12 cm / 8,6°, valores estáveis com o
LMS291 a ~9 Hz). Em seguida o Maestro mede a pose pelo `/amcl_pose` e, se estiver fora de 5 cm / 3°, executa uma
manobra diferencial em malha fechada pela odometria: gira para o alvo, anda (de ré se o alvo estiver atrás) e gira
para o yaw final. Depois mede de novo. Cada iteração (erro, covariância, manobra) vai para o CSV. A medição só vale
com o AMCL confiante: se a covariância (variância x/y) passar de `cov_max_validacao` (0,05 m²), o Maestro não aprova
nem corrige, espera 1 s e mede de novo (até 5 vezes). Se ela não baixar, a validação falha e o braço não é acionado.

## Plano de produção

[`config/plano_producao.yaml`](config/plano_producao.yaml) segue o formato do enunciado. Com o plano de exemplo:

```
Ordem do arquivo: ['P3@C2(p3)', 'P1@C1(p1)', 'P2@C1(p2)', 'P1@C3(p1)']
Fila do Maestro : ['P1@C1(p1)', 'P1@C3(p1)', 'P2@C1(p2)', 'P3@C2(p3)']
```

A arena nova (mapa de 02/12/2026) tem um corredor à esquerda com ~1,0 m de largura e uma sala à direita
(x 1,9..4,5 m, y −0,7..2,5 m). A salinha inferior esquerda é estreita demais para o Pioneer girar (folga ≤ 0,32 m).
Pontos atuais (marcados pelo grupo no mapa):

| Local | x (m) | y (m) | θ | Função | Folga até a parede |
|---|---|---|---|---|---|
| C1 | 4,00 | 0,00 | 180° | coleta (sala direita, embaixo) | 0,60 m |
| C2 | 4,00 | 2,00 | 180° | coleta (sala direita, em cima) | 0,60 m |
| C3 | −1,70 | 0,00 | 0° | coleta (fundo do corredor) | 0,50 m |
| C4 | 0,00 | 0,00 | 0° | pick and place com o TM = origem do mapa; o robô também parte daqui | 0,50 m |

O C3 foi marcado em (−2,0; 0), mas lá sobram só 0,30 m até a parede do fundo, e a traseira do Pioneer fica a 0,28 m
do centro. Por isso ele foi recuado para −1,70.

### Como alterar os pontos

1. Edite só a linha do ponto em [`config/plano_producao.yaml`](config/plano_producao.yaml) (`[x, y, theta]`, theta em
   radianos: 0 = +x, 1,57 = +y, 3,14 = −x, −1,57 = −y).
2. Confira contra o mapa: `python scripts/verificar_locais.py`. Ele mostra a folga de cada ponto e acusa ponto
   fora da área livre ou com menos de 0,45 m de folga (o mesmo critério do `test/test_offline.py`).
3. Não precisa recompilar: o Maestro lê o YAML ao iniciar. Para testar outro plano sem mexer no padrão, use
   `roslaunch celula_integrada estacao_maestro.launch plano:=/caminho/outro_plano.yaml`.

Para medir um ponto em campo, estacione o robô sobre a marca e rode `rosrun tf tf_echo map base_link`: x e y vêm da
*Translation* e o theta do 3º valor do *RPY (radian)*. O C4 deve ser ajustado com o robô parado onde o TM alcança a peça.

## Log de rastreabilidade (`execucao_celula.csv`)

Colunas: `timestamp_ros, timestamp_iso, missao, peca, origem, estado, evento, detalhe`. O arquivo recebe flush a cada linha,
é sobrescrito a cada bateria e ganha uma cópia datada em `~/celula_logs/baterias/`. Eventos principais:

| estado | eventos |
|---|---|
| `INIT` | `plano_arquivo`, `fila_ordenada` (prova da ordenação) |
| `MISSAO` | `inicio` (prioridade e índice no arquivo), `fim` / `FALHA` |
| `IR_COLETA` / `IR_ENTREGA` | `velocidade_max` (solicitada × aplicada), `inicio_navegacao`, `chegada` (com `vel_max_obs` e `vel_media` medidas na odometria), `timeout_navegacao`, `navegacao_falhou` |
| `CARREGANDO` | `inicio`, `fim` |
| `ESPERA_TM` | `inicio`, `fim` |
| `VALIDA_POSE` | `inicio`, `fora_tolerancia`, `covariancia_alta`, `correcao_fina`, `ok` / `FALHA` (erro em m e graus, covariância) |
| `HANDSHAKE` | `inicio`, `pega_iniciada`, `timeout_pega` |
| `LIBERADO` | `pioneer_livre` |
| `TM` | `feedback` (cada etapa), `conclusao` / `falha_tm` |
| `RESUMO` | `tempos_s` por missão: ciclo do Pioneer, navegação, validação, TM total, paralelismo |
| `BATERIA` | `inicio`, `fim` |

Análise para a apresentação: `python scripts/analisar_log.py ~/celula_logs/execucao_celula.csv --plot` gera a
tabela de tempos de ciclo e `tempos_ciclo.png`. A coluna `paralelismo` mostra os segundos em que o TM trabalhou com
o Pioneer já liberado.

## Resultados: bateria 1 (05/12/2026)

Execução completa no hardware real (Pioneer 3DX + TM5X-900 + Maestro). Arquivos:
[`resultados/execucao_celula_bateria1.csv`](resultados/execucao_celula_bateria1.csv) (log bruto) e
[`resultados/tempos_ciclo_bateria1.png`](resultados/tempos_ciclo_bateria1.png) (gerado por `analisar_log.py --plot`).

![Tempos de ciclo por missão](resultados/tempos_ciclo_bateria1.png)

**4 de 4 missões concluídas, 0 falhas, 559,9 s no total** (≈ 140 s por peça). Partida validada: Pioneer a 3,3 cm e
−0,5° de C4, braço em `home`.

| Missão | Peça → mesa | Coleta | Ida à coleta | Volta a C4 | Validação | Handshake até liberar | Ciclo do Pioneer | Braço total | Braço em paralelo |
|---|---|---|---|---|---|---|---|---|---|
| 0 | P1 → esquerda | C1 | 48,9 s | 53,8 s | 21,5 s | 24,3 s | 151,9 s | 48,9 s | 24,6 s |
| 1 | P1 → esquerda | C3 | 31,5 s | 27,7 s | 15,7 s | 24,3 s | 102,5 s | 49,8 s | 25,5 s |
| 2 | P2 → direita | C1 | 38,2 s | 41,2 s | 40,3 s | 24,1 s | 147,0 s | 69,6 s | 45,5 s |
| 3 | P3 → esquerda | C2 | 45,3 s | 53,6 s | 7,1 s | 24,6 s | 133,9 s | 48,9 s | 24,4 s |
| **média** | | | 41,0 s | 44,1 s | 21,2 s | 24,3 s | **133,8 s** | 54,3 s | **30,0 s** |

**Evidências dos requisitos:**

- **Ordenação por prioridade:** arquivo `P3@C2, P1@C1, P2@C1, P1@C3` → fila executada `P1@C1, P1@C3, P2@C1, P3@C2`.
- **Limites dinâmicos de velocidade** (máximo medido na odometria × limite configurado):

  | Trecho | Limite | Máximo medido |
  |---|---|---|
  | coleta (todas) | 0,35 m/s | 0,351–0,358 m/s |
  | entrega P1 (m0 / m1) | 0,50 m/s | 0,503 / 0,464 m/s |
  | entrega P2 | 0,30 m/s | 0,303 m/s |
  | entrega P3 | 0,40 m/s | 0,404 m/s |

  O excedente máximo é de 2,3%, dentro do ruído da odometria e da aceleração do DWA.
- **Validação de pose em C4 (< 5 cm e < 3°):** 3 das 4 chegadas precisaram de correção fina. Exemplos: m0 foi de
  11,9 cm / 3,5° para 3,4 cm / −2,9° com 1 correção; m1 foi de 3,6 cm / −4,1° para 0,8 cm / −0,1°; m3 chegou direto em
  4,7 cm / 1,2°. Em todas, o braço só foi acionado depois do `VALIDA_POSE ok`.
- **Handshake concorrente:** o Pioneer é liberado em `PICK_CLEAR` (peça erguida) e o braço termina o depósito com o
  robô já a caminho da próxima coleta. Em média, foram **30 s de braço trabalhando em paralelo por missão**. A
  coluna `espera_tm` ficou vazia: o braço sempre terminou e voltou para `home` antes de o Pioneer retornar a C4.

**Análise dos tempos:**

- **Navegação domina o ciclo** (≈ 85 s de 134 s). C3 (−1,7; 0) é a coleta mais próxima de C4 e dá o ciclo mais curto
  (102 s). C1 e C2 ficam na sala direita (~4 m de C4).
- **Handshake até liberar ≈ 24 s, constante:** `home → pre_pick → pick → pre_pick` com o TMflow a 5% de velocidade.
  É o principal ganho possível no posto C4: subir o % de velocidade do TMflow reduz direto o ciclo do Pioneer.
- **P2 (direita) ocupa o braço 20 s a mais** (69,6 × ~49 s), porque `pre_place_direita → home` é um movimento extra. Na
  esquerda, a `pre_place` coincide com a `home`. Mesmo assim, o tempo fica escondido pela concorrência.
- **Validação de 40 s em m2:** foram 2 correções. Cada correção diferencial gira até ~70° para andar só 5 cm
  (gira → anda → gira), o que custa tempo para erros pequenos.

**Observações para as próximas baterias:**

- Em m2, o `VALIDA_POSE ok` saiu com **covariância do AMCL = 0,737 m²**, contra ~0,008 nas demais. A estimativa de pose
  estava muito incerta naquele instante, então o "ok" de 1,2 cm era pouco confiável. **Corrigido depois da bateria 1:** a
  validação agora exige covariância ≤ `cov_max_validacao` (0,05 m²). Acima disso, o Maestro não aprova nem corrige:
  espera o AMCL convergir e mede de novo (até `max_remedicoes_cov` = 5 vezes; evento `covariancia_alta` no CSV).
- Para erros pequenos e laterais, uma correção só em ré/avanço + yaw evitaria os giros grandes.

## Instalação

**Notebooks (Melodic ou Noetic):**
```bash
cd ~/catkin_ws/src
git clone https://github.com/LR-O24/Celula-de-Manufatura-Flexivel.git celula_integrada
# somente no Notebook 2 (TM): driver + MoveIt do TM
git clone -b melodic https://github.com/TechmanRobotInc/tmr_ros1.git   # Noetic: -b noetic
cd .. && rosdep install --from-paths src --ignore-src -y && catkin_make
```

**Robô (Hydro, sem acesso ao GitHub; mesmo procedimento da Tarefa 3):**
```bash
# no notebook
scp -r ~/catkin_ws/src/celula_integrada root@192.168.1.100:~/catkin_ws/src/
# no robô
cd ~/catkin_ws && catkin_make --pkg celula_integrada && source devel/setup.bash
```
O pacote foi escrito para compilar no Hydro: `package.xml` no formato 1, sem `catkin_install_python` e scripts compatíveis
com Python 2.7 e 3. A action `TransferPiece` é gerada nas três máquinas a partir do mesmo `.action`, então o md5 é igual.

## Execução

| # | Máquina | Comando |
|---|---|---|
| 0 | Robô (root) | `bash env/sync_clock_robot.sh`; nos notebooks: `sudo ntpdate -u a.st1.ntp.br` |
| 1 | Robô | `source env/env_robo.sh && roscore` |
| 2 | Robô | `roslaunch celula_integrada robo_completo.launch init_x:=.. init_y:=.. init_a:=..` |
| 3 | Notebook 1 | `source env/env_notebook.sh`; no RViz, **2D Pose Estimate** e esperar o AMCL convergir |
| 4 | Notebook 2 | TMflow com o nó *Listen* ativo; `source env/env_notebook.sh && roslaunch celula_integrada estacao_tm.launch` (padrões: `modelo:=tm5x-900`, `robot_ip:=192.168.1.50`; para só ler as juntas sem mover o braço: `tm_node:=false`) |
| 5 | Notebook 1 | `roslaunch celula_integrada estacao_maestro.launch` |

Parada de emergência do Pioneer: `rostopic pub -1 /move_base/cancel actionlib_msgs/GoalID -- {}` e o botão físico.

### Teste pela IHM Online

O `estacao_maestro.launch` sobe Maestro, RViz e IHM juntos (`ihm:=true`, padrão). Com a IHM, o Maestro **não começa
sozinho**: ele fica em `BATERIA aguardando_inicio` até alguém clicar em **"Executar Plano Completo"**, que chama
`/maestro/iniciar`. A bateria roda no Maestro, com as mesmas regras e o mesmo `execucao_celula.csv`. Ao terminar, o
Maestro volta a esperar o próximo clique. Cada bateria gera um CSV novo, e a anterior fica em `~/celula_logs/baterias/`.

1. Abra `http://<IP_DA_VM>:8080` em qualquer computador ou celular da rede `192.168.1.x`.
2. **"Resetar Célula"**: leva o braço para `home` (saindo pela pre-pose) e só então o Pioneer para C4.
3. **"Executar Plano Completo (YAML)"**: dispara a bateria no Maestro.

Regras de segurança da IHM no modo ROS:
- o Pioneer só anda (comandos diretos, missão, reset) com o braço em `HOME`;
- comandos diretos ficam bloqueados enquanto o Maestro executa uma bateria;
- a validação de C4 da IHM usa o mesmo limite de covariância do Maestro;
- **Emergência**: cancela o `move_base`, para o Pioneer (`/cmd_vel` zero) e manda **STOP** ao controlador do TM
  (`tm_driver/set_event`). O braço fica parado onde está, sem voltar sozinho, até o **Reset**. Depois de uma emergência
  durante uma bateria, o Maestro aborta a bateria e volta a esperar. **A emergência da IHM é por software: o botão físico
  do Pioneer e o do TM continuam sendo a proteção principal.**

Se o Maestro não estiver no ar (por exemplo, `roslaunch celula_integrada ihm.launch` sozinho), o botão de plano completo
executa pela própria IHM e avisa que **não gera o CSV do Maestro**.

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

## Calibração obrigatória antes da demonstração

- [ ] **C4**: medir com o robô estacionado ao lado do TM e ajustar o `theta` para a peça ficar ao alcance do braço.
- [ ] **Mapa**: se a mesa do TM ou outros móveis fixos mudarem de lugar, refazer o mapa (`mapeamento.launch` + `teleop.launch`).
- [ ] **Poses do TM**: ensinar `home`, `pre_pick`, `pick`, `place_esquerda` e `place_direita` (veja abaixo). No braço real o `tm_node` **recusa** ir para uma pose que não foi ensinada.
- [ ] Garra: confirmar pino e lógica em `config/poses_tm.yaml` (`gripper`) e só então usar `simular_gripper:=false`.
- [ ] Footprint, caso a bandeja de peças sobre o Pioneer ultrapasse a carenagem.

### Ensinar as poses do TM

Com o roscore rodando, o projeto `Listen_task` no TMflow e o driver ativo, **sem** o `tm_node`:
```bash
roslaunch celula_integrada estacao_tm.launch tm_node:=false
```
Para cada pose, leve o braço até a posição pelo TMflow (jog ou botão FREE) e grave:
```bash
rosrun celula_integrada gravar_pose.py home        # e pre_pick, pick, place_esquerda, place_direita
rosrun celula_integrada gravar_pose.py --listar    # mostra as gravadas (em graus) e as que faltam
```
As poses vão para [`config/poses_gravadas.yaml`](config/poses_gravadas.yaml), com os ângulos em radianos e o nome de
cada junta. `pick` e `pre_pick` devem ser gravadas com o Pioneer parado em C4 e uma peça em cima. `pre_place_esquerda`
e `pre_place_direita` são opcionais (aproximação das mesas). Gravar de novo um nome substitui a pose anterior.

**Área de trabalho do braço.** Em [`config/poses_tm.yaml`](config/poses_tm.yaml), `limites_juntas_graus` limita **J1
a [−90°, 90°]**: o braço só trabalha no semicírculo da frente e nunca gira na direção dos monitores da bancada. O limite
vale em três camadas: pose de destino recusada se estiver fora, MoveIt planejando com restrição de caminho (não pode
"dar a volta por trás") e cada ponto da trajetória conferido antes de executar. O `gravar_pose.py` também se recusa a
gravar fora da faixa, e o `tm_node` e o `testar_pose.py` não movem o braço se ele já estiver fora: nesse caso, leve-o
para dentro pelo TMflow.

**Movimento PTP.** Com `modo_movimento: ptp` (padrão em `config/poses_tm.yaml`), cada trecho interpola as juntas em
linha reta entre duas poses, como o PTP do TMflow. O movimento fica suave e previsível, sem o "zigue-zague" do
planejador por amostragem do MoveIt (OMPL), e sem singularidades, porque não há cálculo cartesiano no caminho. Cada
ponto intermediário passa pela área de trabalho e pela checagem de colisão do MoveIt (`/check_state_validity`). Se
esse serviço não existir, o nó usa o OMPL com a restrição de J1. Ciclo completo do braço:
`pre_pick → pick → (fecha) → pre_pick → pre_place_X → place_X → (abre) → pre_place_X → home`.

**Primeiro movimento pelo ROS, uma pose por vez.** Com o `Listen_task` em Play (`is_sct_connected: True`):
```bash
rosrun celula_integrada testar_pose.py home          # planeja, mostra no RViz e pergunta antes de mover
rosrun celula_integrada testar_pose.py pre_pick --vel 0.05
```
Comece por `home` (a mais próxima da posição de descanso), depois `pre_pick` → `pick` → `pre_pick` → `place_esquerda`
→ `home` → `place_direita` → `home`, sempre com alguém no botão de emergência. Só depois rode o ciclo completo com o
`tm_node`.

## Roteiro do vídeo (até 4 min)

1. Terminal do Maestro com `fila_ordenada` ao lado do YAML (ordenação por prioridade).
2. Trecho com P1 (0,5 m/s) e com P2 (0,3 m/s). Mostrar no log `velocidade_max aplicada=` e `vel_max_obs=` na chegada.
3. Chegada em C4: linhas `VALIDA_POSE fora_tolerancia → correcao_fina → ok` (erro em cm e graus).
4. Handshake: o Pioneer sai de C4 enquanto o braço leva a peça à mesa (`LIBERADO` e depois `TM conclusao`).
5. Uma pessoa entra na frente do Pioneer: costmap local no RViz e desvio. Faça isso **na sala direita**; no corredor de
   ~1 m não sobra espaço para contornar, e o robô só para e espera.
6. Fim: `analisar_log.py --plot` com os tempos de ciclo.

## Estrutura

```
action/TransferPiece.action      interface Maestro ↔ TM
config/plano_producao.yaml       locais, catálogo de peças e plano
config/poses_tm.yaml             poses articulares do TM + garra
config/nav/                      move_base, costmaps, DWA, gmapping (Pioneer + LMS291)
env/                             rede (robô = master), configurar_sessao.sh (IP do notebook do dia) e relógio
docs/GUIA_TESTE.md               roteiro do zero para ligar a célula e rodar o teste pela IHM
launch/robo_*.launch             PC do Pioneer (bringup, navegação, completo)
launch/estacao_maestro.launch    Notebook 1 (Maestro + RViz + IHM)
launch/ihm.launch                IHM Online isolada (supervisão e controle manual/missão)
launch/estacao_tm.launch         Notebook 2
launch/mapeamento.launch, teleop.launch
maps/arena.{pgm,yaml}            mapa da arena (gmapping, 02/12/2026)
rviz/nav.rviz
web/                             interface web 2D/3D da IHM Online (100% offline/Wi-Fi local)
scripts/maestro.py               nó Maestro
scripts/tm_node.py               action server do TM (MoveIt!)
scripts/ihm_server.py            servidor ROS + HTTP/SSE da IHM Online
scripts/ordenacao.py             leitura, validação e ordenação do plano
scripts/celula_util.py           geometria da validação de pose + log CSV + tempos de ciclo
scripts/analisar_log.py          análise dos tempos de ciclo
test/test_offline.py             testes sem ROS
resultados/                      CSV e gráfico de tempos de ciclo das baterias reais
```
