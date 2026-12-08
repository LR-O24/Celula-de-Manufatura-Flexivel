# Guia de teste e apresentação: do zero

Roteiro para ligar a célula e rodar uma bateria completa pela IHM. Siga na ordem. Os números `R1`, `T1`… são terminais.

| Equipamento | IP | Observação |
|---|---|---|
| PC do Pioneer (ROS Hydro) | `192.168.1.100` | ROS Master (roscore), drivers, AMCL e move_base |
| Braço TM5X-900 | `192.168.1.50` | IP fixo no TMflow, cabo no roteador |
| Notebook/VM da estação | `192.168.1.10x` | Maestro, IHM e estação TM. **Precisa estar entre `.100` e `.110`** (IP Filter do braço) |

---

## 0. Antes de ligar os computadores

- [ ] Roteador ligado e braço no cabo do roteador.
- [ ] **Pioneer ligado e estacionado em C4** (origem do mapa), virado para +x.
- [ ] **Braço ligado** e TMflow aberto:
  - **Setting → Connection → Ethernet Slave**: STATUS **Enable**, IP Filter `192.168.1.100 ~ 110`;
  - projeto **`Listen_task`** em **Play**;
  - % de velocidade combinado (a bateria 1 foi a 5%).
- [ ] Uma pessoa no **botão de emergência do Pioneer** e outra no **do braço**.
- [ ] Arena livre e peças posicionadas.

## 1. Robô: roscore e navegação

**R1** (SSH):
```bash
ssh root@192.168.1.100
```
```bash
source ~/catkin_ws/src/celula_integrada/env/env_robo.sh && nohup roscore > /tmp/roscore.log 2>&1 &
```
Confira com `rosnode list` (deve aparecer `/rosout`). O roscore roda em segundo plano, então pode fechar este terminal.

**R2** (outro SSH, **fica aberto**):
```bash
ssh root@192.168.1.100
```
```bash
source ~/catkin_ws/src/celula_integrada/env/env_robo.sh && roslaunch celula_integrada robo_completo.launch
```
Espere uns 30 s pelo laser.

## 2. Notebook/VM: configurar a sessão (T1, uma vez por dia)

Descubra o IP do notebook (`ip -4 addr | grep 192.168.1`) e rode o configurador com ele:
```bash
source ~/catkin_ws/src/celula_integrada/env/configurar_sessao.sh 192.168.1.102
```
Troque `192.168.1.102` pelo IP do **seu** notebook. Sem o IP, o script detecta pela rota até o robô.

O script:
1. **Recusa** um IP que não seja desta máquina, incluindo o do robô por engano, e avisa se o IP estiver fora do IP Filter do braço.
2. Grava a escolha em `~/.celula_sessao`. **Todo terminal novo já abre com o `ROS_IP` e o `ROS_MASTER_URI` certos.**
3. Testa a rede: robô, roscore (11311), braço, Ethernet Slave (5891) e Listen (5890). Cada falha vem com a solução.
4. **Sincroniza o relógio** com o do robô, o que evita o erro `extrapolation into the past`. Pede a senha do root do robô e a do `sudo`.
5. Limpa os nós "fantasmas" de sessões anteriores (`rosnode cleanup`).

Todos os itens precisam aparecer como `[ OK ]`. Ao abrir qualquer terminal novo, a primeira linha deve ser:
```
ROS_DISTRO=melodic  ROS_MASTER_URI=http://192.168.1.100:11311  ROS_IP=192.168.1.102
```

> **Primeira vez neste notebook?** Garanta que o `~/.bashrc` carrega o ambiente (o configurador avisa se faltar):
> ```bash
> echo 'source ~/catkin_ws/src/celula_integrada/env/env_notebook.sh' >> ~/.bashrc
> ```
> Comente qualquer linha antiga do `~/.bashrc` que defina `ROS_IP` ou `ROS_MASTER_URI` à mão.

**Código atualizado** (só com internet; pule se o código do dia anterior já estiver no notebook):
```bash
cd ~/catkin_ws/src/celula_integrada && git fetch origin && git reset --hard origin/main && cd ~/catkin_ws && catkin_make && cd ~
```

## 3. Braço: driver + MoveIt + tm_node (T2, uma única vez)
```bash
roslaunch celula_integrada estacao_tm.launch
```
Espere aparecer `You can start planning now!` e **`tm_node pronto (action: transfer_piece, modo: moveit)`**. Antes disso pode aparecer `Aguardando o move_group (MoveIt) subir...`, o que é normal. A janela *moveit.rviz* pode ser fechada para aliviar a VM.

Conferência (T1):
```bash
rostopic echo -n1 /feedback_states | grep -E "is_svr_connected|is_sct_connected|robot_link"
```
Os três devem estar `True`.
```bash
rostopic echo -n1 /tm_node/estado
```
Deve aparecer `data: "HOME"`. Se não aparecer, rode `rosrun celula_integrada testar_pose.py home` e responda `s`.

## 4. Maestro + IHM + RViz (T3)
```bash
roslaunch celula_integrada estacao_maestro.launch
```
Espere aparecer:
```
IHM ONLINE - CELULA DE MANUFATURA FLEXIVEL (ROS)
Maestro aguardando o inicio pela IHM (/maestro/iniciar)...
```
No RViz da navegação, o laser tem que ficar sobre as paredes. Se não ficar, use o **2D Pose Estimate**.

## 5. Log ao vivo (T4)
```bash
tail -F ~/celula_logs/execucao_celula.csv
```

## 6. Rodar pela IHM

Abra `http://localhost:8080`, ou `http://<IP_DO_NOTEBOOK>:8080` em outro aparelho da rede `192.168.1.x`. O configurador mostra esse endereço no final.

Confira no topo da IHM: modo **ROS**, indicadores **verdes** e **TM: HOME**.

1. **"Resetar Célula"**: o braço vai para `home`; só depois o Pioneer vai a C4 e faz o ajuste fino.
2. **"▶ Executar Plano Completo (YAML)"**: o Maestro executa a bateria e grava o CSV.
   - "Executar Missão Completa" (uma missão) roda pela IHM e **não gera o CSV**. Use o plano completo para o teste avaliado.
3. Ao terminar, a IHM volta a "Maestro pronto". Dá para rodar outra bateria; cada uma gera um CSV novo, e a anterior vai para `~/celula_logs/baterias/`.

**O que mostrar durante a bateria:**

| Requisito | Evidência |
|---|---|
| Ordenação por prioridade | fila na IHM / `INIT fila_ordenada`: **P1@C1 → P1@C3 → P2@C1 → P3@C2** |
| Velocidade por peça | `IR_ENTREGA velocidade_max` e `chegada ... vel_max_obs` (0,5 / 0,3 / 0,4 m/s) |
| Validação em C4 | `VALIDA_POSE` (erro em cm e graus, covariância) antes de o braço ser acionado |
| Handshake concorrente | `LIBERADO pioneer_livre`: o Pioneer sai com o braço ainda levando a peça à mesa |
| Obstáculo dinâmico | pessoa na frente do Pioneer **na sala direita** (no corredor de 1 m não há espaço para contornar) |
| Rastreabilidade | CSV ao vivo no T4 e linhas `RESUMO` com os tempos ao final |

**Emergência:** o botão **"EMERGÊNCIA"** para o Pioneer e o braço onde estão. Para destravar, use **"Resetar Célula"**. **Os botões físicos continuam sendo a proteção principal.**

## 7. Depois da bateria (T1)
```bash
python ~/catkin_ws/src/celula_integrada/scripts/analisar_log.py ~/celula_logs/execucao_celula.csv --plot
```
Mostra a tabela de tempos de ciclo e gera `tempos_ciclo.png` na pasta atual.

## 8. Desligar
1. Ctrl+C no **T3**.
2. Ctrl+C no **T2** e espere até 30 s. Se travar:
   ```bash
   pkill -9 -f tm_driver; pkill -9 -f move_group; pkill -9 -f rviz; pkill -9 -f roslaunch
   ```
3. Robô: Ctrl+C no **R2** e depois `pkill -f roscore`.

---

## Problemas conhecidos

| Sintoma | Causa | Solução |
|---|---|---|
| `[FALHA] roscore no robo` / `Unable to communicate with master` | roscore do robô parado | R1: `nohup roscore > /tmp/roscore.log 2>&1 &` |
| `Unable to contact my own server at http://192.168.1.100...` | terminal com o IP do robô | rode o `configurar_sessao.sh` e abra um terminal novo |
| `AVISO: o IP da sessao ... nao esta mais nesta maquina` | o notebook mudou de IP | rode o `configurar_sessao.sh <IP novo>` |
| `extrapolation into the past` / `TF_OLD_DATA` | relógio atrasado | rode o `configurar_sessao.sh` (sincroniza) e reinicie o T2 e o T3 |
| `new node registered with same name` | o mesmo launch aberto duas vezes | `pkill` (passo 8) e `rosnode cleanup`, depois suba **uma vez** |
| `[FALHA] Ethernet Slave (5891)` ou `is_svr_connected: False` | Ethernet Slave desligado ou IP fora do IP Filter | TMflow: Enable e IP Filter `100 ~ 110`. Depois reinicie o T2 |
| `[FALHA] Listen node (5890)` ou `is_sct_connected: False` | `Listen_task` parado | Play no TMflow |
| IHM: "Maestro não está pronto" | `tm_node` ou `move_base` fora do ar | espere `tm_node pronto` no T2 e confira o R2 |
| IHM não abre na própria máquina | o T3 não subiu ou caiu | veja as últimas linhas do T3 |
| IHM não abre em outro aparelho | o aparelho não está no Wi-Fi do laboratório (4G ativo), ou o roteador isola clientes | aparelho em `192.168.1.x`, dados móveis desligados, endereço `http://` completo; teste o outro PC no cabo |
| `INICIO FALHA ... Pioneer fora de C4` | robô longe de C4 | "Resetar Célula" e depois o plano de novo |
| Pioneer não sai: "braço TM fora de HOME" | trava de segurança | "TM → Home" ou "Resetar Célula" |
