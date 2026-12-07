# Robô Autônomo para Operações em Armazém

Projeto desenvolvido em **ROS 2 Humble** e **Gazebo Classic 11** para
executar uma missão logística em um ambiente de armazém. A solução
integra simulação do robô, sensores com ruído, estimativa de estado,
navegação autônoma com Nav2 e um planejador de tarefas capaz de reagir a
mudanças na missão.

> **Escopo:** este README documenta a solução da equipe e sua integração
> com o pacote `warehouse_task_challenge`. O mundo-base do armazém é
> disponibilizado pelo pacote externo `aws_robomaker_small_warehouse_world`.
> O pacote `warehouse_task_challenge` acrescenta os recursos do desafio,
> como avaliador, missão, estações, marcadores e obstáculos móveis. O robô,
> sua localização/navegação e o orquestrador de tarefas são executados pela equipe.

## 1. Objetivo

O objetivo é fazer com que o robô execute tarefas de coleta, entrega e
inspeção em estações do armazém, respeitando dependências entre tarefas
e evitando estações bloqueadas. A navegação é realizada pelo Nav2,
enquanto um orquestrador de alto nível organiza a sequência de tarefas e
acompanha os eventos publicados pelo avaliador.

A solução também considera incertezas de sensores e movimento. Para
isso, o projeto injeta ruído nas medições de odometria e IMU e utiliza o
`robot_localization` para combinar essas informações.

## 2. Tecnologias

-   Ubuntu com **ROS 2 Humble**.
-   **Gazebo Classic 11** para simulação.
-   **Nav2** para navegação autônoma.
-   **robot_localization (EKF)** para fusão de odometria e IMU.
-   **Python** para o injetor de ruído e o orquestrador.
-   **URDF** para descrição do robô.
-   **LiDAR 2D** para percepção de obstáculos.
-   **AWS RoboMaker Small Warehouse World** como ambiente de simulação.
-   Pacote `warehouse_task_challenge` para avaliação e gerenciamento da
    missão.

## 3. Relação com as práticas da disciplina

O desafio final integra conceitos desenvolvidos ao longo das práticas de
Robótica. Cada prática contribuiu com uma parte da solução, desde a
movimentação do robô até a localização e o planejamento da missão.

| Prática | Conteúdo desenvolvido | Importância para o desafio final |
|---|---|---|
| **02 — Controle de movimento I** | Conversão do modelo SDF para URDF, configuração do acionamento diferencial com `gazebo_ros2_control` e controle por `/cmd_vel`. | Forneceu a base de movimentação do robô no Gazebo, permitindo receber comandos de velocidade linear e angular. |
| **03 — Controle de trajetória** | Controladores de pose, PID, seguimento de waypoints e trajetória em oito. | Desenvolveu os conceitos de controle necessários para conduzir o robô a posições e trajetórias desejadas. |
| **04 — Sensores** | Integração de IMU, GPS, câmera RGB e LiDAR, visualização das medições e inclusão de ruído. | Permitiu instrumentar o robô com sensores e obter informações do ambiente e do próprio movimento. |
| **05.1 — Estimação de estados** | Utilização do `robot_localization` e do filtro de Kalman para estimar a pose; comparação entre estado real, medido e estimado. | Introduziu a fusão sensorial para reduzir a influência de medições ruidosas e produzir uma estimativa mais consistente do movimento. |
| **05.2 — SLAM** | Ruído no LiDAR, configuração do `slam_toolbox` e comparação de cenários com diferentes fontes de ruído. | Trabalhou a relação entre odometria, LiDAR e construção/localização em mapas. Na configuração final documentada, a navegação utiliza um mapa disponível e AMCL, não a construção de mapa em tempo real durante a missão. |

## 4. Organização das contribuições da equipe

As responsabilidades foram divididas em três frentes, de acordo com as
etapas de desenvolvimento da solução: preparação do ambiente e do robô
com navegação, planejamento inicial das tarefas e replanejamento com
integração do sistema.

### Maristela — Ambiente, sensores e navegação

-   Preparação e inicialização do ambiente de simulação do armazém,
    utilizando o mundo-base `aws_robomaker_small_warehouse_world`.
-   Integração do modelo do robô ao ambiente e configuração dos sensores.
-   Ajustes relacionados às medições dos sensores e à injeção de ruído
    na odometria e na IMU.
-   Configuração da fusão sensorial com EKF e da localização com AMCL.
-   Configuração e ajustes da navegação autônoma com Nav2, incluindo
    parâmetros de navegação e testes de deslocamento no ambiente.

### José Vinicius — Planejamento inicial das tarefas

-   Análise da missão, das tarefas, das estações e das dependências
    entre as operações.
-   Desenvolvimento do algoritmo de planejamento para determinar uma
    sequência válida e eficiente de execução.
-   Consideração das dependências entre tarefas e das distâncias entre
    as estações na escolha da sequência.
-   Testes do planejamento inicial e da submissão da ordem de tarefas
    ao avaliador.

### Wesley — Replanejamento dinâmico e integração

-   Desenvolvimento do tratamento das alterações dinâmicas da missão,
    incluindo bloqueio de estações, redirecionamento de entregas e inclusão
    de novas tarefas.
-   Implementação do fluxo de replanejamento, coordenando o recálculo e o
    envio de uma nova sequência de tarefas após eventos dinâmicos.
-   Organização do fluxo de execução da missão por meio de uma árvore de
    comportamentos (Behavior Tree), contemplando as etapas de inicialização,
    replanejamento e execução das tarefas.
-   Integração do orquestrador com o planejador, o Nav2 e a interface do
    avaliador, incluindo testes do funcionamento conjunto desses componentes.

## 5. Organização do projeto

O projeto utiliza os seguintes pacotes e dependências:

| Pacote | Responsabilidade |
|---|---|
| `warehouse_robot` | Descrição do robô, sensores, injeção de ruído, EKF e inicialização do Nav2. |
| `warehouse_task_challenge` | Pacote fornecido para o desafio: avaliador, estações, marcadores, missão e obstáculos móveis. |
| `aws_robomaker_small_warehouse_world` | Pacote externo da AWS que fornece o mundo-base do armazém. |

Arquivos relevantes da solução:

```text
workspace_ros/
└── src/
    ├── warehouse_robot/
    │   ├── config/
    │   │   ├── ekf_warehouse.yaml
    │   │   └── nav2_warehouse.yaml
    │   ├── launch/
    │   │   ├── warehouse_robot.launch.py
    │   │   └── nav2.launch.py
    │   ├── models/
    │   │   └── my_robot/
    │   │       └── model.urdf
    │   └── scripts/
    │       ├── noise_injector.py
    │       └── mission_orchestrator.py
    └── warehouse_task_challenge/
        ├── config/
        │   ├── mission.json
        │   ├── stations.json
        │   ├── dynamic_obstacles.json
        │   └── dynamic_obstacles.sdf
        └── launch/
            └── arena.launch.py
```

A árvore acima destaca os arquivos centrais usados na execução; outros
arquivos de configuração, recursos e scripts podem existir nos pacotes.

## 6. Robô e sensores

O robô é descrito em URDF e utiliza uma base móvel com acionamento
diferencial: duas rodas motrizes e uma roda caster de apoio. A
configuração revisada utiliza separação entre rodas de **0,26 m** e
diâmetro de roda de **0,20 m**.

Sensores presentes no modelo:

-   **LiDAR 2D:** publica o tópico `/scan`, utilizado pelo Nav2 para
    detectar obstáculos.
-   **IMU:** publica `/imu/data`.
-   **Odômetro:** publica `/odom`.
-   **GPS:** publica `/gps/fix`; não faz parte do fluxo de localização
    usado atualmente pelo EKF/Nav2.
-   **Câmera RGB:** presente no modelo, mas não utilizada no fluxo atual
    de navegação.

O tópico `/ground_truth/odom`, quando disponível na simulação, serve
para diagnóstico e comparação. Ele não deve ser utilizado como entrada
de localização do robô, pois representa a pose de referência do
simulador.

## 7. Ruído dos sensores e estimativa de estado

O nó `noise_injector.py` recebe as mensagens de odometria e IMU e
publica versões com ruído gaussiano:

| Entrada | Saída |
|---|---|
| `/odom` | `/odom_noisy` |
| `/imu/data` | `/imu/data_noisy` |

Na odometria, o nó adiciona ruído à posição em `x` e `y`, à orientação
em yaw, à velocidade linear em `x` e à velocidade angular em `z`. Na
IMU, adiciona ruído ao yaw e à velocidade angular em `z`. As
covariâncias correspondentes também são atualizadas.

O nível de ruído da odometria é parametrizado pelo argumento
`noise_level` do launch do robô. Com o valor padrão `1.0`, os
desvios-padrão configurados são:

-   Posição da odometria: `0,05 m`.
-   Orientação yaw da odometria: `0,03 rad`.
-   Velocidade linear: `0,05 m/s`.
-   Velocidade angular: `0,05 rad/s`.
-   Orientação yaw da IMU: `0,05 rad`.
-   Velocidade angular da IMU: `0,05 rad/s`.

O `robot_localization` executa um filtro de Kalman estendido (EKF),
configurado em `ekf_warehouse.yaml`, para combinar as medições ruidosas
de odometria e IMU. O resultado é publicado em `/odometry/filtered`. A
configuração utiliza `two_d_mode`, apropriado para a navegação planar do
robô.

## 8. Navegação autônoma com Nav2

O Nav2 é iniciado por `nav2.launch.py` e utiliza os parâmetros de
`nav2_warehouse.yaml` e o mapa `galpao.yaml`.

A configuração integra:

-   **AMCL** para estimativa da pose no mapa.
-   **Costmaps** global e local para representar obstáculos.
-   Camada de obstáculos alimentada pelo LiDAR em `/scan`.
-   **DWB** como controlador local.
-   Planejamento global e acompanhamento de objetivos por meio da pilha
    Nav2.

O orquestrador envia objetivos ao action server `/navigate_to_pose`, no
frame `map`. As coordenadas das estações são obtidas da missão publicada
pelo avaliador.

A navegação do robô é independente do avaliador: o avaliador verifica a
pose real do modelo no Gazebo e publica eventos de chegada, mas não
envia comandos de velocidade nem conduz o robô.

## 9. Planejamento e execução das tarefas

O nó `mission_orchestrator.py` implementa um planejador de alto nível
baseado em uma árvore de comportamento (Behavior Tree) em Python. Ele
acompanha a missão, organiza tarefas respeitando suas dependências e
coordena a navegação até as estações.

Em linhas gerais, o fluxo é:

1.  Receber a missão e as coordenadas das estações.
2.  Iniciar a prova pelo serviço `/challenge04/start`.
3.  Calcular uma ordem de execução válida para as tarefas pendentes.
4.  Enviar o plano ao avaliador por `/challenge04/commands`.
5.  Selecionar a próxima tarefa liberada.
6.  Solicitar a navegação até a estação correspondente.
7.  Aguardar a confirmação de chegada (`ARRIVED`) pelo avaliador.
8.  Solicitar a conclusão da tarefa.
9.  Continuar até finalizar a missão ou receber uma alteração dinâmica.

O planejador considera as dependências entre tarefas e utiliza a
distância euclidiana entre estações para buscar uma sequência eficiente,
respeitando a ordem obrigatória das operações.

### 9.1 Missão inicial

| Tarefa | Operação | Item | Estação | Dependência |
|---|---|---|---|---|
| T1 | PICK | SKU-A | RACK_A | — |
| T2 | DELIVER | SKU-A | PACK_A | T1 |
| T3 | PICK | SKU-B | RACK_B | — |
| T4 | DELIVER | SKU-B | PACK_A | T3 |
| T5 | INSPECT | — | AUDIT | — |

### 9.2 Evento dinâmico

O avaliador gera uma mudança dinâmica após o intervalo configurado (45
segundos por padrão, contado a partir do início da prova):

1.  A estação `PACK_A` é bloqueada.
2.  As tarefas de entrega ainda pendentes `T2` e `T4` são redirecionadas
    para `PACK_B`.
3.  São adicionadas as tarefas `T6` (coletar `SKU-C` em `RACK_D`) e `T7`
    (entregar `SKU-C` em `PACK_B`, dependente de `T6`).
4.  O planejador deve receber a missão atualizada, calcular e submeter
    um novo plano e enviar `replan_ack`.

Tarefas já concluídas antes do evento permanecem concluídas. O
replanejamento deve considerar apenas as tarefas ainda pendentes e não
deve enviar o robô a uma estação bloqueada.

## 10. Pacote do desafio: tópicos e serviços

O pacote `warehouse_task_challenge` fornece a interface de avaliação da
missão.

### 10.1 Tópicos principais

| Tópico | Tipo | Finalidade |
|---|---|---|
| `/challenge04/mission` | `std_msgs/msg/String` | Missão atual em JSON, incluindo tarefas, estações, fase e bloqueios. |
| `/challenge04/commands` | `std_msgs/msg/String` | Recebe comandos do planejador em JSON. |
| `/challenge04/events` | `std_msgs/msg/String` | Publica eventos como início, chegada, mudança dinâmica e término. |
| `/challenge04/score` | `std_msgs/msg/String` | Publica a pontuação parcial/final. |
| `/challenge04/visual_markers` | `visualization_msgs/msg/MarkerArray` | Marcadores de estações para visualização no RViz. |

O tópico de diagnóstico `/challenge04/dynamic_obstacles/state` informa o estado dos obstáculos para observação. Ele não substitui a percepção do robô: a navegação deve detectar obstáculos usando o próprio LiDAR, por `/scan`.

### 10.2 Serviços

Os serviços abaixo utilizam `std_srvs/srv/Trigger`; as informações JSON
são retornadas no campo `response.message`.

| Serviço | Finalidade |
|---|---|
| `/challenge04/get_task` | Consultar tarefas pendentes e liberadas. |
| `/challenge04/get_mission` | Consultar a missão completa. |
| `/challenge04/start` | Iniciar a prova e o cronômetro. |
| `/challenge04/get_score` | Consultar a pontuação. |
| `/challenge04/reset` | Reiniciar o estado do avaliador. |

O reset do avaliador não reinicia o Gazebo nem teletransporta o robô.

### 10.3 Formato dos comandos

Os comandos são enviados como JSON em mensagens `std_msgs/msg/String` no
tópico `/challenge04/commands`. As ações utilizadas pelo protocolo
incluem:

-   `navigate`: solicitar deslocamento até uma estação.
-   `complete`: registrar a conclusão de uma tarefa após a chegada
    validada.
-   `submit_plan`: submeter a ordem planejada das tarefas.
-   `replan_ack`: confirmar que o replanejamento após a mudança dinâmica
    foi realizado.

Exemplo de submissão de plano:

```json
{
  "action": "submit_plan",
  "task_order": ["T1", "T3", "T5", "T2", "T4"]
}
```

Exemplo de confirmação de replanejamento:

```json
{
  "action": "replan_ack",
  "reason": "plano atualizado para PACK_B"
}
```

## 11. Obstáculos dinâmicos

O ambiente do desafio inclui três obstáculos móveis com geometrias de
colisão no Gazebo: dois modelos retangulares semelhantes a
carrinhos/caixas e um tambor cilíndrico. Eles se deslocam em trajetórias
de ida e volta pelos corredores.

O nó `dynamic_obstacle_manager` controla o movimento dos modelos por
meio do serviço `/gazebo/set_entity_state`. O movimento começa após o
evento `STARTED` e os modelos retornam às poses iniciais quando recebem
`RESET`.

Os obstáculos devem ser percebidos pelo LiDAR 2D do robô. A informação
de diagnóstico publicada pelo pacote do desafio não deve ser utilizada
como substituta da leitura do sensor na navegação.

## 12. Instalação e compilação

O ambiente considerado neste projeto é ROS 2 Humble com Gazebo Classic e
os pacotes de navegação/localização necessários. O pacote
`aws_robomaker_small_warehouse_world` também deve estar instalado e
disponível no ambiente ROS.

No workspace:

```bash
cd ~/workspace_ros
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Se abrir um novo terminal, executar novamente:

```bash
source ~/workspace_ros/install/setup.bash
```

## 13. Execução da simulação

A execução é distribuída em terminais separados. Abra cada terminal no
workspace e carregue o ambiente ROS:

```bash
cd ~/workspace_ros
source install/setup.bash
```

**Terminal 1 --- ambiente do desafio:**

```bash
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=student_robot max_time_sec:=1200.0 start_rviz:=True
```

**Terminal 2 --- descrição, spawn do robô, sensores com ruído e EKF:**

```bash
ros2 launch warehouse_robot warehouse_robot.launch.py robot_name:=student_robot
```

**Terminal 3 --- navegação Nav2:**

```bash
ros2 launch warehouse_robot nav2.launch.py
```

**Terminal 4 --- acompanhar eventos da missão (opcional, para
monitoramento):**

```bash
ros2 topic echo /challenge04/events
```

**Terminal 5 --- iniciar o orquestrador de tarefas:**

```bash
ros2 run warehouse_robot mission_orchestrator.py --ros-args -p use_sim_time:=true
```

O `mission_orchestrator.py` inicia a missão pelo serviço do desafio e
conduz o fluxo de planejamento e execução. Não é necessário chamar
manualmente `/challenge04/start` quando o orquestrador estiver
responsável por iniciar a prova.

## 14. Diagnóstico

Comandos úteis para verificar os componentes:

```bash
# Tópicos do desafio
ros2 topic list | grep challenge04

# Eventos e pontuação da missão
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score

# Sensores e odometria
ros2 topic echo /scan
ros2 topic echo /odom_noisy
ros2 topic echo /imu/data_noisy
ros2 topic echo /odometry/filtered

# Navegação
ros2 action list | grep navigate_to_pose

# Serviços do desafio
ros2 service list | grep challenge04
```

Se o robô não navegar, verifique se o Nav2 está ativo, se o action
server `/navigate_to_pose` está disponível, se o mapa foi carregado e se
`/scan` está publicando. Se a localização estiver inconsistente, confira
os frames e tópicos configurados no AMCL e no EKF.

## 15. Principais problemas encontrados

Durante o desenvolvimento e os testes do projeto, foram identificadas
algumas dificuldades que exigiram ajustes na configuração e na integração
dos componentes:

-   **Oscilações na estimativa de orientação:** foram observadas variações na
    orientação do robô mesmo quando estava parado. Para melhorar a estabilidade,
    foram realizados ajustes na configuração do EKF, incluindo a utilização das
    informações de orientação da IMU.
-   **Ajustes na localização:** foram aumentados os limites mínimos de deslocamento
    linear e angular necessários para que o AMCL atualizasse a estimativa de localização,
    evitando atualizações muito frequentes provocadas por pequenas variações no movimento
    do robô.
-   **Comportamento da navegação:** foram necessários ajustes nos parâmetros do Nav2,
    incluindo limites de velocidade, aceleração e configuração dos costmaps, buscando
    melhorar a estabilidade dos deslocamentos e o desvio de obstáculos.
-   **Sincronização da comunicação assíncrona:** foi identificada uma dificuldade no
    fluxo entre o envio da solicitação de início da missão pelo orquestrador e o recebimento
    da resposta do avaliador. Como a comunicação é assíncrona, foi necessário ajustar o
    fluxo para aguardar a confirmação do início antes de enviar o planejamento inicial.

## 16. Melhorias futuras

Como possibilidades de evolução do projeto, destacam-se:

- **Aumento da velocidade de execução:** ajustar os parâmetros de movimento para reduzir o tempo de conclusão da missão sem comprometer a segurança e a estabilidade da navegação.
- **Aprimoramento das trajetórias e do desvio de obstáculos:** ajustar os parâmetros do planejador e do controlador local do Nav2 para gerar caminhos mais diretos e permitir que o robô aproveite melhor os espaços livres, evitando desvios excessivamente amplos quando houver condições seguras.

## 17. Observações

- A chegada a uma estação deve ser validada pelo evento `ARRIVED` antes do envio do comando de conclusão da tarefa.
- O projeto utiliza o `slam_toolbox` para mapeamento, enquanto a navegação no desafio final utiliza o mapa previamente disponibilizado (`galpao.yaml`) e o AMCL para localização.

## 18. Resultado final e demonstração

A solução desenvolvida obteve **29,55 de 30 pontos** na avaliação do desafio.

- **Vídeo de demonstração:** https://drive.google.com/drive/folders/1l9V0VTtHZRuZVgLm9Uc8chE2-MS8rCoO?usp=sharing

### Pontuação por critério

| Critério | Pontuação |
|---|---:|
| Planejamento e dependências | 8,00 |
| Eficiência da sequência | 5,00 |
| Execução das tarefas | 8,00 |
| Replanejamento dinâmico | 6,00 |
| Eficiência de tempo | 2,55 |
| **Total** | **29,55 / 30,00** |

