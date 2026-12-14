# Orb-slam3-clahe
Efeito do CLAHE na estimativa de trajetória com ORB-SLAM3 RGB-D em um Husky simulado

# Husky A200: ORB-SLAM3 RGB-D com e sem CLAHE

Este repositório acompanha o artigo sobre a **comparação do ORB-SLAM3 RGB-D com e sem CLAHE em um Husky simulado**. O piloto usa o Husky A200 no mundo `warehouse` do Gazebo Fortress, com aquisição via ROS 2 Humble e processamento offline pelo executável `rgbd_tum` do ORB-SLAM3 e não é necessário um pacote ROS 2 próprio nem compilar com `colcon`.

## 1. O que é possível reproduzir

| Objetivo | O que é necessário | Onde começar |
| --- | --- | --- |
| **Recalcular os números publicados** | As duas trajetórias estimadas, a referência e os scripts. Não requer Gazebo, ROS 2 nem imagens. | [Recalcular](#3-recalcular-ate-rpe-e-cobertura-do-artigo) |
| **Reexecutar o SLAM sobre o piloto original** | Sequência original com PNGs de cor e profundidade, `associations.txt`, `groundtruth.tum`, `husky_rgbd.yaml` original e versão do software registrada, ou o bag original com a descrição geométrica necessária para exportá-lo. | [Compilar](#4-compilar-e-testar-o-orb-slam3) e [Comparar](#7-executar-a-comparação-pareada) |
| **Repetir o protocolo com um percurso novo** | Ubuntu 22.04, ROS 2 Humble, Clearpath, Gazebo Fortress e ORB-SLAM3. O resultado não tem de ser igual ao do piloto. | [Aquisição](#5-configurar-o-husky-e-gravar-um-novo-percurso) |

**Disponibilidade dos dados:** este pacote inclui as trajetórias, as associações e os resultados derivados. **Não inclui o rosbag original, os PNGs do piloto, o `robot.yaml` efetivo nem o `husky_rgbd.yaml` original.** Para reprodução de ponta a ponta com os mesmos quadros, o mantenedor deve recuperar esses arquivos do projeto local e indicar a versão e a localização do conjunto de dados, se puder publicá-lo. Uma coleta nova não substitui o piloto original.

## 2. Estrutura

```text
README.md
scripts/
  bag_husky.py                     # audita/exporta sincronização, imagens e pose óptica
  preparar_calibracao.py           # gera o YAML do SLAM a partir da auditoria
  comparar_husky_clahe.py           # prepara as duas entradas e gera comparação ATE/cobertura
  recalcular.py                    # recalcula ATE e RPE com o protocolo exato do artigo
config/
  robot.example.yaml               # exemplo de referência, não o arquivo efetivo do piloto
  ground_truth.urdf.xacro           # publica pose do modelo no Gazebo
resultados/
  piloto_01/
    associations.txt
    groundtruth.tum
    sem_clahe/                    # CameraTrajectory.txt e KeyFrameTrajectory.txt
    com_clahe/                    # CameraTrajectory.txt e KeyFrameTrajectory.txt
    metricas_por_amostra.csv
    comparacao.md e comparacao.png  # resumo e gráfico do ATE/cobertura
    fig_ate.pdf
    fig_rpe.pdf
    SHA256SUMS
```

As pastas `dados/`, `sequencias/`, `execucoes/` e `dependencias/` são locais. Execute os blocos em **Bash**, da raiz do projeto. Nas etapas com vários terminais, abra cada um na raiz e carregue o ambiente ROS em cada terminal que o usar.

## 3. Recalcular ATE, RPE e cobertura do artigo

No Ubuntu 22.04:

```bash
sudo apt update
sudo apt install python3-numpy python3-scipy python3-opencv python3-matplotlib

PILOTO="$PWD/resultados/piloto_01"
(cd "$PILOTO" && sha256sum -c SHA256SUMS) &&
python3 scripts/recalcular.py \
  "$PILOTO/groundtruth.tum" \
  "$PILOTO/sem_clahe/CameraTrajectory.txt" \
  "$PILOTO/com_clahe/CameraTrajectory.txt"
```

Para gerar também o relatório e gráfico de ATE/cobertura (a pasta de saída **não deve existir**):

```bash
mkdir -p execucoes
python3 scripts/comparar_husky_clahe.py comparar \
  --assoc "$PILOTO/associations.txt" \
  --sem "$PILOTO/sem_clahe" --com "$PILOTO/com_clahe" \
  --gt "$PILOTO/groundtruth.tum" --out execucoes/verificacao_piloto
```

| Métrica do piloto | Sem CLAHE | Com CLAHE | Redução relativa |
| --- | ---: | ---: | ---: |
| Cobertura de poses exportadas | 100% (1.062/1.062) | 100% (1.062/1.062) | — |
| ATE de posição, RMSE | 2,480 cm | 1,837 cm | 25,9% |
| ATE médio | 2,195 cm | 1,654 cm | — |
| Percentil 95 do ATE | 4,163 cm | 3,216 cm | — |
| RPE translacional em 1 s, RMSE | 0,6042 cm | 0,4083 cm | 32,4% |
| RPE rotacional em 1 s, RMSE | 0,0763° | 0,0624° | 18,3% |
| Janelas do RPE | 1.031 | 1.031 | — |

## 4. Compilar e testar o ORB-SLAM3

Se já tiver o executável `Examples/RGB-D/rgbd_tum` e o vocabulário `Vocabulary/ORBvoc.txt`, use a mesma cópia nas duas condições.
```bash
sudo apt install build-essential cmake git curl \
  libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev \
  libgl1-mesa-dev libegl1-mesa-dev libglew-dev libx11-dev
mkdir -p dependencias dados execucoes sequencias

git clone -b v0.6 https://github.com/stevenlovegrove/Pangolin.git dependencias/Pangolin
git clone -b 'c++14_comp' https://github.com/UZ-SLAMLab/ORB_SLAM3.git dependencias/ORB_SLAM3
```

Se os repositórios já existirem, não clone por cima. Execute um bloco de compilação por vez, com o Gazebo fechado, e pare no primeiro erro:

```bash
cmake -S dependencias/Pangolin -B dependencias/Pangolin/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_TOOLS=OFF \
  -DBUILD_EXAMPLES=OFF -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_VIDEO=OFF &&
cmake --build dependencias/Pangolin/build --parallel 2 &&
test -s dependencias/Pangolin/build/src/PangolinConfig.cmake
```

```bash
ORB="$PWD/dependencias/ORB_SLAM3"
PANGO="$PWD/dependencias/Pangolin/build/src"
cmake -S "$ORB/Thirdparty/DBoW2" -B "$ORB/Thirdparty/DBoW2/build" -DCMAKE_BUILD_TYPE=Release &&
cmake --build "$ORB/Thirdparty/DBoW2/build" --parallel 2 &&
tar -xf "$ORB/Vocabulary/ORBvoc.txt.tar.gz" -C "$ORB/Vocabulary" &&
cmake -S "$ORB" -B "$ORB/build" -DCMAKE_BUILD_TYPE=Release -DPangolin_DIR="$PANGO" &&
cmake --build "$ORB/build" --target g2o --parallel 2 &&
test -s "$ORB/Thirdparty/g2o/lib/libg2o.so" &&
cmake --build "$ORB/build" --target rgbd_tum --parallel 2
```

A ordem importa: no projeto, o ORB-SLAM3 liga o `libg2o.so` fornecido em `Thirdparty`. Se o build disser `No rule to make target ... libg2o.so`, confirme se o alvo `g2o` foi compilado. Se houver `GLXBadFBConfig`, altere apenas o argumento do visualizador na chamada `ORB_SLAM3::System` em `Examples/RGB-D/rgbd_tum.cc` de `true` para `false`, recompile `rgbd_tum`, registre a alteração e use **a mesma configuração nas duas condições**. Para reproduzir o ensaio histórico, mantenha a configuração original quando conhecida; compare tempos novos à parte.

**Teste opcional da instalação:** baixe o arquivo **tgz `fr1/xyz`** da [TUM](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download), não o rosbag. Coloque o arquivo na pasta `dados/` e rode:

```bash
ORB="$PWD/dependencias/ORB_SLAM3"
tar -xzf dados/rgbd_dataset_freiburg1_xyz.tgz -C dados
TUM="$PWD/dados/rgbd_dataset_freiburg1_xyz"
test -r "$TUM/rgb/1305031102.175304.png" && mkdir -p execucoes/teste_tum && (
  cd execucoes/teste_tum &&
  "$ORB/Examples/RGB-D/rgbd_tum" "$ORB/Vocabulary/ORBvoc.txt" \
    "$ORB/Examples/RGB-D/TUM1.yaml" "$TUM" \
    "$ORB/Examples/RGB-D/associations/fr1_xyz.txt" &&
  test -s CameraTrajectory.txt
)
```

Esse teste só valida a instalação. **Nunca use a trajetória ou o YAML do TUM na avaliação do piloto do Husky.**

## 5. Configurar o Husky e gravar um novo percurso

Pule esta etapa se você já tiver uma sequência exportada ou o rosbag com a referência necessária. Siga a [instalação do Humble no Ubuntu 22.04](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) e a [instalação da Clearpath](https://docs.clearpathrobotics.com/docs/ros2humble/ros/installation/offboard_pc/). Use o pacote do Humble compatível com o **Gazebo Fortress** (`ign gazebo --versions`, série 6.x), não a receita do Gazebo Classic. Após configurar os repositórios:

```bash
sudo apt update
sudo apt install ros-humble-clearpath-simulator ros-humble-teleop-twist-keyboard \
  ros-humble-rqt-image-view ros-humble-rosbag2-py ros-humble-cv-bridge \
  python3-opencv python3-numpy python3-scipy python3-matplotlib
source /opt/ros/humble/setup.bash
ros2 pkg prefix clearpath_gz
ign gazebo --versions
```

### 5.1. Terminal 1 — simulador

Se já tiver um `robot.yaml` funcional, preserve-o. Caso contrário, copie o exemplo **uma vez**. Ajuste `platform.extras.urdf.path` no arquivo local para o caminho absoluto mostrado por `realpath`. Não crie um segundo bloco `platform` ou `extras`. A câmera do exemplo é uma RealSense RGB-D simulada voltada para a frente; confirme a geometria no SDF efetivo, não pela aparência da montagem.

```bash
cp -n config/robot.example.yaml robot.yaml
realpath config/ground_truth.urdf.xacro
# Edite robot.yaml e substitua o valor de platform.extras.urdf.path pelo resultado acima.
ros2 launch clearpath_gz simulation.launch.py \
  setup_path:="$(pwd)" world:=warehouse rviz:=false generate:=true \
  2>&1 | tee fase3_launch.log
```


### 5.2. Terminal 2 — ponte da referência

Com Humble carregado, mantenha a ponte aberta durante a captura:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/experimento/gt_model@nav_msgs/msg/Odometry[ignition.msgs.Odometry'
```

### 5.3. Terminal 3 — validação, geometria e gravação

Confirme que os tópicos entregam mensagens (não apenas que aparecem na lista):

```bash
CAM=/a200_0000/sensors/camera_0
timeout 10s ros2 topic echo "$CAM/color/image" --once --field encoding
timeout 10s ros2 topic echo "$CAM/depth/image" --once --field encoding
timeout 10s ros2 topic echo "$CAM/color/camera_info" --once
timeout 10s ros2 topic echo /experimento/gt_model --once
timeout 10s ros2 topic echo /clock --once
```

Espere `rgb8`, `32FC1`, calibração válida e pose com `frame_id: world` e `child_frame_id: husky_model`. Em `rqt_image_view`, escolha o tópico da câmera do Husky, **não** `/overhead_camera/image`. Se `/experimento/gt_model` não chegar, consulte `ign topic -l` e o log do simulador: sem publicação do Gazebo, a ponte sozinha não resolve. Não use odometria de rodas no lugar da pose verdadeira.

Salve a descrição do robô enquanto o simulador está ativo. Se o nome do nó for diferente, localize-o com `ros2 node list | grep robot_state_publisher` e ajuste o comando:

```bash
mkdir -p dados sequencias execucoes
ros2 param get --hide-type /a200_0000/robot_state_publisher robot_description > dados/husky_efetivo.urdf &&
ign sdf -p dados/husky_efetivo.urdf > dados/husky_efetivo.sdf &&
grep -nE 'rgbd_camera|OdometryPublisher' dados/husky_efetivo.sdf
```

Grave com um nome novo e espere as inscrições antes de mover o Husky:

```bash
BAG="dados/piloto_$(date +%Y%m%d_%H%M%S)"
printf 'Bag: %s\n' "$BAG"
ros2 bag record --use-sim-time -s sqlite3 -o "$BAG" \
  "$CAM/color/image" "$CAM/depth/image" "$CAM/color/camera_info" \
  /experimento/gt_model /clock
```

### 5.4. Terminal 4 — teleoperação

```bash
ros2 topic type /a200_0000/cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/a200_0000/cmd_vel
```

Deixe o robô parado por alguns segundos, faça um avanço e uma curva suave perto de estantes e pare. Aguarde mais alguns segundos e encerre o gravador com `Ctrl+C` no Terminal 3 e rode `ros2 bag info "$BAG"` no mesmo terminal.

## 6. Auditar o bag, exportar e obter a calibração

Na raiz, com o ROS 2 Humble carregado, use o `BAG` do terminal de gravação ou ajuste-o para o nome real de um bag existente.

```bash
ORB="$PWD/dependencias/ORB_SLAM3"
SEQ="$PWD/sequencias/$(basename "$BAG")"
CFG="${SEQ}_husky_rgbd.yaml"
python3 scripts/bag_husky.py "$BAG"
```

Cheque pares RGB-D exatos, calibração única, timestamps crescentes, ausência de duplicatas e de lacunas internas na referência. A exportação não extrapola e limita a interpolação de pose do modelo a lacunas de 50 ms. Com a auditoria aprovada:

```bash
python3 scripts/bag_husky.py "$BAG" --sdf dados/husky_efetivo.sdf --out "$SEQ" &&
python3 scripts/preparar_calibracao.py "$SEQ/audit.json" \
  "$ORB/Examples/RGB-D/TUM1.yaml" "$CFG" --fps 30
```

Use a frequência nominal da câmera se for diferente de 30. A sequência tem RGB, `depth/` em PNG de 16 bits em **milímetros**, `associations.txt`, `groundtruth.tum` e `audit.json`. O gerador copia intrínsecos do `CameraInfo` do Husky, não os do TUM, o YAML usa `RGBD.DepthMapFactor: 1000.0`.

## 7. Executar a comparação pareada

Com o Gazebo fechado, use `SEQ` e `CFG` da etapa anterior, ou aponte para a sequência original e a calibração correspondente. No mesmo terminal da preparação:

```bash
PROJ="$PWD"
ORB="$PROJ/dependencias/ORB_SLAM3"
BIN="$ORB/Examples/RGB-D/rgbd_tum"
VOC="$ORB/Vocabulary/ORBvoc.txt"
ASSOC="$SEQ/associations.txt"
GT="$SEQ/groundtruth.tum"
EXP="$PROJ/execucoes/comparacao_$(date +%Y%m%d_%H%M%S)"
ENT="$EXP/entradas"

test -x "$BIN" && test -s "$VOC" && test -s "$CFG" && test -s "$ASSOC" &&
python3 scripts/comparar_husky_clahe.py preparar --seq "$SEQ" \
  --assoc "$ASSOC" --out "$ENT" --clip 2.0 --grade 8 --brilho 1.0
```

Abra `amostra.png` na pasta de entradas para verificar o mesmo quadro em cinza, com e sem realce. O script cria **links para a profundidade original**: mantenha a sequência de origem disponível e gere as entradas de novo se mover o projeto. Não publique a pasta gerada `entradas/` no lugar de um conjunto de dados completo.

```bash
rodar_orb() {
  local modo="$1"
  mkdir "$EXP/$modo" && (
    set -o pipefail
    cd "$EXP/$modo" || exit 1
    "$BIN" "$VOC" "$CFG" "$ENT/$modo" "$ENT/associacoes.txt" 2>&1 | tee orb.log
  )
}
rodar_orb sem_clahe && rodar_orb com_clahe
```

Espere o programa salvar as trajetórias e sair. Se só uma rodada iniciou, verifique o status e o log antes de rodar apenas a condição faltante. Não sobrescreva os dados publicados.

```bash
grep -H 'Images in the sequence' "$EXP/sem_clahe/orb.log" "$EXP/com_clahe/orb.log"
wc -l "$EXP/sem_clahe/CameraTrajectory.txt" "$EXP/com_clahe/CameraTrajectory.txt"

python3 scripts/comparar_husky_clahe.py comparar --assoc "$ENT/associacoes.txt" \
  --sem "$EXP/sem_clahe" --com "$EXP/com_clahe" --gt "$GT" --out "$EXP/avaliacao"

python3 scripts/recalcular.py "$GT" \
  "$EXP/sem_clahe/CameraTrajectory.txt" "$EXP/com_clahe/CameraTrajectory.txt"
```


