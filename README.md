# 全方位人物距離推定システム

## 1. システム概要

### 機能
* **全方位人物検知**: 全方位カメラ映像からYOLOを用いて人物をリアルタイム検知
* **人物距離推定**: 検知結果と2D LiDARデータを統合し，対象者までの距離を算出

### 環境・ハードウェア
#### ロボット（TurtleBot3）
* **ベースハードウェア**: Jetson Nano (Ubuntu 22.04, ROS 2 Humble)
* **実行環境**: Dockerコンテナ (Ubuntu 24.04, ROS 2 Jazzy)

#### サポートマシン
* **スペック**: CPU Intel Core i9-14900KF / GPU NVIDIA GeForce RTX 3060（ubuntu 24.04）
* **実行環境**: Dockerコンテナ (Ubuntu 24.04, ROS 2 Jazzy)

#### ターミナル
ロボットとサポートマシン両方に、以下のコマンドを実行してターミナルをインストール
```bash
sudo apt update
sudo apt install terminator
```

---

## 2. システム起動手順

### 【STEP 1】 ロボット側の操作

#### ディレクトリ構成
```
.
└── ros2_jazzy_ws/
    ├── Dockerfile.dev
    ├── compose.yml
    ├── robot_c1.launch.py
    └── src/
       　├── package_name/
       　│   ├── package_name/
       　│   │   ├── __init__.py
       　│   │   └── omnidirectional_camera_node.py
       　│   ├── package.xml
       　│   ├── setup.cfg
       　│   └── setup.py
       　└── sllidar_ros2/
```

#### 1. セットアップ
1. OpenCRを起動（バッテリーまたは有線電源）
2. Jetsonを起動（モバイルバッテリー接続）
3. カメラをライブストリーミングモードに設定（詳細は[注意点](#3-注意点)を参照）

#### 2. SSH接続
サポートマシンからターミナルを3つ（ターミナル1〜3）開き，以下のコマンド（どちらか）でJetsonへログイン
```bash
ssh yates@jetson-1.local
ssh yates@ipアドレス
```

#### 3. workspaceの作成, imageのbuild, コンテナ起動（ターミナル1）
```bash
mkdir ros2_jazzy_ws(例)
docker compose build
```
buildが終わったらコンテナを起動して入る
```bash
docker compose up -d
docker compose exec dev bash
```

#### 4. パッケージ作成, ソースコードの配置（ターミナル1）
コンテナ内（~/ros2_ws$）で以下のコマンドを実行
```bash
cd src

ros2 pkg create --build-type ament_python package_name

git clone https://github.com/Slamtec/sllidar_ros2.git

cd ~/ros2_ws

source /opt/ros/jazzy/setup.bash

source ~/ros2_ws/install/setup.bash

colcon build
```

その後、念の為一度コンテナから出る
```bash
exit
```

#### 5. システム実行
サポートマシンからターミナルを3つ（ターミナル1〜3）開き、Jetsonへログイン

#### ターミナル1: コンテナの起動とロボットのbringup
```bash
cd ~/ros2_jazzy_ws

docker compose up -d

docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
colcon build

source /opt/ros/jazzy/setup.bash

source install/setup.bash

ros2 launch ~/ros2_ws/robot_c1.launch.py
```

#### ターミナル2: カメラノードの実行
```bash
cd ~/ros2_jazzy_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
source install/setup.bash
ros2 run package_name camera_node
```

#### ターミナル3: カメラ画像の圧縮
```bash
cd ~/ros2_jazzy_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressed -r in:=/image_topic -r out/compressed:=/image_compressed/compressed
```

### 【STEP 2】 サポートマシン側の操作

#### ディレクトリ構成
```
.
└── ros2_docker_ws/
    ├── Dockerfile.dev
    ├── compose.yml
    └── src/
       　├── package_name/
       　│   ├── package_name/
       　│   │   ├── __init__.py
       　│   │   ├── equirectangular_node.py
       　│   │   └── human_dis_and_point_node_v7.py
       　│   ├── package.xml
       　│   ├── setup.cfg
       　│   └── setup.py
       　└── yolo_ros/
```

#### 1. ターミナルの準備
サポートマシン上でターミナルを5つ（ターミナル4〜8）開く

#### 2. workspaceの作成, imageのbuild, コンテナ起動（ターミナル4）
```bash
mkdir ros2_docker_ws(例)
docker compose build
```
buildが終わったらコンテナを起動して入る
```bash
docker compose up -d
docker compose exec dev bash
```

#### 3. パッケージ作成, ソースコードの配置（ターミナル4）
コンテナ内（~/ros2_ws$）で以下のコマンドを実行
```bash
cd src

ros2 pkg create --build-type ament_python package_name
```
ソースコードは[ディレクトリ構成](#ディレクトリ構成)を参照して配置

#### 4. yolo_rosの導入（ターミナル4）
コンテナ内（~/ros2_ws$）で以下のコマンドを実行
```bash
cd src

pip install -r yolo_ros/requirements.txt --break-system-packages

git clone https://github.com/mgonzs13/yolo_ros.git
```
その後、念の為一度コンテナから出る
```bash
exit
```

#### 5. システム実行

#### ターミナル4: パノラマノードの実行
```bash
cd ~/ros2_docker_ws

docker compose down

docker compose up -d

docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
colcon build --packages-select package_name

source install/setup.bash

ros2 run package_name panorama_node
```

#### ターミナル5: YOLOの実行
```bash
cd ~/ros2_docker_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
colcon build --packages-up-to yolo_bringup

source install/setup.bash

ros2 launch yolo_bringup yolo.launch.py model:=yolo11s.pt input_image_topic:=/image_raw/compressed image_reliability:=2 device:="cuda:0"
```

#### ターミナル6: 距離推定ノードの実行
```bash
cd ~/ros2_docker_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
colcon build --packages-select myros2

source install/setup.bash

ros2 run package_name dis_and_point_node_v7
```

#### ターミナル7: 検出結果画像の圧縮
```bash
cd ~/ros2_docker_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
source install/setup.bash

ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressed -r in:=/detection_debug -r out/compressed:=/detection_debug/compressed
```

#### ターミナル8: 検出結果の表示
```bash
cd ~/ros2_docker_ws
docker compose exec dev bash
```
コンテナに入った後，以下のコマンドを実行
```bash
source install/setup.bash
ros2 run rqt_image_view rqt_image_view
```

## 3. 注意点

### ライブストリーミングの設定方法
側部の一番上のボタン（電源ボタン）を押して起動させる<br>
→ もう一度電源ボタンを押して落とす<br>
→ 側部の一番下のボタンを押したまま電源ボタンを押して起動する

### 検出結果（rqt_image_view）が見えなくなった場合
一度実行を停止すると，その後もう一度実行してもエラーになる

#### 復旧手順
任意のターミナルでコンテナを落とし，再度起動する
```bash
cd ~/ros2_docker_ws

docker compose down

docker compose up -d

docker compose exec dev bash
```

ほかのターミナルは以下のコマンドで再度コンテナへ
```bash
cd ~/ros2_docker_ws
docker compose exec dev bash
```
