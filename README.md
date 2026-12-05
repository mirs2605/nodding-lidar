# nodding_lidar

実機とシミュレーションで共通化する走行中の点群補償・蓄積・自己位置推定の計画は、
[走行中の点群生成・自己位置推定設計](docs/MOTION_LOCALIZATION_DESIGN.md) を参照してください。
共通の点群蓄積と診断は実装済みです。機器時刻の同期・サーボ実測角の取得と、実機の精度評価は別途必要です。

首振り2D LiDARのスキャンを、時刻ごとのTFで変換して `/points` に出すROS 2 Jazzyパッケージです。
MIRS本体と首振り2D LiDARをまとめて起動する場合は、このパッケージの
`bringup/bringup_launch.py` を使います。RTAB-Mapを使う場合は
`enable_rtabmap:=true` を指定してください。この起動構成ではMIRSのEKFを有効にし、
`/odometry/local` をRTAB-Mapへ渡します。SLAM Toolboxとは同時起動しません。

## 撮影・校正画面

車体を停止し、上記の `lidar_imu_launch.py` などでセンサを起動してから、同じROS Domainで別端末から画面を起動します。

```sh
ros2 launch nodding_lidar hmi_launch.py
```

同じPCのブラウザーで `http://127.0.0.1:8765/` を開きます。既定では `~/ws/nodding_lidar_sessions/<記録フォルダ>/bag/` にrosbagを保存します。実機用コンテナの `~/ws` はホストの `ws_real` に対応します。`data_dir:=/保存先` で記録先を変更できます。HTTPはローカルPCのみで受け付けます。記録開始後、点群待ちから受信状態を確認し、停止して保存します。1往復記録は最初の折り返しから次の2回の折り返しまで記録します。待機中の停止で解除できます。指令角は実測角ではありません。センサの途絶や停止・保存の失敗を画面で確認してください。

各記録には `/scan`、`/points`、`/servo_state`、`/imu/data_raw`、`/tf`、`/tf_static` のrosbagと、撮影時の校正値が入ります。PCDは受信した有限XYZ点をすべて含みます。レビュー画面の表示は負荷を抑えるため間引きます。PCDは車体が静止している撮影に使い、移動中の点を単純に重ねて壁の形を判断しないでください。記録時間は最大600秒、PCD用データは約2 GiBで停止します。rosbagの容量は入力頻度に依存するので、保存先の空き容量も確認してください。

HMIは画面表示のために常時購読しているメッセージを、記録区間中にMCAP形式のrosbagへ書き込みます。
記録開始時に受信済みの静的TFも収録します。

校正は候補を確認してから適用します。サーボ保持中は手動で往復を再開してください。適用値の反映先と再起動の要否を確認し、別の撮影で再検証します。詳しい実機確認項目は [撮影・校正画面の要件](docs/HMI.md) を参照してください。

## launchの選び方

SLAMの入口は`slam_<追加で使うセンサ>_<SLAM方式>_launch.py`で表します。
首振りLiDARは全構成で使用するため名前から省略します。
`wheel`は車輪オドメトリ、`imu`は慣性センサです。
追加センサを使わない場合は`slam/rtabmap/slam_rtabmap_launch.py`です。
SLAMの入口は一つだけ起動してください。

| launch | 使用する入力と処理 |
|---|---|
| `slam/rtabmap/slam_rtabmap_launch.py` | LiDAR点群でICP位置推定し、RTAB-Mapで地図生成 |
| `slam/rtabmap/slam_imu_sweep_rtabmap_launch.py` | IMU姿勢と首振り片道分の点群でフレーム間ICP位置推定し、RTAB-Mapで地図生成 |
| `slam/rtabmap/slam_imu_rtabmap_launch.py` | LiDAR点群とIMU姿勢でICP位置推定し、RTAB-Mapで地図生成 |
| `slam/glim/slam_imu_sweep_glim_launch.py` | 首振り片道分の蓄積点群と生IMUでGLIMの位置推定・地図生成 |
| `slam/glim/slam_imu_glim_launch.py` | LiDAR点群と生IMUをGLIM内部で統合して地図生成 |
| `slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` | 車輪・IMUのEKF推定で点群を補正・蓄積し、RTAB-Mapで地図生成 |
| `processing/assemble_wheel_imu_cloud_launch.py` | 外部の車輪・IMU移動推定と点群から照合用点群を蓄積する補助launch。センサやSLAMは起動しない |
| `sensors/lidar_imu_launch.py` | LiDAR・首振り角度・IMUの受信と点群生成。SLAMは起動しない |
| `sensors/lidar_sweep_view_launch.py` | 首振り片道分の点群を蓄積し、スキャンマッチなしでRVizに表示 |

### 首振り片道分の点群をRVizで表示する

```bash
ros2 launch nodding_lidar lidar_sweep_view_launch.py
```

既定ではLiDARを `/dev/ttyUSB0`、首振り角度を送るマイコンを `/dev/ttyACM0` から読みます。
変更する場合は `lidar_port` と `servo_serial_port` を指定します。
折り返しから次の折り返しまでの点群を `base_link` 座標系で `/points_matching` に配信します。
RVizはこのトピックを起動時から購読します。起動直後の不完全な片道や欠測のある区間は破棄されます。

### 水平位置を 0° として登録する

水平位置の保存に対応する [Uno ファームウェア](../../../../micon/servo_angle/README.md) を書き込み、
ROS パッケージをビルドします。片道点群の表示を起動したまま、別の端末で操作画面を起動します。

```bash
ROS_DOMAIN_ID=90 ros2 launch nodding_lidar hmi_launch.py
```

1. ブラウザで `http://127.0.0.1:8765` を開き、「校正」→「サーボ」で「保持」を押します。
2. 車体を水平な場所に固定し、水平器などで LiDAR の走査面を確認しながら「− 1 度」「＋ 1 度」で合わせます。
3. 角度表示が安定したら「現在位置を水平 0° にする」を押します。水平位置は Arduino の EEPROM に保存されます。
4. 「首振り再開」を押し、角度基準が異なる蓄積点を破棄するため片道点群の表示を再起動します。

登録には 0.5 秒以上安定したサーボの指令角を使います。角度の受信が途絶えたり、
稼働中の校正設定を取得できなかったりした場合は登録できません。登録できる指令角は
71〜109° です。保存を確認すると、登録した指令角が `/servo_state` で 0 rad になり、
以後の TF と点群にも反映されます。電源を入れ直しても Arduino は保存した角度を首振りの中心にします。
中心の両側を同じ幅で振り、指令角は 70〜110° の範囲に収まります。

### 首振りの角度範囲と往復時間を設定する

「校正」→「サーボ」で「Arduino から読み込む」を押すと、現在の設定と指令角範囲が表示されます。
「保持」を押し、水平からの片側の振り幅 [deg] と往復時間 [s] を入力して
「首振り設定を保存」を押します。Arduino の EEPROM に書き込み、読み出した値を画面に表示します。
「首振り再開」で動作に反映し、電源を入れ直した後も同じ設定を使います。

片側の振り幅は 1° 刻みで、水平位置の両側が 70〜110° に収まる値を指定します。
例えば水平位置が 87° なら片側の上限は 17° で、片側 12° を指定すると 75〜99° を走査します。
往復時間は 1.0〜10.0 秒を 0.1 秒刻みで指定できます。片道点群の更新間隔は往復時間の半分が目安です。
未保存時は往復 2.0 秒で、水平位置の両側に取れる最大の振り幅を使います。

## ノードとインターフェース

| ノード | 入力 | 出力 |
|---|---|---|
| `serial_angle_bridge` | UnoのUSBシリアル `timestamp_ms,angle_deg,angular_velocity_deg_s,saved_center_deg` | `/servo_state` (`sensor_msgs/msg/JointState`、positionはrad、velocityはrad/s) |
| `servo_tf_node` | `/servo_state` | `servo_link → laser` の動的TF |
| `scan_to_cloud` | `/scan`、角度・角速度を含む`/servo_state`、`odom → servo_link`等のTF | `/points` (`sensor_msgs/msg/PointCloud2`, スキャンごとの運動補償済み点群) |
| `motion_cloud_assembler` | `/points`、`/odometry/local`、計測時刻のTF | `/points_matching` (`PointCloud2`)、`/nodding_lidar/motion_cloud/diagnostics` (`DiagnosticArray`) |

校正用の `/servo_calibration/command`（`std_msgs/msg/String`）には `HOLD`、`JOG -1`、`JOG 1`、`RESUME`、`ZERO <保持角度 [deg]>` を送れます。対応するUnoファームウェアでは保持中の移動は1度刻みで70〜110度に制限されます。通信断でも保持が続き、応答確認や実角度の測定は行いません。草刈り出力の停止操作とは独立しています。

`serial_angle_bridge` は `/dev/ttyACM0`、115200 baudを既定値とします。Arduino時刻とPCのROS時刻は同期していないので、JointState/TFのstampにはPCでの受信時刻を使います。Arduinoは正弦波の指令角度と解析的な角速度を送ります。角度はサーボの指令位置からの推定値であり、エンコーダによる実測値ではありません。Arduino の保存角があればそれを中央角度に使い、未保存のときと3列のCSVを送るファームウェアでは
`center_angle_deg` を使います。`angle_sign` は回転方向を指定します。

## TFと取り付け位置

MIRSの既存フレーム名を使います。

```text
base_footprint → base_link → servo_link → laser
                              static        dynamic
```

`bringup/bringup_launch.py` は、首振りを有効にするとMIRSの `base_link → laser` 静的TFを停止します。代わりに `base_link → servo_link` を静的配信し、Uno角度から `servo_link → laser` を配信します。これにより同じTFを複数ノードから配信しません。首振りを無効にした場合はMIRS既定の静的TFを使います。

既定の `base_to_servo_z=0.142 m` は、MIRS既存設定のLiDAR高さ `0.1745 m` から、回転軸より32.5 mm上にあるセンサ原点を差し引いた暫定値です。LiDAR高さ0.1745 mが実際のセンサ原点高さと一致するかは別途確認してください。回転軸の位置、サーボ中央角度、正方向、LiDARの軸からのオフセットは、実機に合わせて調整してください。起動引数 `base_to_servo_{x,y,z,roll,pitch,yaw}` とパラメータ `lidar_height`、`center_angle_deg`、`angle_sign` で設定できます。

`servo_node` は従来のPCA9685指令方式として残しています。通常のMIRS起動ではシリアル角度入力を使い、同じ角度やTFを二重配信しないようにします。PCA9685方式で単独起動する場合は `use_pca9685:=true` を指定してください。

## ビルドと起動

```bash
source /opt/ros/jazzy/setup.bash
cd <workspace>
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select nodding_lidar mirs
source install/setup.bash

ros2 launch nodding_lidar bringup_launch.py \
  enable_nodding_lidar:=true \
  enable_rtabmap:=true \
  servo_angle_port:=/dev/ttyACM0
```

`slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` / `bringup/bringup_launch.py` / `nav/nav_launch.py` は実機専用です。
MIRSのmicro-ROS AgentとEKFを起動し、実機の `/odom` とセンサーを使用します。
ファームウェアのROS Domain IDは `90` なので、実機用launchは次の環境で起動します。

```bash
export ROS_DOMAIN_ID=90
ros2 launch nodding_lidar slam_wheel_imu_rtabmap_launch.py
```

Gazeboではこのlaunchを使わず、`simulation` パッケージのlaunchを使います。
Gazebo側はROS Domain ID `91` を使うため、実機用AgentやEKFとTF・センサーtopicが混線しません。

## 首振りLiDARとMIRSのIMUだけを起動する

`sensors/lidar_imu_launch.py` は、首振りLiDARのスキャン・角度受信・TF・点群生成と、
MIRSのIMU受信用micro-ROS Agent、`base_link → imu_link` の取付TFを起動します。
MIRSの `mirs_launch.py` を利用し、パラメータ配信、EKF、SLAM、Nav2、Foxgloveは無効にします。

```bash
export ROS_DOMAIN_ID=90
ros2 launch nodding_lidar lidar_imu_launch.py \
  lidar_port:=/dev/ttyUSB0 \
  esp_port:=/dev/ttyUSB1 \
  servo_angle_port:=/dev/ttyACM0
```

上記のビルド後に起動してください。RVizを表示する場合は `enable_rviz:=true` を追加します。
ESP32にはMIRSのIMU配信ファームウェアが必要です。IMUは `/imu/data_raw`、
磁気は `/imu/mag` に配信されます。AgentはESP32の通信全体を中継するため、
ファームウェアが配信するオドメトリなども受信します。IMUだけに配信を限定する構成ではありません。
ESP32との通信が途絶えると、新しいIMUデータは受信できません。
点群の基準は `base_link` で、車輪オドメトリやIMUによる機体移動の補正は行いません。

## LiDARとIMUでRTAB-MapまたはGLIMを起動する

車輪オドメトリを使わず、`sensors/lidar_imu_launch.py`で実機センサを起動する入口です。
二つのlaunchは同時に起動しないでください。別のセンサlaunch、車体EKF、
SLAMのlaunchも同時に起動すると、シリアルポートやTFが競合します。
Nav2と走行指令は起動しません。ただしmicro-ROS AgentはESP32の全通信を中継します。

- `slam/rtabmap/slam_imu_rtabmap_launch.py`: `/imu/data_raw`の加速度[m/s²]と角速度[rad/s]から
  Madgwickフィルタで姿勢を推定し、`/imu/data`をICP位置推定へ渡します。
  磁気は使わず、重力加速度はメッセージに残します。ICPの`/odometry/lidar`と
  `/points`をRTAB-Mapへ渡し、`map → odom → base_link`を配信します。
  IMU受信まではICP初期化を待ちます。位置推定は点群照合にも依存し、
  IMUだけで位置を求める構成ではありません。
- `slam/glim/slam_imu_glim_launch.py`: `/points`を`imu_link`座標で生成し、
  `/imu/data_raw`とともにCPU版GLIMへ直接渡します。
  点群とIMUの座標が一致するため、`T_lidar_imu`は単位変換です。
  GLIMが`map → odom → base_link`を配信します。
  aptのGLIM設定を一時ディレクトリへコピーし、`config/glim/`を重ねます。
  配布パッケージのファイルは変更しません。

GLIM公式PPAを登録済みのJazzy環境で、依存を導入してビルドします。
ワークスペースのパスは実際の配置に合わせてください。

```bash
cd /home/developer/ws
printf 'yaml file://%s/src/original/nodding_lidar/config/rosdep.yaml\n' "$PWD" \
  | sudo tee /etc/ros/rosdep/sources.list.d/10-mirs-glim.list
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select nodding_lidar
source install/setup.bash
export ROS_DOMAIN_ID=90
```

RTAB-Mapを使う場合:

```bash
ros2 launch nodding_lidar slam_imu_rtabmap_launch.py \
  lidar_port:=/dev/ttyUSB0 esp_port:=/dev/ttyUSB1 \
  servo_angle_port:=/dev/ttyACM0
```

RVizとRTAB-Map画面は既定で有効です。不要なら
`enable_rviz:=false enable_rtabmap_viz:=false`を追加します。
データベースは`~/.ros/nodding_imu_rtabmap.db`へ保存します。
別の地図を作るときは`database_path:=/絶対パス/別名.db`を指定してください。

GLIMを使う場合:

```bash
ros2 launch nodding_lidar slam_imu_glim_launch.py \
  lidar_port:=/dev/ttyUSB0 esp_port:=/dev/ttyUSB1 \
  servo_angle_port:=/dev/ttyACM0 enable_glim_viewer:=true
```

GLIMの保存先引数は`dump_path`で、既定値は`~/mirs_maps/glim_imu_dump`です。
両方とも実時間専用です。首振り角度による点の向きは補正しますが、
スキャン中の車体移動は補正しません。GLIM設定ではスキャン内の点を同時刻扱いにします。
静止状態から開始し、ゆっくり移動して確認してください。
ESP32のIMUは約17 Hzで、GLIMで十分な推定精度が出るかは未検証です。
センサの時計合わせと`base_link → imu_link`の取付位置・向きの確認が必要です。
IMU・点群・角度またはTFが欠けた場合、地図更新や推定継続は保証しません。

## ESP32なしで起動する

LiDARとサーボ角度送信用Unoだけを接続する構成です。
`slam/rtabmap/slam_rtabmap_launch.py` はMIRSのlaunchを読み込まず、micro-ROS Agent、
車輪オドメトリ用EKF、Foxglove、Nav2を起動しません。

ROS 2環境のワークスペース直下で依存を導入してビルドします。

```bash
rosdep install --from-paths src/original/nodding_lidar --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select nodding_lidar
source install/setup.bash
ros2 launch nodding_lidar slam_rtabmap_launch.py \
  lidar_port:=/dev/ttyUSB0 \
  servo_angle_port:=/dev/ttyACM0
```

ROS Domain IDの指定は不要ですが、確認用ターミナルとは同じ値にしてください。
MIRS側のSLAMやEKFと同じDomainで同時に起動しないでください。
既定でRTAB-Map VizとRViz2の両方を表示します。
個別に停止する場合は `enable_rtabmap_viz:=false` または
`enable_rviz:=false` を指定します。画面なしの場合は両方をfalseにします。
DBの既定保存先は `~/.ros/nodding_standalone.db` です。
`database_path` で変更でき、既存DBは自動削除しません。

standalone構成では、車体が静止していても首振り角度の異なる点群を地図へ
追加するため、`RGBD/LinearUpdate=0.0 m`、`RGBD/AngularUpdate=0.0 rad` とします。
`Rtabmap/DetectionRate=10.0 Hz` は地図処理の頻度上限であり、実際の更新頻度は
点群とオドメトリの受信・同期、位置推定の成否、処理時間に依存します。
入力は1スキャンずつで、首振り1往復分をまとめてから照合する構成ではありません。
移動量による更新制限を使う構成より、静止中もDB容量と処理負荷が増えます。
地図の作り直しはSLAMを停止してから、まだ存在しない `database_path` を指定します。
既存DBを開いたまま削除しないでください。

```text
/scan + /servo_state → /points → icp_odometry → /odometry/lidar
                         └────────────────────────┬─────────┘
                                               RTAB-Map
map → odom → base_link → servo_link → laser
```

`odom → base_link` はICPオドメトリ、`map → odom` はRTAB-Mapが配信します。
点群生成の `fixed_frame` は `base_link` に固定しています。
これにより最初の点群を生成する前にオドメトリが必要になる循環を避けます。
サーボ角度は補正しますが、スキャン中の車体移動による歪みは補正しません。
最初は静止状態で点群とオドメトリの出力を確認し、その後ゆっくり動かしてください。
1スキャンは薄い点群であり、首振りによる重なり不足や平坦な環境では
ICPが追跡を失う可能性があります。実機での精度・安定性は未検証です。

```bash
ros2 topic hz /points
ros2 topic hz /odometry/lidar
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
```

SLAMなしで点群だけ表示する場合は既存の単体launchを使えます。
この構成もESP32を必要としません。

```bash
ros2 launch nodding_lidar lidar_launch.py \
  servo_serial_port:=/dev/ttyACM0 fixed_frame:=base_link
```

ICPオドメトリの接続構成は
[RTAB-Map公式LiDAR例](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_examples/launch/lidar3d.launch.py)
を参照しています。

## 3D 地図の作成と保存

`slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` は固定の `base_link → laser` TFを無効にし、
`base_link → servo_link → laser` のみを使用します。EKF用の
`base_link → imu_link` TFも有効にします。TFの全体は次の構成です。

```text
map → odom → base_footprint → base_link → servo_link → laser
 RTAB-Map   EKF                 └→ imu_link
```

`config/rtabmap.yaml` は `slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` と
`bringup/bringup_launch.py enable_rtabmap:=true` の共通設定です。
`/points_matching` と `/odometry/local` を同期して読み込み、ICPと空間的に近い
過去のスキャンによるループ閉じ込みを使います。カメラは不要です。
`motion_cloud_assembler` は各スキャンを計測時刻のTFでodomへ変換し、
時間・旋回量・点数の上限内で重ねます。出力は最新スキャンの基準時刻のbase_link座標です。
直進時は最大2 s、旋回時は絶対角速度の積分が0.2 rad以内になるように古い点を除きます。
左右切返しの角度を相殺せず、オドメトリ履歴が欠ける場合は単発点群だけを残します。
首振りの全範囲を含むとは限らないため、形状不足による照合失敗は別途評価が必要です。


`slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` はRTAB-Mapの3Dモードで起動し、RVizに `/cloud_map` と
現在の `/points` を表示します。RTAB-MapのセッションDBは既定で
`~/.ros/mirs_3d.db` に保存されます。別の地図を新規に作るときは、異なる
`database_path` を指定してください。

```bash
ros2 launch nodding_lidar slam_wheel_imu_rtabmap_launch.py \
  servo_angle_port:=/dev/ttyACM0 \
  database_path:=$HOME/.ros/mirs_3d.db
```

地図作成を止めてDBが閉じられた後、点群地図をPCDとして書き出せます。
`<workspace>` はこのリポジトリのワークスペースのパスに置き換えます。

```bash
mkdir -p <workspace>/maps/real/3d
rtabmap-export --scan --voxel 0.05 \
  --output gazebo_3d.pcd \
  --output_dir <workspace>/maps/real/3d \
  $HOME/.ros/mirs_3d.db
```

`gazebo.yaml` と `gazebo.pgm` は既存の2D占有地図として残し、3D点群は
`maps/3d/gazebo_3d.pcd` に分けて保存します。RTAB-Map DBは姿勢グラフと
センサーデータを含む編集・再処理用の元データ、PCDは統合済み3D点群です。

`bringup/bringup_launch.py` はMIRSの `mirs_launch.py` とこのパッケージの
`sensors/lidar_launch.py` をincludeします。MIRS側のLiDAR起動引数 `lidar_frame` と
サーボTFの `child_frame` は既定で `laser` です。
`enable_nodding_lidar:=false` にすると首振り関連ノードを起動せず、MIRS既定の静的LiDAR TFを使います。
`enable_lidar:=false` にするとLiDARドライバーも起動しません。

MIRSを起動せず首振り機能だけを起動する場合は、LiDARノードと親フレームTFを別途用意してください。

```bash
ros2 launch nodding_lidar lidar_launch.py \
  enable_nodding_lidar:=true \
  servo_serial_port:=/dev/ttyACM0
```

シリアルブリッジには、リポジトリ内の `micon/servo_angle` のUnoファームウェアが出力するCSV形式を使います。ファームウェアは次のコマンドでビルド・書き込みできます。

```bash
cd micon/servo_angle
pio run -e uno
pio run -e uno --target upload
```

ファームウェアのサーボ最小・最大角度とピンは、実機に取り付ける前に安全を確認してください。

## 点群生成と時刻の制約

- `/servo_state` の角度と角速度から隣接サンプル間を3次Hermite補間し、各LaserScanビームの時刻でLiDAR姿勢を計算します。各点はその時刻の `fixed_frame`（既定 `odom`）へ変換し、蓄積開始時刻の `base_link` に戻します。`odom -> servo_link` など親フレームまでのTFと、サーボ状態サンプルの両方が測定時刻をカバーする必要があります。
- 範囲外、NaNなどの無効な距離値は点群から除外されます。
- `time_increment` が0の場合は `scan_time`（なければ `default_scan_time`）から点間時間を推定します。この推定値は実測点時刻とは限りません。
- S1ドライバの `LaserScan` は点ごとの実測時刻を含まず、`time_increment` をスキャン時間と点数から作ります。角度補償で点が並べ替えられるため、各点に割り当てる時刻とサーボ角度は推定値です。実機で壁などの形状を確認してください。
- `/scan` のstampが終了時刻なら `stamp_is_scan_end` を有効にし、配列方向と時間方向が逆なら `reverse_time_order` を有効にしてください。使用するLiDARドライバがどちらを使うか、実機またはドライバ仕様で確認してください。
- 必要な時刻のTFが `tf_timeout` 内に得られないスキャンは警告を出して破棄します。最新TFで置き換えません。
- 1回の `/scan` から1個の `/points` をpublishします。各ビームの測定時刻に対応するサーボ角度と車体TFを使い、スキャン開始時刻の `base_link` 座標に揃えます。S1が10 Hzでスキャンを出せば、欠測やTF待ちがない場合の点群出力も10 Hzです。1個の点群が首振りの全範囲を含むわけではありません。RTAB-Mapで `scan_cloud` として使う場合、`frame_id` を `base_link` に合わせます。
- `/points` はRTAB-MapのICP用PointCloud2です。FAST-LIO2固有の `ring` や点ごとのtimestamp形式を出力するものではありません。
- 現在のRTAB-Map統合はMIRSのEKFオドメトリをICPの初期推定として使う構成です。RTAB-MapとEKFのTF競合を避けるため、RTAB-Map側はロボット姿勢TFを直接配信せず、SLAM補正の `map → odom` を配信します。

## 確認

SLAM起動後、別ターミナルでもワークスペースをsourceし、
`export ROS_DOMAIN_ID=90` を設定してから確認します。

```bash
ros2 topic hz /points
ros2 topic hz /odometry/local
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
ros2 topic echo /info --once
```

RVizのFixed Frameは `map` にし、`/cloud_map` が走行に合わせて広がることを
確認します。点群が出ない場合は角度入力と `odom → base_link` のTF、
地図が出ない場合は `/odometry/local` とRTAB-Mapの同期・ICP警告を確認します。
同じ場所に戻ったときの地図の重なりとループ閉じ込みは実機で確認してください。
`/cloud_map` の表示だけでは、ループ閉じ込みの成功を確認したことにはなりません。


```bash
ros2 topic echo /servo_state
ros2 topic echo /scan --once
ros2 topic echo /points --once
ros2 run tf2_ros tf2_echo servo_link laser
```

FoxgloveまたはRVizではFixed Frameを `base_link` に設定し、`/points` を `PointCloud2` 表示として追加します。実機でのシリアル接続、回転方向、取り付け寸法、点群の形状は別途検証が必要です。

## 旋回量に応じた照合用点群

`slam/rtabmap/slam_wheel_imu_rtabmap_launch.py` と `bringup/bringup_launch.py enable_rtabmap:=true` は共通の
`processing/assemble_wheel_imu_cloud_launch.py` を起動します。LiDARだけで移動を推定する
`slam/rtabmap/slam_rtabmap_launch.py` と2D地図で走行する `nav/nav_launch.py` は変更対象外です。

`motion_cloud_config:=/absolute/path/config.yaml` で設定を差し替えられます。
既定は `config/motion_cloud.yaml`。実機とシミュレーションで同じ実行ファイル・設定を使い、
topicとシミュレーション時刻の有無だけを起動側で指定します。
実機の取付位置・点時刻とGazeboの同時刻計測の違いは、入力アダプタで扱います。

| 設定 | 既定値 | 意味 |
|---|---|---|
| `max_window_s` | 2.0 s | 点群の最初と最後の基準時刻の差の上限 |
| `max_turn_span_rad` | 0.2 rad | 局所オドメトリの絶対yaw角速度の積分上限 |
| `max_motion_gap_s` | 0.15 s | 角速度を補間できるサンプル間隔の上限 |
| `max_input_age_s` | 1.0 s | 到着した点群・オドメトリの許容経過時間 |
| `tf_wait_s` | 0.3 s | 計測時刻のTF・角速度履歴の到着待ち上限（実時間） |
| `max_output_rate_hz` | 2.0 Hz | 計測時刻で制限する点群出力頻度の上限 |
| `voxel_size_m` | 0.1 m | odom座標で点をまとめる格子幅。0で無効 |
| `max_scans` | 32 | 保持スキャン数上限。1なら単発点群の比較構成 |
| `max_points` | 200000 | 保持点数と単発入力点数の上限 |
| `min_points` | 100 | 格子でまとめた後の出力点数の下限 |
| `max_pending_scans` | 8 | TF待ちの入力数上限。超過時は古い入力を破棄 |

これらは調整開始用の値です。角度・時間の制限はスキャン間の蓄積に適用し、
単発スキャン内の角度変化・点時刻の推定誤差を制限するものではありません。
角速度はEKFのtwistを車体座標に変換して使います。別のIMU積分は行いません。
設定値は起動時に読み、実行中の変更は反映しません。

入力はlittle-endianのFLOAT32 x・y・zを持つ、行末パディングのないPointCloud2です。
NaN・Infの点を除き、出力にはx・y・z [m]だけを含めます。intensityなどの追加fieldは引き継ぎません。
pointの時刻ごとの補償は上流の `scan_to_cloud` が担当し、蓄積ノードは各点群のstampで変換します。
TFが得られない場合は古いTFや最新TFで代用せず、待ち期限を超えると破棄します。
角速度履歴が欠ける場合は蓄積を単発点群へ縮め、最低点数がなければ照合用点群を出しません。
時計が戻ると、点群・角速度履歴・出力周期の状態を初期化します。

診断は1 Hzで、蓄積幅、旋回量、保持スキャン数・点数、入力棄却数、オドメトリ無効数、
出力の経過時間・遅延 [s]と直近の処理時間（実時間）[s]を配信します。旋回量が-1 radの場合は角速度履歴不足です。
出力停止はERROR、単発への退避はWARNです。診断だけで車体の停止を指令しません。
TFが出続けることを自己位置推定の成功と判断せず、実機の自律運用には別途停止・復帰条件が必要です。

```bash
ros2 topic echo /nodding_lidar/motion_cloud/diagnostics --once
ros2 topic hz /points_matching
```

車輪・IMU・TFと単発点群を記録したbagから、同じ起動定義で再生評価できます。
実機のドライバ・EKFを同時起動せず、bagの時刻と静的TFが再生されることを確認してください。

```bash
ros2 launch nodding_lidar assemble_wheel_imu_cloud_launch.py use_sim_time:=true
```


### 実機launchの担当と同時起動

実機用の入口launchはROS_DOMAIN_IDを90に設定します。Gazeboのsimulationは91を使います。
同じ実機に対する`bringup/bringup_launch.py`、`nav/nav_launch.py`、`slam/rtabmap/slam_wheel_imu_rtabmap_launch.py`、`slam/rtabmap/slam_rtabmap_launch.py`は、用途に応じて一つだけ起動してください。
`slam/rtabmap/slam_rtabmap_launch.py`はLiDAR照合がodomのTFを配信するため、車輪用EKFを別に追加しないでください。

`nav/nav_launch.py`では、mirsがEKF・IMU取付TF・Nav2・安全ゲートを担当し、lidar_launchがLiDARドライバと首振りTFを担当します。
固定のbase_link→laserは配信せず、base_link→servo_link→laserを使います。
各includeの引数はGroupActionの範囲に閉じ、ドライバ停止指定やRViz設定を隣のincludeに引き継ぎません。
`bringup/bringup_launch.py`で`enable_rtabmap`と`enable_nav2`を同時にtrueにすると、AMCLとRTAB-Mapがmap→odomを二重配信するため起動を拒否します。

## 角度選択と立体蓄積の比較試験

車体を静止させ、次の二つを一つずつ起動して比較します。どちらもIMUと車輪を使いません。
Unoには`servo_angle`の往復ファームウェアが必要です。位置合わせ用`servo_zero`は使えません。
両方式とも`/points`と`/servo_state`から`/points_matching`を作り、
ICPとRTAB-Map、RTAB-Map表示へ同じ照合点群を渡します。
ICPは`Odom/Strategy=1`のフレーム間照合を使います。
原点や位置が同じであることを仮定して結果を保証するものではありません。

```bash
cd /home/developer/ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select nodding_lidar
source install/setup.bash
export ROS_DOMAIN_ID=90

# 指定した首振り角度を同じ方向へ通過する1スキャンを選ぶ
ros2 launch nodding_lidar slam_angle_rtabmap_launch.py

# 上記をCtrl+Cで停止してから、首振り片道分の立体点群を試す
ros2 launch nodding_lidar slam_sweep_rtabmap_launch.py
```

### 同じ角度付近のスキャンを照合する

`slam/rtabmap/slam_angle_rtabmap_launch.py`は既定で首振り中央0度の±4度以内を、
角度が増える方向に通過する際の最初の1スキャンを選びます。
一つの通過で繰り返し選ばず、目標から許容幅の2倍を超えて離れた後に再び選択します。
複数の角度別オドメトリを統合する構成ではありません。

```bash
ros2 launch nodding_lidar slam_angle_rtabmap_launch.py \
  target_angle_deg:=0.0 angle_tolerance_deg:=4.0 angle_direction:=1
```

`target_angle_deg`と`angle_tolerance_deg`の単位は度で、ROSの中央0 radを基準とします。
`angle_direction`は増加方向が1、減少方向が-1です。目標角が首振り範囲の外にある場合や、
許容幅をスキャン間で飛び越えた場合、点群は出力されません。
往復周期2 sなら出力の目安は0.5 Hzで、実測による確認が必要です。
データベースは`~/.ros/nodding_angle.db`です。

### 首振り片道分を立体点群にする

`slam/rtabmap/slam_sweep_rtabmap_launch.py`は角速度の符号反転で折り返しを検出します。
最初の不完全な片道は捨て、次の折り返しから区間を蓄積します。
角速度の絶対値0.05 rad/s以下は境界判定に使いません。
折り返し近傍のスキャンはスキャン中央時刻の方向で分類するため、
厳密な端点でスキャンを分割する方式ではありません。
少なくとも20度の代表角度範囲がある区間だけを配信します。
片道1 sなら出力の目安は1 Hzです。XYZのみを蓄積し、強度は出力しません。
データベースは`~/.ros/nodding_sweep.db`です。

### 時刻・欠測・比較の制約

- `/points`の座標系は`base_link`が必要です。首振り角は指令値であり実測値ではありません。
- スキャン中央時刻の角度・角速度を前後の観測で線形補間して分類します。
  1回転の時間は`scan_duration_s`[s]（既定0.1 s）で指定し、実際のLiDARに合わせます。
  首振り中の1回転は完全な平面ではなく、角度方式でも同一形状になる保証はありません。
- 角度待ち0.5 s超、観測間隔0.25 s超、点群間隔0.4 s超、時刻逆行では蓄積を破棄します。
  待機点群は20件までです。片道が2.5 sを超える場合も破棄します。
- 1点群は20000点、蓄積は200000点までとし、超過時は蓄積を破棄します。
- **車体移動の補正はしません。** 最後のスキャンの開始時刻を立体点群の時刻としますが、
  そこへ各点を移動補正したという意味ではありません。静止中の比較から始めてください。
  移動中の利用には別の移動補償と実測評価が必要です。
- 比較用RVizは生の`/points`ではなく`/points_matching`を表示します。
  選択・蓄積の間は新しい位置TFが出ないため、生の点群を`map`基準で表示すると
  時刻が合わないことがあります。生点群の確認には`base_link`基準を使います。
- `database_path`で各試験に別の保存先を指定できます。既存地図を読み込む影響を避けるため、
  条件を変える比較では未使用のパスを指定してください。

```bash
ros2 topic hz /points_matching
ros2 topic echo /odometry/lidar --once
```

周波数だけでなく、姿勢が有効で共分散9999の失敗通知になっていないこと、
静止中に推定位置がずれ続けないことを確認します。


## IMU姿勢と首振り片道分の点群を使う

`slam/rtabmap/slam_imu_sweep_rtabmap_launch.py`は、ESP32のIMUをMadgwickフィルタで姿勢に変換し、
`/imu/data`をICPへ渡します。首振り片道分の`/points`を`/points_matching`へ蓄積し、
ICP・RTAB-Map・RTAB-Map表示に同じ点群を入力します。
ICPは直前の参照フレームとの照合（`Odom/Strategy=1`）を使い、IMU受信まで初期化を待ちます。

```bash
ros2 launch nodding_lidar slam_imu_sweep_rtabmap_launch.py \
  lidar_port:=/dev/ttyUSB0 esp_port:=/dev/ttyUSB1 \
  servo_angle_port:=/dev/ttyACM0
```

実機専用で、ROS_DOMAIN_IDは90です。ESP32のIMU配信ファームウェアと、
Unoの`servo_angle`往復ファームウェアが必要です。
他のセンサ・SLAM用launchは停止してから起動してください。
既定のデータベースは`~/.ros/nodding_imu_sweep.db`です。
`enable_rviz`、`enable_rtabmap_viz`、`database_path`、`scan_duration_s`を指定できます。

片道の検出・欠測時の破棄・蓄積上限は`slam/rtabmap/slam_sweep_rtabmap_launch.py`と同じです。
IMUはICPの姿勢推定に使いますが、蓄積中の車体の回転・並進を補正する構成ではありません。
車体を静止させた比較に使ってください。IMUを使用しても位置の揺れがなくなる保証はありません。


## launchの配置

- `launch/slam/rtabmap/`: RTAB-Mapによる位置推定と地図生成。
- `launch/slam/glim/`: GLIMによる位置推定と地図生成。
- `launch/nav/`: 保存済み地図を使う走行。
- `launch/sensors/`: LiDAR・首振り角度・IMUの受信と点群生成。
- `launch/processing/`: 点群蓄積の補助処理。
- `launch/bringup/`: 機体全体の起動。

`ros2 launch nodding_lidar slam_imu_sweep_rtabmap_launch.py`のように、
起動コマンドにはファイル名を指定します。ROS 2がサブディレクトリも検索するため、
ファイル名はlaunch全体で重複させないでください。

## GLIMへ首振り片道分の点群を入力する

```bash
ros2 launch nodding_lidar slam_imu_sweep_glim_launch.py \
  lidar_port:=/dev/ttyUSB0 esp_port:=/dev/ttyUSB1 \
  servo_angle_port:=/dev/ttyACM0 enable_glim_viewer:=true
```

「片道」は首振りの折り返しから次の折り返しまでで、180度を要求しません。
`/points`を`imu_link`座標で生成し、片道分を`/points_matching`へ蓄積します。
GLIMはこの点群と`/imu/data_raw`を受信します。Madgwickフィルタは使いません。
`prepare_matching_cloud.py`の`preserve_point_time=true`は、時刻付きXYZを蓄積します。
時刻フィールド欠落・負値・スキャン時間の1.5倍超では区間を破棄します。
`input_frame`は受け付ける座標系を指定するだけで、
座標変換はしません。既定値は`base_link`で、このlaunchでは`imu_link`を指定します。
単発点群のGLIM launchは`points_topic`引数で入力先を指定でき、既定値は`/points`です。

GLIMのCPU設定はGICPによる蓄積モデルとの照合とIMU統合を使います。
RTAB-Map片道版の直前の参照フレームとのICPと同一の照合方式ではありません。
片道の検出、欠測時の破棄、時間・点数上限はRTAB-Map片道版と共通です。
片道版の既定は`deskew=false`で、RTAB-Map版と同じく車体移動は補正しません。
サーボ角による首振り補正はどちらでも行います。
この条件は車体を静止させた比較用です。
`deskew:=true`を指定した場合だけ、各点に計測時刻`time`[s]を付け、
片道先頭のスキャン開始からの相対時刻へ揃えます。
XYZは各計測時の`imu_link`座標を表し、サーボの首振りだけを先に補正します。
`deskew=true`ではGLIMの`global_shutter_lidar=false`、
`deskew=false`では`true`を一時設定へ明示します。点群生成側の時刻出力も同じ引数で切り替えます。
車輪オドメトリやGLIMの出力TFを入力点群の生成には使いません。
単発点群版でも`slam_imu_glim_launch.py deskew:=true`で同じ点ごとの時刻出力を使えます。
`publish_point_time=true`の点群生成は`fixed_frame=base_link`を要求し、
`output_frame`も車体に固定した座標系である必要があります。動的座標系を指定すると二重補正になります。

片道点群は最後の点の計測と折り返しの判定まで待つため、TF出力の遅延は残ります。
移動中の精度は未検証です。起動後はまず静止してGLIMの初期化完了を確認し、低速で試します。
ESP32のIMUが約17 Hzのままなら、GLIM公式の推奨（100 Hz超）を下回ります。
実測値は`ROS_DOMAIN_ID=90 ros2 topic hz /imu/data_raw`で確認します。
参照: https://github.com/koide3/glim/wiki/Sensor-setup-guide
他のセンサ・SLAM launchは停止してから起動します。ROS_DOMAIN_IDは90です。

`scan_duration_s`[s]、`enable_rviz`、`enable_glim_viewer`、`glim_config_path`、
`dump_path`を指定できます。既定保存先は`~/mirs_maps/glim_imu_sweep_dump`です。
単発版・片道版ともRVizを既定で起動し、`rviz/glim.rviz`を読み込みます。
`map`基準で`/glim/aligned_points_corrected`（推定点群、3 s保持）、
`/glim/odom_corrected`（位置・姿勢の矢印）、`/glim/map`（地図全体）を表示します。
推定点群と位置姿勢はGLIMの結果の配信ごとに更新します。地図全体は低頻度更新です。
片道版の更新間隔は片道点群の入力間隔に制限されます。
初期化前や入力途絶時には新しい推定結果が出ず、RVizのmap座標もまだ存在しない場合があります。
`enable_rviz:=false`で画面なしにでき、`rviz_config`で別の設定ファイルを指定できます。
`enable_glim_viewer`はGLIM専用ビューアの追加表示を制御します。
生の`/points`や`/points_matching`を確認する場合は、別のPointCloud2表示を追加し、
計測時刻付きの移動補正前点群には`imu_link`を固定フレームとして使います。

移動補正を有効にし、単発点群からGLIMの結果をRVizで確認する起動例:

```bash
ros2 launch nodding_lidar slam_imu_glim_launch.py deskew:=true
```

### RTAB-Map版との入力条件の比較

首振り角の符号・角度補間・投影は両方とも同じ点群生成ノードを使います。
RTAB-Map版は`base_link`座標の点群と、Madgwickで求めたIMU姿勢を使います。
GLIM版は同じ点群を`imu_link`座標へ変換し、加速度・角速度を内部で積分します。
点群をIMU座標へ変換済みなのでGLIM側の`T_lidar_imu`は単位変換です。
IMUと車体の取付回転が正しくTFに定義されていることが前提です。
GLIMはIMUメッセージのorientationを使用しないため、Madgwickの出力へ切り替えるだけでは
RTAB-Mapと同じ姿勢拘束にはなりません。

静止した車体で比較する場合は、単発・片道の両方で`deskew:=false`を指定します。
S1の点ごとの時刻は並べ替え後の配列からの推定であり、移動補正の精度は未検証です。
この切替で推定の流れが止まることは保証しません。生点群の形状、IMUの軸・バイアス、
時刻と受信頻度、GLIM初期化時のログを併せて確認します。

### 首振り角の時刻と取得順を比較する

GLIM単発版・片道版は`servo_time_offset_s`[s]と`reverse_time_order`をセンサ起動へ渡します。
`servo_time_offset_s`はサーボ角を照会する時刻へ加算します。負なら過去の角度を参照します。
点群ヘッダや各点の計測時刻、IMU時刻は変えません。サーボ角の履歴で対象区間を補間できない
スキャンは待機期限後に破棄します。有限値のみ受け付け、既定は0 sです。
`reverse_time_order=true`は距離・強度と角度の対応を保って配列を反転し、時間を割り当てます。
既定falseです。ドライバの角度順への並べ替えと、実際の取得順が一致するかを確認します。

静止した車体で往路・復路の壁の形状を比較し、同じ方向の片道間との差も確認します。
片側の壁だけに合わせた値を校正値とせず、異なる場所・首振り速度で検証してください。
これらはサーボの実角度を測定する機能ではなく、GLIMの静止ドリフト解消を保証しません。

## Uno 1枚で草刈りと首振りを制御する

`micon/servo_angle`のUnoは、A0の可変抵抗で草刈りPWMを操作します。
起動後はつまみの最小位置を約0.3秒確認してから出力を有効にします。
草刈りPWMはD5、DIRはD7、首振りサーボはD9です。PWMの上限は191/255（約75%）です。
配線と起動手順は`micon/servo_angle/README.md`を参照してください。

`serial_angle_bridge`は角度と草刈り状態を同じUSBから受信します。
草刈り状態は`/md10c/state`（`diagnostic_msgs/msg/DiagnosticArray`）へ配信し、
`status[0].values`に次の値を文字列で格納します。

| キー | 内容 |
|---|---|
| `device_time_ms` | Unoの起動後時刻 [ms] |
| `control_source` | 指令元（`potentiometer`または`ros`） |
| `command` | 可変抵抗由来の操作量、またはROS制御時の指令値（0〜255） |
| `volume_adc` | A0の読取り値（0〜1023） |
| `volume_pwm_limit` | 可変抵抗で決まるPWM値（0〜191） |
| `applied_pwm` | D5へ設定したPWM値（0〜191） |
| `waiting_for_minimum` | つまみの最小位置の確認待ちで1 |
| `command_timed_out` | ROS指令式ファームウェアでUnoへの指令が途絶えた場合に1 |

```sh
ros2 topic echo /md10c/state
ros2 bag record /md10c/state
```

ROSで操作する旧ファームウェアを使用する場合は、ブリッジの`forward_mower_commands`を
`true`にすると`/md10c/cmd_pwm`をUnoへ転送します。既定の`false`では状態を受信します。
`md10c_serial_bridge`やシリアルモニタを同じポートで同時起動しないでください。
stampはPC受信時刻です。PWM波形・電流・回転数の実測値は含まれません。

## 草刈りPWMと走行速度のCSV記録

ビルド後、走行制御と`serial_angle_bridge`を起動した状態で実行します。

```sh
ros2 run nodding_lidar record_mower_csv.py --ros-args -p output:=$HOME/mower_run.csv
```

Ctrl+Cで終了します。既存の同名ファイルには上書きしません。
`output`を省略すると現在のディレクトリにUTC日時付きのCSVを作成します。
`mower_topic`（既定`/md10c/state`）と`odom_topic`（既定`/odom`）も変更できます。

草刈り状態の受信ごと（通常約20 Hz）に1行を保存します。
`control_source`、`waiting_for_minimum`、`command`、`volume_adc`、`volume_pwm_limit`、
`applied_pwm`、`command_timed_out`、Unoの`device_time_ms`に加え、最新の`/odom`の前後速度`linear_x_m_s` [m/s]と
旋回角速度`angular_z_rad_s` [rad/s]を記録します。前後速度は前進が正、後退が負です。
PWM値は出力設定であり、刃の回転数や電流の実測値ではありません。
`/odom`はファームウェアの設定に応じてエンコーダ由来またはEKF融合の速度です。

`received_utc`はPC受信日時、`elapsed_s`は記録開始からの経過秒、
`mower_stamp_s`と`odom_stamp_s`は各ROSメッセージの時刻です。
`odom_age_s`は最新の速度をPCで受信してからの経過秒で、厳密な時刻同期はしません。
速度が未受信なら速度・オドメトリ時刻・経過秒は空欄です。
速度配信が途絶えた場合は最後の速度と増加する`odom_age_s`を保存します。
草刈り状態が届かなければ行は増えません。各行を書いた後にファイルをflushします。

## 撮影画面の校正値とセンサ起動

Arduino への水平位置の登録は保存時に反映されます。PC の校正ファイルへの保存値はセンサ起動時に読み込みます。
取付値とサーボ中央・符号を実機で確認して保存し、センサを停止してから、
明示的に校正JSONを指定して再起動します。

```sh
ros2 launch nodding_lidar lidar_imu_launch.py calibration_file:=$HOME/ws/nodding_lidar_sessions/calibration.json
```

`lidar_launch.py`にも同じ引数を指定できます。`servo.center_deg`・`sign`は
シリアルブリッジの首振り角に、`lidar.height_m`はサーボTFと点群投影に、
`lidar.time_offset_s`は点群の首振り角照会時刻に、`lidar`の`x_m`・`y_m`・
`z_m`・`roll_rad`・`pitch_rad`・`yaw_rad`は車体から首振り軸への静的TFに
反映されます。`z_m`は車体から軸までの高さ、`height_m`は軸から測距原点までの
高さで、初期値はそれぞれ0.142 mと0.0325 mです。`height_m`のない旧JSONは
軸位置の意味が不明なため、そのまま起動に使えません。実機で寸法を確認し、
両方の値を明示してください。校正ファイルを指定しない起動は従来の起動設定を使います。

校正ファイルを指定した`lidar_imu_launch.py`は、生の`/imu/data_raw`を保ち、
補正済みの`/imu/data_calibrated`（`sensor_msgs/msg/Imu`）も配信します。
加速度は各軸について `(生値 - accel_bias) × accel_scale`、角速度は
`生値 - gyro_bias`です。加速度の共分散にもスケールを反映し、時刻と
座標系、姿勢、角速度共分散は生の値を維持します。生データの受信が止まると
補正済みデータも止まり、無効な標本は破棄します。ESP32内部の姿勢推定や
既存のSLAM入力は自動で切り替わらないため、利用側で補正済みトピックを指定します。
校正の保存後はセンサを再起動し、次の2つを別々の端末で確認してください。

```sh
ros2 topic echo /imu/data_raw --once --qos-reliability best_effort
ros2 topic echo /imu/data_calibrated --once --qos-reliability best_effort
```

静止時には異なる時刻の標本を比較するため、同じ値になるとは限りません。
補正済みトピックが出ない場合はノードのエラーと生トピックを確認してください。サーボ角はUnoの指令からの推定値で、
軸の実測値ではありません。校正後は別の静止区間と往復撮影で確認してください。

撮影時には`serial_angle_bridge`と`scan_to_cloud`の稼働中パラメータ、および
`base_link → servo_link`静的TFを照会し、保存済み候補とは別に記録します。
取得できない場合も撮影とレビューはできますが、記録の校正値は不明となり再投影はできません。
スキャン終端をstampとする設定やビーム時刻の逆順設定では再投影に対応していません。
IMUは`/imu/data_raw`の生値を保存し、校正候補は稼働中の補正として扱いません。
