# multi_sensor_kf

2つの距離センサー（`sensor_msgs/msg/Range`）から得られるデータを、1次元カルマンフィルタを用いて融合・平滑化するROS 2パッケージです。センサーごとの観測ノイズ分散（信頼度）に応じて重み付けを行い、推定距離と推定誤差共分散を出力します。

## ノード仕様

### `sensor_fusion_node`

非同期に届く2つの距離センサートピックを購読し、カルマンフィルタで融合した結果をパブリッシュします。`NaN`、`inf`、および `min_range` / `max_range` の範囲外の値は自動的に無視します。

* **サブスクライブするトピック**
  * `/sensor_a/range` (`sensor_msgs/msg/Range`): センサーAの距離データ
  * `/sensor_b/range` (`sensor_msgs/msg/Range`): センサーBの距離データ
* **パブリッシュするトピック**
  * `/fused/range` (`sensor_msgs/msg/Range`): 融合・平滑化された推定距離
  * `/fused/variance` (`std_msgs/msg/Float64`): 現在の推定誤差共分散 $P$
* **サービス**
  * `/reset_filter` (`std_srvs/srv/Trigger`): フィルタの内部状態（推定値と共分散）をリセットする
* **パラメータ**
  * `q` (`double`, デフォルト: `0.01`): プロセスノイズ共分散 ($Q \ge 0$)
  * `r_a` (`double`, デフォルト: `1.0`): センサーAの観測ノイズ共分散 ($R_A > 0$)
  * `r_b` (`double`, デフォルト: `0.2`): センサーBの観測ノイズ共分散 ($R_B > 0$)

## 動作確認環境

* OS: Ubuntu 24.04.1 LTS
* ROS 2: Jazzy Jalisco

## インストールとビルド

ROS 2ワークスペースの `src` ディレクトリにクローンしてビルドします。

```bash
$ mkdir -p ~/ros2_ws/src
$cd ~/ros2_ws/src$ git clone [https://github.com/kumiyuzu/multi_sensor_kf.git](https://github.com/kumiyuzu/multi_sensor_kf.git)
$cd ~/ros2_ws$ source /opt/ros/jazzy/setup.bash
$colcon build --packages-select multi_sensor_kf
$ source install/setup.bash
```

## 実行方法

### ノード単体で起動

```bash
$ ros2 run multi_sensor_kf sensor_fusion_node
```

### launchファイルで起動

```bash
$ ros2 launch multi_sensor_kf fusion.launch.py
```

## 動作確認例

別の端末からセンサーデータを送信し、融合結果を確認できます。

```bash
$ ros2 topic echo /fused/range
```

```bash
$ ros2 topic pub --once /sensor_a/range sensor_msgs/msg/Range "{min_range: 0.0, max_range: 10.0, range: 2.0}"
$ ros2 topic pub --once /sensor_b/range sensor_msgs/msg/Range "{min_range: 0.0, max_range: 10.0, range: 3.0}"
```

フィルタ状態をリセットする場合は、以下のサービスを呼び出します。

```bash
$ ros2 service call /reset_filter std_srvs/srv/Trigger
```

## テスト

```bash
$ cd ~/ros2_ws
$colcon test --packages-select multi_sensor_kf$ colcon test-result --verbose
```

## ライセンス

本ソフトウェアは BSD-3-Clause ライセンスのもとで公開されています。詳細は [LICENSE](./LICENSE) をご覧ください。

## 著作権表示

Copyright 2026 Yuzuki KUMITA
