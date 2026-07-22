# systemd によるノード自動起動

systemd を利用して、ローバーの全 ROS2 ノードをOS起動時に自動実行する仕組み。
関連ファイルは全て `deploy/` ディレクトリに格納されている。

## ファイル構成

```
deploy/
├── env.sh                        # 共通環境設定
├── setup_services.sh             # インストーラスクリプト
├── scripts/
│   ├── launch_ublox.sh           # u-blox GNSSドライバ起動
│   ├── launch_ntrip.sh           # NTRIPクライアント起動
│   ├── launch_mavlink.sh         # MAVLinkブリッジ起動
│   ├── launch_look_ahead.sh      # 経路追従制御起動
│   ├── launch_maestro.sh         # Maestroサーボドライバ起動
│   └── launch_roboteq.sh         # Roboteqモータードライバ起動
└── systemd/
    ├── ros2-ublox.service
    ├── ros2-ntrip.service
    ├── ros2-mavlink.service
    ├── ros2-look-ahead.service
    ├── ros2-maestro.service
    └── ros2-roboteq.service
```

## サービス一覧

| サービス名 | 起動スクリプト | 対応ノード |
|-----------|--------------|-----------|
| `ros2-ublox` | `launch_ublox.sh` | ublox_gnss_driver (RTKローバー + Moving Base) |
| `ros2-ntrip` | `launch_ntrip.sh` | ntrip_client (RTK補正データ) |
| `ros2-mavlink` | `launch_mavlink.sh` | mavlink_ros2_bridge (QGC連携) |
| `ros2-look-ahead` | `launch_look_ahead.sh` | look_ahead_control (経路追従制御) |
| `ros2-maestro` | `launch_maestro.sh` | maestro_driver (サーボ制御) |
| `ros2-roboteq` | `launch_roboteq.sh` | roboteq_driver (モーター制御) |

MaestroとRoboteqのサービスは両方を常時起動する。各ドライバは同じ
`/rc_pwm`を購読し、実験時にUSB接続した側だけがハードウェアへ出力する。
両方の制御経路を同時に物理接続しないこと。

## 仕組み

### env.sh (共通環境設定)

全起動スクリプトから `source` される共通設定:

- ROS2 Jazzy のセットアップ (`/opt/ros/jazzy/setup.bash`)
- ワークスペースのセットアップ (`~/ros2_ws/install/setup.bash`)
- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (ノード検出をローカルに限定)
- `ROS_DOMAIN_ID=0`

### 起動スクリプト (scripts/)

各ノードに対応する起動スクリプト。共通の構造:

1. `env.sh` を `source` して ROS2 環境を読み込む
2. (pyproj が必要なノードのみ) venv を有効化し `PYTHONPATH` を設定
3. `exec` で `ros2 launch` を実行 (PID を引き継ぎ、systemd のプロセス管理に適合)

venv が必要なスクリプト:
- `launch_ublox.sh` — pyproj 使用
- `launch_look_ahead.sh` — pyproj 使用

### systemd ユニットファイル (systemd/)

全サービスに共通の設定:

| 項目 | 値 |
|------|---|
| `User` | kikai |
| `Restart` | always |
| `RestartSec` | 5秒 |
| `After` | network-online.target |
| `StandardOutput/Error` | journal |
| `TimeoutStopSec` | 10秒 |

## インストール

```bash
cd ~/ros2_ws/deploy
sudo bash setup_services.sh
```

`setup_services.sh` が行う処理:

1. `env.sh` と `scripts/*.sh` に実行権限を付与
2. サービスファイルを `/etc/systemd/system/` にシンボリックリンク
3. `systemctl daemon-reload`
4. 全サービスを `enable` (OS起動時に自動実行)
5. ユーザー `kikai` が `dialout` グループに属しているか確認 (シリアルポートアクセスに必要)

## 操作方法

### 全サービスの起動・停止

```bash
# 起動
sudo systemctl start ros2-ublox ros2-ntrip ros2-mavlink ros2-look-ahead ros2-maestro ros2-roboteq

# 停止
sudo systemctl stop ros2-ublox ros2-ntrip ros2-mavlink ros2-look-ahead ros2-maestro ros2-roboteq
```

### 個別サービスの操作

```bash
# 状態確認
systemctl status ros2-mavlink

# ログ表示 (リアルタイム)
journalctl -u ros2-mavlink -f

# Roboteqドライバ
systemctl status ros2-roboteq
journalctl -u ros2-roboteq -f

# 再起動
sudo systemctl restart ros2-mavlink
```

### サービスの無効化

```bash
sudo systemctl disable ros2-ublox ros2-ntrip ros2-mavlink ros2-look-ahead ros2-maestro ros2-roboteq
```

## 前提条件

- ワークスペースがビルド済みであること (`~/ros2_ws/install/` が存在)
- ユーザー `kikai` が `dialout` グループに属していること
  (u-blox、Maestro、Roboteqのシリアルデバイスアクセス用)
  ```bash
  sudo usermod -aG dialout kikai
  # 反映にはログアウト・ログインが必要
  ```
- pyproj が `~/ros2_ws/.venv` にインストール済みであること
