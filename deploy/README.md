# systemd 自動起動サービス

自律走行ローバーの6つの ROS2 サービスを systemd で起動時に自動実行する。
MaestroとRoboteqのドライバは両方を常時起動し、実験時に接続した側を使用する。

## ファイル構成

| ファイル | 役割 |
|------|------|
| `env.sh` | 共通環境設定: ROS2 + ワークスペースの source、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| `scripts/launch_*.sh` | 各サービスの起動スクリプト（6つ）。ublox と look_ahead は venv も activate。全て `exec` で PID を引き継ぎ |
| `systemd/ros2-*.service` | systemd ユニットファイル（6つ）。`User=kikai`、`Restart=always`、`RestartSec=5` |
| `setup_services.sh` | インストーラ: 権限付与、シンボリックリンク、daemon-reload、enable、dialout 確認 |

## インストール方法

```bash
cd ~/ros2_ws/deploy && sudo bash setup_services.sh
```

## テスト方法

```bash
# 単体テスト
sudo systemctl start ros2-mavlink
journalctl -u ros2-mavlink -f

# 全サービス起動/停止
sudo systemctl start ros2-ublox ros2-ntrip ros2-mavlink ros2-look-ahead ros2-maestro ros2-roboteq
sudo systemctl stop ros2-ublox ros2-ntrip ros2-mavlink ros2-look-ahead ros2-maestro ros2-roboteq

# Roboteqログ
journalctl -u ros2-roboteq -f
```
