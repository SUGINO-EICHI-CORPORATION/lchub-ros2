# LCHub ROS 2

この プロジェクト には ROS 2 パッケージ が含まれています。

## Status

This package is provided as an experimental reference implementation
of a ROS 2 driver for LCHub products.
 
This repository is not an official product support channel.
Issue responses and maintenance are provided on a best-effort basis.

## License
 
This software is open source and licensed under the Apache License,
Version 2.0.
 
You are free to use, modify, and redistribute this software in
compliance with the License.
 
See the LICENSE file for the full license text, and the NOTICE file
for additional information.
 
## Overview
 
This package provides a ROS 2 driver for sensor measurement devices
developed by SUGINO EICHI Corp, intended as a reference integration example.

## サポートポリシー

This package is provided as open source software.
Issues are primarily used for bug reports and contributions.
Individual support requests may not be addressed.

商用サポートが必要な場合は、別途 SUGINO EICHI Corp. へお問い合わせください。

## 公式実装について

Only the unmodified version released by SUGINO EICHI Corp.
is considered the official reference implementation.

本パッケージを改変した場合、それは公式バージョンではありません。
改変版に起因する問題について、SUGINO EICHI Corp. は責任を負いません。
詳細は NOTICE ファイルの免責条項をご参照ください。

## 前提環境

- ROS 2 Jazzy
- Python パッケージ `pyserial`

Windows PowerShell:

```powershell
py -m pip install pyserial
```

Linux:

```bash
python3 -m pip install pyserial
```

## 配置

展開した `lchub_ros/` ディレクトリを、colcon ワークスペースの `src/` 配下に配置します。

例:

```text
my_ws/
  src/
    lchub_ros/
```

## ビルド

ワークスペースのルートで実行します。

```bash
colcon build --packages-select lchub_ros
```

Windows PowerShell:

```powershell
. .\install\setup.ps1
```

Linux:

```bash
source install/setup.bash
```

## 起動

### Windows / PowerShell

```powershell
ros2 launch lchub_ros bridge.launch.py port:=COM3
```

### Linux / bash

```bash
sudo chmod 666 /dev/ttyACM0
ros2 launch lchub_ros bridge.launch.py port:=/dev/ttyACM0
```

## ストリーミング受信例

bridge ノード起動後、実機からストリーミングが流れている状態で実行します。

### 単一受信

```bash
ros2 topic echo /stream --once
```

### 垂れ流し受信

```bash
ros2 topic echo /stream --no-lost-messages
```

### 型確認

```bash
ros2 topic info /stream -v
```

## サービス呼び出し例

### レジスタ読取

```bash
ros2 service call /read_holding_registers lchub_ros/srv/ReadHoldingRegisters "{address: 4097, count: 1}"
```

### 単一レジスタ書込

```bash
ros2 service call /write_single_register lchub_ros/srv/WriteSingleRegister "{address: 4097, value: 1000}"
```

### 複数レジスタ書込

```bash
ros2 service call /write_multiple_registers lchub_ros/srv/WriteMultipleRegisters "{address: 4608, values: [1, 2, 3]}"
```

## Acknowledgements / 謝辞
本ROS 2ドライバの開発にあたり、愛知工業大学教授香川高弘先生に多大なご協力をいただきました。ここに感謝申し上げます。