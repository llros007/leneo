# LeNeo 实机升降

## USB 直连 JH_FOC 42V3

从 LeNeo 仓库根目录执行。安装过 LeRobot 的 Feetech 依赖时，环境里已有 `pyserial`。

```bash
python -m pip install pyserial
python software/lerobot/examples/leneo/motor_keyboard_control.py --list
python software/lerobot/examples/leneo/motor_keyboard_control.py --motor 42 --port /dev/ttyACM0 --speed 20
```

把 `/dev/ttyACM0` 换成列表中 JH_FOC 驱动器的串口。按 `W` 或 `S` 分别发送正、负转速，实际升降方向取决于安装。松开按键会维持已设转速，按 `0` 归零，空格发送停止命令。

## LeNeo 键盘遥控

板端运行 `software/lerobot/examples/leneo/run_leneo_remote_board.sh`，客户端运行 `software/lerobot/examples/leneo/run_leneo_remote_keyboard_pc.sh`。用 `HOST` 指定板端 IP。默认按住 `R` 请求上升、按住 `F` 请求下降，松开后发送零转速。板端默认自动识别升降串口，也可以用 `LIFT_PORT=/dev/ttyACM0` 指定实际设备。
