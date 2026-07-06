# Control Menu UI

这是 `control/control_menu.h` 和 `control/control_menu.c` 的本地 Web 调参面板。

## 启动

在项目根目录运行：

双击项目根目录的：

```text
start_control_menu_ui.bat
```

或者在本目录运行：

```powershell
python server.py --port 5173
```

然后打开：

```text
http://127.0.0.1:5173/
```

## 功能

- 打开/关闭控制功能开关。
- 控制轮腿舵机是否参与平衡补偿。
- 切换姿态解算模式：互补滤波、EKF、Mahony。
- 修改 Balance、Speed、Angle、Gyro、Turn 五组 PID 参数。
- 每个功能项和参数旁边都有 `?` 按钮，点击后显示说明。
- 自动保存到浏览器本地存储。
- 点击“生成配置文件”后，写出：
  - `control/control_menu_user_config.h`
  - `control/control_menu_user_config.c`
- 生成的 `control_menu_user_config_apply()` 会在 `control_menu_init()` 之后自动应用。

## 注意

网页生成配置文件后，需要重新编译并烧录固件才会生效。
如果要做到网页点一下就实时改车上的参数，需要再增加一层串口/无线串口命令协议。

第一次使用时，请确认 `control/control_menu_user_config.c` 已加入 IAR 工程。
