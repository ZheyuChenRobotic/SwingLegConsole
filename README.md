# Swing Leg Console CD1 OneClick v0.9.0

Windows Qt 控制台，用于 CD1 单关节、多关节和多腿循环测试。

## 页面

用户只需要选择：

1. 一条或多条腿。
2. 单腿时直接选择一个或多个关节；多腿时自动运行每条腿的全部关节。
3. 循环次数。

关节4固定按轮子处理。默认共同目标为 `0.10 rad/s`，使用反馈限位的位置斜坡：
只有新鲜反馈存在时才推进目标，目标位置只允许小幅领先实际位置，反馈丢失或轮速超限会立即释放四轮。

## 控制逻辑

- 连接时先在电脑端生成 `CompatibilityProfile`：自动识别当前 Wi-Fi 入口、
  103 identity/ECAN 节点、106 ROS/SDK 伴随节点、16 路反馈/休眠状态，
  并只读核验机器狗现有厂家程序、隔离器哈希和能力。
- 只有“现有 `swing_leg_run` + `LD_PRELOAD` 逐槽 ECAN 隔离链”全部通过时才选择发送路线；
  哈希变化、反馈静默、未解除 Critical/Timeout、冲突进程或关键能力未验证都会在发送前闭锁。
- 官方全局 SDK 固定标记为 `unsupported_for_isolated_joint`：它会接管 16 槽，
  已出现四个 J4 同时动作且退出 `command=0` 返回 `-1`，不得自动回退到该路线。
- 程序不向机器狗上传、编译或修复控制文件；隐藏的旧部署入口也只执行只读复核。
- UI 和 `RobotConnection` 底层启动入口执行同一份闭锁；任何页面都不能绕过
  `CompatibilityProfile` 直接启动厂家链或官方全局 SDK。
- 只给被选中的轴下发控制增益；未选轴保持零增益、被动状态。
- 关节1～3在 `±0.10 rad` 的保守探索范围内慢速往返。
- 持续检测到“扭矩升高、速度接近零、跟踪误差存在”时，记录限位、回退并换向，不退出程序。
- 关节4默认使用反馈钳制的位置斜坡慢速控制；旧 `control=60` 速度路径只保留作诊断。
- 反馈丢失时释放增益并等待；反馈恢复后继续剩余次数。
- 异常关节保持被动并写入日志，不阻止其他已选关节开始。

## 运行

- 源码运行：双击 `启动摆腿关节测试控制台.bat`。
- 构建：运行 `build_exe.bat`。
- 成品：`dist_v0.9.0\SwingLegConsole_CD1_OneClick\SwingLegConsole_CD1_OneClick.exe`。

MobaXterm 直接运行方法见 `payload\JOINT_TEST_MOBAXTERM.md`。

连接参数默认从当前用户桌面的
`host_test_backend_2\runtime_settings.json` 读取；如果文件位于其他位置，
请设置环境变量 `HOST_TEST_SETTINGS_PATH`。实际配置和密码不会写入本项目。

## 当前验证

- 兼容层单元测试覆盖 S10-26、S10 PRO-029 和未知 CD1 三类能力矩阵及失败闭锁。
- 只读 Profile 同时记录 103/106 CPU 与可用内存、反馈关节数/status、
  反馈频率/间隔、近期 Critical/Timeout、残留发送端和共享锁声明。
- 029高层候选按实际DDS入口拆分：
  `vendor_motion_layer_navcmd`记录已失败实证，
  `vendor_motion_layer_steer_state0`也已实测为无有效运动；
  `vendor_cart_motion_state16`精确使用`/MOTION_STATE 0x10→/STEER`，
  禁止GAIT/SDK/JOINTS/NAV，保持未验证且不可选。
- 029轮子历史`zero-hold`可能进入危险的`/MOTION_SDK_MODE`，
  因而非只读轮子阶段固定拒绝，不能作为state16候选的准备路径。
- 当前轮子高层控制器和启动器已彻底移除SDK服务调用与回退，
  使用`MOTION_LAYER_HIGH_LEVEL_ONLY`标记审计；历史zero-hold只在电脑本地拒绝。
- 029厂家单槽的raw sniffer handoff已在命令前因反馈断流失败；
  `streamed_writer_direct_shared_listener`也在BEGIN前因Kp门等待导致反馈过期失败；
  新增的受限gain-gate bypass版本仅登记为未验证。
- Python、Shell 和直连控制器 C++ 逻辑均已完成本地语法检查。
- `CompatibilityProfile.json/.txt` 与逐条共享结论只写入电脑端应用数据目录。
- 项目已保留 CD1 实机调试记录。2026-07-24 的关节4测试在末段因断电中断，轮子可见响应仍未确认，必须上电复测后才能判定结果。
- 后续实机仍应架空机器人并先做“腿1、关节1、2次”，确认方向、反馈和停止后再改为10次及多轴测试。
