# CD1 Runtime7 关节测试控制台

## 2026-08-07 温度、角度与日志交付

- 设备联通后自动启动完整 16 路温度与角度检测；界面按 5 Hz 刷新，日志每 5 秒写入一批完整 16 路数据。
- 标准 DDS/RTPS 与厂家进程内存两条只读采集路径自动切换；机器人源时间戳负责 5 Hz 限流，避免 SSH 数据突发导致误丢帧。
- 每次连接立即创建独立 `temperature-angle-*.txt`，断联时写入结束时间、原因和批次数。
- 用户未选择目录时优先使用 `D:\CD1_SwingLegConsole_20260807_log\temperature_angle`；D 盘不可写时使用 `EXE所在目录\CD1_SwingLegConsole_20260807_log\temperature_angle`。用户更换目录时同样自动创建上述两层目录，并迁移、校验旧历史日志，同名文件不会覆盖。
- 全屏历史窗口支持搜索、切换日志目录、原始文本、32 条温度曲线和阅读手册。
- 单文件交付位于 `release/CD1_SwingLegConsole_20260807.exe`；验收报告及 SHA-256 同目录提供。

当前CD1入口使用电脑端 `..\7` 目录，并按SHA256同步到机器人
`/home/user/7`。每次运行只修改 `/tmp/cd1-runtime7.*` 中的临时INI；
停止仅向启动进程所属PTY发送真实 `Ctrl+C`（字节 `0x03`）。

连接设备及手动“重新校验并同步”都会同时处理电脑端
`..\ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb`：安装包按SHA256
同步到机器人 `/home/user`；ECAN与`libecanmaster.so`正常时不重复安装，
缺失或损坏时才使用当前sudo密码执行`dpkg -i`。上述同步过程不会启动关节动作。

直接双击 `启动CD1关节测试控制台.bat`。详细迁移、映射、参数、停止机制与
验证记录见 `CD1_Runtime7迁移与运行说明_2026-08-06.txt`。

## 原始工程说明（仅作历史审计，不代表当前Runtime7活动路径）

# Swing Leg Console CD1 OneClick v0.9.0

Windows Qt 控制台，用于规划和监督 CD1 的单关节、多关节、多腿限位往返及 J4 低速轮动疲劳测试。

> 当前交付是“电脑端完整、默认闭锁”的离线候选版。高级限位、轮组和数小时疲劳路线尚未在当前机器狗版本上完成实机验收，因此 `CompatibilityProfile` 不会仅凭代码存在或能力字符串自动解锁运动。

## 设计依据

- `resources/swing-leg-test-260603.zip` 中的厂家 AArch64 `swing_leg_run` 是不可变参考锚点；程序核对包和二进制 SHA-256，不把它的整腿 `enable_legs_mask` 误解释成逐关节协议。
- 底层候选沿用厂家 `swing_leg_run + LD_PRELOAD` 的 ECAN 初始化和所有权链，逐槽隔离、反馈保护和状态机由 `payload/cd1_factory_joint_isolator.cpp` 提供。
- AutoSetHome2 仅用于理解厂家自动标零的状态机与解析既有日志。普通触限、遇障、重连和疲劳段永远不会自动运行 AutoSetHome2，也不会自动写零位。
- 机器狗持久文件保持只读；主程序没有上传、远端编译、替换或删除控制文件的入口。
- 全局 SDK daemon、旧 direct-cycle 和旧厂家 `start()` 公共入口均在任何远端 I/O 前永久拒绝；唯一候选发送入口是 `CompatibilityProfile`、逐 operation、支架合同和共享运动锁共同授权的参考运行时。
- 成品 EXE 不再携带旧全局 SDK、direct-cycle 或无保护厂家发送 payload，只携带受保护隔离器源码、只读指令快照助手和厂家参考资源；旧文件仅留在源码仓库供审计。

## 已实现的电脑端能力

- 显式选择一条或多条腿，以及 J1～J4 中任意关节组合。多腿不会再偷偷补选 J4；J1～J3 按腿、按目标轴顺序执行，J2/J3 的底层耦合保持会被明确记录。
- J1～J3 以低速、低加速度搜索两侧阻力点。只有连续出现“力矩相对基线上升 + 低速度 + 跟踪误差”才确认接触；搜索早期的接触按障碍处理，只退让、确认脱离并反向，不消耗限位次数。只有接近本次搜索边缘的接触才可能登记为机械限位，最后仍需反馈确认回到中点。
- J4 低速设置为 `0.01～0.25 rad/s`。多轮共享一个方向状态；某轮确认受阻后，先把所有选中轮降为零并确认停止，再统一反向，禁止一边继续驱动、一边等待反转。
- 主页面的“安全参数…”可在启动前设置 J1～J3 半行程、接近速度/加速度、身体与轮子接触力矩、确认帧数、停滞速度、退让距离、反馈超时、温度上限、单循环时间、分段循环数、段间暂停和总时长硬上限。除已有 J4 速度与循环次数外，这些值只在当前会话有效；运行期间选择、支架和全部参数一起冻结。
- 疲劳计划可覆盖数小时并分段运行。每个动作单元和每个分段前后都重新检查 Profile、16/16 反馈、CPU/内存、温度、发送端、共享锁和清理结果；任何撤权或异常都会阻止下一单元。
- 运行适配器在后台线程执行，界面不会因长时间测试而阻塞；停止请求采用协作取消，底层清理仍是最后一道保护。
- 共享锁内及进程执行前会两次复核现有四文件哈希；每轮取消同时核对随机128位运行身份、root runner记录、PID、`timeout`和`swing_leg_run`命令行，禁止按进程名清理或因PID复用误伤其他页面。
- 交接前的16槽静止命令快照要求连续5帧/至少0.20秒、速度不超过0.001rad/s、位置漂移不超过0.002rad、力矩及增益/控制模式稳定；失败时不停止服务、不进入有效发送。
- 底层安全失败先把本帧和后续帧锁成全被动并尝试发送，再发出中断；正常完成使用独立marker，失败信号不能冒充成功。清理固定先停本轮sniffer和删除tmpfs对象，再恢复服务。
- 主程序已有的连接、温度、力矩和角度显示未改动，只把现有温度快照镜像给疲劳保护。

## 支架/台架工况

疲劳运行默认显示“未确认”并保持闭锁。操作者必须明确选择一种物理工况：

1. 关节支架：机身固定，仅允许 J1～J3，所选轴全行程及退让空间无干涉；
2. 轮子支架：机身固定，仅允许 J4，所有选中轮完全悬空；
3. 全净空支架：机身固定，所选体关节和轮子均有完整净空。

工况与选择不匹配会在电脑端拒绝。工况编号还会进入不可变动作合同；参考运行时的底层隔离器会在第一帧有效指令前二次核验并输出 `TEST_ENVIRONMENT_ACCEPTED`，否则输出 `TEST_ENVIRONMENT_REFUSED` 并中断。程序不会因为选择了支架而自动提高速度、力矩或放宽保护；支架接触仍按障碍处理。支架确认不写入长期设置；程序每次启动均回到 `unconfirmed`，换狗或换支架后必须重新核对。

## CompatibilityProfile 闭锁

连接时先只读识别 PC Wi-Fi 入口、103 identity/ECAN 节点、106 ROS/SDK 伴随节点、休眠/反馈状态、厂家文件哈希、能力、服务、CPU/内存、冲突发送端和共享锁。授权细分到具体操作：短时厂家单轴、限位探索、J4 低速轮动和疲劳运行互不继承。

官方全局 SDK 固定为 `unsupported_for_isolated_joint`，不得作为失败回退；已知它会接管 16 槽，并出现四个 J4 一起动作及退出失败。029 的 NAV、state0+STEER 和 cargo/state16 整车路线也不能替代逐关节安全路线。

当前高级 C++ 源码与机器狗上已知隔离器版本/哈希不是同一个已验收产物。即使源码、单测和构建全部通过，Profile 仍必须等待以后逐机型、逐操作的受保护实机证据才可增加 `verified_operations`。

## 调试与日志

- 进程级调试：`<AppLocalData>/debug/runtime/runtime_debug.jsonl`，保留一份轮转文件和 `fatal_debug.log`；记录主线程、工作线程、异常栈和生命周期。
- 每次疲劳计划：`<AppLocalData>/debug/fatigue/<run_id>.jsonl`；`run_id` 使用 UTC 时间加完整 128 位随机 UUID。日志记录参考包身份、选择、支架、动作合同、逐段检查、目标位移/峰值力矩、温度、撤权、清理和停止原因。参考运行时的每一条完整底层 stdout/stderr 也以 `factory.output` 原样归档；单行超过 64 KiB 会闭锁失败。活动日志按 32 MiB 分卷、最多保留 8 个历史卷；`<run_id>.plan.json` 以排他创建永久锚定首次计划，已存在时拒绝复用该运行身份，`<run_id>.status.json` 保存最新终态，因此数小时运行不会无限占盘，也不会因轮转或重名覆盖而丢失授权计划或结论。
- Profile：`<AppLocalData>/compatibility/CompatibilityProfile.json` 与统一 TXT。
- 日志会遮蔽 password、passphrase、token、secret 和 private-key 字段，不写入机器狗。

## 运行、测试与构建

- 源码运行：双击 `启动摆腿关节测试控制台.bat`。
- 完整离线回归：`python -m unittest discover -s tests -p "test_*.py"`。
- Windows 成品构建：运行 `build_exe.bat`。
- 构建清单会主动排除历史全局 SDK/direct-cycle/无保护厂家发送 payload，防止成品目录被误当成可绕过入口。
- 成品路径：`dist_v0.9.0\SwingLegConsole_CD1_OneClick\SwingLegConsole_CD1_OneClick.exe`。
- 成品纯离线冒烟：在 EXE 后加 `--offline-smoke-test`，界面初始化后约 1.5 秒自然退出，不连接设备。
- GitHub Actions 会在 Ubuntu 上执行完整 Python 回归，并用 `g++ -fsyntax-only -Wformat=2` 校验 Linux 隔离器源码。

默认连接参数只读来自桌面的 `host_test_backend_2\runtime_settings.json`。可用 `HOST_TEST_SETTINGS_PATH` 指定共享设置文件，或用 `SWING_LEG_CONNECTION_SETTINGS` 仅覆盖本程序读取路径；密码不会复制进仓库。

完整的状态机、安全合同、已知不足和以后实机验收顺序见 [参考包与疲劳运行设计](docs/REFERENCE_FATIGUE_RUNTIME.md) 及 `电脑端限位与疲劳运行方案_2026-08-02.txt`。
