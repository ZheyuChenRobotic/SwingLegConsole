# MobaXterm 最简运行方法

把下面 3 个文件直接拖到机器狗的同一个目录，不用压缩：

- `cd1_direct_controller.cpp`
- `cd1_cycle_controller.cpp`
- `joint_test.sh`

然后只执行一次：

```sh
chmod +x joint_test.sh
```

以后按下面三种方式运行：

```sh
sudo ./joint_test.sh joint 1 2 10
sudo ./joint_test.sh joints 1 1,2,4 10
sudo ./joint_test.sh legs 1,2,3,4 10
```

- `joint`：单关节。上例是腿1、关节2、往返10次。
- `joints`：同一条腿的多关节。上例选择关节1、2、4。
- `legs`：多腿。所选腿自动运行关节1～4。
- 关节4固定是轮子，`10` 自动表示转10圈，不需要单独的轮子模式。

关节1～3到达设定探索范围会换向；若提前检测到“扭矩升高、速度接近零、跟踪误差持续存在”，会先回退再换向。普通告警不会结束程序，反馈丢失时会释放增益并等待恢复。

第一次上机请把机器架空、实体急停放在手边，先运行：

```sh
sudo ./joint_test.sh joint 1 1 2
```

确认方向、反馈和停止都正常后，再把次数改成 `10`，最后测试多关节和多腿。
