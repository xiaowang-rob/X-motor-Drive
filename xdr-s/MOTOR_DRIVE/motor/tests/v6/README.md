# V6 电流环离线回归

在 xdr-s 目录运行 `python MOTOR_DRIVE/motor/tests/v6/run.py`。需要本机 GCC、Python 3 和 NumPy，使用默认断言设置。脚本只运行主机模型，覆盖 build/V6 下的仿真 CSV 和主机程序。

- step.csv 中 profile 0/1 为原整定 0.50/0.44，2/3 为一阶修正 0.50/0.44，4/5/6 为离散零点匹配 0.50/0.44/0.40。skip 为零基周期编号，−1 表示正常更新。summary.csv 按组统计超过 1.10 A 的数量。
- recover.csv 中 clipped 表示初始 5 ms 人为限压，ramp 表示每拍指令最多改变 0.1 A。cross_us 为 −50 表示未过零。
- dq.csv 中 ff 0/1/2 对应关闭、电感解耦、电感解耦加磁链前馈。speed_e 单位为电气 rad/s。
- nonlinear.csv 来自 V5 的 20 组历史输入条件。discrete 为 1 时重编译启用 XDR_DISCRETE_PI。t90_us 空白代表 4 ms 内未触达 90%。各组参数会覆盖历史带宽系数。

断言覆盖收敛、积分和输出限幅、回归退化。±20% 边界组仍有超调超过 10% 的情况，V5 模型仍有跟踪不足。通过回归不能作为上板验收依据。Production 禁止定义试验宏。
