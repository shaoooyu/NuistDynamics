# 候选 172 工程接入记录

2026-11-27，当前工程直接修改，完成 shadow 和 on；没有烧录、连接串口或启动电机。

操作入口：[User/LQR.md](../../../User/LQR.md)。离线筛选依据：[REPORT_IDENTIFICATION.md](REPORT_IDENTIFICATION.md)。

## 已实现

- 固定候选 172 的增量 LQR，2 ms 递推；`APP_LQR_ENABLE` 编译开关和 `lqr.mode=off/shadow/on` 运行配置。
- shadow 保留独立限幅后候选命令记忆，legacy 驱动；on 用同一候选接管输出，legacy 继续作对照。记忆从零启动，停止/错误输入/改参后清空。
- observer ON、实际 LP8 依赖检查；STOP/电机停止确认事务；原倾倒、速度、电机通信、observer 拒绝和总力矩保护。
- 原慢参考抽为公共更新函数，只有一份积分状态，按实际选中控制器的参考和限幅门控；原 momentum 和 moving mean 接口沿用。shadow 不影响原状态；on 不重复旧轮速参考项。
- 辨识力矩外加、不回灌命令记忆；现有辨识器会拒绝将导致总力矩限幅的注入。已通过真实 app_control/app_identify 联合路径检查。
- Flash 格式 12 / 配置协议 11；旧 Flash 5～11、各备份槽读取迁移，保留 v11 的 momentum 全部参数并追加 LQR OFF，无启动时写入。新版电脑工具恢复旧完整参数文件时显式关闭 LQR。
- schema 8：维持 NDB3 的 164 字节帧和现有样本缓冲区大小，记录候选记忆、raw/limited、参考、绝对轮速、legacy 输出、slow/observer、实际力矩及注入。原 schema 1～7 保持可解码。
- `bike.py` 的 `lqr` 别名、参数字典；屏幕 Dynamic 页增加 LQR 172 mode。
- 新工具 `tools/analyze_lqr.py`：核验逐拍公式、独立记忆、参考/单位、输出选择和最终力矩；结果默认放入该实验的 `analysis/`。
- 现有 `tools/analyze_phase_blocks.py` 接通 schema 8，BIN/CSV 比对新增 LQR/config 元数据，分频分析前先执行 LQR 审计。

on 中的 `rate_ref_rad_s=0` 表示没有旧串级角速度参考，不是要求角速度必须等于零。旧串级两级内部限幅不用于 LQR；公共参考限幅、总力矩上限和物理保护仍执行。

## 验证

ARM Debug 构建成功：`build/Debug/NuistDynamics.elf`、`.hex`。RAM 126200 B / 131072 B（96.28%），FLASH 249812 B / 516096 B（48.40%）。这是链接器分配量，不是实机最坏栈深或 TIM7 耗时测量。

本地主机检查：

- 32 个 C 测试/编译变体中，31 个通过。完整 runner 在 `app_control` 独立套件处被现有 `tests/comm_servo_fake.h` 对缺失 `User/comm_policy.c` 的引用阻断；该文件在本轮开始时即不存在，未为通过测试伪造通信实现。后续套件单独继续运行，均通过。
- 已通过的 `control_refactor` 使用真实 app_control、app_balance、app_observer、app_identify、app_config、app_storage、app_capture、app_debug，验证 LQR 输出接管、STOP 互锁、依赖拒绝、存储恢复、原始倾倒停机；另运行完整初始辨识等待和脉冲，验证外加注入与私有命令记忆隔离、慢参考冻结。
- 新 `test_lqr.c` 验证 shadow 下实际输出/slow 状态逐点一致、独立记忆、0.55/0.7/3/10/20/40/80 Hz 的独立解析频响、轮速项符号和稳态增益、限幅后反向恢复、复位/非法输入、legacy 关闭时公共慢参考仍可工作，以及编译禁用拒绝 ON。
- Python discovery 共 165 项：163 通过、1 项历史实测样本缺失跳过、1 项旧测试仍将当前 FIELDS 硬编码为配置 v10 而失败。已将该测试显式覆盖 v8/v9/v10/v11，相关 4 项重跑全部通过；因此所有可运行项目均已验证通过。随后对 CLI 18 项、LQR 采集 3 项及接通 schema 8 后的分频分析 9 项再次针对性检查通过。
- schema 8 测试直接读取生产 C 编码，覆盖任意分块、完整元数据、实时采集器接收、无激励基线禁止启动注入，以及独立数学重放。故意篡改 raw 力矩符号会使审计失败。
- Flash 迁移覆盖 5～11；新格式保存/恢复的全部 167 个 doubleword 写入位置故障注入通过，失败不发布新配置，备份槽保留。

日志：`build/lqr_build.log`、`build/lqr_regression.log`、`build/lqr_remaining_c.log`、`build/lqr_python.log`、`build/lqr_cli_tests.log`、`build/lqr_phase_tests.log`。完整 runner 的缺文件错误保留在日志中，没有标成全套通过。

原工程有其它会话/用户的未提交改动。本轮未改 FOC 工程、电机驱动或硬件配置，没有恢复工作区。仅为本次审查在 `build/lqr_before/` 保存开始时的源码副本。

## 下一轮目的

先 shadow 静止 → on 静止 → on 六次普通短推 → legacy 六次短推。测试命令、目录、停机换模式及回退见 User/LQR.md。正常短推之外不加持续强推；本轮要确认接管后的恢复过程、输出需求和慢参考行为。

目前仍是一个经离线筛选的候选。实际角度/轮速改善、力矩代价、限幅时间和旧/新模型分歧，需要这轮 ON 数据检验。shadow 的公式通过不能代替 ON 闭环验证；此次没有新增实测性能结论。
