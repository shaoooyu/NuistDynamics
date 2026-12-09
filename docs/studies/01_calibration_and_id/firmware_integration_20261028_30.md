# 历史 FOC 接入与构建记录（2026-10-28～30）

本页从原正常应用说明中归档，保留旧协议、40 A 配置和当时的验证结果。这里的二进制路径、内存数值和对端固件假设不适用于当前源码的直接验收。当前操作见 [FOC 接入与联调](../../guides/FOC_INTEGRATION.md)。

## 2026-10-28 INIT 请求被拒绝

以下为 2026-10-28 的旧协议联调历史，不代表当前 FOC 源码或限流配置：

联调记录：菜单 INIT 时主控保持 PREPARING，CAN 无错误且持续收包，但 FOC 保持 `setup_op=0/result=0/phase=0/limit=500`；同轮 FOC CANSTAT 为 `rx=3 rejected=1 stale=0 setup_seq=65535`。这说明 INIT 在登记操作前被拒绝。主控请求携带 30000 mA，而旧参考 `ReceiveSetup()` 对 INIT/ARM 仍检查 `value>15000U`；需核实新版 CAN 入口也已支持 30 A，不能仅修改电流环上限。旧接口对这种拒绝只增加 rejected，不回传 setup_result=4，主控会等到 INIT 截止后急停，产生后续 fault=14。

该次联调说明需要同步更新 INIT/ARM 参数校验、电流帧校验、实际限流及反馈，不能只修改电流环上限。主控 `status detail` 的 `motor_stop` 行保留首次停机前的握手状态。


## 2026-10-30 协议 v3 / 40 A 构建

2026-10-30 协议 v3 / 40 A 合并验证：主机 GCC `-Wall -Wextra -Werror` 通过正常驱动正反方向、真实控制联动正反方向、分片反馈、独立标定、调试 CSV、控制台与控制保护测试；包括 ±40 A 发送、±50 A 接收及故障快照、旧 v2 拒收和两种采样缓存的 mA 导出。Python 分析测试 20 项通过。正常模式保持 `APP_FOC_CURRENT_TEST=0`，标定仅在专用构建参数中置 1；两种构建均未覆盖 `MOTOR_RUN_ILIMIT_MA`。

本机 Ninja 构建停滞，改用同一 ARM GCC 13.3.1 工具链和 MinGW Makefiles 完成两种 Debug 固件：

```powershell
cmake -S . -B build/Current40NormalMake -G 'MinGW Makefiles' '-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake' '-DCMAKE_BUILD_TYPE=Debug'
cmake --build build/Current40NormalMake --parallel 4
cmake -S . -B build/Current40FocMake -G 'MinGW Makefiles' '-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake' '-DCMAKE_BUILD_TYPE=Debug' '-DCMAKE_C_FLAGS=-DAPP_FOC_CURRENT_TEST=1'
cmake --build build/Current40FocMake --parallel 4
```

正常主控产物为 `build/Current40NormalMake/NuistDynamics.hex`，链接 RAM 占用 59352/131072 B（45.28%）、Flash 154612/516096 B（29.96%）；独立标定产物为 `build/Current40FocMake/NuistDynamics.hex`，RAM 55760 B（42.54%）、Flash 60568 B（11.74%）。正常调试缓存仍为 80 字节/样本，独立标定缓存仍为 24 字节/样本。本次未烧录或进行实机 CAN/电流验证，`build/Debug` 中旧产物不作为本次交付。


## 更早的低速测试

2026-10-26 的旧配套固件完成上电自动准备、+2 A/3 秒及后续六档分段试验，正负 4 A/1 秒各三次重复。原说明记载 INIT 约 14.5～14.9 秒，配套版本采用 8 A 校准、15 A 校准采样保护；这些是该版本记录，不是主控能够证明的当前 FOC 配置。

当时 ARM 阶段出现过单次接收填充错误：hal=0x00200000、lec=1、tec=0、rec=1、ep=0、bo=0，随后 ARM 成功。主控保留受限兼容窗口，未用总线波形排除所有线路因素。标定原始数据与方法见 [实验记录](../../experiments/2026-10-26_torque/notes.md)。
