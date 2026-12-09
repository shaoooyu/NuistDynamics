# 控制重构操作与验收（2026-11-05）

已实施于当前工程，未烧录、未提交。任务依据为 CONTROL_REFACTOR_HANDOFF_20261105.md。原有用户修改保留，轴映射、编码器反馈与控制调用顺序、辨识 1–21 波形以及电机 FOC 算法未改。本文件描述新行为；旧 DYNAMIC_FEEDBACK/RATE_FILTER 文档中的固定 version 1、仅 RAM 模式、纯 P 限制不适用于本版。

## 配置与控制

`app_config` 统一管理 32 个字段、范围、单位、出厂默认、校验、来源、revision 和摘要。实际配置是完整双缓冲发布，发布前生成滤波系数、初始化 PID，原子指针切换；控制更新锁期间不运行控制 tick，其他 IRQ 保持开启。CONTROL/串口 param 修改先进入草稿；应用和 PROFILE 加载都先提交并校验当前槽 0，再切换实际参数，全程持有同一停车锁；校验成功且 STOP、无启动请求、无故障、获得电机停止确认、无活动辨识、无采集运行/流式/排空时才能应用。错误不修改 applied，草稿应用失败保留草稿和原 revision。允许在草稿存在时启动；随后编辑/应用被锁，STOP 始终可请求。串口断开或超时不自动应用/取消草稿，重连用 `param cancel` 明确放弃。来源冲突必须由拥有者取消，过期 revision 拒绝应用。

OFF：PID 实际输出，不计算动态支路。SHADOW：PID 实际输出，动态仅对照。ON：动态实际输出，完整 PID 仅对照。两套输出不相加。辨识注入保持原位置；最终总指令再限幅。nominal/raw 和 candidate 均不包含注入。ON 下 PID 的 Ki/Kd 不再阻止动态控制；辨识启动对 OFF/SHADOW 仍保留原纯 P 实验资格要求，ON 对照 PID 可有 I/D。

出厂配置由本次实施明确选择：动态 OFF，反馈滤波 OFF（保留旧默认旁路），滤波频率 8 Hz，动态系数 K=100、W=0.0036414、R_high=8、R_low=10.5、shelf=1.5 Hz；名义 PID 采用已有静态试验说明中的 speed Kp=0.000035、angle Kp=11.765、rate Kp=8.5，Ki/Kd=0，terms=7。基准 0，速度修正限幅 3°，总参考限幅 3°，角速度参考上限 0.5 rad/s，力矩上限 1.6 名义 N·m，转速停机上限 2000 rpm。不是宣称此组默认适合直接启动每台车。启动和恢复默认共用 `app_balance_defaults()` 这一份完整配置；不再提供 D0/A/C/B 模板或 CUSTOM 名称识别。既有当前参数与 1–5 备份不因移除模板而改变。

动态权威字段 K/W/R_high/R_low/shelf_hz；rate_add 只在元数据派生，不能编辑。各字段直接修改，采集记录使用实际数值和摘要，不按模板名称判断参数。R_low=R_high 可去掉附加支路，无新增顶层模式。范围是编辑边界，不是稳定性保证。

PID terms 位值 P=1、I=2、D=4，组合 1/3/5/7 对应 P/PI/PD/PID；关闭项保留增益。积分显式限制，以该环输出单位表示。D 继续使用误差差分（error_v1），首次采样为零；可选 D 低通为 `d += (1-exp(-2*pi*fc*dt))*(Kd*de/dt-d)`，fc=0 旁路。内环仍是测量角速度减参考。抗饱和为各环局部条件积分，未实现跨环抗饱和。停车、故障、实际参数变化并应用时清零历史；相同参数重复应用不重置控制历史或 revision；反馈和 shelf 初次用当前测量播种。

慢平衡、主动动量管理只保留 `app_reference_manager_supported()==false` 接口，DIAG 标为 unsupported/reserved。`param set slow.*` / `momentum.*` 返回 UNSUPPORTED，没有假开关。

## 串口操作

USART1，921600，8N1，最长 127 字节，CR/LF/CRLF，单条命令，不支持分号批量。可加 `@42 ` 请求编号，编号关联回复，不做重放去重。启动/停止回复 accepted，实际完成看 status；单独 `stop` 仍不是命令。

先 `balance stop`，再 `status` 确认 STOP、requested=0、stopped=1、无故障。结束采集应 `capture stop` 并等待 END；这不停止平衡。`ident abort` 只停激励；`output cancel` 是取消输出，不是正常收尾。

查询和事务：

```text
param show
param fields
param begin
param set dynamic.mode shadow
param set filter.rate.mode on
param diff
param validate
param apply
profile save 1
profile slots
```

`param show` 输出 applied 的 version/revision/id、来源、是否存在有效存档和所有字段；批量输出以同编号 `result=end` 收尾。`param fields` 列出字段单位、范围、类型和作用。mode 可用 off/shadow/on 或 0/1/2。`param diff` 输出每字段 active/draft；`param validate` 校验整个草稿。`param apply` 校验整组草稿，提交槽 0 后应用，成功后清除草稿。`profile save 1..5` 将当前 applied 复制为备份，即使有草稿也不会保存草稿。`profile load 1..5` 将备份提交至槽 0 并立即应用；有任意来源草稿则冲突，失败不改变实际参数，不创建草稿、不启动电机。槽 0 为内部当前配置，不列出，也不接受 `profile save/load 0`。`profile slots` 的 occupied 按实际槽号置位，bit 0 不列入。`param cancel` 放弃拥有者草稿。查询任务会冻结快照；普通配置查询在现有流输出期间返回 OUTPUT_BUSY，status 等短回复仍通过帧传输。

直接调参示例（停平衡、结束采集并确认停止 ACK 后）：

```text
profile save 1
param begin
param set dynamic.rate_low 12.5
param set dynamic.cutoff_hz 2.5
param set filter.rate.mode on
param set dynamic.mode shadow
param diff
param apply
param show
```

这里的数值只是逐项修改的操作示例，不是推荐的实车参数。其他字段保持原值；退出/应用不会启动电机。先备份再调参，可用 `profile load 1` 恢复完整备份并自动保存为当前配置。要让动态实际控车，停稳后 `balance dynamic on`；需要时 `motor init`，等待 STOP 且 prepared，再显式 `balance start`。

恢复唯一出厂默认（覆盖全部 32 字段，包括 PID、基准、限幅、动态和滤波；备份不变）：

```text
param begin
param defaults confirm
param diff
param apply
```

`param defaults` 不带 confirm 只返回确认提示，不改变草稿；confirm 必须在本串口拥有的事务内执行，填入默认值后仍需 `param apply` 才保存并生效，`param cancel` 可以放弃。旧 `param preset ...` 已移除。有草稿时快捷 `balance dynamic ...`、`rate filter ...` 返回 DRAFT_CONFLICT。快捷命令 Flash 写入失败时保留串口草稿，可用 `param apply` 重试或 `param cancel` 放弃；数值/校验错误取消临时草稿。

## 屏幕操作

首页短按中键停止/清故障，STOP 下短按后长按请求启动；保留原防重复长按规则。左键菜单，右键 DIAG。菜单为 CONTROL / STATUS / DIAG / PROFILE / EXPERIMENT。首页显示实际动态模式；FLASH 表示存在有效当前存档，FACTORY 表示仍使用未存档的出厂默认值。

CONTROL 已改为多级菜单、多参数同屏：

- Dynamic：Mode、Coefficients（K/W/R high/R low）、Filters（反馈低通模式/频率、shelf频率）。
- Three-loop PID：Wheel speed / Roll angle / Roll rate；各环同屏显示 Kp/Ki/Kd，Advanced 内含项使能、积分上限、D滤波。
- Reference：手动直立基准。
- Limits：速度修正、总角度、角速度参考、力矩和转速限制（上下翻页）。
- Draft：校验、放弃、A/D差异查看。
- Restore default：完整恢复默认的确认页，默认选中 Cancel。

上下选项，中键或右键进入，左键逐级返回。中键编辑数值，左右切步进，上下增减，中键结束编辑；同屏保留其他参数，底部显示步进和编辑前值。小增益最小步进1e-6，模式显示 OFF/SHADOW/ON，项使能显示 P/PI/PD/PID 等名称。ACTIVE 为实际配置，DRAFT 为草稿，src=1 屏幕、2 串口。最多四项一页，较长列表上下继续翻页。

**退出子菜单仅保留草稿；从 CONTROL 根菜单按左键退出时，校验、自动保存槽 0 并整组应用。** 失败则留在 CONTROL，显示原因并保留草稿及原实际参数，Flash 失败显示 FLASH SAVE FAILED；STOP/停止ACK/采集排空等条件仍必须满足。串口草稿不会被屏幕应用。PROFILE 仅保留 Save current / Load profile；没有显式草稿操作。两者都只列出备份槽 1–5。Save current 将当前配置复制到所选备份槽；Load profile 将所选备份复制到槽 0 并应用，失败停留并显示原因。恢复默认入口在 CONTROL 根菜单第二页。进入不会修改参数；选 Confirm reset 才替换整组草稿，返回 CONTROL 后退出才自动保存并应用。Cancel 或左键返回保留原修改；确认后仍可在 Draft → Discard changes 放弃。确认页明确提示 PID / trim / limits 都会重置，备份保留。

直接调参：CONTROL → Dynamic → Coefficients / Filters 修改系数和滤波；Mode 选择 OFF/SHADOW/ON，SHADOW/ON 要配合反馈滤波 ON。逐级返回，退出整个 CONTROL 时整组自动保存并应用。需要备份时到 PROFILE → Save current。新版页面图：build/control_profile_menu.png。布局沿用旧版双行参数块：短名称与数值同一行、单位或步进在下一行，各块之间留白；长名称保留整行，数值右对齐。数值采用小数显示，保留最多7位小数，避免W和小增益被科学计数法或显示精度掩盖。

EXPERIMENT 可循环选 1–21、配置、取消激励及 FOC INIT；不从菜单绕过 PC 记录就绪和心跳启动激励。DIAG 右键到 MARGINS，再右键返回；显示原始/使用角速度、正负转速/指令余量、基础与最终限幅连续/累计 ms、overruns。速度无效显示 --。这些是配置边界到当前值的余量，不是已标定外扰承受力。饱和统计只计实际路径，dt=实际调用的固定 2ms；进入 BALANCE 清累计，停车/故障清连续、保留累计至下次 BALANCE。最终限幅统计只计注入后额外总限幅，不重复计算基础控制器限幅。

串口参数命令改为 `param`，存档命令为 `profile slots` / `profile save N` / `profile load N`，不再接受旧 `config ...` 命令。`param` 保留 begin/set/defaults/diff/validate/apply/cancel 批量事务。采集文件中的 `# config` / `# cfg` 是数据格式标记，继续保留。`ident configure N` 和采集工具的 `--profile` 仍表示辨识激励方案，与参数存档槽独立。

## 存档

新 magic=0x4E444335、version=5，不读取或迁移 v4。无有效新记录使用上述出厂配置、保持 STOP、不自动写 Flash。配置固定 128 B（32 个 IEEE float 字），记录 808 B、commit 偏移 800，静态断言检查布局、8 字节对齐及小于 4KiB。保留双 4KiB 区交替、CRC32、序号、commit 最后写、提交前后回读校验。链接区仍为 504KiB 程序+末尾 8KiB 存档。

槽 0 是内部自动保存的当前配置，不在 PROFILE 屏幕和串口槽列表中显示；1–5 是备份。CONTROL 退出、param apply、快捷模式/滤波修改和加载备份都更新槽 0；普通调参不会覆盖备份槽。保存备份复制当前配置；加载备份保留该备份，并使其成为新的当前和开机配置。下次启动总读槽 0，恢复模式但从不自动启动电机。未变化不擦写，单纯查看、无变化编辑或改后撤回原值也不擦写；无有效存档且未改出厂值不自动建立存档。写入提交标志前掉电仍恢复上次完整存档，提交后掉电恢复新完整存档，不恢复半组参数。新存档会使旧参数不可用；历史 CSV/BIN 离线读取仍支持。

## 采集与分析

新记录不再输出模板 profile 标签；历史文件里的 DYN_D0/DYN_A/DYN_C/DYN_B/CUSTOM 标签仍可读取，计算以数值字段为准。配置字段布局和存档版本未变化。普通 CSV/BIN 都包含冻结的 `# config` 加 32 行 `# cfg`、滤波和动态元数据。每字段同时给显示值与原始 SI float bits；摘要按字段表顺序、规范化零、小端 IEEE 位模式 FNV-1a，避免 padding/hash 歧义。采集开始后锁住所有配置入口，排空结束前不解锁。

普通采样布局仍 schema 1/NDB1。完整控制比较请用 `record_identification.py --baseline`：新 schema 5/NDB3、164B 帧、148B payload，schema 4 原字段后增加 nominal limited、nominal roll/rate ref、三环 I 项与三环 D 项（9 个 float）。2ms 完整轨迹可复算 P+I+D；缺样时不能假定 I/D 历史可重建。NDB1/schema 1–3、NDB2/schema 4 历史解码保留。

```powershell
python tools/record_identification.py COM5 build/current_shadow.csv --profile 21 --baseline --dynamic shadow
python tools/record_identification.py COM5 build/current_on.csv --profile 21 --baseline --dynamic on
python tools/record_debug.py COM5 build/general.csv --format bin --rate 250 --seconds 30
python tools/analyze_dynamic_feedback.py build/current_on.csv --output build/current_on.audit.json
```

用实际 COM 号和新文件名；工具不覆盖既有原始记录。采集工具不再提供 `--preset`；系数、频率和 PID 使用当前配置。可先通过 CONTROL / param 修改或 PROFILE 加载备份。可选的动态模式和滤波模式修改合为一次 param 事务，只在 param apply 时提交槽 0；不给模式参数就保持当前配置。ident 的 shadow/on 仍自动选择滤波 ON（不重置频率）。普通采集显式 on 需要先设合法滤波，或同时给 `--rate-filter on`。采集就绪后用屏幕启动平衡；baseline 下 Enter 不注入。非 baseline 才可 Enter/s 开始，a 取消激励，q/Ctrl+C 停采集等待排空 END。一个串口只能一个拥有者，不另开串口助手抢占。保留 BIN、解码 CSV 和质量 JSON。

新采集器检查元数据完整性、摘要、实际模式和 schema；完整配置缺行不能标完整。分析使用实际频率/系数，名义 PID raw/limited 与实际 base/注入/最终指令分开。事件 `mark` 本版未实现。普通 schema1 不含完整 PID 状态，深度复算用 baseline schema5。

500Hz schema5 原始帧 82,000 B/s，占 921600/8N1 理论有效 92,160 B/s 的约 89%；不要在高频记录时持续刷查询，观察丢帧/overruns。512 样本缓冲保持不变，每样本内存由144增到180B；发送行缓冲1024B支持新长列头，元数据依旧按行分帧，流中回复不插裸文本。主机不保证无线链路可持续此带宽，质量报告是判据。

## 验收与限制

运行 `python -X utf8 tests/run_refactor_tests.py`：16 组 C 行为测试/变体，包括旧控制保护、CAN/FOC 正反向、辨识全波形、按键、TFT、完整配置/存储/控制台、UI；Python 全套97项，96通过、1因历史样本缺失跳过，结果见 build/refactor_validation.log。新测试检查 OFF/SHADOW 完整 I/D 实际输出逐点相同、原始动态系数与独立旧公式/逐级限幅一致、可变系数六频点幅相、积分限制/抗饱和/首次 D/参考跳变、NaN/dt、应用当前和加载备份各101个双字写入位置中断（202种）、自动保存/失败保留草稿/无变化不擦写/隐藏槽0、完整恢复默认确认/取消/失败及备份保留、历史模板标签兼容读取、损坏回退、旧v4拒绝、原命令/请求ID/拥塞STOP、元数据分片/坏帧/缺字段/错误读回、baseline 无注入。

UI 检查真实固件字体和像素布局，全部32字段/配置翻页/槽位边界、步进、来源冲突、长错误、局部刷新；生成 build/control_profile_menu.png 可查看。C合成 schema5 数据的动态/PID复算误差在微小浮点舍入内，不能当作实车试验。旧 Python 样本回归使用已有历史/合成 fixture，不声称由新固件重生成旧协议。

Debug构建：`cmake --preset Debug`、`cmake --build --preset Debug`；产物 build/Debug/NuistDynamics.elf 和 .hex，哈希及大小见 CONTROL_REFACTOR_BUILD_20261105.txt。

未上板验证：500Hz 最坏 ISR 时间、串口/无线连续带宽、RAM栈高水位、真实Flash掉电/ECC、屏幕实物观感、电机停止ACK时序、实际参数的抗扰表现。host与构建验收不证明任一参数组合在实车上更好。软件1.6Nm和2000rpm是配置边界，不是全速实测力矩或机械认证。
