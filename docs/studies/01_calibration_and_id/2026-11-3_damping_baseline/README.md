# 2026-11-03 无激励参数对照

实测顺序：A_before → D_half → D_one → K_up → K_down。分析结论见 [报告](analysis/report.md)。

K_up 原始文件头为 D_one 参数，但整个有效 BALANCE 的逐样本内部参考/控制输出对应 rate P=9、roll P=12.222。用户确认可能在采集后改参，并要求恢复 K_up 文件名。CSV/BIN/quality.json 曾临时改名 D_one_repeat，现已恢复；原始字节内容未改。分析同时保存头信息及有效增益推断，不能只按文件头分类。

这五组都是 baseline，未启动激励。`identification_completed=false` 为正常现象；不能按“未完成辨识”丢弃。D_one 的约 22 Hz 强振荡记录完整保留，不能因为未触发故障就算优化成功。
