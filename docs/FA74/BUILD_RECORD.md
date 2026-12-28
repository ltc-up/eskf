# 构建与文件校验

- 研究基线 e87fbdb，最终算法与专项测试提交 0a1dfce。研究分支 codex/fa68-quality-observer。
- 常规 Release 构建和安装由外置 eskf_build 完成。默认关闭与开启研究宏分别配置和测试。路径及实际构建记录见外置 FA74/build.log、verify.log、cmake_default.log、cmake_v3.log。
- 默认关闭的 8 个 CTest 套件全部通过。开启时 7/8 套件通过，test_core 内两项旧断言失败。专项原生 C++ 测试 9/9 通过，见 test_final.log。失败断言名称见 NUMERICAL.json。
- 冻结回放、GT 资格、六组消融和闭环日志保留在外置目录。oracle 两包原生回放均完成，初次包装脚本在回放结束后报 shell 命令错误，随后单独完成解析和评分，见 oracle_parse.log 和 oracle_score.log。
- 外置 SHA256SUMS 覆盖生成时目录下的 466 个普通文件，包括构建产物、日志、原始录包、派生数据及归档实验。符号链接目标不在此清单范围内。用 sha256sum --check SHA256SUMS 复核。
- 本目录 SHA256SUMS 覆盖研究文档、脚本、布局、图表和补丁。源码由 Git 提交及 implementation.patch 校验。CSV 的仓库副本统一使用 LF，数值与外置文件一致。
