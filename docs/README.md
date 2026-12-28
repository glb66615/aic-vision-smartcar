# 文档索引

本目录是对源码的第二次整理：先说明系统如何工作，再说明每个文件做什么，最后说明依赖和边界。建议按以下顺序阅读。

| 文档 | 内容 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | 双处理器结构、视觉流水线、下位机调度、控制时序和串口协议 |
| [FILE_MAP.md](FILE_MAP.md) | 按目录逐文件说明源码职责，以及本快照故意没有包含的内容 |
| [BUILD_AND_RUN.md](BUILD_AND_RUN.md) | 上位机部署编译、下位机 IAR 构建、接线和硬件入口 |
| [DEPENDENCIES.md](DEPENDENCIES.md) | 逐飞库、工具链、模型、第三方许可和外部资料入口 |
| [KNOWN_ISSUES.md](KNOWN_ISSUES.md) | 当前快照的限制、待确认项和验证边界 |

如果只关心代码结构，可以先看 [../README.md](../README.md) 和 [FILE_MAP.md](FILE_MAP.md)。
