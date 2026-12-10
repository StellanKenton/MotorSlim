# 入口规则（全仓）

这是整个仓库的规则入口。仓库结构和跨工程同步规则见根目录 [AGENTS.md](../AGENTS.md)。本文写各工程共用的规则；各工程只在自己的入口规则里写差异，不重复本文。

## 1. 文档定位

阅读顺序：本文 → 写 C 代码时读 [coderule.md](coderule.md) → 所在工程的入口文档。

| 工程 | 入口文档 |
|---|---|
| `App/` | [App/README.md](../App/README.md) |
| `Boot/` | [Boot/README.md](../Boot/README.md) |
| `Upper/` | [Upper/README.md](../Upper/README.md) |

全仓共用的协议文档放在 `Shared/Docum/`；只属于一个工程的文档留在该工程里。

新增子目录或 md 文件时，必须同时更新父目录的总文档。根目录的总文档是 [README.md](../README.md) 和 [AGENTS.md](../AGENTS.md)。

## 2. 程序编写约束（App、Boot 的 C 代码）

- 硬规则：宏定义和所有 `typedef` 定义必须放在 `.h` 文件中，不能放在 `.c` 文件中，没有例外。
- 注释使用英语，在关键的地方需要添加注释。
- 禁止直接使用 printf、puts、putchar 等标准库函数输出日志，必须使用 LOG_I、LOG_W、LOG_E 等宏。
- MCU 资源受限：代码保持轻量、简洁，少分支，复用性 > 高效 > 可读 > 资源占用。
- 新增模块直接加入 `CMakeLists.txt` 的编译列表，不做兼容层。

## 3. Upper 专用（Python）

- 第 2 节和 coderule.md 的 C 约束不适用；coderule.md 第 1、4、7 节仍然适用。
- Python 代码遵循 PEP 8，注释使用英文。
