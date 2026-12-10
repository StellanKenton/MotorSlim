# MotorSlim

MotorSlim 的全部固件和配套工具。各工程独立构建。

| 目录 | 内容 | 入口文档 |
|---|---|---|
| `App/` | app 固件 | [App/README.md](App/README.md) |
| `Boot/` | boot 固件 | [Boot/README.md](Boot/README.md) |
| `Upper/` | 电脑上位机 | [Upper/README.md](Upper/README.md) |
| `Rule/` | 全仓通用规则 | [Rule/rule.md](Rule/rule.md)、[Rule/coderule.md](Rule/coderule.md) |
| `Shared/` | 各工程共用的内容 | — |
| `Shared/Docum/` | 全仓共用的协议和方案文档 | [hardware.md](Shared/Docum/hardware.md)（板卡与电机硬件说明） |

## 开发环境

VS Code 打开 `MotorSlim.code-workspace`（多根工作区：App、Boot、Upper、Rule、Shared）。仓库根目录只放 README.md、AGENTS.md、CLAUDE.md、.gitignore 和工作区文件，不在侧边栏显示，需要时用 Ctrl+P 打开。
