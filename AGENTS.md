## Session Start

Every new session must begin by reading this AGENTS.md, then [Rule/rule.md](Rule/rule.md) (and [Rule/coderule.md](Rule/coderule.md) before writing C). Then read only the entry document of the project you are working in:

| Project | Read first |
|---|---|
| `App/` | [App/README.md](App/README.md) |
| `Boot/` | [Boot/README.md](Boot/README.md) |
| `Upper/` | [Upper/README.md](Upper/README.md) |
| `Ozone/` | [Ozone/README.md](Ozone/README.md) |

Do not traverse the whole repository up front. Each project builds on its own; run builds and tools from inside its directory.

## Cross-project rules

- Repository-wide rules live in `Rule/`; content shared by several projects (protocol documents in `Shared/Docum/`, shared code) lives in `Shared/`. Anything used by only one project stays inside that project.
- Adding a top-level directory: update this file and the root README.md.
