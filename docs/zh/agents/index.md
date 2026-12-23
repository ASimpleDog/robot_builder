# Agent 指南

这一部分写给 AI agent。

- [使用本包](using.md)：给替用户使用本包的 agent。
- [修改本仓库](developing.md)：给修改代码或文档的 agent。

```{toctree}
:hidden:

using
developing
```

## MCP server

本包带一个本地的 MCP server，agent 通过它读文档、调用本包的主要功能。启动方法见[使用本包](using.md)。

## llms.txt

文档站点为从网上读取文档的 agent 准备了两个文件：

- `llms.txt`：索引，列出每个页面的标题和链接。
- `llms-full.txt`：所有页面的全文，合在一个文件里。

站点根目录下的两个文件是英文的，中文的在 `zh/` 里。
