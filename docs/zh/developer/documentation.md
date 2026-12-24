# 文档

## 结构

英文文档在 `docs/en/`，中文文档在 `docs/zh/`。
这是两棵独立的源文件树，文件和章节一一对应。
每棵树分三部分：`user/`、`developer/` 和 `agents/`。

API 参考从 docstring 生成。构建时 Sphinx 把它写到 `docs/<语言>/apidocs/`，Git 不跟踪这些目录。

MCP server 读的也是这些 Markdown 文件。wheel 里带着 `docs/en/` 和 `docs/zh/` 的一份拷贝，位置是 `robot_bones/docs/`。

## 怎么写

- 每处改动两种语言都要改，两个版本的信息必须一致。
- 英文按 Simplified Technical English 写：短句、主动语态、一个词只表示一个意思。
- 中文按中文的习惯直接写，不要逐句翻译英文。
- 新术语加进两种语言的术语表。
- 功能的局限和已知缺陷，写在这个功能自己的页面上，放在警告框里。
- docstring 用 Markdown 写，`Args:`、`Returns:` 这些小节按 Google 风格。

## 构建

```bash
uv run python docs/build_docs.py
```

脚本构建两种语言，站点输出到 `docs/build/html/`：

| 路径 | 内容 |
| --- | --- |
| `index.html` | 跳转到 `en/`。 |
| `en/`、`zh/` | 两种语言。 |
| `llms.txt`、`llms-full.txt` | 给 agent 用的页面索引和全文。`zh/` 里另有一套。 |

加 `--strict` 后，Sphinx 一有警告构建就失败。CI 用的就是这个选项。

查看结果：

```bash
uv run python -m http.server 8000 -d docs/build/html
```

然后打开 <http://localhost:8000>。

## 部署

文档是项目网站的一部分，地址是 `/docs/`，另外两部分是主页和 builder。整个网站怎么构建、怎么部署，见[项目网站](site.md)。
站点是静态网站，部署在 Cloudflare。`cloudflare.yml` 这个 workflow 负责构建，用 `tools/py_check.mjs` 检查 builder 里的 Python，再把网站部署成带静态资源的 Worker。
Worker 的名字写在 `site/wrangler.jsonc` 里。

仓库里有下面这些设置时，workflow 才会运行：

| 设置 | 类型 | 值 |
| --- | --- | --- |
| `DOCS_DEPLOY_TARGET` | variable | `cloudflare` |
| `SITE_BASE_URL` | variable | 站点地址。构建时用它生成 `llms.txt` 里的链接。 |
| `CLOUDFLARE_API_TOKEN`、`CLOUDFLARE_ACCOUNT_ID` | secrets | 部署用的凭据。 |

站点不提供远程 MCP server。agent 用本地的 `bones mcp`。
