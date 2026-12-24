# Documentation

## Structure

The English documentation is in `docs/en/`. The Chinese documentation is in `docs/zh/`.
The two directories are independent source trees with the same files and the same sections.
Each tree has three parts: `user/`, `developer/` and `agents/`.

The API reference comes from the docstrings.
Sphinx writes it to `docs/<language>/apidocs/` during the build. Git ignores these directories.

The MCP server reads the same Markdown files. The wheel holds a copy of `docs/en/` and `docs/zh/` in `robot_bones/docs/`.

## Write

- Make each change in both languages. The two versions must give the same information.
- Write the English pages in Simplified Technical English: short sentences, active voice, one word for one meaning.
- Write the Chinese pages as original Chinese text. Do not translate sentence by sentence.
- Add new terms to the glossary in both languages.
- Describe a limit or a known fault on the page of the feature that has it, in a warning box.
- Write docstrings as Markdown, with Google-style `Args:` and `Returns:` sections.

## Build

```bash
uv run python docs/build_docs.py
```

The script builds both languages and writes the site to `docs/build/html/`:

| Path | Content |
| --- | --- |
| `index.html` | Redirect to `en/`. |
| `en/`, `zh/` | The two languages. |
| `llms.txt`, `llms-full.txt` | The page index and the full text for agents. `zh/` has its own two files. |

Add `--strict` to stop the build when Sphinx gives a warning. The CI uses this option.

To see the result, run:

```bash
uv run python -m http.server 8000 -d docs/build/html
```

Then open <http://localhost:8000>.

## Deploy

The documentation is one part of the project site, at `/docs/`. The homepage and the builder are the other two parts.
[The project site](site.md) describes how the whole site is built and deployed.
The site is a static site on Cloudflare. The workflow `cloudflare.yml` builds it, checks the Python of the builder with `tools/py_check.mjs` and deploys the site as a Worker with static assets.
The Worker name is in `site/wrangler.jsonc`.

The workflow runs only when the repository has these settings:

| Setting | Type | Value |
| --- | --- | --- |
| `DOCS_DEPLOY_TARGET` | variable | `cloudflare` |
| `SITE_BASE_URL` | variable | The address of the site. The build uses it for the links in `llms.txt`. |
| `CLOUDFLARE_API_TOKEN`, `CLOUDFLARE_ACCOUNT_ID` | secrets | The credentials for the deployment. |

The site has no remote MCP server. Agents use the local server, `bones mcp`.
