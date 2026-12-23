# Agent guide

This part is for AI agents.

- [Use the package](using.md): for an agent that uses the package for a user.
- [Change the repository](developing.md): for an agent that changes the code or the documentation.

```{toctree}
:hidden:

using
developing
```

## MCP server

The package has a local MCP server. It gives an agent the documentation and the main functions of the package.
[Use the package](using.md) shows how to start it.

## llms.txt

The documentation site has two files for agents that read it from the web:

- `llms.txt`: an index with the title and the link of each page.
- `llms-full.txt`: the full text of all pages in one file.

The files at the site root are in English. The Chinese files are in `zh/`.
