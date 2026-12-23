---
description: The small JSON reader inside YACS.
icon: toolbox
---

# yacsim.core.util

## MinimalJson

YACS uses this class to read its own files. That way it needs no other JSON library.

* **`parse(json)`**: Reads JSON text. It returns a `Map`, a `List`, a `String`, a number, a boolean or `null`.
* **`toPrettyJson(value)`**: Turns the same kinds of values back into text.

For a robot file, use `CadManifestLoader` in [`yacsim.core.manifest`](yacsim-core-manifest.md) instead.
