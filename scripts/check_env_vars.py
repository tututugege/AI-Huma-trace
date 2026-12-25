#!/usr/bin/env python3
"""Verify that every runtime environment variable read in trace-model C++ sources
is documented in docs/ENV_VARS.md (active sections before '## 已删除')."""
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

GETENV_RE = re.compile(r'(?:std::)?getenv\(\s*"([A-Z][A-Z0-9_]+)"\s*\)')
PF_PARAM_RE = re.compile(r'pf::param\(\s*"([A-Z][A-Z0-9_]+)"')
SKIP_DIRS = {".git", "third_party", "results", "docs", "scripts", "baremetal", "tests"}


def scan_code():
    found = {}
    for dp, dns, fns in os.walk(ROOT):
        dns[:] = [d for d in dns if d not in SKIP_DIRS and not d.startswith("build")]
        for fn in sorted(fns):
            if not fn.endswith((".cpp", ".h", ".hpp")):
                continue
            fp = os.path.join(dp, fn)
            rel = os.path.relpath(fp, ROOT)
            txt = open(fp, encoding="utf-8", errors="ignore").read()
            # Strip line comments to avoid matching comment examples
            txt = re.sub(r"//.*", "", txt)
            for m in GETENV_RE.finditer(txt):
                found.setdefault(m.group(1), set()).add(rel)
            for m in PF_PARAM_RE.finditer(txt):
                found.setdefault("PF_" + m.group(1), set()).add(rel)
    return found


def scan_doc():
    doc_path = os.path.join(ROOT, "docs/ENV_VARS.md")
    txt = open(doc_path, encoding="utf-8", errors="ignore").read()
    active = txt.split("## 已删除")[0]
    # Support both full `VAR_NAME` and grouped prefixes like `PF_BERTI_DEG` / `_HI` / `_LO`
    documented = set()
    for line in active.splitlines():
        if not line.startswith("|"):
            continue
        first_col = line.split("|")[1]
        tokens = re.findall(r"`([A-Z0-9_]+)(?:=[^`]*)?`", first_col)
        prefix = None
        for tok in tokens:
            if tok.startswith("_") and prefix:
                documented.add(prefix + tok)
            else:
                documented.add(tok)
                # Remember multi-segment prefix (e.g., PF_BERTI from PF_BERTI_DEG, PF_BOP from PF_BOP_ROUNDS)
                parts = tok.split("_")
                if len(parts) >= 3:
                    prefix = "_".join(parts[:-1])
    return documented


def main():
    code_vars = scan_code()
    doc_vars = scan_doc()
    undoc = sorted(set(code_vars) - doc_vars)
    print(f"check_env_vars: {len(code_vars)} active env vars in code, {len(doc_vars)} documented in docs/ENV_VARS.md")
    if undoc:
        print(f"[UNDOCUMENTED ENV VARS] ({len(undoc)}):")
        for v in undoc:
            print(f"  {v:26s} <- {', '.join(sorted(code_vars[v]))}")
        return 1
    print("check_env_vars: OK (all active env vars documented)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
