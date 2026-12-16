#!/usr/bin/env python3
"""
Ramanuj Engine — Progress Tracker & Automated Gate Verifier
Reads roadmaps_and_progress/progress.json, executes live static/repo checks
against Gate 0.1+ criteria, prints status, and updates roadmaps_and_progress/PROGRESS.md.
"""
import json
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MANIFEST = ROOT / "roadmaps_and_progress" / "progress.json"
PROGRESS_MD = ROOT / "roadmaps_and_progress" / "PROGRESS.md"


def count_loc():
    exts = {".c", ".h", ".cpp", ".hpp"}
    dirs = ["include", "src", "editor", "tests"]
    total = 0
    files = 0
    for d in dirs:
        p = ROOT / d
        if not p.exists():
            continue
        for f in p.rglob("*"):
            if f.is_file() and f.suffix in exts:
                files += 1
                total += len(f.read_text(errors="ignore").splitlines())
    return files, total


def check_gate_01():
    makefile_txt = (ROOT / "Makefile").read_text(errors="ignore")
    portable_moc = "/usr/lib/qt6/libexec/moc" not in makefile_txt and "pkg-config" in makefile_txt
    portable_py = "/home/noywrit/" not in makefile_txt
    has_werror = "-Werror" in makefile_txt
    has_sanitizers = ("asan" in makefile_txt) and ("tsan" in makefile_txt)
    has_ci = (ROOT / ".github" / "workflows" / "ci.yml").exists()
    split_vulkan = (ROOT / "src" / "render" / "vulkan").is_dir()

    has_rhi_v2 = (
        "rmj_rhi_create_buffer" in (ROOT / "include" / "ramanuj" / "render" / "rhi.h").read_text(errors="ignore")
        and "test_rhi_v2_conformance" in (ROOT / "tests" / "test_engine.c").read_text(errors="ignore")
    )

    bare_allocs = 0
    for f in (ROOT / "src").rglob("*.c"):
        if f.name == "alloc.c":
            continue
        txt = f.read_text(errors="ignore")
        bare_allocs += len(re.findall(r"\b(malloc|calloc|realloc)\s*\(", txt))

    return {
        "Portable Makefile (no personal paths)": portable_moc and portable_py,
        "Strict -Werror + ASan/TSan targets": has_werror and has_sanitizers,
        "GitHub Actions CI (.github/workflows/ci.yml)": has_ci,
        "Split Vulkan backend (src/render/vulkan/)": split_vulkan,
        "RHI v2 handles & Vulkan/GL conformance test": has_rhi_v2,
        "Zero bare malloc/calloc outside alloc.c": (ROOT / "src" / "core" / "alloc.c").exists() and bare_allocs == 0,
        "Live shader watcher in src/": any("inotify" in f.read_text(errors="ignore") for f in (ROOT / "src").rglob("*.c")),
    }, bare_allocs


def render_markdown(data, file_count, loc, gate_checks, bare_allocs):
    total_hours = 0
    done_hours = 0
    in_prog_hours = 0

    lines = [
        "# Ramanuj Engine — Master Progress Tracker",
        "",
        "> Auto-generated summary from [`progress.json`](progress.json) + live codebase checks via `make progress`.",
        "",
        "## Live Codebase Telemetry",
        "",
        f"- **Baseline (commit `{data['baseline_commit']}`)**: {data['baseline_loc']:,} LOC across 31 files",
        f"- **Current Workspace**: {loc:,} LOC across {file_count} C/C++ source & header files",
        f"- **Bare `malloc`/`calloc`/`realloc` calls outside `src/core/alloc.c`**: `{bare_allocs}`",
        "",
        "## Capability Scorecard (0–5 Rubric)",
        "",
        "| Strip | Current | Target | Notes |",
        "|---|---|---|---|",
    ]
    for k, v in data["scorecard"].items():
        name = k.replace("_", " ").title()
        lines.append(f"| {name} | {v['current']} / 5 | {v['target']} / 5 | {v['note']} |")

    lines += ["", "## Automated Gate 0.1 Checks", ""]
    for label, passed in gate_checks.items():
        mark = "PASS" if passed else "PENDING"
        box = "x" if passed else " "
        lines.append(f"- [{box}] **{label}** (`{mark}`)")

    lines += ["", "## Six-Year Program Summary", "", "| Year | Release | Theme | Done / Total Hours | Progress |", "|---|---|---|---|---|"]

    milestone_blocks = []
    for m in data["milestones"]:
        m_total = sum(it["hours"] for it in m["items"])
        m_done = sum(it["hours"] for it in m["items"] if it["status"] == "DONE")
        m_inprog = sum(it["hours"] for it in m["items"] if it["status"] == "IN_PROGRESS")
        total_hours += m_total
        done_hours += m_done
        in_prog_hours += m_inprog
        pct = (100.0 * m_done / m_total) if m_total else 0.0
        lines.append(f"| {m['id']} | `{m['release']}` | {m['title']} | {m_done} / {m_total} h | {pct:.1f}% |")

        blk = [f"### {m['id']} — `v{m['release']}`: {m['title']} ({m_done}/{m_total} h)", ""]
        blk.append("| ID | Phase | Deliverable | Est. Hours | Status |")
        blk.append("|---|---|---|---|---|")
        for it in m["items"]:
            st = it["status"]
            badge = "✅ DONE" if st == "DONE" else ("🔄 IN_PROGRESS" if st == "IN_PROGRESS" else "⬜ TODO")
            blk.append(f"| `{it['id']}` | {it['quarter']} | {it['title']} | {it['hours']} h | {badge} |")
        blk.append("")
        milestone_blocks.extend(blk)

    overall_pct = (100.0 * done_hours / total_hours) if total_hours else 0.0
    lines += [
        "",
        f"**Overall Program Completion**: **{done_hours} / {total_hours} h ({overall_pct:.1f}%)** | In Progress: {in_prog_hours} h",
        "",
        "## Detailed Breakdown",
        "",
        *milestone_blocks,
    ]
    return "\n".join(lines) + "\n"


def main():
    data = json.loads(MANIFEST.read_text())
    file_count, loc = count_loc()
    gate_checks, bare_allocs = check_gate_01()

    md = render_markdown(data, file_count, loc, gate_checks, bare_allocs)
    PROGRESS_MD.write_text(md)

    total_h = sum(it["hours"] for m in data["milestones"] for it in m["items"])
    done_h = sum(it["hours"] for m in data["milestones"] for it in m["items"] if it["status"] == "DONE")
    print(f"=== Ramanuj Engine Progress Tracker ===")
    print(f"Codebase: {loc} LOC across {file_count} C/C++ files (bare allocs outside alloc.c: {bare_allocs})")
    print(f"Program : {done_h}/{total_h} hours complete ({(100.0 * done_h / total_h):.1f}%)")
    for m in data["milestones"]:
        mt = sum(it["hours"] for it in m["items"])
        mdone = sum(it["hours"] for it in m["items"] if it["status"] == "DONE")
        print(f"  {m['id']} (v{m['release']}): {mdone:4d}/{mt:4d} h")
    print("Gate 0.1 Live Checks:")
    for k, ok in gate_checks.items():
        print(f"  [{'PASS' if ok else 'TODO'}] {k}")


if __name__ == "__main__":
    main()
