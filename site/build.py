#!/usr/bin/env python3
"""Build the static submission site from the repository.

  python3 site/build.py --out build/site [--junit build/dev/results.xml]
                        [--coverage build/coverage-summary.json] [--gates-passed]

Pages are the markdown in README.md and docs/, plus an Evidence page generated
from test results. Every number on the site comes from the files given here, and
every link to source code points at the exact commit the site was built from.
The supplied brief (brief/) is never copied into the site.
"""
import argparse
import html
import json
import os
import pathlib
import re
import shutil
import subprocess
import time
import sys
import xml.etree.ElementTree as ET
from string import Template

import markdown

ROOT = pathlib.Path(__file__).resolve().parent.parent
SITE = ROOT / "site"
sys.path.insert(0, str(ROOT / "tools"))
import trace  # noqa: E402  tools/trace.py: requirement parsing shared with G5

# Output page and its markdown source. Pages not in NAV are listed on the Reference page.
PAGES = [
    ("index.html", "README.md"),
    ("Q1_architecture.html", "docs/Q1_architecture.md"),
    ("Q2_can_protocol.html", "docs/Q2_can_protocol.md"),
    ("Q3_monitor_and_physical.html", "docs/Q3_monitor_and_physical.md"),
    ("Q4_validation_plan.html", "docs/Q4_validation_plan.md"),
    ("code_tour.html", "docs/code_tour.md"),
    ("limitations.html", "docs/limitations.md"),
    ("header_review.html", "docs/header_review.md"),
    ("quality.html", "docs/quality.md"),
    ("system_spec.html", "docs/system_spec.md"),
    ("glossary.html", "docs/glossary.md"),
    ("requirement_matrix.html", "docs/requirement_matrix.md"),
]
NAV = [
    ("index.html", "Overview"),
    ("Q1_architecture.html", "State machine"),
    ("Q2_can_protocol.html", "CAN protocol"),
    ("Q3_monitor_and_physical.html", "Monitor"),
    ("Q4_validation_plan.html", "Validation"),
    ("evidence.html", "Evidence"),
    ("code_tour.html", "Code tour"),
    ("limitations.html", "Limitations"),
    ("reference.html", "Reference"),
]


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()


def repo_url():
    if os.environ.get("GITHUB_REPOSITORY"):
        return f"https://github.com/{os.environ['GITHUB_REPOSITORY']}"
    url = git("remote", "get-url", "origin")
    return re.sub(r"\.git$", "", re.sub(r"^git@github\.com:", "https://github.com/", url))


def github_slug(value, separator="-"):
    """Heading ids as GitHub renders them, so links written for GitHub work here too."""
    return re.sub(r"[^\w\- ]", "", value.strip().lower()).replace(" ", separator)


def source_page(rel):
    """Site page name for a repository file shown as source, e.g. common/src/crc8.cpp → code-common-src-crc8.cpp.html."""
    return "code-" + rel.replace("/", "-") + ".html"


class Linker:
    """Rewrites links in rendered markdown: doc → page, image → img/, file → source page, folder → GitHub.

    Files under brief/ are the company's and stay on GitHub only. Every file linked
    elsewhere is collected in `sources` and rendered as a source page.
    """

    def __init__(self, sha, repo):
        self.sha, self.repo = sha, repo
        self.page_of = {src: out for out, src in PAGES}
        self.sources = set()

    def target(self, href, source):
        if re.match(r"^(https?:|mailto:|#)", href):
            return href
        path, _, anchor = href.partition("#")
        rel = os.path.normpath(os.path.join(os.path.dirname(source), path))
        anchor = f"#{anchor}" if anchor else ""
        if rel in self.page_of:
            return self.page_of[rel] + anchor
        if rel.startswith("docs/img/"):
            return "img/" + rel[len("docs/img/"):]
        if (ROOT / rel).is_file() and not rel.startswith("brief/"):
            self.sources.add(rel)
            return source_page(rel) + anchor
        kind = "tree" if (ROOT / rel).is_dir() else "blob"
        return f"{self.repo}/{kind}/{self.sha}/{rel}{anchor}"

    def rewrite(self, body, source):
        return re.sub(r'(href|src)="([^"]+)"',
                      lambda m: f'{m.group(1)}="{html.escape(self.target(html.unescape(m.group(2)), source))}"',
                      body)


def render_markdown(text):
    md = markdown.Markdown(extensions=["tables", "fenced_code", "sane_lists", "toc"],
                           extension_configs={"toc": {"slugify": github_slug}})
    body = md.convert(text)
    body = re.sub(r'<pre><code class="language-mermaid">(.*?)</code></pre>',
                  r'<pre class="mermaid">\1</pre>', body, flags=re.S)
    return re.sub(r"(<table>.*?</table>)", r'<div class="table">\1</div>', body, flags=re.S)


def source_body(rel, linker):
    """One repository file with numbered, linkable lines (#L120 works as on GitHub)."""
    lines = (ROOT / rel).read_text().split("\n")
    if lines and lines[-1] == "":
        lines.pop()
    rows = "".join(f'<span id="L{n}"><a href="#L{n}">{n}</a>{html.escape(line)}\n</span>'
                   for n, line in enumerate(lines, 1))
    gh = f"{linker.repo}/blob/{linker.sha}/{rel}"
    return (f'<h1 class="path">{html.escape(rel)}</h1>'
            f'<p class="lede"><a href="{gh}">View on GitHub</a> (needs access to the private repository)</p>'
            f'<pre class="src"><code>{rows}</code></pre>')


def collapse_section(body, heading_id):
    """Wrap one h2 section in <details>, for content the site keeps out of the way."""
    m = re.search(rf'<h2 id="{heading_id}">(.*?)</h2>(.*?)(?=<h2 |\Z)', body, re.S)
    if not m:
        return body
    return body.replace(m.group(0), f"<details><summary>{m.group(1)}</summary>{m.group(2)}</details>")


def page_title(text, fallback):
    m = re.search(r"^# (.+)$", text, re.M)
    return re.sub(r"[`*]", "", m.group(1)) if m else fallback


def junit_cases(path):
    """[{name, suite, passed}] from ctest --output-junit; names 'unit.Suite.Name' or 'sil.Suite.Name'."""
    cases = []
    for case in ET.parse(path).getroot().iter("testcase"):
        name = case.get("name", "")
        failed = any(case.find(t) is not None for t in ("failure", "error", "skipped"))
        cases.append({"name": name, "kind": name.split(".", 1)[0], "passed": not failed})
    return cases


def collect_data(args, sha):
    data = {"commit": sha, "built": git("show", "-s", "--format=%cI", sha), "gates_passed": args.gates_passed}
    results = trace.junit_results(args.junit) if args.junit else {}
    if args.junit:
        cases = junit_cases(args.junit)
        data["tested_at"] = ET.parse(args.junit).getroot().get("timestamp")  # ctest writes the run's start time
        data["tests"] = {k: {"total": sum(c["kind"] == k for c in cases),
                             "passed": sum(c["kind"] == k and c["passed"] for c in cases)} for k in ("unit", "sil")}
    scenarios = re.findall(r"^(SIL_\d{3})\s+(.+)$", (ROOT / "tests/sil/scenarios.txt").read_text(), re.M)
    data["scenarios"] = [
        {"id": sid, "text": text.strip(),
         "passed": next((ok for name, ok in results.items() if name.split(".", 1)[-1].startswith(sid + "_")), None)}
        for sid, text in scenarios]
    refs = trace.tests_by_requirement()
    data["requirements"] = [
        {"id": req, "text": text, "tests": sorted(refs.get(req, ())),
         "passed": all(results.get(t) for t in refs.get(req, ())) if results and refs.get(req) else None}
        for req, text in sorted(trace.spec_requirements().items())]
    if args.coverage:
        totals = json.loads(pathlib.Path(args.coverage).read_text())
        data["coverage"] = {k: {"covered": totals[k]["covered"], "count": totals[k]["count"],
                                "percent": round(totals[k]["percent"], 2)} for k in ("lines", "branches")}
    return data


def run_line(data):
    """One line naming when and on which commit the tests ran (not repeated per scenario)."""
    when = (data.get("tested_at") or "").replace("T", " ")[:16]
    zone = "UTC" if os.environ.get("GITHUB_ACTIONS") else "local time"  # GitHub runners run in UTC
    return f'Run {when} {zone} · commit <code>{data["commit"][:7]}</code>' if when else \
        f'Commit <code>{data["commit"][:7]}</code>'


def evidence_body(data):
    def result(ok):
        return {True: '<span class="pass">pass</span>', False: '<span class="fail">fail</span>'}.get(ok, "–")

    stats = []
    if "tests" in data:
        t = data["tests"]
        stats.append((f'{t["unit"]["passed"] + t["sil"]["passed"]}/{t["unit"]["total"] + t["sil"]["total"]}',
                      f'tests pass ({t["unit"]["total"]} unit, {t["sil"]["total"]} SIL)'))
    reqs = data["requirements"]
    stats.append((f'{sum(1 for r in reqs if r["tests"])}/{len(reqs)}', "requirements with tests"))
    if "coverage" in data:
        c = data["coverage"]
        stats.append((f'{c["lines"]["percent"]:g} %', f'line coverage, {c["branches"]["percent"]:g} % branch'))
    if data["gates_passed"]:
        stats.append(("G1-G11", "all CI gates passed"))
    out = ['<h1>Evidence</h1>',
           '<div class="stats">' + "".join(f'<div><b>{v}</b><span>{k}</span></div>' for v, k in stats) + "</div>",
           "<h2 id=\"sil-scenarios\">SIL scenarios</h2>",
           f'<p class="lede">{run_line(data)}</p>',
           '<div class="table"><table><thead><tr><th>ID</th><th>Scenario</th><th>Result</th></tr></thead><tbody>']
    out += [f'<tr><td><code>{s["id"]}</code></td><td>{html.escape(s["text"])}</td><td>{result(s["passed"])}</td></tr>'
            for s in data["scenarios"]]
    out += ["</tbody></table></div>",
            '<h2 id="sil-traces">SIL traces</h2>',
            *[f'<p><img src="img/{p.name}" alt="{p.stem}"></p>' for p in sorted((ROOT / "docs/img").glob("*.svg"))],
            '<h2 id="requirements">Requirements</h2>',
            '<input id="filter" type="search" placeholder="Filter by ID, text or test" aria-label="Filter requirements">',
            '<div class="table"><table id="req"><thead><tr><th>ID</th><th>Requirement</th><th>Tests</th>'
            "<th>Result</th></tr></thead><tbody>"]
    for r in reqs:
        tests = "".join(f'<code title="{html.escape(t)}">{html.escape(t)}</code>' for t in r["tests"]) or "–"
        out.append(f'<tr><td><code>{r["id"]}</code></td><td>{html.escape(r["text"].replace(chr(96), "").replace(chr(92) + "|", "|"))}</td>'
                   f'<td><div class="tests">{tests}</div></td><td>{result(r["passed"])}</td></tr>')
    out.append("</tbody></table></div>")
    return "\n".join(out)


def reference_body():
    in_nav = {href for href, _ in NAV}
    rows = [(out, page_title((ROOT / src).read_text(), out)) for out, src in PAGES if out not in in_nav]
    items = "".join(f'<li><a href="{out}">{html.escape(title)}</a></li>' for out, title in rows)
    return f'<h1>Reference</h1><ul class="plain">{items}</ul><p><a href="site-data.json">site-data.json</a>: ' \
           "every figure on this site, as data.</p>"


ON = ' class="on" aria-current="page"'
VERSION = str(int(time.time()))  # cache-buster for CSS/JS, new on every build


def write_page(out_dir, name, title, body, sha, repo, template):
    nav = "".join(f'<a href="{href}"{ON if href == name else ""}>{label}</a>' for href, label in NAV)
    mermaid = f'<script type="module" src="mermaid-init.js?v={VERSION}"></script>' if 'class="mermaid"' in body else ""
    (out_dir / name).write_text(template.substitute(
        title=html.escape(title), nav=nav, body=body, mermaid=mermaid,
        commit=sha[:7], version=VERSION, repo=repo))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--junit", help="ctest --output-junit file")
    ap.add_argument("--coverage", help="llvm-cov export totals (tools/coverage.sh, OMNI_COVERAGE_SUMMARY)")
    ap.add_argument("--gates-passed", action="store_true", help="set by CI after every gate job passed")
    args = ap.parse_args()

    out_dir = pathlib.Path(args.out)
    shutil.rmtree(out_dir, ignore_errors=True)
    out_dir.mkdir(parents=True)
    sha, repo = os.environ.get("GITHUB_SHA") or git("rev-parse", "HEAD"), repo_url()
    template = Template((SITE / "template.html").read_text())
    linker = Linker(sha, repo)

    for name, src in PAGES:
        text = (ROOT / src).read_text()
        body = render_markdown(text)
        if src == "README.md":
            body = re.sub(r"<p><a [^>]*><img alt=\"ci\"[^>]*></a></p>", "", body)  # CI badge needs repo access
            body = collapse_section(body, "build-and-run")
        write_page(out_dir, name, page_title(text, name), linker.rewrite(body, src), sha, repo, template)
    for rel in sorted(linker.sources):
        write_page(out_dir, source_page(rel), rel, source_body(rel, linker), sha, repo, template)

    data = collect_data(args, sha)
    write_page(out_dir, "evidence.html", "Evidence", evidence_body(data), sha, repo, template)
    write_page(out_dir, "reference.html", "Reference", reference_body(), sha, repo, template)
    (out_dir / "site-data.json").write_text(json.dumps(data, indent=1) + "\n")
    shutil.copytree(ROOT / "docs/img", out_dir / "img")
    for asset in ("style.css", "site.js", "mermaid-init.js"):
        shutil.copy(SITE / asset, out_dir / asset)
    (out_dir / "robots.txt").write_text("User-agent: *\nDisallow: /\n")
    print(f"site: {len(PAGES) + 2} pages and {len(linker.sources)} source files in {out_dir}")


if __name__ == "__main__":
    main()
