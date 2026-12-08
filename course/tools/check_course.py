#!/usr/bin/env python3
"""Check the course for stale links and stale numbers.

    python3 course/tools/check_course.py          # check, exit 1 on any problem
    python3 course/tools/check_course.py --fix    # also rewrite the quoted results

What it checks:
  * Results. A number quoted from a run is marked <!--r key-->0.96<!--/r--> (or key:1 for one
    decimal) and must equal course/tools/results.json. After a new measurement, edit the JSON
    and run --fix: every page and the README follow.
  * Links. Relative links in the pages must reach a file inside course/ (and an id, if they
    name one). Links to this repository's sources must name a file that exists.
  * Line anchors. A source link with #L10-L20 carries data-first="..." (and data-last="..."
    for a range): text that line must contain. When the code moves, the check fails instead
    of the link silently pointing at the wrong lines.
  * The repository's old name, twin_VO, which GitHub Pages does not redirect.
Standard library only.
"""
import json
import re
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

COURSE = Path(__file__).resolve().parent.parent
REPO = COURSE.parent
RESULTS = COURSE / "tools" / "results.json"
SOURCE_URL = re.compile(r"^https://github\.com/Tim-HW/Stereo_VO/(?:blob|tree)/main/([^#?]*)(?:#L(\d+)(?:-L(\d+))?)?$")
MARK = re.compile(r"<!--r ([\w.]+)(?::(\d))?-->(.*?)<!--/r-->")
OLD_NAME = "twin_VO"

problems = []


def problem(path, line, message):
    problems.append(f"{path.relative_to(REPO)}:{line}: {message}")


# ---------- results


def load_results():
    data = json.loads(RESULTS.read_text())

    def get(key):
        node = data
        for part in key.split("."):
            node = node[part]
        if not isinstance(node, str):
            raise KeyError(key)
        return node

    k = lambda key: float(get("kitti00." + key))
    lab = lambda key: float(get("lab06." + key))
    derived = {  # key: (value, decimals)
        "kitti00.drift_cut_pct": (100 * (1 - k("ba.drift_pct") / k("pnp.drift_pct")), 0),
        "kitti00.end_ratio": (k("pnp.end_m") / k("ba.end_m"), 1),
        "kitti00.ba.end_pct_path": (100 * k("ba.end_m") / k("length_m"), 2),
        "lab06.drift_cut_pct": (100 * (1 - lab("ba.drift_pct") / lab("pnp.drift_pct")), 0),
        # share of PnP's gap to BA that tuning PnP's RANSAC threshold closed
        "kitti00.tuning_share_pct": (100 * (k("pnp_2px.drift_pct") - k("pnp.drift_pct"))
                                     / (k("pnp_2px.drift_pct") - k("ba.drift_pct")), 0),
    }
    for h in data["lab06"]["horizon"]["pnp"]:  # BA / PnP over each horizon, and BA's gain
        ratio = lab(f"horizon.ba.{h}") / lab(f"horizon.pnp.{h}")
        derived[f"lab06.horizon.ratio.{h}"] = (ratio, 2)
        derived[f"lab06.horizon.gain_pct.{h}"] = (100 * (1 - ratio), 0)

    def value(key, decimals):
        if key in derived:
            v, d = derived[key]
            return f"{v:.{decimals if decimals is not None else d}f}"
        text = get(key)
        return text if decimals is None else f"{float(text):.{decimals}f}"

    return value


def check_results(path, text, value, fix):
    def replace(m):
        key, decimals = m.group(1), m.group(2)
        try:
            want = value(key, int(decimals) if decimals else None)
        except KeyError:
            problem(path, text.count("\n", 0, m.start()) + 1, f"unknown result {key}")
            return m.group(0)
        if m.group(3) != want:
            if not fix:
                problem(path, text.count("\n", 0, m.start()) + 1,
                        f"{key} is {m.group(3)}, results.json says {want} (run with --fix)")
            return m.group(0).replace(f"-->{m.group(3)}<!--/r-->", f"-->{want}<!--/r-->")
        return m.group(0)

    new = MARK.sub(replace, text)
    if fix and new != text:
        path.write_text(new)
        print(f"updated {path.relative_to(REPO)}")
    return new


# ---------- links


class Tags(HTMLParser):
    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.links = []  # (line, attrs)
        self.ids = set()

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        for name in ("id", "name"):
            if attrs.get(name):
                self.ids.add(attrs[name])
        if attrs.get("href") is not None or (attrs.get("src") is not None and tag != "iframe"):
            self.links.append((self.getpos()[0], attrs))

    handle_startendtag = handle_starttag


_ids = {}


def ids_of(page):
    if page not in _ids:
        tags = Tags()
        tags.feed(page.read_text())
        _ids[page] = tags.ids
    return _ids[page]


def check_source_link(path, line, url, attrs):
    m = SOURCE_URL.match(url)
    if not m:
        return
    target = REPO / unquote(m.group(1))
    if not target.exists():
        problem(path, line, f"no such file in the repository: {m.group(1)}")
        return
    if not m.group(2) or attrs is None:  # no anchor, or Markdown (no attributes to check)
        return
    first, last = int(m.group(2)), int(m.group(3) or m.group(2))
    lines = target.read_text().split("\n")
    if last > len(lines) or first > last:
        problem(path, line, f"{m.group(1)} has {len(lines)} lines, the link wants L{first}-L{last}")
        return
    for which, n, single in (("data-first", first, True), ("data-last", last, first != last)):
        want = attrs.get(which)
        if want is None:
            if single:
                problem(path, line, f"line anchor #L{n} needs {which}=\"<text on that line>\"")
            continue
        got = lines[n - 1]
        ok = got.rstrip() == want if len(want) < 3 else want in got
        if not ok:
            problem(path, line, f"{m.group(1)} line {n} is now {got.strip()!r}, expected {want!r}: "
                                "the code moved, update the anchor")


def check_relative(path, line, url):
    parts = urlsplit(url)
    if parts.scheme or url.startswith(("//", "mailto:")):
        return
    target = (path.parent / unquote(parts.path)).resolve() if parts.path else path
    if path.suffix == ".html" and not target.is_relative_to(COURSE):
        problem(path, line, f"{url} leaves course/, which is all GitHub Pages publishes")
    elif not target.exists():
        problem(path, line, f"broken link {url}")
    elif parts.fragment and target.suffix == ".html" and parts.fragment not in ids_of(target):
        problem(path, line, f"{url}: no id \"{parts.fragment}\" in {target.name}")


def check_html(path, text):
    tags = Tags()
    tags.feed(text)
    for line, attrs in tags.links:
        url = attrs.get("href") or attrs.get("src")
        check_source_link(path, line, url, attrs)
        check_relative(path, line, url)


MD_LINK = re.compile(r"\]\(([^)\s]+)\)|<(https://[^>\s]+)>")


def check_markdown(path, text):
    in_code = False
    for n, line in enumerate(text.split("\n"), 1):
        if line.lstrip().startswith("```"):
            in_code = not in_code
        if in_code:
            continue
        for m in MD_LINK.finditer(line):
            url = m.group(1) or m.group(2)
            check_source_link(path, n, url, None)
            check_relative(path, n, url)


# ---------- main


def files():
    skip = COURSE / "labs" / "third_party"
    for p in sorted(COURSE.rglob("*")):
        if p.is_file() and p.suffix in (".html", ".md", ".js", ".css", ".cpp", ".hpp", ".json") \
                and not p.is_relative_to(skip):
            yield p
    yield REPO / "README.md"


def main():
    fix = "--fix" in sys.argv[1:]
    value = load_results()
    for path in files():
        text = path.read_text()
        for n, line in enumerate(text.split("\n"), 1):
            if OLD_NAME in line:
                problem(path, n, f"old repository name {OLD_NAME}: the repository is Stereo_VO")
        text = check_results(path, text, value, fix)
        if path.suffix == ".html":
            check_html(path, text)
        elif path.suffix == ".md":
            check_markdown(path, text)
    for p in problems:
        print(p)
    print(f"{len(problems)} problem(s)" if problems else "course OK")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
