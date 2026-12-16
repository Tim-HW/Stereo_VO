#!/usr/bin/env python3
"""Check the course for stale links and stale numbers.

    python3 course/tools/check_course.py          # check, exit 1 on any problem
    python3 course/tools/check_course.py --fix    # also rewrite the quoted results
    python3 course/tools/check_course.py --lab-results FILE   # also compare what the labs printed

What it checks:
  * Results. A number quoted from a run is marked <!--r key-->0.96<!--/r--> and must equal
    course/tools/results.json. key:1 shows one decimal, key:1e scientific notation, key:0s
    typographic (1&nbsp;049, a real minus sign). After a new measurement, edit the JSON and run
    --fix: every page and the README follow.
  * Lab results. Each lab records the numbers its lesson quotes (lab::record, when $LAB_RESULTS
    names a file); --lab-results compares them with results.json, within 1 %. CI runs it, so a
    change to twin_vo that moves a lab's output fails until the lessons are updated.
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
MARK = re.compile(r"<!--r ([\w.]+)(?::(\d)?([se])?)?-->(.*?)<!--/r-->")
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
        "kitti00.ba.ate_align_factor": (k("ba.ate_raw_m") / k("ba.ate_m"), 1),
        "lab06.drift_cut_pct": (100 * (1 - lab("ba.drift_pct") / lab("pnp.drift_pct")), 0),
        # share of PnP's gap to BA that tuning PnP's RANSAC threshold closed
        "kitti00.tuning_share_pct": (100 * (k("pnp_2px.drift_pct") - k("pnp.drift_pct"))
                                     / (k("pnp_2px.drift_pct") - k("ba.drift_pct")), 0),
    }
    num = lambda key: float(get(key))
    derived["lab08.rot_cut_pct"] = (100 * (1 - num("lab08.ba.deg") / num("lab08.pnp.deg")), 0)
    derived["lab10.cost_factor"] = (num("lab10.w750.pnp.cost") / num("lab10.w750.gn8.cost"), 0)
    poses, landmarks = num("lab10.w750.poses"), num("lab10.w750.landmarks")
    derived["lab10.w750.pose_dim"] = (6 * poses, 0)        # S is pose_dim x pose_dim
    derived["lab10.w750.landmark_dim"] = (3 * landmarks, 0)
    derived["lab10.w750.h_dim"] = (6 * poses + 3 * landmarks, 0)
    for h in data["lab06"]["horizon"]["pnp"]:  # BA / PnP over each horizon, and BA's gain
        ratio = lab(f"horizon.ba.{h}") / lab(f"horizon.pnp.{h}")
        derived[f"lab06.horizon.ratio.{h}"] = (ratio, 2)
        derived[f"lab06.horizon.gain_pct.{h}"] = (100 * (1 - ratio), 0)

    def value(key, decimals, style=None):
        if key in derived:
            v, d = derived[key]
            decimals = d if decimals is None else decimals
        else:
            text = get(key)
            if decimals is None and style is None:
                return text
            v = float(text)
            decimals = decimals if decimals is not None else len(text.partition(".")[2])
        if style == "e":
            return f"{v:.{decimals}e}"
        if style == "s":  # 18&nbsp;964, and a minus sign rather than a hyphen
            return f"{v:,.{decimals}f}".replace(",", "&nbsp;").replace("-", "\u2212")
        return f"{v:.{decimals}f}"

    def labs():  # every key recorded by a lab, flattened
        out = {}

        def walk(node, prefix):
            for k, v in node.items():
                if k.startswith("_"):
                    continue
                if isinstance(v, dict):
                    walk(v, prefix + k + ".")
                else:
                    out[prefix + k] = v
        walk({k: v for k, v in data.items() if re.fullmatch(r"lab\d\d", k)}, "")
        return out

    value.labs = labs
    return value


def check_results(path, text, value, fix):
    def replace(m):
        key, decimals, style, shown = m.group(1), m.group(2), m.group(3), m.group(4)
        try:
            want = value(key, int(decimals) if decimals else None, style)
        except KeyError:
            problem(path, text.count("\n", 0, m.start()) + 1, f"unknown result {key}")
            return m.group(0)
        if shown != want:
            if not fix:
                problem(path, text.count("\n", 0, m.start()) + 1,
                        f"{key} is {shown}, results.json says {want} (run with --fix)")
            return m.group(0).replace(f"-->{shown}<!--/r-->", f"-->{want}<!--/r-->")
        return m.group(0)

    new = MARK.sub(replace, text)
    if fix and new != text:
        path.write_text(new)
        print(f"updated {path.relative_to(REPO)}")
    return new


def check_lab_results(path, value):
    """Compare the numbers the labs recorded with results.json."""
    recorded = {}
    for line in Path(path).read_text().splitlines():
        key, number = line.split()
        recorded[key] = float(number)
    where = RESULTS
    for key, text in sorted(value.labs().items()):
        if key not in recorded:
            problems.append(f"{where.relative_to(REPO)}: {key} was not recorded by its lab")
            continue
        want, got = float(text), recorded[key]
        mantissa, _, exponent = text.lower().partition("e")
        last_digit = 10 ** (int(exponent or 0) - len(mantissa.partition(".")[2]))  # value of the last digit
        tolerance = max(0.01 * abs(want), 1.5 * last_digit)
        if abs(got - want) > tolerance:
            problems.append(f"{where.relative_to(REPO)}: {key} is {text}, but the lab now gives "
                            f"{got:.6g}: update results.json, run --fix, and reread the lesson's text")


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
    args = sys.argv[1:]
    fix = "--fix" in args
    value = load_results()
    if "--lab-results" in args:
        check_lab_results(args[args.index("--lab-results") + 1], value)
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
