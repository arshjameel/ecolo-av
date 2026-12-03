"""
Every relative link in our Markdown points at a file that exists (TODO 0.8, 2 Dec).

The pages checked: docs/**/*.md, README.md, TODO.md, CLAUDE.md and every ros/**/README.md.
A link with a #heading must also name a heading in that page, by GitHub's slug or by
the built site's (Python-Markdown's toc), or an explicit `{#id}` or `<a id>`. Web links (http, https, mailto) and anything inside code are skipped. When a page
moves (git mv to docs/history/), this is what catches the links left behind. No ROS.
"""

from functools import lru_cache
from pathlib import Path
import re
import subprocess
import unicodedata
from urllib.parse import unquote

import pytest

ROOT = Path(__file__).resolve().parents[2]

# Links we know are broken and keep on purpose, each with its reason:
# (page, link) -> why.
ALLOWED = {}

FENCE = re.compile(r'^ {0,3}(```|~~~)')
CODE_SPAN = re.compile(r'(`+)(?:(?!\1).)+?\1')
INLINE = re.compile(r'!?\[(?:[^\[\]]|\[[^\]]*\])*\]\(\s*<?([^)\s>]+)>?(?:\s+"[^"]*")?\s*\)')
REFERENCE = re.compile(r'^ {0,3}\[[^\]]+\]:\s*<?(\S+?)>?(?:\s+.*)?$')
HEADING = re.compile(r'^ {0,3}(#{1,6})\s+(.*?)\s*#*\s*$')
ATTR_ID = re.compile(r'\{#([\w-]+)\}\s*$')
HTML_ID = re.compile(r'<a\s+(?:id|name)="([^"]+)"')


def tracked():
    try:
        out = subprocess.run(['git', 'ls-files', '-z', '--', 'docs', 'README.md', 'TODO.md',
                              'CLAUDE.md', 'ros'], cwd=ROOT, capture_output=True, text=True,
                             check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip('not a git checkout')
    names = [p for p in out.split('\0') if p]
    pages = [p for p in names if p.endswith('.md') and (
        p.startswith('docs/') or p in ('README.md', 'TODO.md', 'CLAUDE.md')
        or (p.startswith('ros/') and p.endswith('/README.md')))]
    return sorted(ROOT / p for p in pages)


def lines_outside_code(text, keep_spans=False):
    """Yield (number, line) for every line not inside a fenced block, code spans blanked."""
    fence = None
    for n, line in enumerate(text.splitlines(), 1):
        m = FENCE.match(line)
        if m:
            if fence is None:
                fence = m.group(1)
            elif m.group(1) == fence:
                fence = None
            continue
        if fence is None:
            yield n, line if keep_spans else CODE_SPAN.sub('', line)


def words(heading):
    """Return a heading's text as it shows: no tags, links as their words, no backticks."""
    text = re.sub(r'<[^>]+>', '', heading)
    text = re.sub(r'!?\[([^\]]*)\]\([^)]*\)', r'\1', text)
    return text.replace('`', '')


def slug(heading):
    """Return the anchor GitHub gives a heading: lower case, no punctuation, spaces to -."""
    text = re.sub(r'[^\w\- ]', '', words(heading).lower())
    return text.replace(' ', '-')


def site_slug(heading):
    """Return the built site's anchor (Python-Markdown's toc): runs of spaces, - as one."""
    text = unicodedata.normalize('NFKD', words(heading)).encode('ascii', 'ignore').decode()
    text = re.sub(r'[^\w\s-]', '', text).strip().lower()
    return re.sub(r'[-\s]+', '-', text)


@lru_cache(maxsize=None)
def anchors(path):
    """Every anchor a page has: its headings' slugs (numbered when repeated), its ids."""
    seen, found = {}, set()
    for _, line in lines_outside_code(path.read_text(encoding='utf-8'), keep_spans=True):
        found.update(HTML_ID.findall(line))
        m = HEADING.match(line)
        if not m:
            continue
        heading = m.group(2)
        own = ATTR_ID.search(heading)   # `## Title {#id}`: build_docs's attr_list id
        if own:
            found.add(own.group(1))
            heading = heading[:own.start()]
        # Both: GitHub shows the Markdown, build_docs.py builds the site and the PDFs.
        for base, sep in ((slug(heading.strip()), '-'), (site_slug(heading), '_')):
            n = seen.get((base, sep), 0)
            seen[(base, sep)] = n + 1
            found.add(base if n == 0 else f'{base}{sep}{n}')
    return found


def links(path):
    for n, line in lines_outside_code(path.read_text(encoding='utf-8')):
        for m in INLINE.finditer(line):
            yield n, m.group(1)
        m = REFERENCE.match(line)
        if m:
            yield n, m.group(1)


def problem(page, target):
    """Return what is wrong with one link, or None."""
    if re.match(r'[a-zA-Z][a-zA-Z0-9+.-]*:', target) or target.startswith('//'):
        return None   # http, https, mailto...: not ours to check
    path, _, frag = target.partition('#')
    path = unquote(path.split('?')[0])
    if path.startswith('/'):
        dest = ROOT / path.lstrip('/')
    else:
        dest = (page.parent / path) if path else page
    if not dest.exists():
        return 'no such file'
    if frag and dest.is_file() and dest.suffix == '.md' and unquote(frag) not in anchors(dest):
        return f'no heading #{frag}'
    return None


def broken():
    found = []
    for page in tracked():
        rel = str(page.relative_to(ROOT))
        for n, target in links(page):
            why = problem(page, target)
            if why and (rel, target) not in ALLOWED:
                found.append(f'{rel}:{n}: {target} ({why})')
    return found


def test_every_relative_link_points_at_something():
    bad = broken()
    assert not bad, f'{len(bad)} broken links:\n' + '\n'.join(bad)


def test_the_allow_list_is_still_needed():
    stale = [f'{page}: {target}' for (page, target) in ALLOWED
             if not problem(ROOT / page, target)]
    assert not stale, f'these links work now: take them out of ALLOWED: {stale}'


def test_slug_follows_github():
    assert slug('2 December: one MPC, the trajectory, a clean slate') == \
        '2-december-one-mpc-the-trajectory-a-clean-slate'
    assert slug('The `smooth` loop (TODO 52b)') == 'the-smooth-loop-todo-52b'
    assert slug('Ravensim & CARLA') == 'ravensim--carla'
    assert site_slug('A2 · Back up every machine') == 'a2-back-up-every-machine'
    assert site_slug('The full suite: `pixi run ladder all --sim`') == \
        'the-full-suite-pixi-run-ladder-all-sim'
