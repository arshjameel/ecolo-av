"""tools/build_docs.py: where the built pages' links go, on a laptop and on the site."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import build_docs  # noqa: E402

BLOB = 'https://github.com/AAV-2025-2026/ecolo-av/blob/main/'


def test_locally_every_file_is_one_folder_up():
    assert build_docs.site_link('img/graph.svg') == '../img/graph.svg'
    assert build_docs.site_link('../ros/x.py') == '../../ros/x.py'
    assert build_docs.site_link('interfaces.yaml#top') == '../interfaces.yaml#top'


def test_on_the_site_pictures_stay_beside_the_pages():
    assert build_docs.site_link('img/graph.svg', site=True) == '../img/graph.svg'
    assert build_docs.site_link('./img/a/b.png', site=True) == '.././img/a/b.png'


def test_on_the_site_code_goes_to_github():
    assert build_docs.site_link('../ros/x/y.py', site=True) == BLOB + 'ros/x/y.py'
    assert build_docs.site_link('../tools/build_docs.py', site=True) == \
        BLOB + 'tools/build_docs.py'
    assert build_docs.site_link('../firmware/spine/', site=True) == BLOB + 'firmware/spine'
    assert build_docs.site_link('interfaces.yaml', site=True) == BLOB + 'docs/interfaces.yaml'
    assert build_docs.site_link('../README.md#credits', site=True) == \
        BLOB + 'README.md#credits'
    assert build_docs.site_link('../', site=True) == \
        'https://github.com/AAV-2025-2026/ecolo-av'


def test_fix_links_pages_stay_pages_both_ways():
    body = '<a href="status.md#next">s</a><img src="img/a.png"><a href="../ros/x.py">x</a>'
    local = build_docs.fix_links(body)
    site = build_docs.fix_links(body, site=True)
    for out in (local, site):
        assert 'href="status.html#next"' in out
        assert 'src="../img/a.png"' in out
    assert 'href="../../ros/x.py"' in local
    assert f'href="{BLOB}ros/x.py"' in site


def test_fix_links_leaves_web_links_and_anchors():
    body = '<a href="https://example.com/a">a</a><a href="#here">h</a>'
    assert build_docs.fix_links(body, site=True) == body


def test_the_pdf_points_at_its_own_pages_and_github_on_the_site():
    out = build_docs.fix_links('<a href="status.md#next">s</a><a href="../ros/">r</a>',
                               pdf=True, site=True)
    assert 'href="#status--next"' in out
    assert f'href="{BLOB}ros"' in out
