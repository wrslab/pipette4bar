"""Build static HTML pages of the project site from docs/*.md (no Jekyll needed, so the anonymized mirror can
serve them as a website under /w/).

  docs/index.md -> docs/index.html, docs/bom.md -> docs/bom.html, ...
  links between the pages (x.md)      -> x.html
  links out of docs/ (../hardware/..) -> REPO_URL/hardware/... (the repository browser; GitHub Pages and the /w/
                                         mirror serve only docs/)
docs/.nojekyll is written too, so GitHub Pages serves the HTML as is.

usage: python tools/build_docs_html.py        (needs: pip install markdown)
After the review, set REPO_URL to the public repository (e.g. https://github.com/<owner>/<repo>/blob/main).
"""
import re
from pathlib import Path
import markdown

REPO_URL = 'https://anonymous.4open.science/r/pipette-ee-69C7'
DOCS = Path(__file__).resolve().parent.parent / 'docs'
PAGES = [('index', 'Overview'), ('bom', 'Bill of materials'), ('assembly', 'Assembly'), ('software', 'Software')]
SITE = 'Single-Motor Pipette End-Effector'
TAGLINE = 'A robot end-effector that operates a standard manual pipette with one motor'

CSS = """
:root { --ink: #1d2733; --muted: #5a6573; --line: #d9dee5; --bg: #ffffff; --soft: #f4f6f9; --accent: #1d4fa0;
        --band: #16324f; --band-ink: #ffffff; --code: #eef1f5; }
@media (prefers-color-scheme: dark) {
  :root { --ink: #e4e8ee; --muted: #a5afbc; --line: #34404e; --bg: #11161c; --soft: #18202a; --accent: #7fb2f0;
          --band: #0d2236; --band-ink: #ffffff; --code: #1c2530; color-scheme: dark; } }
* { box-sizing: border-box; }
body { margin: 0; background: var(--bg); color: var(--ink);
       font: 16px/1.6 -apple-system, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif; }
header { background: var(--band); color: var(--band-ink); }
header .in, nav .in, main { max-width: 960px; margin: 0 auto;
       padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px)); }
header .in { padding-block: 28px 22px; }
header .site { font-size: 1.6rem; font-weight: 650; letter-spacing: .01em; margin: 0; text-wrap: balance; }
header .tag { margin: 4px 0 0; opacity: .85; }
nav { border-bottom: 1px solid var(--line); background: var(--soft); }
nav .in { display: flex; flex-wrap: wrap; gap: 4px 20px; padding-block: 10px; }
nav a { color: var(--muted); text-decoration: none; font-weight: 550; }
nav a.on { color: var(--accent); border-bottom: 2px solid var(--accent); }
main { padding-block: 24px 56px; }
h1 { font-size: 1.7rem; margin: .2em 0 .6em; text-wrap: balance; }
h2 { font-size: 1.3rem; margin: 1.8em 0 .6em; padding-bottom: .25em; border-bottom: 1px solid var(--line); }
p, li { max-width: 72ch; }
a { color: var(--accent); }
img { max-width: 100%; height: auto; border-radius: 4px; }
.row { display: flex; gap: 12px; align-items: flex-start; }
.row figure { margin: 0; min-width: 0; flex-basis: 0; }
.row img { display: block; width: 100%; }
.row figcaption { font-size: .9rem; text-align: center; margin-top: 4px; }
.chap video { display: block; width: 100%; background: #000; border-radius: 4px; }
.chap ol { list-style: none; padding: 0; margin: 8px 0 0; display: flex; flex-wrap: wrap; gap: 6px; }
.chap li { max-width: none; }
.chap button { font: inherit; font-size: .9rem; cursor: pointer; border: 1px solid var(--line); background: var(--soft);
               color: var(--ink); border-radius: 4px; padding: 4px 10px; }
.chap button b { color: var(--accent); margin-right: 2px; }
.chap button span { color: var(--muted); margin-left: 4px; font-variant-numeric: tabular-nums; }
.chap button.on { border-color: var(--accent); background: var(--accent); color: var(--bg); }
.chap button.on b, .chap button.on span { color: var(--bg); }
.tw { overflow-x: auto; margin: 1em 0; }
table { border-collapse: collapse; width: 100%; font-size: .95rem; }
th, td { border: 1px solid var(--line); padding: 6px 10px; text-align: left; vertical-align: top; }
th { background: var(--soft); }
code { background: var(--code); padding: .1em .35em; border-radius: 3px; font-size: .9em;
       font-family: Consolas, "SFMono-Regular", Menlo, monospace; }
pre { background: var(--code); padding: 12px 14px; border-radius: 4px; overflow-x: auto; }
pre code { background: none; padding: 0; }
footer { border-top: 1px solid var(--line); color: var(--muted); font-size: .85rem; }
footer .in { max-width: 960px; margin: 0 auto; padding: 14px max(16px, env(safe-area-inset-right, 0px)) 24px
       max(16px, env(safe-area-inset-left, 0px)); }
"""


JS = '''<script>
/* chapter players: the mirror server cannot serve parts of a file, so a video cannot be seeked there; each chapter is
   its own short file instead. Click a chapter to play it; at the end of one the next one starts. */
document.querySelectorAll('.chap').forEach(function (box) {
  var v = box.querySelector('video'), bs = box.querySelectorAll('button'), cur = 0;
  function go(i, play) {
    cur = i; bs.forEach(function (b, k) { b.classList.toggle('on', k === i); });
    v.poster = bs[i].dataset.poster; v.src = bs[i].dataset.src; v.load();
    if (play) { var p = v.play(); if (p && p.catch) p.catch(function () {}); }
  }
  bs.forEach(function (b, k) { b.addEventListener('click', function () { go(k, true); }); });
  v.addEventListener('ended', function () { if (cur + 1 < bs.length) go(cur + 1, true); });
  bs[0].classList.add('on');
});
</script>
'''

def fix_links(html):
    def rep(m):
        attr, url = m.group(1), m.group(2)
        if re.match(r'^[a-z]+:', url) or url.startswith('#'):
            return m.group(0)
        if url.startswith('../'):                              # outside docs/: the repository browser
            url = REPO_URL + '/' + url[3:]
        elif url.endswith('.md') or '.md#' in url:             # another page of the site
            url = url.replace('.md', '.html', 1)
        return f'{attr}="{url}"'
    return re.sub(r'(href|src)="([^"]*)"', rep, html)


def page(name, title, body):
    nav = ''.join(f'<a href="{n}.html"{" class=on" if n == name else ""}>{t}</a>' for n, t in PAGES)
    body = re.sub(r'<table>', '<div class="tw"><table>', body).replace('</table>', '</table></div>')
    head_title = SITE if name == 'index' else f'{title} · {SITE}'
    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>{head_title}</title>
<style>{CSS}</style>
</head>
<body>
<header><div class="in"><p class="site">{SITE}</p><p class="tag">{TAGLINE}</p></div></header>
<nav><div class="in">{nav}<a href="{REPO_URL}/">Files</a></div></nav>
<main>
{body}
</main>
<footer><div class="in">Static page built from docs/{name}.md by tools/build_docs_html.py. Code: MIT license; see the
repository for the hardware files.</div></footer>
{JS}
</body>
</html>
"""


def main():
    md = markdown.Markdown(extensions=['tables', 'fenced_code'])
    for name, title in PAGES:
        src = (DOCS / f'{name}.md').read_text(encoding='utf-8')
        body = fix_links(md.reset().convert(src))
        if name == 'index':                                    # the header band already shows the title and tagline
            body = re.sub(r'^\s*<h1>.*?</h1>\s*<p>.*?</p>\s*', '', body, count=1, flags=re.S)
        (DOCS / f'{name}.html').write_text(page(name, title, body), encoding='utf-8', newline='\n')
        print('wrote', f'docs/{name}.html')
    (DOCS / '.nojekyll').write_text('', encoding='utf-8')


if __name__ == '__main__':
    main()
