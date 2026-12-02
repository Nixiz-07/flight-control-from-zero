"""Build the course into one self-contained page.

    python3 build.py        -> index.html
    python3 build.py --ui   -> index_ui.html (adds the hidden component showcases #ui, #uitex, ...)

Every chapter is a click-paced film tour: engine src/film.js (+ stage3d.js, stage2d.js), one spec per chapter in
src/films/cN.js, the course opening in src/films/intro.js. src/c0.js ... c17.js are the older paged chapters kept as the
content source; they are not built. The 3D models and figures load assets/*.gltf.json and assets/img/* by relative URL,
so serve index.html together with assets/ (assets/LICENSES.md lists their licences).
"""
import json, pathlib, re, sys
here = pathlib.Path(__file__).parent
src = here / "src"
public = True   # open-source repo: always the public build
ui_flag = "--ui" in sys.argv
# shared components: ui.js first, then every other src/ui_*.js (sorted) except the showcase pages ui_demo*.js
ui_all = sorted(p.name for p in src.glob("ui_*.js"))
ui_parts = ["ui.js"] + [f for f in ui_all if not f.startswith("ui_demo")]
ui_demo = [f for f in ui_all if f.startswith("ui_demo")] if ui_flag else []
num = lambda p: int(re.sub(r"\D", "", p.stem) or 0)
films = ["films/" + p.name for p in sorted((src / "films").glob("c*.js"), key=num)]   # chapter films, in chapter order
import os
_skip = set(x.strip() for x in os.environ.get("FILM_SKIP", "").split(",") if x.strip())   # e.g. FILM_SKIP=c2 to leave out a film still being written
films = [f for f in films if f[6:-3] not in _skip]
# the course intro (序章, src/films/intro.js) comes after the chapter films: it reads their titles / minutes from K.FILMS
if (src / "films" / "intro.js").exists() and "intro" not in _skip:
    films.append("films/intro.js")


papers = ["papers/" + p.name for p in sorted((src / "papers").glob("*.js"))]

def order():
    """script order: toolkit, 3D viewer + film stages, shared components, film engine, chapter films, papers, (showcases), shell router"""
    return ["kit.js", "d3.js", "stage3d.js", "stage2d.js"] + ui_parts + ["film.js"] + films + ["papers.js"] + papers + ui_demo + ["app.js"]


def build_html(extra_head=""):
    js = ("window.FC_PUBLIC = true;\n" if public else "") + "\n".join((src / f).read_text(encoding="utf-8") for f in order())
    return extra_head + (src / "shell.html").read_text(encoding="utf-8").replace("<!--SCRIPTS-->", "<script>\n" + js + "\n</script>")


def assets_map():
    files = sorted((here / "assets").glob("*.gltf.json")) + [here / "assets" / "LICENSES.md"] + sorted((here / "assets" / "img").rglob("*"))
    return {str(p.relative_to(here)): str(p.relative_to(here)) for p in files if p.is_file()}


if __name__ == "__main__":
    html = build_html()
    out = here / ("index_ui.html" if ui_demo else "index.html")
    out.parent.mkdir(exist_ok=True)
    # standalone page (GitHub Pages / local server): add the document skeleton the artifact host would otherwise supply
    head = ('<!doctype html>\n<html lang="zh-CN">\n<head>\n<meta charset="utf-8">\n'
            '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n')
    html = head + html + "\n"
    out.write_text(html, encoding="utf-8")
    print(out, len(html.encode("utf-8")), "bytes;", "films:", ", ".join(films))
    am = assets_map()
    print("assets files map (publish next to the page):", json.dumps(am, ensure_ascii=False))
    print("assets total", round(sum((here / v).stat().st_size for v in am.values()) / 1e6, 3), "MB; page + assets",
          round((len(html.encode('utf-8')) + sum((here / v).stat().st_size for v in am.values())) / 1e6, 3), "MB")
