"""Render canonical Mermaid blocks to offline SVGs and check documentation links.

Requires the optional ui-test dependency and a browser, not a runtime vision
dependency. Supply a local Mermaid 11 browser bundle with --mermaid-js. No
JavaScript or browser is needed to read the generated SVG documentation.
"""

import argparse
from html import unescape
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET


DIAGRAM = re.compile(r"<!-- diagram: ([a-z0-9-]+) -->\s*```mermaid\s*\n(.*?)\n```", re.S)


def check_links(root, documents):
    checked = 0
    for document in documents:
        text = document.read_text(encoding="utf-8")
        # Ignore code blocks: example paths are not documentation hyperlinks.
        text = re.sub(r"```.*?```", "", text, flags=re.S)
        for target in re.findall(r"!?\[[^\]]*\]\(([^)]+)\)", text):
            target = unescape(target.split("#", 1)[0].split("?", 1)[0])
            if not target or re.match(r"[a-z]+:", target):
                continue
            if not (document.parent / target).exists():
                raise ValueError(f"Broken local link in {document.relative_to(root)}: {target}")
            checked += 1
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--mermaid-js", type=Path, help="Local Mermaid 11 UMD browser bundle")
    parser.add_argument("--browser-executable", help="Optional system Chrome/Chromium executable")
    parser.add_argument("--check-only", action="store_true", help="Validate source, existing SVGs and local links without a browser")
    parser.add_argument("--report", type=Path, help="Optional JSON validation report")
    parser.add_argument("--document", type=Path, action="append", help="Render/check a specific document relative to --root; repeat to replace the default document set")
    args = parser.parse_args()
    root = args.root.resolve()
    documents = ([root / path for path in args.document] if args.document else
                 [root / "docs/visual-guide.md", root / "docs/calibration-integration.md",
                  root / "docs/angular-velocity.md", root / "docs/single-ball-tracking.md",
                  root / "docs/photo-calibration-estimates.md"])
    diagrams = []
    names = set()
    for doc in documents:
        text = doc.read_text(encoding="utf-8")
        for slug, source in DIAGRAM.findall(text):
            if slug in names:
                raise ValueError(f"Duplicate diagram ID: {slug}")
            if "accTitle:" not in source or "accDescr:" not in source:
                raise ValueError(f"Missing accessible description: {slug}")
            names.add(slug)
            diagrams.append((slug, source))
    if not diagrams:
        raise ValueError("No canonical diagrams found")
    output = root / "docs/diagrams"
    output.mkdir(parents=True, exist_ok=True)
    if not args.check_only:
        if args.mermaid_js is None or not args.mermaid_js.is_file():
            parser.error("Supply a local --mermaid-js bundle, or use --check-only")
        from playwright.sync_api import sync_playwright
        with sync_playwright() as playwright:
            launch = {"headless": True, "args": ["--no-sandbox"]}
            if args.browser_executable:
                launch["executable_path"] = args.browser_executable
            browser = playwright.chromium.launch(**launch)
            try:
                page = browser.new_page(viewport={"width": 1500, "height": 1000})
                page.set_content("<!doctype html><html><head><meta charset='utf-8'></head><body></body></html>")
                page.add_script_tag(path=str(args.mermaid_js.resolve()))
                for slug, source in diagrams:
                    svg = page.evaluate("""async ({slug, source}) => {
                        mermaid.initialize({startOnLoad: false, securityLevel: 'strict',
                          deterministicIds: true, deterministicIDSeed: slug,
                          theme: 'default', fontFamily: 'Arial, sans-serif', htmlLabels: false,
                          flowchart: {htmlLabels: false, useMaxWidth: false, curve: 'linear'},
                          sequence: {useMaxWidth: false}});
                        const result = await mermaid.render('doc-' + slug, source);
                        const wrapper = document.createElement('div');
                        wrapper.innerHTML = result.svg;
                        return new XMLSerializer().serializeToString(wrapper.querySelector('svg'));
                    }""", {"slug": slug, "source": source})
                    (output / f"{slug}.svg").write_text(svg + "\n", encoding="utf-8")
                    print(f"Rendered {slug}", flush=True)
            finally:
                browser.close()
    sizes = {}
    for slug, _ in diagrams:
        svg_path = output / f"{slug}.svg"
        tree = ET.parse(svg_path)
        element = tree.getroot()
        ns = {"s": "http://www.w3.org/2000/svg"}
        if element.find("s:title", ns) is None or element.find("s:desc", ns) is None:
            raise ValueError(f"Missing accessible SVG metadata: {slug}")
        sizes[slug] = element.get("viewBox")
    links = check_links(root, [root / "README.md", root / "docs/system-walkthrough.md", root / "docs/capture-and-calibration.md", *documents])
    report = {"diagrams": len(diagrams), "svg_accessibility": "passed", "view_boxes": sizes,
              "checked_local_links": links, "source_documents": [str(p.relative_to(root)) for p in documents],
              "scope": "Diagram parsing/rendering, SVG metadata and local link existence; no model accuracy or motor checks"}
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
