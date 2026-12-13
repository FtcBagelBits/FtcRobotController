#!/usr/bin/env python3
"""Build the printable drive-team PDFs in docs/drive-team/print/ from the Markdown pages.
Usage: python3 tools/build-drive-team-pdfs.py
Add --packet to write the bookmarked event packet in the repository root.
Needs: pip install markdown playwright pypdf reportlab && python3 -m playwright install chromium
Edit the Markdown, not the PDFs. Redraw pictures first with tools/draw-drive-team-figures.py."""
import argparse
import os
import pathlib
import re
import markdown
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(__file__).resolve().parent.parent
# Footer build id comes from the code, so a reprint can't show an old build.
BUILD = re.search(r'BUILD = "([^"]+)"', (ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pollen/PollenConfig.java')
                  .read_text()).group(1)
PAGES = ROOT / 'docs' / 'drive-team'
OUT = PAGES / 'print'
# Duplex order. Counts also guard the page references in event-index.md.
PACKET = [
    ('event-index', 1), ('pit-sheet', 1),
    ('8-beta-primary-angled', 2), ('9-beta-secondary-angled', 2),
    ('3-teleop', 2), ('coach-strategy', 2),
    ('11-beta-pickups', 2), ('12-beta-roles', 1), ('13-pit-tests', 1),
    ('6-primary-garden', 2), ('7-secondary-flower', 2),
    ('1-shoot-and-park', 2), ('2-supporting-shooter', 2),
    ('fallback-timed-autos', 1), ('fallback-park-only', 1),
    ('4-hive-practice', 2), ('5-hive-benchmark', 1), ('10-shot-practice', 1),
    ('baseline', 1), ('match-record', 1),
]
SHEETS = [name for name, _ in PACKET if name != 'pit-sheet']

CSS = """
@page { size: Letter; margin: 0.45in 0.55in; }
body { margin: 0; font-family: -apple-system, 'Helvetica Neue', Arial, sans-serif; font-size: 11pt; line-height: 1.3; color: #111; }
h1 { font-size: 20pt; margin: 0 0 4pt; border-bottom: 3px solid #1f6fb2; padding-bottom: 3pt; }
h2 { font-size: 13.5pt; margin: 8pt 0 3pt; color: #1f4f80; break-after: avoid; }
p { margin: 4pt 0; }
ul { margin: 3pt 0 3pt 0; padding-left: 18pt; }
li { margin: 1.5pt 0; }
table { border-collapse: collapse; width: 100%; margin: 3pt 0 5pt; font-size: 10pt; break-inside: avoid; }
th, td { border: 1px solid #999; padding: 2pt 5pt; text-align: left; vertical-align: top; }
th { background: #e9eef5; }
.side td:first-child { white-space: nowrap; }
code { font-family: Menlo, Consolas, monospace; font-size: 9.5pt; background: #f1f1f1; padding: 0 2pt; border-radius: 2px; }
img { display: block; margin: 4pt auto; break-inside: avoid; }
/* Pictures sit beside the text they explain, so a guide fits on one sheet (front and back). */
/* Picture beside its text (div.side), and a page break between front and back, so each main
   guide prints on one sheet. */
.side { display: grid; grid-template-columns: 3.35in 1fr; gap: 14pt; align-items: start; margin: 4pt 0; }
.side img { width: 100%; margin: 0; }
.side.buttons { grid-template-columns: 3.6in 1fr; }
.page-break { break-after: page; }
img[src*="controller"] { width: 5.65in; }
a { color: inherit; text-decoration: none; }
.footer { margin-top: 6pt; font-size: 8pt; color: #666; border-top: 1px solid #ccc; padding-top: 2pt; }
"""


def html_for(name):
    text = (PAGES / f'{name}.md').read_text()
    body = markdown.markdown(text, extensions=['tables', 'md_in_html'])
    base = PAGES.as_uri() + '/'
    css = CSS
    if name in ('3-teleop', '4-hive-practice', '5-hive-benchmark', '10-shot-practice'):
        css += 'body { font-size: 10pt; line-height: 1.2; }'
    if name in ('3-teleop', '4-hive-practice'):
        css += 'table { font-size: 9.5pt; } th, td { padding: 1.5pt 4pt; }'
    if name in ('6-primary-garden', '7-secondary-flower', 'coach-strategy', '8-beta-primary-angled', '9-beta-secondary-angled'):
        css += ('body { font-size: 9.6pt; line-height: 1.18; } table { font-size: 8.8pt; margin: 2pt 0 3pt; }'
                ' th, td { padding: 1pt 3.5pt; } h2 { margin: 5pt 0 2pt; } p { margin: 3pt 0; }')
    if name in ('6-primary-garden', '7-secondary-flower', '8-beta-primary-angled', '9-beta-secondary-angled'):
        css += '.side { grid-template-columns: 2.75in 1fr; gap: 10pt; }'
    if name == 'baseline':
        css += ('body { font-size: 10pt; line-height: 1.2; } table { font-size: 9pt; }'
                ' tbody td { height: 16pt; } li { margin-bottom: 3pt; }')
    if name == 'match-record':
        css += ('body { font-size: 10pt; } table { font-size: 9pt; } tbody td { height: 24pt; }'
                ' th:first-child { width: 0.2in; } th { vertical-align: bottom; }')
    if name == 'coach-strategy':
        css += ('body { font-size: 10.5pt; line-height: 1.23; } table { font-size: 9.6pt; margin: 4pt 0; }'
                ' th, td { padding: 2pt 4pt; } h2 { margin-top: 8pt; }'
                ' body > table td:first-child { min-width: 0.95in; }')
    if name == '4-hive-practice':
        css += 'th:first-child { width: 1.55in; } .side { grid-template-columns: 2.7in 1fr; }'
    if name in ('11-beta-pickups', '12-beta-roles', '13-pit-tests'):
        css += 'body { font-size: 10.5pt; line-height: 1.26; } td:first-child { width: 21%; }'
    if name == '11-beta-pickups':
        css += 'body { font-size: 10.5pt; line-height: 1.32; } table { font-size: 10pt; }'
    if name in ('8-beta-primary-angled', '9-beta-secondary-angled'):
        css += 'body { font-size: 10pt; } table { font-size: 9.2pt; }'
    if name == '3-teleop':
        css += 'td:first-child { min-width: 1in; }'
    if name == 'event-index':
        css += ('h1 { font-size: 24pt; } body { font-size: 10.5pt; } td, th { padding: 4pt 5pt; }'
                ' tbody tr:nth-child(even) { background: #f1f5f8; } td:first-child { white-space: nowrap; }')
    return (f'<!DOCTYPE html><html><head><meta charset="utf-8"><base href="{base}"><style>{css}</style></head>'
            f'<body>{body}<div class="footer">Team 31452 drive team guide - build {BUILD} - '
            f'source: docs/drive-team/{name}.md</div></body></html>')


def packet():
    from pypdf import PdfReader, PdfWriter, Transformation
    from pypdf.generic import RectangleObject

    from io import BytesIO
    from reportlab.pdfgen.canvas import Canvas

    writer = PdfWriter()
    writer.add_metadata({'/Title': 'FTC 31452 | Meet 3 field manual | ' + BUILD})
    for name, count in PACKET:
        reader = PdfReader(OUT / (name + '.pdf'))
        if len(reader.pages) != count:
            raise ValueError(f'{name} has {len(reader.pages)} pages, expected {count}. Check the layout.')
        start = len(writer.pages)
        if name == 'pit-sheet':
            title = 'Partner map'
            page = reader.pages[0]
            # Rotate the graphic onto portrait stock for consistent duplex orientation.
            page.add_transformation(Transformation().rotate(90).translate(tx=612))
            page.mediabox = page.cropbox = RectangleObject([0, 0, 612, 792])
            writer.add_page(page)
        else:
            title = (PAGES / (name + '.md')).read_text().splitlines()[0].lstrip('# ')
            writer.append(reader, import_outline=False, excluded_fields=['/Annots'])
        writer.add_outline_item(title, start)
        if name == '11-beta-pickups':
            writer.add_outline_item('Beta Primary - Side Flower', start + 1)
    # Keep page numbers on the same edge even on the sideways partner map.
    for i, page in enumerate(writer.pages, 1):
        stamp = BytesIO()
        pen = Canvas(stamp, pagesize=(612, 792))
        pen.setFont('Helvetica-Bold', 8)
        pen.setFillColorRGB(.12, .27, .41)
        pen.drawRightString(572, 23, f'31452    /    {BUILD}       {i:02d}  of  {len(writer.pages)}')
        pen.save()
        page.merge_page(PdfReader(stamp).pages[0])
    path = ROOT / f'31452-meet-3-manuals-{BUILD.split("-")[-1]}.pdf'
    writer.write(path)
    print(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--packet', action='store_true', help='also create the combined Letter PDF')
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    with sync_playwright() as p:
        browser = p.chromium.launch(executable_path=os.getenv('FTC_PRINT_CHROMIUM'))
        page = browser.new_page()
        page.emulate_media(media='print')
        for name in SHEETS:
            tmp = PAGES / f'.{name}.html'  # beside the page so relative image paths resolve
            tmp.write_text(html_for(name))
            try:
                page.goto(tmp.as_uri())
                page.wait_for_load_state('load')
                if not page.evaluate('Array.from(document.images).every(i => i.complete && i.naturalWidth > 0)'):
                    raise RuntimeError(f'Missing image on {name}')
                page.pdf(path=str(OUT / f'{name}.pdf'), format='Letter', print_background=True, prefer_css_page_size=True)
            finally:
                tmp.unlink()
        pit = (ROOT / 'docs' / 'POLLEN_PIT_SHEET.svg').as_uri()
        page.goto(PAGES.as_uri() + '/README.md')
        page.set_content('<!DOCTYPE html><html><head><style>@page { size: Letter landscape; margin: 0.25in; }'
                         'body { margin: 0; } img { display: block; margin: 0 auto; max-width: 100%; max-height: 7.9in; }</style></head>'
                         f'<body><img src="{pit}"></body></html>')
        if not page.evaluate('document.images[0].naturalWidth > 0'):
            raise RuntimeError('Missing partner diagram')
        page.pdf(path=str(OUT / 'pit-sheet.pdf'), print_background=True, prefer_css_page_size=True)
        browser.close()
    if args.packet:
        packet()
    for f in sorted(OUT.glob('*.pdf')):
        print(f.relative_to(ROOT), f.stat().st_size // 1024, 'KB')


if __name__ == '__main__':
    main()
