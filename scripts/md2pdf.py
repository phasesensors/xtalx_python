# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Renders a Markdown file, such as an app's README.md, as a PDF to hand to
customers, styled much as GitHub shows Markdown.

    python3 scripts/md2pdf.py README.md README.pdf

The Makefile runs it to build the PDFs that ship with the package, so only
the development machine needs what it uses: markdown-it-py, to turn the
Markdown into HTML, and PySide6's QtWebEngine (the PySide6-WebEngine
package, part of a full PySide6 install), whose Chromium engine prints the
HTML.
'''
import argparse
import html
import sys

from markdown_it import MarkdownIt
from PySide6.QtCore import QEvent, QMarginsF, QTimer, QUrl
from PySide6.QtGui import QPageLayout, QPageSize
from PySide6.QtWebEngineCore import QWebEnginePage
from PySide6.QtWidgets import QApplication


PAGE_SIZE    = QPageSize.PageSizeId.Letter
MARGINS_MM   = QMarginsF(20, 18, 20, 18)
TIMEOUT_SECS = 60

CSS = '''
html { font-size: 10.5pt; }
body {
  font-family: -apple-system, "Helvetica Neue", Helvetica, sans-serif;
  line-height: 1.45; color: #1d1d1f; margin: 0;
}
h1 { font-size: 22pt; font-weight: 700; margin: 0 0 6pt;
     padding-bottom: 6pt; border-bottom: 1.5pt solid #0a5cad; }
h2 { font-size: 14.5pt; font-weight: 650; color: #0a5cad;
     margin: 20pt 0 6pt; padding-bottom: 3pt;
     border-bottom: 0.75pt solid #d0d7de; break-after: avoid; }
h3 { font-size: 11.5pt; font-weight: 650; margin: 14pt 0 4pt;
     break-after: avoid; }
p { margin: 0 0 7pt; }
ul, ol { margin: 0 0 8pt; padding-left: 18pt; }
li { margin: 0 0 3pt; }
a { color: #0a5cad; text-decoration: none; }
code {
  font-family: Menlo, "SF Mono", monospace; font-size: 8.8pt;
  background: #f2f4f7; border-radius: 3pt; padding: 0.5pt 3pt;
}
pre {
  background: #f6f8fa; border: 0.75pt solid #e1e4e8; border-radius: 4pt;
  padding: 7pt 9pt; margin: 4pt 0 10pt;
  white-space: pre-wrap; overflow-wrap: anywhere; break-inside: avoid;
}
pre code { background: none; padding: 0; font-size: 8.6pt;
           line-height: 1.4; }
strong { font-weight: 650; }
table { border-collapse: collapse; margin: 4pt 0 10pt; }
th, td { border: 0.75pt solid #d0d7de; padding: 3pt 7pt;
         text-align: left; vertical-align: top; }
th { background: #f6f8fa; font-weight: 650; }
'''


def title_of(tokens):
    '''
    Returns the text of the first heading in the Markdown tokens, or ''.
    '''
    for i, tok in enumerate(tokens):
        if tok.type == 'heading_open' and i + 1 < len(tokens):
            return tokens[i + 1].content
    return ''


def to_html(text):
    '''
    Returns the Markdown text as a complete, styled HTML document, titled
    with its first heading.
    '''
    md     = MarkdownIt('commonmark').enable('table')
    tokens = md.parse(text)
    title  = title_of(tokens)
    body   = md.renderer.render(tokens, md.options, {})
    doc    = ('<!DOCTYPE html>\n<html><head><meta charset="utf-8">'
              '<title>%s</title><style>%s</style></head>\n<body>\n%s'
              '</body></html>\n' % (html.escape(title), CSS, body))
    return doc


def print_pdf(doc, out):
    '''
    Prints the HTML document doc to the PDF file out; returns whether it
    worked.
    '''
    app    = QApplication.instance() or QApplication(['md2pdf'])
    page   = QWebEnginePage()
    layout = QPageLayout(QPageSize(PAGE_SIZE),
                         QPageLayout.Orientation.Portrait, MARGINS_MM,
                         QPageLayout.Unit.Millimeter)
    result = []

    def loaded(ok):
        if ok:
            page.printToPdf(out, layout)
        else:
            app.exit(1)

    def printed(_path, ok):
        result.append(ok)
        app.exit(0)

    page.loadFinished.connect(loaded)
    page.pdfPrintingFinished.connect(printed)
    QTimer.singleShot(TIMEOUT_SECS * 1000, lambda: app.exit(1))
    page.setHtml(doc, QUrl('file:///'))
    app.exec()

    # Destroy the page while the QApplication still exists.
    page.deleteLater()
    QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    return result == [True]


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Renders a Markdown file as a PDF.')
    parser.add_argument('markdown', help='The Markdown file to render.')
    parser.add_argument('pdf', help='The PDF file to write.')
    args = parser.parse_args(argv)

    with open(args.markdown, encoding='utf8') as f:
        doc = to_html(f.read())
    if not print_pdf(doc, args.pdf):
        sys.exit("md2pdf: couldn't print %s to %s"
                 % (args.markdown, args.pdf))
    return 0


if __name__ == '__main__':
    sys.exit(main())
