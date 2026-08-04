# Build the BDShot STM32H562 user manual.
#
#   make          -> manual.pdf
#   make clean    -> remove LaTeX aux files, keep the PDF
#   make distclean-> remove everything generated, including the PDF
#
# Requires a TeX Live installation with latexmk. On Debian/Ubuntu:
#   sudo apt install texlive-latex-recommended texlive-latex-extra \
#                    texlive-fonts-recommended latexmk

DOC := manual

.PHONY: all clean distclean view

all: $(DOC).pdf

# latexmk reruns pdflatex as many times as the cross-references need.
$(DOC).pdf: $(DOC).tex preamble.tex
	latexmk -pdf -interaction=nonstopmode -halt-on-error $(DOC).tex

clean:
	latexmk -c $(DOC).tex 2>/dev/null || true
	rm -f $(DOC).aux $(DOC).fdb_latexmk $(DOC).fls $(DOC).log \
	      $(DOC).out $(DOC).toc

distclean: clean
	rm -f $(DOC).pdf

view: $(DOC).pdf
	xdg-open $(DOC).pdf
