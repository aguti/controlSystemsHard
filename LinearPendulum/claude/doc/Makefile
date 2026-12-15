all: main.pdf

figs:
	cd .. && python3 doc/figs/make_figs.py

main.pdf: main.tex capitulos/*.tex figs/*.pdf
	pdflatex -interaction=nonstopmode main.tex
	pdflatex -interaction=nonstopmode main.tex

clean:
	rm -f *.aux capitulos/*.aux *.log *.toc *.out *.lof *.lot

.PHONY: all figs clean
