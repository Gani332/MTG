PYTHON ?= python3
.PHONY: test demo verify
demo:
	$(PYTHON) mtg.py demo

test:
	PYTHONPATH=publication MPLBACKEND=Agg $(PYTHON) -m unittest discover -s tests

verify: demo test
	$(PYTHON) mtg.py example
	$(PYTHON) -m pip check
