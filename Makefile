# Development workflow adapted from MuJoCo Menagerie; see UPSTREAM.md.
.PHONY: help install check test all

help:
	@echo "make install     Install native Python development dependencies"
	@echo "make check       Check native family layout, XML style, and Lumo derivation"
	@echo "make test        Load, step, and copy native models and scenes"
	@echo "make all         Run native acceptance checks (also run in CI)"

install:
	uv sync --locked --extra dev

check:
	uv run --locked --extra dev python -m unittest discover -s test -p '*_dir_test.py'
	uv run --locked --extra dev python scripts/build-lumo-mjlab.py --check
	uv run --locked --extra dev python scripts/build-lumo-urdf.py --check

test:
	uv run --locked --extra dev python -m unittest discover -s test -p 'model_test.py'

all: check test
