SHELL := /bin/bash

.PHONY: help test test-py test-gcs

help:
	@echo "ISDC 2027 Workspace Targets:"
	@echo "  make test      - Run Python companion + exporter tests"
	@echo "  make test-py   - Run pytest on tests/test_rpi_camera_backend.py & gcs/exporter/test_exporter.py"
	@echo "  make test-gcs  - Run Rust cargo test --workspace via Windows toolchain"

test-py:
	python3 -m pytest $(CURDIR)/tests/test_rpi_camera_backend.py $(CURDIR)/gcs/exporter/test_exporter.py -v

test-gcs:
	cd "/mnt/c/D Folder/Projects/isdc_2027_win/gcs" && /mnt/c/Windows/System32/cmd.exe /c "cargo test --workspace" < /dev/null

test: test-py
