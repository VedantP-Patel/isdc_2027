SHELL := /bin/bash

.PHONY: help build test test-cpp test-py test-gcs

help:
	@echo "ISDC 2027 Workspace Targets:"
	@echo "  make build     - Configure & build C++ companion + helper tools"
	@echo "  make test      - Run C++ ctest suite (+ Python exporter tests if cv2 present)"
	@echo "  make test-cpp  - Build and run C++ companion & tools ctest suite"
	@echo "  make test-py   - Run pytest on gcs/exporter/test_exporter.py"
	@echo "  make test-gcs  - Run Rust cargo test --workspace"

build:
	cmake -S $(CURDIR) -B $(CURDIR)/build -DCMAKE_BUILD_TYPE=Release
	cmake --build $(CURDIR)/build -j$$(nproc)

test-cpp: build
	ctest --test-dir $(CURDIR)/build --output-on-failure

test-py:
	python3 -m pytest $(CURDIR)/gcs/exporter/test_exporter.py -v

test-gcs:
	cargo test --manifest-path $(CURDIR)/gcs/Cargo.toml --workspace

test: test-cpp
