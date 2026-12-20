SHELL := /bin/bash
ROS_DISTRO ?= lyrical
ROS_SETUP := /opt/ros/$(ROS_DISTRO)/setup.bash
WS_DIR := $(CURDIR)/ros2_ws
SEED ?= 42

.PHONY: help build-pi build-sim test test-sim test-ros test-py test-gcs world fmt clean

help:
	@echo "ISDC 2027 Industrial Workspace Targets:"
	@echo "  make build-pi    - Build headless Pi 4B/5 packages (drone_interfaces mars_autonomy)"
	@echo "  make build-sim   - Build full workstation + Gazebo testbed"
	@echo "  make test        - Run ROS 2 GTests + Python exporter/generator checks"
	@echo "  make test-sim    - Run automated headless Gazebo end-to-end mission regression"
	@echo "  make test-ros    - Run colcon test on mars_autonomy"
	@echo "  make test-py     - Run pytest on gcs/exporter + validate world generator"
	@echo "  make test-gcs    - Run Rust cargo test --workspace via Windows toolchain"
	@echo "  make world       - Regenerate 1.5m Minecraft Sproscape SDF & YAML (SEED=$(SEED))"
	@echo "  make fmt         - Check/apply formatting (clang-format if installed)"
	@echo "  make clean       - Remove ros2_ws build/install/log directories"

build-pi:
	cd $(WS_DIR) && source $(ROS_SETUP) && colcon build --packages-select drone_interfaces mars_autonomy

build-sim:
	cd $(WS_DIR) && source $(ROS_SETUP) && colcon build --symlink-install --packages-select drone_interfaces sim_testbed mars_autonomy

test-ros:
	cd $(WS_DIR) && source $(ROS_SETUP) && colcon test --packages-select mars_autonomy && colcon test-result --all --verbose

test-py:
	python3 -m pytest $(CURDIR)/gcs/exporter/test_exporter.py -v
	python3 $(CURDIR)/ros2_ws/src/sim_testbed/scripts/generate_mars_world.py --seed $(SEED) --out-sdf /tmp/isdc_world_check.sdf --out-yaml /tmp/isdc_world_check.yaml
	rm -f /tmp/isdc_world_check.sdf /tmp/isdc_world_check.yaml /tmp/meshes/sproscape_terrain.stl

test-gcs:
	cd "/mnt/c/D Folder/Projects/isdc_2027_win" && /mnt/c/Windows/System32/cmd.exe /c "set \"PATH=C:\toolchains\cargo\bin;C:\msys64\mingw64\bin;%PATH%\" & set \"CARGO_HOME=C:\toolchains\cargo\" & set \"RUSTUP_HOME=C:\toolchains\rustup\" & cargo test --workspace" < /dev/null

test: test-ros test-py

test-sim:
	source $(ROS_SETUP) && source $(WS_DIR)/install/setup.bash && python3 $(CURDIR)/scripts/run_sim_regression.py

world:
	python3 $(WS_DIR)/src/sim_testbed/scripts/generate_mars_world.py --seed $(SEED)

fmt:
	@command -v clang-format >/dev/null && find $(WS_DIR)/src/mars_autonomy -name '*.cpp' -o -name '*.hpp' | xargs clang-format -i || echo "clang-format not installed; skipping C++ format"

clean:
	rm -rf $(WS_DIR)/build $(WS_DIR)/install $(WS_DIR)/log
