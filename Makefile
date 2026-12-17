SHELL := /bin/bash

ROS_SETUP ?= install/setup.bash

.PHONY: help build test test-result clean shell

help:
	@printf "%s\n" \
		"Targets:" \
		"  make build        - colcon build (whole workspace)" \
		"  make test         - colcon test" \
		"  make test-result  - colcon test-result --all" \
		"  make shell        - open a sourced subshell" \
		"  make clean        - remove build artifacts"

build:
	colcon build

test:
	colcon test

test-result:
	colcon test-result --all

shell:
	@bash -lc "source $(ROS_SETUP) && exec $$SHELL -i"

clean:
	rm -rf build/ install/ log/
