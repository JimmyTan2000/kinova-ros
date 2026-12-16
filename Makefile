SHELL := /bin/bash

ROS_SETUP ?= install/setup.bash

.PHONY: help build build-api test test-result clean shell api api-8081

help:
	@printf "%s\n" \
		"Targets:" \
		"  make build        - colcon build (whole workspace)" \
		"  make build-api    - colcon build --packages-select api" \
		"  make api          - build api package and run api_server" \
		"  make api-8081     - run api_server on 0.0.0.0:8081" \
		"  make test         - colcon test" \
		"  make test-result  - colcon test-result --all" \
		"  make shell        - open a sourced subshell" \
		"  make clean        - remove build artifacts"

build:
	colcon build

build-api:
	colcon build --packages-select api

build-api:
	colcon build --packages-select robot_events_bridge

api: build-api
	@bash -lc "source $(ROS_SETUP) && ros2 run api api_server"

api-8081: build-api
	@bash -lc "source $(ROS_SETUP) && ros2 run api api_server --ros-args -p host:=0.0.0.0 -p port:=8081"

test:
	colcon test

test-result:
	colcon test-result --all

shell:
	@bash -lc "source $(ROS_SETUP) && exec $$SHELL -i"

clean:
	rm -rf build/ install/ log/
