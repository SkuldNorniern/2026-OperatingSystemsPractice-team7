# Common tasks. Options go through ARGS as --name value flags, e.g.
#   make demo ARGS="--target-ids 8,19,29 --no-record"
#   make sim ARGS="--world studio_glass --seed 2 --set perimeter_weight=1"
#   make eval ARGS="--targets ~/team7_run/targets.csv --truth truth.csv --tol 0.25"
ARGS ?=

.PHONY: help build test ws demo sim eval markers clean

help:
	@echo "make build    Rust crates, release"
	@echo "make test     Rust crate tests"
	@echo "make ws       ROS workspace (host_ws/scripts/prep.sh; ARGS=\"--deps\" also installs dependencies)"
	@echo "make demo     live run on the robot (host_ws/scripts/run_demo.sh ARGS)"
	@echo "make sim      one closed-loop run in tb4_sim (ARGS: --world --seed --seconds --set name=value)"
	@echo "make eval     score targets.csv against measured positions (ARGS: --targets --truth [--tol])"
	@echo "make markers  printable marker sheet, markers/aruco_original_sheet.pdf"
	@echo "make clean    cargo clean"

build:
	cargo build --release

test:
	cargo test

ws:
	bash host_ws/scripts/prep.sh $(ARGS)

demo:
	bash host_ws/scripts/run_demo.sh $(ARGS)

sim:
	cargo run --release -p tb4_sim --example run -- $(ARGS)

eval:
	cargo run --release -q -p tb4_markers --example eval_targets -- $(ARGS)

markers:
	mkdir -p markers
	python3 host_ws/tools/make_markers.py markers/aruco_original_sheet.pdf $(ARGS)

clean:
	cargo clean
