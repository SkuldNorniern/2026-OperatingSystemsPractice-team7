# Common tasks. Options go through ARGS as --name value flags, e.g.
#   make build
#   make run ARGS="--target-ids 8,19,29"
#   make run ARGS="--replay ~/team7_runs/<run>/rosbag_0"
#   make sim ARGS="--world studio_glass --seed 2 --set perimeter_weight=1"
#   make sim-gui ARGS="--world lab_plus --seed 1 --speed 4x"
#   make eval ARGS="--targets ~/team7_run/targets.csv --truth truth.csv --tol 0.25"
ARGS ?=
# make run / make stock build first (~14 s when nothing changed); NOBUILD=1 skips it
NOBUILD ?=
PREP = $(if $(NOBUILD),@echo "[*] NOBUILD set: not building",bash host_ws/scripts/prep.sh)

.PHONY: help build crates test run stock timesync timesync-status sim sim-gui eval markers clean

help:
	@echo "make build    ROS workspace with the team7 nodes (host_ws/scripts/prep.sh; ARGS=\"--deps\" installs dependencies first)"
	@echo "make run      build, then the team7 run on the robot, or a replay with ARGS=\"--replay BAG_DIR\" (NOBUILD=1 skips the build)"
	@echo "make stock    the same run on the stock stack (Nav2, slam_toolbox)"
	@echo "make timesync         clock sync laptop -> Pi -> Create3 and ROS domain (Reference/tb4_timesync/tb4_push_timesync.sh)"
	@echo "make timesync-status  only check the Pi and Create3 clocks"
	@echo "make crates   Rust crates only, release"
	@echo "make test     Rust crate tests"
	@echo "make sim      one closed-loop run in tb4_sim (ARGS: --world --seed --seconds --set name=value)"
	@echo "make sim-gui  the same in a window (ARGS: --world --seed --set name=value --speed 1x|4x|16x|max --paused --exit-after S)"
	@echo "make eval     score targets.csv against measured positions (ARGS: --targets --truth [--tol])"
	@echo "make markers  printable marker sheet, markers/aruco_original_sheet.pdf"
	@echo "make clean    cargo clean"
	@echo "run options (ARGS): --target-ids, --explorer, --nav, --no-record, --no-prepare, ... see run_demo.sh --help"

build:
	bash host_ws/scripts/prep.sh $(ARGS)

run:
	$(PREP)
	bash host_ws/scripts/run_demo.sh $(ARGS)

stock:
	$(PREP)
	bash host_ws/scripts/run_demo.sh --stock $(ARGS)

timesync:
	bash Reference/tb4_timesync/tb4_push_timesync.sh $(ARGS)

timesync-status:
	bash Reference/tb4_timesync/tb4_push_timesync.sh status

crates:
	cargo build --release

test:
	cargo test

sim:
	cargo run --release -p tb4_sim --example run -- $(ARGS)

sim-gui:
	cargo run --release -p tb4_viewer -- $(ARGS)

eval:
	cargo run --release -q -p tb4_markers --example eval_targets -- $(ARGS)

markers:
	mkdir -p markers
	python3 host_ws/tools/make_markers.py markers/aruco_original_sheet.pdf $(ARGS)

clean:
	cargo clean
