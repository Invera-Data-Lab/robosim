# PeraBots RoboSim - short commands. Run from robosim/ (or: make -C robosim <target>).
# xmake always gets -P . so it builds THIS project, never the repo's root workspace (that one rebuilds the ESP32 firmware).

ROBOT  ?= design5l
MODE   ?= release
BIN    := build/macosx/arm64/$(MODE)/robosim
SHOT   ?= /tmp/robosim.png
XMAKE  := xmake
UV_CAD := uv run -q --python 3.12 --with numpy --with manifold3d --with matplotlib python

.PHONY: help build run debug check check-js export shot modelcheck diag-test sync clean distclean robots

help:            ## list the commands
	@grep -E '^[a-z-]+:.*##' $(MAKEFILE_LIST) | awk -F':.*## ' '{printf "  make %-10s %s\n", $$1, $$2}'
	@echo "  variables: ROBOT=$(ROBOT) MODE=$(MODE) SHOT=$(SHOT)"

build:           ## configure + build the app (MODE=release|debug)
	$(XMAKE) f -P . -m $(MODE) -y >/dev/null
	$(XMAKE) -P . -y robosim

run: build       ## build and open the app with robots/$(ROBOT)
	./$(BIN) --robot robots/$(ROBOT)

debug:           ## debug build + run
	$(MAKE) run MODE=debug

check:           ## engine cross-check (C++); compare with make check-js
	$(XMAKE) f -P . -m release -y >/dev/null
	$(XMAKE) -P . -y engine_check
	$(XMAKE) run -P . engine_check robots/$(ROBOT)

check-js:        ## the same scenarios on the JS engine (cad/sim/sim_engine.js)
	node tests/engine_check.js

export:          ## re-export robots/design5l from the CAD (cad/chassis_optimized)
	cd cad/chassis_optimized && $(UV_CAD) export_robot_package.py

shot: build      ## render 150 frames and save a screenshot to SHOT
	./$(BIN) --robot robots/$(ROBOT) --screenshot $(SHOT) --frames 150
	@echo "saved $(SHOT)"

modelcheck: build ## part-collision check of the robot model (all poses), printed
	./$(BIN) --robot robots/$(ROBOT) --check --screenshot $(SHOT) --frames 40

diag-test: build ## PBDP end-to-end: the virtual main + head nodes over UDP, fault injection (opens a window)
	python3 tests/diag_e2e.py

sync:            ## refresh third_party/ + cad/ copies from the perabots project (PERABOTS=<path> if not ../)
	./tools/sync_from_perabots.sh

robots:          ## list the robot packages
	@for d in robots/*/; do [ -f "$$d/robot.json" ] && echo "  $$d"; done; true

clean:           ## remove build outputs
	$(XMAKE) c -P . >/dev/null 2>&1; true

distclean:       ## remove build + xmake config
	rm -rf build .xmake
