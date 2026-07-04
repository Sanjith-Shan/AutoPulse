# AutoPulse developer Makefile.
#
# Run make help for the list of targets. Comments explain why a target exists,
# not how make works.

UNAME_S := $(shell uname -s)

# The vcan interface name for the SocketCAN demo. Override it on the command line
# if vcan0 is taken.
VCAN ?= vcan0

.PHONY: help build sim gateway backend dashboard test bench docker k8s clean vcan

# help is the default so a bare make prints guidance instead of building blindly.
help:
	@echo "AutoPulse make targets"
	@echo "  build      build the simulator, the gateway, and the dashboard"
	@echo "  sim        build the C++ simulator with CMake"
	@echo "  gateway    build the Go gateway binary"
	@echo "  backend    install the Python backend dependencies"
	@echo "  dashboard  install and build the dashboard bundle"
	@echo "  test       run the C++, Python, and Go test suites"
	@echo "  bench      run the benchmark harness and write bench results"
	@echo "  docker     build every container image with docker compose"
	@echo "  k8s        apply the illustrative Kubernetes manifests"
	@echo "  vcan       bring up a Linux virtual CAN interface for the demo"
	@echo "  clean      remove build artifacts"

build: sim gateway dashboard

sim:
	@echo "building the simulator"
	cmake -S simulator -B simulator/build -DCMAKE_BUILD_TYPE=Release
	cmake --build simulator/build --parallel

gateway:
	@echo "building the gateway"
	cd gateway && go build -trimpath -ldflags "-s -w" -o build/gateway .

backend:
	@echo "installing backend dependencies"
	python3 -m pip install -r backend/requirements.txt

dashboard:
	@echo "building the dashboard"
	cd dashboard && npm ci && npm run build

test:
	@echo "running the simulator tests"
	cmake -S simulator -B simulator/build -DCMAKE_BUILD_TYPE=Debug
	cmake --build simulator/build --parallel
	ctest --test-dir simulator/build --output-on-failure
	@echo "running the Python tests"
	pytest -q
	@echo "running the gateway tests"
	cd gateway && go test -race ./...

bench:
	@echo "running the benchmarks"
	bash bench/run_all.sh

docker:
	@echo "building all images"
	docker compose build

k8s:
	@echo "applying the Kubernetes manifests"
	kubectl apply -k k8s

# vcan only exists on Linux. On anything else we print a clear note rather than
# failing, because macOS has no SocketCAN.
vcan:
ifeq ($(UNAME_S),Linux)
	@echo "bringing up $(VCAN)"
	sudo modprobe vcan
	sudo ip link add dev $(VCAN) type vcan
	sudo ip link set up $(VCAN)
	@echo "watch traffic with"
	@echo "  candump $(VCAN)"
else
	@echo "SocketCAN and vcan are Linux only, so there is nothing to bring up on $(UNAME_S)."
	@echo "Use the UDP path instead. The simulator can emit UDP frames on port 9000."
endif

clean:
	@echo "removing build artifacts"
	rm -rf simulator/build build gateway/build dashboard/dist
	rm -f bench/bench_gateway bench/results.md
	find . -type d -name __pycache__ -prune -exec rm -rf {} +
