# AutoPulse CAN simulator image.
#
# Two stages keep the final image small. The builder carries the full C++
# toolchain and the runtime carries only the compiled binary plus the SocketCAN
# user tools needed for the vcan demo. Pinning the base tags keeps rebuilds
# reproducible across machines.

# Build context for this image is the repository root, because the simulator links
# the steer by wire firmware library. See docker-compose.yml.

FROM debian:bookworm AS build

# Toolchain for a CMake C++ build. build-essential brings g++ and make.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY . .

# Configure and compile with optimisation on. We locate the produced binary with
# find because the CMake target may place it at the build root or under a
# subdirectory. Copying it to a fixed path lets the runtime stage stay simple.
# Tests are disabled in the image build so it does not fetch GoogleTest over the
# network. The test suites run in continuous integration, not in the runtime image.
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-O2" \
        -DAUTOPULSE_BUILD_TESTS=OFF -DSBW_BUILD_TESTS=OFF \
    && cmake --build build --parallel \
    && mkdir -p /out \
    && cp "$(find build -type f -name can_simulator | head -n1)" /out/can_simulator

FROM debian:bookworm-slim AS runtime

# can-utils gives candump for the SocketCAN demo. iproute2 gives ip so an
# operator can bring up a vcan interface. procps gives pgrep for the healthcheck.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        can-utils \
        iproute2 \
        procps \
    && rm -rf /var/lib/apt/lists/*

# Run as an unprivileged account. UDP egress needs no elevated rights.
RUN useradd --system --create-home --uid 10001 autopulse

WORKDIR /app
COPY --from=build /out/can_simulator /app/can_simulator

USER 10001

# The simulator has no HTTP surface, so health means the process is alive and
# therefore still emitting frames. pgrep returns non zero when it is gone.
HEALTHCHECK --interval=10s --timeout=3s --start-period=5s --retries=3 \
    CMD pgrep -x can_simulator > /dev/null || exit 1

ENTRYPOINT ["/app/can_simulator"]
CMD ["--duration", "0", "--output", "udp", "--port", "9000", "--scenario", "drive_cycle"]
