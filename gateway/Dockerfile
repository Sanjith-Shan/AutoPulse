# AutoPulse gateway image.
#
# The gateway is a single static Go binary. We build it with CGO disabled so it
# runs on the distroless static base, which ships no shell and no libc. Because
# that base has no wget or curl, we also compile a tiny health probe binary in
# the builder stage and use it for the container healthcheck.

# Build context for this image is the gateway directory. See docker-compose.yml.

FROM golang:1.26-bookworm AS build

WORKDIR /src

# Copy the module file first so a later source edit does not bust the dependency
# layer. The gateway uses only the standard library, so there is nothing to
# download, but the layout keeps caching correct if a dependency is ever added.
COPY go.mod ./
COPY . .

ENV CGO_ENABLED=0
# trimpath removes local filesystem paths from the binary. The linker flags strip
# the symbol table and DWARF data for a smaller artifact.
RUN go build -trimpath -ldflags "-s -w" -o /out/gateway .

# Build a minimal health probe. It performs one GET against the local health
# endpoint and exits non zero on any failure. This gives distroless a working
# healthcheck without adding a shell.
RUN mkdir -p /hc
COPY <<'EOF' /hc/main.go
package main

import (
	"net/http"
	"os"
	"time"
)

func main() {
	client := http.Client{Timeout: 2 * time.Second}
	resp, err := client.Get("http://127.0.0.1:9090/healthz")
	if err != nil {
		os.Exit(1)
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		os.Exit(1)
	}
}
EOF
RUN cd /hc \
    && go mod init healthcheck > /dev/null 2>&1 \
    && CGO_ENABLED=0 go build -trimpath -ldflags "-s -w" -o /out/healthcheck .

FROM gcr.io/distroless/static-debian12:nonroot AS runtime

COPY --from=build /out/gateway /gateway
COPY --from=build /out/healthcheck /healthcheck

# Ports are UDP ingress from the simulator, TCP fanout to the backend, and the
# metrics and health HTTP surface.
EXPOSE 9000/udp
EXPOSE 9100/tcp
EXPOSE 9090/tcp

HEALTHCHECK --interval=10s --timeout=3s --start-period=3s --retries=3 \
    CMD ["/healthcheck"]

ENTRYPOINT ["/gateway"]
