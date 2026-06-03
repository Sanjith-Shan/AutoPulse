package main

import (
	"context"
	"flag"
	"fmt"
	"log/slog"
	"os"
	"os/signal"
	"strings"
	"sync"
	"syscall"
	"time"
)

// config holds the parsed command line flags.
type config struct {
	udpPort     int
	fanoutPort  int
	metricsPort int
	ringSize    int
	subQueue    int
	logLevel    string
}

func parseFlags(args []string) (config, error) {
	fs := flag.NewFlagSet("gateway", flag.ContinueOnError)
	var c config
	fs.IntVar(&c.udpPort, "udp-port", 9000, "UDP port for simulator frames")
	fs.IntVar(&c.fanoutPort, "fanout-port", 9100, "TCP port for backend subscribers")
	fs.IntVar(&c.metricsPort, "metrics-port", 9090, "HTTP port for metrics and health")
	fs.IntVar(&c.ringSize, "ring-size", 65536, "ring capacity in frames")
	fs.IntVar(&c.subQueue, "sub-queue", 8192, "per subscriber queue depth in frames")
	fs.StringVar(&c.logLevel, "log-level", "info", "log level: debug, info, warn, error")
	if err := fs.Parse(args); err != nil {
		return config{}, fmt.Errorf("parse flags: %w", err)
	}
	return c, nil
}

func parseLevel(s string) slog.Level {
	switch strings.ToLower(s) {
	case "debug":
		return slog.LevelDebug
	case "warn":
		return slog.LevelWarn
	case "error":
		return slog.LevelError
	default:
		return slog.LevelInfo
	}
}

func main() {
	cfg, err := parseFlags(os.Args[1:])
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(2)
	}

	log := slog.New(slog.NewTextHandler(os.Stderr, &slog.HandlerOptions{
		Level: parseLevel(cfg.logLevel),
	}))

	if err := run(cfg, log); err != nil {
		log.Error("gateway exited with error", "err", err)
		os.Exit(1)
	}
}

// run wires the components and blocks until a signal arrives. It cancels the shared
// context on SIGINT or SIGTERM, waits for every server to drain, and enforces a two
// second budget so a stuck goroutine cannot hang shutdown.
func run(cfg config, log *slog.Logger) error {
	ctx, stop := signal.NotifyContext(context.Background(), syscall.SIGINT, syscall.SIGTERM)
	defer stop()

	metrics := NewMetrics()
	ring := NewRing(cfg.ringSize)
	fanout := NewFanout(cfg.subQueue, metrics, log)
	ingest := NewIngest(ring, fanout, metrics, log)

	udpAddr := fmt.Sprintf(":%d", cfg.udpPort)
	fanoutAddr := fmt.Sprintf(":%d", cfg.fanoutPort)
	metricsAddr := fmt.Sprintf(":%d", cfg.metricsPort)

	var wg sync.WaitGroup
	errc := make(chan error, 3)

	start := func(name string, fn func() error) {
		wg.Add(1)
		go func() {
			defer wg.Done()
			if err := fn(); err != nil {
				errc <- fmt.Errorf("%s: %w", name, err)
			}
		}()
	}

	start("ingest", func() error { return ingest.Serve(ctx, udpAddr) })
	start("fanout", func() error { return fanout.Serve(ctx, fanoutAddr) })
	start("metrics", func() error { return ServeMetrics(ctx, metricsAddr, metrics) })

	log.Info("gateway started",
		"udp", udpAddr, "fanout", fanoutAddr, "metrics", metricsAddr,
		"ring_size", cfg.ringSize, "sub_queue", cfg.subQueue)

	// Wait for either a shutdown signal or the first fatal server error.
	var runErr error
	select {
	case <-ctx.Done():
		log.Info("shutdown signal received")
	case err := <-errc:
		runErr = err
		log.Error("server failed, shutting down", "err", err)
		stop()
	}

	// Give servers up to two seconds to drain, then give up regardless so exit is
	// bounded.
	done := make(chan struct{})
	go func() {
		wg.Wait()
		close(done)
	}()
	select {
	case <-done:
		log.Info("clean shutdown complete")
	case <-time.After(2 * time.Second):
		log.Warn("shutdown deadline exceeded, exiting")
	}

	return runErr
}
