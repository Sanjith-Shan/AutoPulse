// End to end latency benchmark for the AutoPulse gateway.
//
// The benchmark subscribes to the gateway TCP fanout, then fires a stream of UDP
// datagrams at the gateway at a target rate. Each datagram is one 21 byte wire
// record whose timestamp field carries the monotonic send time in nanoseconds.
// When the same record arrives back over the fanout we read that field and
// subtract it from the current monotonic clock to get the end to end latency.
// Because both the send and the receive happen in this one process on one host,
// the monotonic clock is shared and the subtraction is valid without any clock
// synchronisation.
//
// The first records are treated as warmup and excluded from the statistics so
// connection setup and cache warming do not pollute the tail. Drops are read from
// the gateway /metrics endpoint rather than guessed.
//
// This measures a single host loopback path. It is a lower bound on latency, not
// a model of a real network.
package main

import (
	"bufio"
	"encoding/binary"
	"flag"
	"fmt"
	"io"
	"net"
	"net/http"
	"os"
	"sort"
	"strconv"
	"strings"
	"time"
)

// frameSize is the fixed wire record size from the interface contract. The layout
// is a little endian uint32 id, one dlc byte, eight payload bytes, then a little
// endian uint64 timestamp.
const frameSize = 21

// wire field offsets.
const (
	offID  = 0
	offTS  = 13
	dlcVal = 8
)

type config struct {
	udpAddr     string
	fanoutAddr  string
	metricsAddr string
	count       int
	warmup      int
	rate        int
}

func parseFlags() config {
	var c config
	flag.StringVar(&c.udpAddr, "udp", "127.0.0.1:9000", "gateway UDP ingest address")
	flag.StringVar(&c.fanoutAddr, "fanout", "127.0.0.1:9100", "gateway TCP fanout address")
	flag.StringVar(&c.metricsAddr, "metrics", "127.0.0.1:9090", "gateway metrics host and port")
	flag.IntVar(&c.count, "count", 100000, "datagrams to send")
	flag.IntVar(&c.warmup, "warmup", 5000, "leading records excluded from stats")
	flag.IntVar(&c.rate, "rate", 20000, "target send rate in datagrams per second")
	flag.Parse()
	return c
}

// buildRecord writes one wire record carrying seq in the id field. The timestamp
// field is filled in at send time, so it is left zero here.
func buildRecord(seq uint32) []byte {
	b := make([]byte, frameSize)
	binary.LittleEndian.PutUint32(b[offID:], seq)
	b[4] = dlcVal
	return b
}

func main() {
	cfg := parseFlags()
	if err := run(cfg); err != nil {
		fmt.Fprintln(os.Stderr, "ERROR", err)
		os.Exit(1)
	}
}

func run(cfg config) error {
	if cfg.warmup >= cfg.count {
		return fmt.Errorf("warmup %d must be smaller than count %d", cfg.warmup, cfg.count)
	}

	// Subscribe to the fanout before sending so no record is missed.
	tcp, err := net.DialTimeout("tcp", cfg.fanoutAddr, 3*time.Second)
	if err != nil {
		return fmt.Errorf("dial fanout %s, is the gateway running, %w", cfg.fanoutAddr, err)
	}
	defer tcp.Close()

	udp, err := net.Dial("udp", cfg.udpAddr)
	if err != nil {
		return fmt.Errorf("dial udp %s, %w", cfg.udpAddr, err)
	}
	defer udp.Close()

	// The receiver collects latencies keyed off the embedded send time. It runs
	// until it has seen count records or the read deadline lapses.
	latencies := make([]time.Duration, 0, cfg.count)
	recvDone := make(chan int, 1)
	go func() {
		reader := bufio.NewReaderSize(tcp, 1<<16)
		buf := make([]byte, frameSize)
		received := 0
		for received < cfg.count {
			_ = tcp.SetReadDeadline(time.Now().Add(5 * time.Second))
			if _, err := io.ReadFull(reader, buf); err != nil {
				break
			}
			received++
			seq := binary.LittleEndian.Uint32(buf[offID:])
			sent := binary.LittleEndian.Uint64(buf[offTS:])
			if sent == 0 {
				continue
			}
			lat := time.Duration(uint64(time.Now().UnixNano()) - sent)
			if int(seq) >= cfg.warmup {
				latencies = append(latencies, lat)
			}
		}
		recvDone <- received
	}()

	// Send at the target rate. A ticker paces the loop. The send time in
	// nanoseconds goes into the timestamp field right before the write.
	interval := time.Second / time.Duration(cfg.rate)
	if interval <= 0 {
		interval = time.Nanosecond
	}
	ticker := time.NewTicker(interval)
	defer ticker.Stop()

	sendStart := time.Now()
	for seq := 0; seq < cfg.count; seq++ {
		<-ticker.C
		rec := buildRecord(uint32(seq))
		binary.LittleEndian.PutUint64(rec[offTS:], uint64(time.Now().UnixNano()))
		if _, err := udp.Write(rec); err != nil {
			return fmt.Errorf("udp write, %w", err)
		}
	}
	sendElapsed := time.Since(sendStart)

	received := <-recvDone

	if len(latencies) == 0 {
		return fmt.Errorf("received %d records but none after warmup, nothing to report", received)
	}

	sort.Slice(latencies, func(i, j int) bool { return latencies[i] < latencies[j] })
	p50 := percentile(latencies, 50)
	p95 := percentile(latencies, 95)
	p99 := percentile(latencies, 99)
	max := latencies[len(latencies)-1]

	dropped, derr := readDropped(cfg.metricsAddr)

	achievedRate := float64(cfg.count) / sendElapsed.Seconds()

	fmt.Println("gateway end to end latency benchmark")
	fmt.Printf("  target rate       %d datagrams per second\n", cfg.rate)
	fmt.Printf("  achieved rate     %.0f datagrams per second\n", achievedRate)
	fmt.Printf("  sent              %d\n", cfg.count)
	fmt.Printf("  received          %d\n", received)
	fmt.Printf("  measured          %d after a %d record warmup\n", len(latencies), cfg.warmup)
	fmt.Println()
	fmt.Printf("  p50               %s\n", p50)
	fmt.Printf("  p95               %s\n", p95)
	fmt.Printf("  p99               %s\n", p99)
	fmt.Printf("  max               %s\n", max)
	if derr != nil {
		fmt.Printf("  dropped           unavailable, %v\n", derr)
	} else {
		fmt.Printf("  dropped           %d from gateway metrics\n", dropped)
	}
	fmt.Println()

	droppedStr := "NA"
	if derr == nil {
		droppedStr = strconv.FormatUint(dropped, 10)
	}
	fmt.Printf(
		"RESULT_GATEWAY p50_us=%.1f p95_us=%.1f p99_us=%.1f max_us=%.1f dropped=%s sent=%d received=%d\n",
		usec(p50), usec(p95), usec(p99), usec(max), droppedStr, cfg.count, received,
	)
	return nil
}

func usec(d time.Duration) float64 {
	return float64(d.Nanoseconds()) / 1000.0
}

// percentile returns the value at the given percentile from a sorted slice using
// nearest rank.
func percentile(sorted []time.Duration, p int) time.Duration {
	if len(sorted) == 0 {
		return 0
	}
	rank := (p * len(sorted)) / 100
	if rank >= len(sorted) {
		rank = len(sorted) - 1
	}
	return sorted[rank]
}

// readDropped scrapes the gateway metrics page and sums the dropped frame
// counters across every reason label.
func readDropped(hostPort string) (uint64, error) {
	url := "http://" + hostPort + "/metrics"
	client := http.Client{Timeout: 3 * time.Second}
	resp, err := client.Get(url)
	if err != nil {
		return 0, err
	}
	defer resp.Body.Close()
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		return 0, err
	}
	var total uint64
	found := false
	for _, line := range strings.Split(string(body), "\n") {
		if strings.HasPrefix(line, "autopulse_gateway_frames_dropped_total") {
			fields := strings.Fields(line)
			if len(fields) < 2 {
				continue
			}
			v, perr := strconv.ParseUint(fields[len(fields)-1], 10, 64)
			if perr == nil {
				total += v
				found = true
			}
		}
	}
	if !found {
		return 0, fmt.Errorf("no dropped counter in metrics")
	}
	return total, nil
}
