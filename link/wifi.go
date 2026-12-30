package main

import (
	"bufio"
	"context"
	"encoding/json"
	"io"
	"net/http"
	"sync"
	"time"
)

// Share one low-priority sampler among tabs. Never block any other route
// on the sampler. A broken connection expires instead of replaying a backlog.
type wifiMonitor struct {
	mu                    sync.Mutex
	lastRequest, measured time.Time
	sample                json.RawMessage
	delay                 time.Duration
}

func (m *wifiMonitor) ServeHTTP(w http.ResponseWriter, r *http.Request) {
	w.Header().Set("Cache-Control", "no-store")
	w.Header().Set("Content-Type", "application/json")
	if r.Method != "GET" || r.Header.Get("X-BotBox-Wifi") != "1" {
		w.WriteHeader(http.StatusForbidden)
		return
	}
	m.mu.Lock()
	m.lastRequest = time.Now()
	sample, delay, age := m.sample, m.delay, time.Since(m.measured)
	m.mu.Unlock()
	if age > 2500*time.Millisecond || sample == nil {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	json.NewEncoder(w).Encode(map[string]any{"wifi": sample, "rtt": delay.Milliseconds(), "age": age.Milliseconds()})
}
func (m *wifiMonitor) active() bool {
	m.mu.Lock()
	defer m.mu.Unlock()
	return time.Since(m.lastRequest) < 10*time.Second
}
func (m *wifiMonitor) run(ctx context.Context) {
	ticker := time.NewTicker(time.Second)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
		if m.active() {
			m.session(ctx)
			select {
			case <-ctx.Done():
				return
			case <-time.After(2 * time.Second):
			}
		}
	}
}

func (m *wifiMonitor) session(parent context.Context) {
	ctx, cancel := context.WithCancel(parent)
	defer cancel()
	cmd := ssh(ctx, "botbox", "/usr/bin/python3", "-u", ".local/share/botbox-link/wifi_health.py")
	in, err := cmd.StdinPipe()
	if err != nil {
		return
	}
	out, err := cmd.StdoutPipe()
	if err != nil {
		return
	}
	if cmd.Start() != nil {
		return
	}
	defer func() { in.Close(); cancel(); cmd.Wait() }()
	reader := bufio.NewScanner(out)
	ticker := time.NewTicker(time.Second)
	defer ticker.Stop()
	warm := false
	for m.active() {
		start := time.Now()
		timer := time.AfterFunc(4*time.Second, cancel)
		_, err := io.WriteString(in, "read\n")
		if err != nil || !reader.Scan() || !json.Valid(reader.Bytes()) {
			timer.Stop()
			return
		}
		timer.Stop()
		elapsed := time.Since(start)
		// The first reply includes SSH setup. Use it only to seed the counters.
		if warm && elapsed < 2500*time.Millisecond {
			m.mu.Lock()
			m.sample = append(json.RawMessage(nil), reader.Bytes()...)
			m.measured, m.delay = start, elapsed
			m.mu.Unlock()
		}
		warm = true
		select {
		case <-ctx.Done():
			return
		case <-ticker.C:
		}
	}
}
