// Loopback-only transport for the BotBox dashboard. Keep the browser's origin
// intact. A stalled picture or map cannot hold the drive TCP stream open.
package main

import (
	"context"
	"encoding/binary"
	"flag"
	"fmt"
	"io"
	"log"
	"net"
	"net/http"
	"net/http/httputil"
	"os"
	"os/exec"
	"os/signal"
	"path/filepath"
	"strconv"
	"strings"
	"sync"
	"syscall"
	"time"
)

func ssh(ctx context.Context, args ...string) *exec.Cmd {
	base := []string{"-F", "ssh-config", "-T", "-S", "none", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes"}
	return exec.CommandContext(ctx, "/usr/bin/ssh", append(base, args...)...)
}

func runLane(ctx context.Context, socket string, drivePort int) {
	args := []string{"-N", "-o", "StreamLocalBindUnlink=yes", "-L", socket + ":127.0.0.1:8090"}
	if drivePort != 0 {
		args = append(args, "-L", fmt.Sprintf("127.0.0.1:%d:127.0.0.1:8092", drivePort))
	}
	for ctx.Err() == nil {
		cmd := ssh(ctx, append(args, "botbox")...)
		cmd.Stderr = os.Stderr
		err := cmd.Run()
		if ctx.Err() != nil {
			return
		}
		log.Printf("%s disconnected (%v)", filepath.Base(socket), err)
		select {
		case <-ctx.Done():
			return
		case <-time.After(2 * time.Second):
		}
	}
}

func lane(method, path string) string {
	if method == "POST" || strings.HasPrefix(path, "/api/drive/") {
		return "control"
	}
	switch path {
	case "/api/telemetry", "/api/live":
		return "telemetry"
	case "/api/camera.jpg", "/api/camera-stream", "/api/camera-preview.jpg":
		return "preview"
	}
	return "bulk"
}

func proxy(socket string, control bool) *httputil.ReverseProxy {
	tr := &http.Transport{DisableCompression: true, DisableKeepAlives: control, ResponseHeaderTimeout: 15 * time.Second,
		DialContext: func(ctx context.Context, _, _ string) (net.Conn, error) {
			d := net.Dialer{Timeout: time.Second}
			return d.DialContext(ctx, "unix", socket)
		}}
	return &httputil.ReverseProxy{
		Rewrite: func(p *httputil.ProxyRequest) {
			p.Out.URL.Scheme = "http"
			p.Out.URL.Host = "127.0.0.1:8090"
			p.Out.Host = p.In.Host
			// The dashboard matches ordered query strings (notably UWB's
			// epoch then cursor). No routing decision here depends on parsed
			// query parameters. Leave validation to the original handler.
			p.Out.URL.RawQuery = p.In.URL.RawQuery
		}, Transport: tr, FlushInterval: -1,
		ErrorHandler: func(w http.ResponseWriter, r *http.Request, e error) { http.Error(w, "BotBox link unavailable", 502) },
	}
}

// ACK only after flushing one complete frame. The producer has three credits,
// so even an SSH receive window of several megabytes cannot accumulate video.
func forwardFrames(w http.ResponseWriter, reader io.Reader, ack io.Writer) error {
	var head [8]byte
	buf := make([]byte, 0, 128*1024)
	ctl := http.NewResponseController(w)
	for {
		if _, err := io.ReadFull(reader, head[:]); err != nil {
			return err
		}
		n := int(binary.BigEndian.Uint32(head[4:]))
		if n < 8 || n > 1000000 {
			return fmt.Errorf("bad video length")
		}
		if cap(buf) < n+8 {
			buf = make([]byte, n+8)
		}
		buf = buf[:n+8]
		copy(buf, head[:])
		if _, err := io.ReadFull(reader, buf[8:]); err != nil {
			return err
		}
		if _, err := w.Write(buf); err != nil {
			return err
		}
		if err := ctl.Flush(); err != nil {
			return err
		}
		if _, err := ack.Write(head[:4]); err != nil {
			return err
		}
	}
}

func video(w http.ResponseWriter, r *http.Request) {
	limit := 3
	if r.URL.RawQuery == "driving=1" {
		limit = 1
	} else if r.Header.Get("X-BotBox-Limit") == "1" {
		limit = 2
	}
	people := "0"
	if r.Header.Get("X-BotBox-People") == "1" {
		people = "1"
	}
	// All arguments are constants or validated enums. No request data is
	// interpolated into remote shell commands.
	cmd := ssh(r.Context(), "botbox", "/usr/bin/python3", "-u", ".local/share/botbox-link/paced_video.py", strconv.Itoa(limit), people)
	stdin, e := cmd.StdinPipe()
	if e != nil {
		http.Error(w, "Video unavailable", 503)
		return
	}
	stdout, e := cmd.StdoutPipe()
	if e != nil {
		http.Error(w, "Video unavailable", 503)
		return
	}
	cmd.Stderr = os.Stderr
	if e = cmd.Start(); e != nil {
		http.Error(w, "Video unavailable", 503)
		return
	}
	defer func() { stdin.Close(); cmd.Process.Kill(); cmd.Wait() }()
	h := w.Header()
	h.Set("Cache-Control", "no-store")
	h.Set("Content-Type", "application/octet-stream")
	h.Set("X-Content-Type-Options", "nosniff")
	h.Set("X-BotBox-Video", "2")
	h.Set("X-BotBox-Paced", "1")
	if people == "1" {
		h.Set("X-BotBox-People", "1")
	}
	w.WriteHeader(200)
	if http.NewResponseController(w).Flush() != nil {
		return
	}
	forwardFrames(w, stdout, stdin)
}

func main() {
	port := flag.Int("http", 8090, "loopback port")
	drive := flag.Int("ws", 8092, "drive websocket port")
	flag.Parse()
	ln, err := net.Listen("tcp4", fmt.Sprintf("127.0.0.1:%d", *port))
	if err != nil {
		log.Fatal(err)
	}
	dir, err := os.MkdirTemp("/tmp", "botbox-link-")
	if err != nil {
		log.Fatal(err)
	}
	defer os.RemoveAll(dir)
	ctx, cancel := signal.NotifyContext(context.Background(), syscall.SIGTERM, os.Interrupt)
	defer cancel()
	var wg sync.WaitGroup
	proxies := map[string]*httputil.ReverseProxy{}
	for _, name := range []string{"control", "telemetry", "bulk", "preview"} {
		socket := filepath.Join(dir, name)
		ws := 0
		if name == "control" {
			ws = *drive
		}
		proxies[name] = proxy(socket, ws != 0)
		wg.Add(1)
		go func() { defer wg.Done(); runLane(ctx, socket, ws) }()
	}
	wifi := &wifiMonitor{}
	go wifi.run(ctx)
	server := &http.Server{ReadHeaderTimeout: 5 * time.Second, MaxHeaderBytes: 32768,
		BaseContext: func(net.Listener) context.Context { return ctx },
		Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
			if (r.Host != ln.Addr().String() && r.Host != "localhost:"+strconv.Itoa(*port)) || r.URL.IsAbs() ||
				(r.Method != "GET" && r.Method != "HEAD" && r.Method != "POST") {
				http.Error(w, "Invalid local request", 400)
				return
			}
			if r.URL.Path == "/api/wifi-health" {
				wifi.ServeHTTP(w, r)
				return
			}
			if r.Method == "GET" && r.URL.Path == "/api/camera-stream" && r.Header.Get("X-BotBox-Video") == "2" && r.Header.Get("X-BotBox-Overlay") == "async" &&
				(r.URL.RawQuery == "" || r.URL.RawQuery == "driving=1") {
				video(w, r)
				return
			}
			proxies[lane(r.Method, r.URL.Path)].ServeHTTP(w, r)
		})}
	go func() { <-ctx.Done(); server.Close() }()
	if err := server.Serve(ln); err != http.ErrServerClosed {
		log.Print(err)
		cancel()
	}
	wg.Wait()
}
