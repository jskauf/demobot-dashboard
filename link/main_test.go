package main

import (
	"bytes"
	"encoding/binary"
	"io"
	"net"
	"net/http"
	"net/http/httptest"
	"path/filepath"
	"testing"
)

func TestIsolation(t *testing.T) {
	for _, c := range [][3]string{{"GET", "/api/drive/status", "control"}, {"POST", "/api/drive/stop", "control"}, {"POST", "/api/voice/stop", "control"}, {"GET", "/api/live", "telemetry"}, {"GET", "/api/telemetry", "telemetry"}, {"GET", "/api/map", "bulk"}, {"GET", "/api/camera-preview.jpg", "preview"}} {
		if lane(c[0], c[1]) != c[2] {
			t.Fatal(c)
		}
	}
}
func TestAckCompleteOnly(t *testing.T) {
	var b, acks bytes.Buffer
	for i := 1; i <= 3; i++ {
		binary.Write(&b, binary.BigEndian, uint32(i))
		binary.Write(&b, binary.BigEndian, uint32(20))
		if i < 3 {
			b.Write(make([]byte, 20))
		} else {
			b.WriteByte(1)
		}
	}
	w := httptest.NewRecorder()
	if err := forwardFrames(w, &b, &acks); err != io.ErrUnexpectedEOF || !w.Flushed || w.Body.Len() != 56 || !bytes.Equal(acks.Bytes(), []byte{0, 0, 0, 1, 0, 0, 0, 2}) {
		t.Fatal(err, acks.Bytes())
	}
}
func TestOversize(t *testing.T) {
	var a bytes.Buffer
	if forwardFrames(httptest.NewRecorder(), bytes.NewReader(bytes.Repeat([]byte{255}, 8)), &a) == nil || a.Len() != 0 {
		t.Fatal("accepted oversized frame")
	}
}

func TestForwardOriginalTarget(t *testing.T) {
	sock := filepath.Join("/tmp", filepath.Base(filepath.Dir(t.TempDir()))+"-botbox-test.sock")
	ln, err := net.Listen("unix", sock)
	if err != nil {
		t.Fatal(err)
	}
	defer ln.Close()
	srv := &http.Server{Handler: http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Write([]byte(r.Host + r.RequestURI))
	})}
	go srv.Serve(ln)
	defer srv.Close()
	target := "/api/uwb?epoch=0123456789abcdef&after=319"
	req := httptest.NewRequest("GET", target, nil)
	req.Host = "127.0.0.1:8090"
	w := httptest.NewRecorder()
	proxy(sock, false).ServeHTTP(w, req)
	if w.Code != 200 || w.Body.String() != req.Host+target {
		t.Fatal(w.Code, w.Body.String())
	}
}
