package main

import (
	"net/http/httptest"
	"strings"
	"testing"
	"time"
)

func TestWifiHealth(t *testing.T) {
	m := &wifiMonitor{}
	get := func(header string) *httptest.ResponseRecorder {
		req := httptest.NewRequest("GET", "/api/wifi-health", nil)
		req.Header.Set("X-BotBox-Wifi", header)
		w := httptest.NewRecorder()
		m.ServeHTTP(w, req)
		return w
	}
	if get("").Code != 403 || m.active() {
		t.Fatal("unexpected activation")
	}
	if get("1").Code != 204 || !m.active() {
		t.Fatal("not waiting for first read")
	}
	m.sample = []byte(`{"signal":-60}`)
	m.delay = 36 * time.Millisecond
	m.measured = time.Now()
	w := get("1")
	if w.Code != 200 || !strings.Contains(w.Body.String(), `"rtt":36`) {
		t.Fatal(w.Body)
	}
	m.measured = time.Now().Add(-3 * time.Second)
	if get("1").Code != 204 {
		t.Fatal("showing stale data")
	}
}
