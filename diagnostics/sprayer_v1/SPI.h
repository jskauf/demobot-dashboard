#pragma once
// Only the Arduino API surface used by this sketch. No host GPIO or SPI calls.
#include <algorithm>
#include <cassert>
#include <cstdint>
using std::min;
constexpr int HIGH = 1, LOW = 0, INPUT_PULLUP = 2, OUTPUT = 1;
constexpr int A1 = 15, A2 = 16, A3 = 17, A4 = 18;
#define F(s) (s)
inline struct SerialStub {
    void begin(int) {}
    template<typename T> void print(T) {}
    template<typename T> void println(T) {}
} Serial;
inline struct SpiStub { void begin() {} } SPI;
inline uint32_t now_ms;
inline int pins[20], modes[20];
inline bool interrupt_low;
inline uint32_t millis() { return now_ms; }
inline int constrain(int value, int lo, int hi) { return std::clamp(value, lo, hi); }
inline void pinMode(int pin, int mode) { assert(pin >= 0 && pin < 20); modes[pin] = mode; }
inline int digitalRead(int pin) {
    assert(pin == 2 && modes[pin] == INPUT_PULLUP);
    return interrupt_low ? LOW : HIGH;
}
inline void digitalWrite(int pin, int value) {
    assert(pin >= 0 && pin < 20 && modes[pin] == OUTPUT && (value == HIGH || value == LOW));
    pins[pin] = value;
}
inline void analogWrite(int pin, int value) {
    assert((pin == 9 || pin == 6) && modes[pin] == OUTPUT && value >= 0 && value <= 255);
    pins[pin] = value;
}
