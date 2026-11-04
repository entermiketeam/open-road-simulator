package world

import "math"

// Time of day. The clock runs with simulation time (so pausing or slow
// motion slows it too); a full day lasts DayLength seconds.
const (
	// DefaultDayLength is 24 real minutes per in-game day.
	DefaultDayLength = 24 * 60
	// DefaultHour is the time of day a new world starts at.
	DefaultHour = 10.0
	// NightStart and NightEnd bound the night (hours).
	NightStart, NightEnd = 20.5, 5.5
)

// Hour returns the time of day in hours, 0 <= h < 24.
func (w *World) Hour() float64 {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.hour
}

// SetHour sets the time of day.
func (w *World) SetHour(h float64) {
	w.mu.Lock()
	defer w.mu.Unlock()
	w.hour = math.Mod(math.Mod(h, 24)+24, 24)
}

// IsNight reports whether it is night (between NightStart and NightEnd).
func IsNight(h float64) bool { return h >= NightStart || h < NightEnd }

// advanceClock moves the clock by span seconds of simulation time.
func (w *World) advanceClock(span float64) {
	if w.DayLength > 0 {
		w.hour = math.Mod(w.hour+span*24/w.DayLength, 24)
	}
}
