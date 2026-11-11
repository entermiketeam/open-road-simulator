package career

import (
	"testing"

	"openroad/sim/achievements"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
)

type unlocks map[string]bool

func (u unlocks) Unlock(id string) (bool, error) {
	if u[id] {
		return false, nil
	}
	u[id] = true
	return true, nil
}

// The record grows only with real driving and earns exactly the
// achievements it reaches.
func TestRecordEarnsAchievements(t *testing.T) {
	prog := progress.Open("")
	got := unlocks{}
	tr := New(prog, got, []string{"a", "b", "c", "d", "e", "f"})
	drive := func(m string, metres, speed float64) {
		p := V(0, 0, 0)
		for d := 0.0; d < metres; d += speed * 0.02 {
			p = p.Add(V(speed*0.02, 0, 0))
			tr.Update(Sample{Map: m, Vehicle: 1, Pos: p, Speed: speed, Wheels: 4, Contact: 4, Dt: 0.02})
		}
	}
	drive("a", 900, 20)
	if got[achievements.FirstKilometre.ID] {
		t.Fatal("First Kilometre after 900 m")
	}
	// A teleport (vehicle respawned 2 km away) is not driving.
	tr.Update(Sample{Map: "a", Vehicle: 1, Pos: V(3000, 0, 0), Speed: 0, Wheels: 4, Contact: 4, Dt: 0.02})
	if km := prog.Stat(StatKm); km > 0.95 {
		t.Fatalf("a teleport counted as %.2f km", km)
	}
	drive("a", 200, 20)
	if !got[achievements.FirstKilometre.ID] || got[achievements.TonUp.ID] {
		t.Fatalf("after 1.1 km at 72 km/h: %v", got)
	}
	drive("b", 50, 30) // 108 km/h, but only 50 m on map b
	if !got[achievements.TonUp.ID] || tr.Visited() != 1 {
		t.Fatalf("100 km/h not counted or 50 m counted as a visit (visited %d)", tr.Visited())
	}
	for _, m := range []string{"b", "c", "d", "e"} {
		drive(m, 250, 15)
	}
	if !got[achievements.Explorer.ID] || got[achievements.WorldTraveller.ID] {
		t.Fatalf("5 of 6 maps: %v", got)
	}
	// Airborne: 1.2 s with no wheel on the ground at speed.
	for i := 0; i < 60; i++ {
		tr.Update(Sample{Map: "e", Vehicle: 1, Pos: V(float64(i)*0.4, 0, 2), Speed: 20, Wheels: 4, Contact: 0, Dt: 0.02})
	}
	if !got[achievements.FrequentFlyer.ID] {
		t.Fatalf("1.2 s of air: best %.2f s", prog.Stat(StatAir))
	}
	tr.Update(Sample{Map: "e", Vehicle: 1, Damage: 0.7, Wheels: 4, Contact: 4, Dt: 0.02, FuelPumped: 10})
	if !got[achievements.TotalLoss.ID] || !got[achievements.PitStop.ID] {
		t.Fatalf("wreck and 10 L pumped: %v", got)
	}
	tr.TaskCompleted()
	if !got[achievements.OnTheJob.ID] || got[achievements.Taskmaster.ID] {
		t.Fatalf("one task: %v", got)
	}
}
