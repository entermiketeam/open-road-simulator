package progress

import (
	"path/filepath"
	"testing"
)

func TestPersistence(t *testing.T) {
	path := filepath.Join(t.TempDir(), "p.json")
	s := Open(path)
	s.AddDistance("sparrow", 1.5)
	s.AddDistance("sparrow", 2)
	if !s.Unlock("paint_midnight") || s.Unlock("paint_midnight") {
		t.Fatal("unlock should succeed exactly once")
	}
	s.UpdateMission("ghost_ride", func(m *Mission) { m.Discovered, m.Attempts = true, 2 })
	if err := s.Save(); err != nil {
		t.Fatal(err)
	}
	r := Open(path)
	if r.Distance("sparrow") != 3.5 || !r.Has("paint_midnight") || !r.Mission("ghost_ride").Discovered || r.Mission("ghost_ride").Attempts != 2 {
		t.Fatalf("reloaded progress wrong: %+v", r)
	}
	if r.Mission("unknown").Completed {
		t.Fatal("unknown mission should be empty")
	}
}
