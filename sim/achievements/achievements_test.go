package achievements

import (
	"path/filepath"
	"testing"
)

func TestUnlockOnceAndPersist(t *testing.T) {
	path := filepath.Join(t.TempDir(), "a.json")
	s := Open(path)
	if s.Has(EndOfWorld.ID) {
		t.Fatal("fresh store has achievement")
	}
	first, err := s.Unlock(EndOfWorld.ID)
	if err != nil || !first {
		t.Fatalf("first unlock: %v %v", first, err)
	}
	again, _ := s.Unlock(EndOfWorld.ID)
	if again {
		t.Fatal("achievement unlocked twice")
	}
	reopened := Open(path)
	if !reopened.Has(EndOfWorld.ID) {
		t.Fatal("achievement not saved")
	}
	if again, _ := reopened.Unlock(EndOfWorld.ID); again {
		t.Fatal("unlocked again after reload")
	}
}
