// Package achievements stores unlocked achievements on disk so they stay
// unlocked between sessions. Each achievement can be unlocked only once.
package achievements

import (
	"encoding/json"
	"os"
	"path/filepath"
	"sync"
	"time"
)

// Definition describes an achievement.
type Definition struct {
	ID          string `json:"id"`
	Name        string `json:"name"`
	Description string `json:"description"`
	Secret      bool   `json:"secret"`
}

// EndOfWorld is unlocked by driving into the world boundary on any map
// except the original testing map.
var EndOfWorld = Definition{
	ID: "end_of_world", Name: "Reach the End of the World",
	Description: "Drive into the invisible barrier at the edge of a map.", Secret: true,
}

// Secret-mission achievements.
var (
	BirdOfPrey = Definition{ID: "bird_of_prey", Name: "Bird of Prey",
		Description: "Complete the secret Sparrow Challenge.", Secret: true}
	InvisibleDriver = Definition{ID: "invisible_driver", Name: "Invisible Driver",
		Description: "Finish the Ghost Ride secret mission.", Secret: true}
	NightOwl = Definition{ID: "night_owl", Name: "Night Owl",
		Description: "Complete the Night Courier mission without taking any damage.", Secret: true}
	SparrowEnthusiast = Definition{ID: "sparrow_enthusiast", Name: "Sparrow Enthusiast",
		Description: "Drive the Sparrow for a total of 50 km.", Secret: true}
	SecretHunter = Definition{ID: "secret_hunter", Name: "Secret Hunter",
		Description: "Discover and complete all three secret missions.", Secret: true}
)

// All lists every achievement.
var All = []Definition{EndOfWorld, NightOwl, BirdOfPrey, InvisibleDriver, SparrowEnthusiast, SecretHunter}

// Lookup returns an achievement by id.
func Lookup(id string) (Definition, bool) {
	for _, d := range All {
		if d.ID == id {
			return d, true
		}
	}
	return Definition{}, false
}

// Store is a persistent set of unlocked achievements.
type Store struct {
	mu       sync.Mutex
	path     string
	Unlocked map[string]time.Time `json:"unlocked"`
}

// DefaultPath is the per-user save file.
func DefaultPath() string {
	dir, err := os.UserConfigDir()
	if err != nil {
		dir = os.TempDir()
	}
	return filepath.Join(dir, "OpenRoadSimulator", "achievements.json")
}

// Open loads (or creates) the store at path.
func Open(path string) *Store {
	s := &Store{path: path, Unlocked: map[string]time.Time{}}
	if data, err := os.ReadFile(path); err == nil {
		_ = json.Unmarshal(data, s)
		if s.Unlocked == nil {
			s.Unlocked = map[string]time.Time{}
		}
	}
	return s
}

// Has reports whether an achievement is unlocked.
func (s *Store) Has(id string) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	_, ok := s.Unlocked[id]
	return ok
}

// Unlock unlocks an achievement and saves the store. It returns true only
// the first time, so callers show the notification exactly once.
func (s *Store) Unlock(id string) (bool, error) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if _, ok := s.Unlocked[id]; ok {
		return false, nil
	}
	s.Unlocked[id] = time.Now()
	data, _ := json.MarshalIndent(s, "", "  ")
	if err := os.MkdirAll(filepath.Dir(s.path), 0o755); err != nil {
		return true, err
	}
	return true, os.WriteFile(s.path, data, 0o644)
}

// List returns all achievements with their unlock state.
func (s *Store) List() []map[string]any {
	s.mu.Lock()
	defer s.mu.Unlock()
	var out []map[string]any
	for _, d := range All {
		t, ok := s.Unlocked[d.ID]
		e := map[string]any{"id": d.ID, "name": d.Name, "description": d.Description, "secret": d.Secret, "unlocked": ok}
		if d.Secret && !ok { // don't spoil locked secrets, not even in the data
			e["id"], e["name"], e["description"] = "", "???", ""
		}
		if ok {
			e["when"] = t.Format(time.RFC3339)
		}
		out = append(out, e)
	}
	return out
}
