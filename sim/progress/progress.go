// Package progress stores the player's long-term progress between
// sessions: distances driven, unlocked rewards and secret-mission records.
package progress

import (
	"encoding/json"
	"os"
	"path/filepath"
	"strings"
	"sync"
)

// Mission is the record of one mission.
type Mission struct {
	Discovered bool    `json:"discovered"`
	Completed  bool    `json:"completed"`
	Attempts   int     `json:"attempts"`
	Best       float64 `json:"best,omitempty"` // best completion time (s)
}

// Store is the persistent progress file.
type Store struct {
	mu       sync.Mutex
	path     string
	dirty    bool
	DistKm   map[string]float64  `json:"distance_km"` // per vehicle definition
	Unlocks  map[string]bool     `json:"unlocks"`
	Missions map[string]*Mission `json:"missions"`
	Stats    map[string]float64  `json:"stats"` // misc. persistent values
}

// DefaultPath is the per-user save file.
func DefaultPath() string {
	dir, err := os.UserConfigDir()
	if err != nil {
		dir = os.TempDir()
	}
	return filepath.Join(dir, "OpenRoadSimulator", "progress.json")
}

// Open loads (or creates) the store at path. An empty path keeps progress
// in memory only (tests).
func Open(path string) *Store {
	s := &Store{path: path}
	if path != "" {
		if data, err := os.ReadFile(path); err == nil {
			_ = json.Unmarshal(data, s)
		}
	}
	if s.DistKm == nil {
		s.DistKm = map[string]float64{}
	}
	if s.Unlocks == nil {
		s.Unlocks = map[string]bool{}
	}
	if s.Missions == nil {
		s.Missions = map[string]*Mission{}
	}
	if s.Stats == nil {
		s.Stats = map[string]float64{}
	}
	return s
}

// AddDistance adds km driven in a vehicle and returns the new total.
func (s *Store) AddDistance(def string, km float64) float64 {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.DistKm[def] += km
	s.dirty = true
	return s.DistKm[def]
}

// Distance returns the km driven in a vehicle.
func (s *Store) Distance(def string) float64 {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.DistKm[def]
}

// Stat returns a stored value (0 if unset).
func (s *Store) Stat(key string) float64 {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.Stats[key]
}

// SetStat stores a value.
func (s *Store) SetStat(key string, v float64) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.Stats[key] != v {
		s.Stats[key] = v
		s.dirty = true
	}
}

// Unlock grants a reward; it returns true the first time.
func (s *Store) Unlock(id string) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.Unlocks[id] {
		return false
	}
	s.Unlocks[id] = true
	s.dirty = true
	return true
}

// Has reports whether a reward is unlocked.
func (s *Store) Has(id string) bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.Unlocks[id]
}

// Mission returns a copy of a mission's record.
func (s *Store) Mission(id string) Mission {
	s.mu.Lock()
	defer s.mu.Unlock()
	if m := s.Missions[id]; m != nil {
		return *m
	}
	return Mission{}
}

// UpdateMission edits a mission's record.
func (s *Store) UpdateMission(id string, fn func(m *Mission)) {
	s.mu.Lock()
	defer s.mu.Unlock()
	m := s.Missions[id]
	if m == nil {
		m = &Mission{}
		s.Missions[id] = m
	}
	fn(m)
	s.dirty = true
}

// Save writes the store if anything changed since the last save.
func (s *Store) Save() error {
	s.mu.Lock()
	defer s.mu.Unlock()
	if !s.dirty || s.path == "" {
		return nil
	}
	data, err := json.MarshalIndent(s, "", "  ")
	if err != nil {
		return err
	}
	if err := os.MkdirAll(filepath.Dir(s.path), 0o755); err != nil {
		return err
	}
	tmp := s.path + ".tmp"
	if err := os.WriteFile(tmp, data, 0o644); err != nil {
		return err
	}
	if err := os.Rename(tmp, s.path); err != nil {
		return err
	}
	s.dirty = false
	return nil
}

// RemoveMission deletes a mission's record (a mission no longer in the
// game).
func (s *Store) RemoveMission(id string) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if _, ok := s.Missions[id]; ok {
		delete(s.Missions, id)
		s.dirty = true
	}
}

// RemoveStatsWithPrefix deletes every stored value whose key starts with
// prefix.
func (s *Store) RemoveStatsWithPrefix(prefix string) {
	s.mu.Lock()
	defer s.mu.Unlock()
	for k := range s.Stats {
		if strings.HasPrefix(k, prefix) {
			delete(s.Stats, k)
			s.dirty = true
		}
	}
}
