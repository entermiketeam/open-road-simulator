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
	// Goal and Unit, for an achievement earned by reaching a number (km
	// driven, top speed...): the progress page shows how far along you are.
	Goal float64 `json:"goal,omitempty"`
	Unit string  `json:"unit,omitempty"`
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

// Campaign achievements (not secret: the campaign screen lists them).
var (
	HandleWithCare = Definition{ID: "handle_with_care", Name: "Handle With Care",
		Description: "Deliver all 16 boxes in Cargo Delivery."}
	CleanSweep = Definition{ID: "clean_sweep", Name: "Clean Sweep",
		Description: "Finish the Checkpoint Challenge in under 2:30."}
	HalcyonDays = Definition{ID: "halcyon_days", Name: "Halcyon Days",
		Description: "Complete the Campaign and unlock the Halcyon."}
	PartsRunner = Definition{ID: "parts_runner", Name: "Parts Runner",
		Description: "Deliver all six crates of Halcyon parts in the Parts Run."}
	MintCondition = Definition{ID: "mint_condition", Name: "Mint Condition",
		Description: "Bring the Halcyon home in Homecoming with less than 3 % damage."}
)

// Missions-board achievements (jobs).
var (
	MarketGardener = Definition{ID: "market_gardener", Name: "Market Gardener",
		Description: "Complete Market Morning."}
	SignedFor = Definition{ID: "signed_for", Name: "Signed For",
		Description: "Complete the Rush Hour Courier round."}
	Tripod = Definition{ID: "tripod", Name: "Tripod",
		Description: "Complete the Three-Wheel Trial."}
	AgainstTheClock = Definition{ID: "against_the_clock", Name: "Against the Clock",
		Description: "Complete Beat the Clock."}
	LongHauler = Definition{ID: "long_hauler", Name: "Long Hauler",
		Description: "Complete the Valley Express."}
	FirstResponder = Definition{ID: "first_responder", Name: "First Responder",
		Description: "Complete the Emergency Call."}
	ArdenOwner = Definition{ID: "arden_owner", Name: "Arden Owner",
		Description: "Complete the three Arden missions and earn the Arden Vireo."}
	Aviator = Definition{ID: "aviator", Name: "Aviator",
		Description: "Take off in the plane, fly and land it again without wrecking it."}
)

// Driving achievements (career.go keeps the numbers they need).
var (
	FirstKilometre = Definition{ID: "first_km", Name: "First Kilometre",
		Description: "Drive 1 km in total.", Goal: 1, Unit: "km"}
	RoadTripper = Definition{ID: "road_tripper", Name: "Road Tripper",
		Description: "Drive 50 km in total.", Goal: 50, Unit: "km"}
	TonUp = Definition{ID: "ton_up", Name: "Ton Up",
		Description: "Reach 100 km/h.", Goal: 100, Unit: "km/h"}
	FlatOut = Definition{ID: "flat_out", Name: "Flat Out",
		Description: "Reach 180 km/h.", Goal: 180, Unit: "km/h"}
	FrequentFlyer = Definition{ID: "frequent_flyer", Name: "Frequent Flyer",
		Description: "Spend a full second in the air with all wheels off the ground.", Goal: 1, Unit: "s"}
	Explorer = Definition{ID: "explorer", Name: "Explorer",
		Description: "Drive at least 200 m on 5 different maps.", Goal: 5, Unit: "maps"}
	WorldTraveller = Definition{ID: "world_traveller", Name: "World Traveller",
		Description: "Drive at least 200 m on every map.", Unit: "maps"} // Goal set from env.MapNames
	TotalLoss = Definition{ID: "total_loss", Name: "Total Loss",
		Description: "Wreck a vehicle: 60 % damage or more."}
	PitStop = Definition{ID: "pit_stop", Name: "Pit Stop",
		Description: "Pump 10 litres of fuel at petrol stations.", Goal: 10, Unit: "L"}
	OnTheJob = Definition{ID: "on_the_job", Name: "On the Job",
		Description: "Complete a task.", Goal: 1, Unit: "tasks"}
	Taskmaster = Definition{ID: "taskmaster", Name: "Taskmaster",
		Description: "Complete 10 different tasks.", Goal: 10, Unit: "tasks"}
)

// All lists every achievement.
var All = []Definition{FirstKilometre, RoadTripper, TonUp, FlatOut, FrequentFlyer, Explorer, WorldTraveller,
	TotalLoss, PitStop, OnTheJob, Taskmaster,
	HandleWithCare, CleanSweep, HalcyonDays, PartsRunner, MintCondition,
	MarketGardener, SignedFor, Tripod, AgainstTheClock, LongHauler, FirstResponder, ArdenOwner, Aviator,
	EndOfWorld, NightOwl, BirdOfPrey, InvisibleDriver, SparrowEnthusiast, SecretHunter}

// SetGoal sets an achievement's goal at start-up (when it depends on the
// game's content, such as the number of maps).
func SetGoal(id string, goal float64) {
	for i := range All {
		if All[i].ID == id {
			All[i].Goal = goal
		}
	}
	if id == WorldTraveller.ID {
		WorldTraveller.Goal = goal
	}
}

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
	for id := range s.Unlocked { // achievements no longer in the game
		if _, ok := Lookup(id); !ok {
			delete(s.Unlocked, id)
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
		if d.Goal > 0 {
			e["goal"], e["unit"] = d.Goal, d.Unit
		}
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
