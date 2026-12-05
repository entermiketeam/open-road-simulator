// Command orplay runs Open Road Simulator as a browser game. The Go
// simulation runs in real time inside this process; the browser (WebGL)
// renders the world and sends driver input over HTTP.
//
//	go run ./cmd/orplay          # then open http://localhost:8080
package main

import (
	"bytes"
	"embed"
	"encoding/binary"
	"encoding/json"
	"flag"
	"fmt"
	"io/fs"
	"log"
	"math"
	"net/http"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"openroad/sim/achievements"
	"openroad/sim/aircraft"
	"openroad/sim/campaign"
	"openroad/sim/career"
	"openroad/sim/challenges"
	"openroad/sim/env"
	"openroad/sim/forest"
	"openroad/sim/jobs"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/progress"
	"openroad/sim/ragdoll"
	"openroad/sim/tasks"
	"openroad/sim/traffic"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

//go:embed web
var webFiles embed.FS

type server struct {
	mu          sync.Mutex
	framing     atomic.Int32 // frame requests being handled: the physics loop lets them through first
	halt        atomic.Bool  // stops simLoop (tests)
	w           *world.World
	mapName     string
	mapVersion  int
	player      int32
	parked      []int32
	status      string
	statusUntil time.Time
	timeScale   float64
	ach         *achievements.Store
	newAch      []map[string]any // unlocked since the last frame (shown once)
	prog        *progress.Store
	missions    *missions.Manager
	campaign    *campaign.Manager // the story mode (campaign.go)
	campT       float64           // sim time of the last campaign update
	tasks       *tasks.Manager    // the task board (tasks.go)
	challenges  *challenges.Manager
	challT      float64         // sim time of the last challenge update
	jobs        *jobs.Manager   // the Missions board (jobs.go)
	jobT        float64         // sim time of the last board update
	career      *career.Tracker // driving record and achievements
	taskT       float64         // sim time of the last task / career update
	pumped      float64         // litres pumped at a station this frame
	missionT    float64         // sim time of the last mission update
	missionEv   []missions.Event
	dev         bool
	forest      *forest.Mode   // Forest of the Forgotten (nil on other maps)
	walker      *forest.Walker // the player on foot (nil while in a vehicle)
	forestEv    []forest.Event
	ridgeback   int32            // the mode's own vehicle
	traffic     *traffic.Manager // AI traffic of the current world
	trafficSet  traffic.Settings // the player's traffic settings (kept across maps)
	trafficT    float64          // sim time of the last traffic update
	fuelScale   float64          // fuel use: 0 off, 1 realistic, 6 game (default), 15 fast (player's vehicles)
	fuelT       float64          // sim time of the last refuelling update
	fuelWarned  bool
	walkT       float64
	// The browser tab that drives: the one with keyboard focus. Another tab
	// (an old one reconnecting after a restart, a second window) keeps
	// receiving frames but its idle input no longer overrides the driver's.
	driver      string
	driverSeen  time.Time
	controlling bool // the frame being handled carries the driver's controls
	forestT     float64
	plane       *aircraft.Plane   // the flyable aircraft (plane.go), nil until called up
	flying      bool              // the player is in the plane's cockpit
	planeT      float64           // sim time of the last plane step
	frameN      int               // frames served (rigid vehicles' full refresh)
	planeFlown  bool              // airborne since the last landing (Aviator)
	air         *aircraft.Traffic // the map's air traffic (aircraft/traffic.go)
	airT        float64
}

func main() {
	addr := flag.String("addr", "localhost:8080", "listen address")
	mapName := flag.String("map", "proving_ground", "start map: proving_ground or valley")
	car := flag.String("vehicle", "sedan", "start vehicle: "+fmt.Sprint(vehicle.IDs()))
	open := flag.Bool("open", true, "open the browser automatically")
	profile := flag.String("profile", "", "directory for achievements/progress (default: the user config dir)")
	dev := flag.Bool("dev", false, "developer commands (goto x,y)")
	flag.Parse()

	achPath, progPath := achievements.DefaultPath(), progress.DefaultPath()
	if *profile != "" {
		achPath, progPath = filepath.Join(*profile, "achievements.json"), filepath.Join(*profile, "progress.json")
	}
	s := newServer(achPath, progPath, *dev)
	if err := s.loadMap(*mapName, *car); err != nil {
		log.Fatal(err)
	}
	go s.simLoop()

	web, _ := fs.Sub(webFiles, "web")
	mux := http.NewServeMux()
	mux.Handle("/", http.FileServer(http.FS(web)))
	mux.HandleFunc("/api/catalog", s.handleCatalog)
	mux.HandleFunc("/api/terrain", s.handleTerrain)
	mux.HandleFunc("/api/props", s.handleProps)
	mux.HandleFunc("/api/topology", s.handleTopology)
	mux.HandleFunc("/api/frame", s.handleFrame)
	mux.HandleFunc("/api/kx", handleKX)
	mux.HandleFunc("/api/custom", handleCustom)
	mux.HandleFunc("/api/parts", handleParts)
	mux.HandleFunc("/api/kx/specs", handleKXSpecs)
	mux.HandleFunc("/api/aircraft", handleAircraft)

	url := "http://" + *addr
	fmt.Printf("Open Road Simulator running at %s  (Ctrl+C to quit)\n", url)
	if *open {
		go func() {
			time.Sleep(300 * time.Millisecond)
			openBrowser(url)
		}()
	}
	log.Fatal(http.ListenAndServe(*addr, mux))
}

// newServer builds the game's server with its saves at the given paths
// (no map loaded yet).
func newServer(achPath, progPath string, dev bool) *server {
	s := &server{timeScale: 1, ach: achievements.Open(achPath), prog: progress.Open(progPath), dev: dev, trafficSet: traffic.DefaultSettings(), fuelScale: 6}
	s.missions = missions.New(s.prog, s.ach)
	s.campaign = campaign.New(s.prog, s.ach)
	s.tasks = tasks.New(s.prog)
	s.challenges = challenges.New(s.prog)
	s.jobs = jobs.New(s.prog, s.ach)
	s.career = career.New(s.prog, s.ach, env.MapNames)
	return s
}

func openBrowser(url string) {
	var cmd *exec.Cmd
	switch runtime.GOOS {
	case "darwin":
		cmd = exec.Command("open", url)
	case "windows":
		cmd = exec.Command("rundll32", "url.dll,FileProtocolHandler", url)
	default:
		cmd = exec.Command("xdg-open", url)
	}
	_ = cmd.Start()
}

// Physics pacing. The world is stepped in short slices so the world lock
// is never held for long, and a frame request (which takes the lock once
// per vehicle) goes first: before, a busy world (traffic, several cars,
// crash debris) held the lock for up to 200 substeps at a time and each
// frame queued behind one such batch per lock it took, so the game froze
// for tenths of a second per frame and stopped reacting to the controls.
const (
	simSlice    = 1.0 / 250             // physics per lock hold: 8 substeps at 2000 Hz
	simBudget   = 12 * time.Millisecond // wall time per tick; beyond it the sim runs slower instead of piling up
	frameYield  = 40 * time.Millisecond // longest the physics waits for a frame in progress
	simInterval = 4 * time.Millisecond
)

// simLoop advances the physics in real time, independent of rendering.
// When the machine cannot keep up, simulated time runs slower than real
// time (slow motion) rather than the backlog stalling the game.
func (s *server) simLoop() {
	last := time.Now()
	for !s.halt.Load() {
		time.Sleep(simInterval)
		now := time.Now()
		dt := math.Min(now.Sub(last).Seconds(), 0.1)
		last = now
		s.mu.Lock()
		w := s.w
		s.mu.Unlock()
		deadline := now.Add(simBudget)
		for dt > 1e-9 {
			s.waitForFrames()
			step := math.Min(dt, simSlice)
			w.Step(step)
			dt -= step
			if time.Now().After(deadline) {
				break // drop the rest of this tick: slow motion, not a freeze
			}
		}
	}
}

// waitForFrames lets a frame request in progress finish before the next
// slice of physics takes the world lock (bounded, so a stuck request can
// never stop the simulation).
func (s *server) waitForFrames() {
	if s.framing.Load() == 0 {
		return
	}
	t0 := time.Now()
	for s.framing.Load() > 0 && time.Since(t0) < frameYield {
		time.Sleep(200 * time.Microsecond)
	}
}

func (s *server) say(msg string) {
	s.status = msg
	s.statusUntil = time.Now().Add(4 * time.Second)
}

// loadMap builds a new world and spawns the player's vehicle. Called with
// s.mu held (or before the server starts).
func (s *server) loadMap(name, car string) error {
	w, err := world.New(name)
	if err != nil {
		return err
	}
	w.TimeScale = s.timeScale
	if s.w != nil {
		w.SetHour(s.w.Hour()) // the clock carries over between maps
	}
	w.Upgrades[missions.SparrowDef] = s.prog.Has(missions.RewardSparrowTuned)
	if name == forest.MapName { // endless night, and you arrive in the Ridgeback
		w.DayLength = 0
		w.SetHour(1.5)
		car = "suv"
	}
	car = s.freeDef(car)
	id, err := w.Spawn(car, "")
	if err != nil {
		return err
	}
	if s.campaign != nil && s.campaign.Active() >= 0 && s.mapName != "" {
		s.campaign.Abort("You left the mission area.")
	}
	if s.traffic != nil {
		s.traffic.Clear()
	}
	s.w, s.mapName, s.player, s.parked = w, name, id, nil
	s.traffic = traffic.New(w, time.Now().UnixNano())
	s.trafficT = 0
	if name != forest.MapName { // the Forest of the Forgotten stays empty
		s.traffic.Apply(s.trafficSet)
	}
	s.mapVersion++
	s.missionT, s.campT, s.taskT, s.challT, s.jobT = 0, 0, 0, 0, 0
	s.walker, s.forest, s.ridgeback = nil, nil, 0
	s.plane, s.flying, s.planeFlown = nil, false, false
	s.air, s.airT = nil, 0
	if name != forest.MapName && name != "proving_ground" { // no traffic over the test track or the haunted forest
		s.air = aircraft.NewTraffic(time.Now().UnixNano())
	}
	if name == forest.MapName {
		s.forest = forest.New(w, s.prog, time.Now().UnixNano())
		s.ridgeback = id
	}
	return nil
}

func (s *server) handleCatalog(rw http.ResponseWriter, _ *http.Request) {
	s.mu.Lock()
	defer s.mu.Unlock()
	var vs []vehicle.Info
	for _, id := range vehicle.IDs() {
		d, _ := vehicle.Lookup(id)
		vs = append(vs, vehicle.DefInfo(d))
	}
	type surf struct {
		Name  string     `json:"name"`
		Color [3]float32 `json:"color"`
	}
	var ss []surf
	for _, x := range env.Surfaces {
		ss = append(ss, surf{x.Name, x.Color})
	}
	var maps []map[string]string
	for _, n := range env.MapNames {
		maps = append(maps, map[string]string{"id": n, "description": env.MapDescriptions[n], "category": env.MapCategories[n]})
	}
	var trailers []vehicle.Info
	for _, id := range vehicle.TrailerIDs() {
		d, _ := vehicle.Lookup(id)
		trailers = append(trailers, vehicle.DefInfo(d))
	}
	writeJSON(rw, map[string]any{"vehicles": vs, "trailers": trailers, "maps": maps, "surfaces": ss, "parts": vehicle.PartNames(),
		"dummy": ragdoll.Segments, "achievements": achievements.All, "maxDummies": world.MaxDummies,
		"defaultStrength": world.DefaultStrength, "locked": s.lockedVehicles(), "lockHints": lockHints(), "campaign": campaign.Missions})
}

// handleKX describes the Kestrel KX generations for the showroom and the
// builder: slots and options, compatibility rules, presets with their
// variant ids and specifications.
func handleKX(rw http.ResponseWriter, _ *http.Request) {
	var out []map[string]any
	for _, g := range vehicle.KXGens() {
		var presets []map[string]any
		for _, p := range g.Presets {
			cfg := g.Stock()
			for k, v := range p.Config {
				cfg[k] = v
			}
			id := g.ID + "@" + p.Key
			d, err := vehicle.Lookup(id)
			if err != nil {
				continue
			}
			presets = append(presets, map[string]any{"key": p.Key, "name": p.Name, "desc": p.Desc, "id": id,
				"config": cfg, "specs": vehicle.KXSpecs(d)})
		}
		out = append(out, map[string]any{"id": g.ID, "name": g.Name, "era": g.Era, "slots": g.Slots,
			"rules": g.Rules, "presets": presets, "stock": g.Stock()})
	}
	writeJSON(rw, out)
}

// handleCustom describes one vehicle's customizer (?id=sedan): slots,
// options, rules and presets with their specifications. Every drivable
// vehicle has one (the Kestrel KX its own large catalogue).
func handleCustom(rw http.ResponseWriter, r *http.Request) {
	g := vehicle.KXGenOf(r.URL.Query().Get("id"))
	if g == nil {
		http.Error(rw, "no customizer for this vehicle", http.StatusNotFound)
		return
	}
	var presets []map[string]any
	for _, p := range g.Presets {
		cfg := g.Stock()
		for k, v := range p.Config {
			cfg[k] = v
		}
		id := g.VariantID(cfg)
		d, err := vehicle.Lookup(id)
		if err != nil {
			continue
		}
		presets = append(presets, map[string]any{"key": p.Key, "name": p.Name, "desc": p.Desc, "id": id,
			"config": cfg, "specs": vehicle.KXSpecs(d)})
	}
	writeJSON(rw, map[string]any{"id": g.ID, "name": g.Name, "era": g.Era, "slots": g.Slots,
		"rules": g.Rules, "presets": presets, "stock": g.Stock(), "kx": strings.HasPrefix(g.ID, "kx_")})
}

// handleKXSpecs validates a build (?gen=kx_classic&config={json}) and
// returns its variant id and specifications, or the incompatibility.
func handleKXSpecs(rw http.ResponseWriter, r *http.Request) {
	g := vehicle.KXGenOf(r.URL.Query().Get("gen"))
	if g == nil {
		http.Error(rw, "unknown generation", http.StatusNotFound)
		return
	}
	cfg := g.Stock()
	if c := r.URL.Query().Get("config"); c != "" {
		var m map[string]string
		if err := json.Unmarshal([]byte(c), &m); err != nil {
			http.Error(rw, err.Error(), http.StatusBadRequest)
			return
		}
		for k, v := range m {
			cfg[k] = v
		}
	}
	id := g.VariantID(cfg)
	d, err := vehicle.Lookup(id)
	if err != nil {
		writeJSON(rw, map[string]any{"id": id, "error": err.Error()})
		return
	}
	writeJSON(rw, map[string]any{"id": id, "name": d.Name, "specs": vehicle.KXSpecs(d)})
}

// handleTerrain returns the heightfield as little-endian binary:
// int32 nx, int32 ny, float32 cell, float32 ox, float32 oy,
// float32 heights[nx*ny], uint8 surfaces[(nx-1)*(ny-1)].
func (s *server) handleTerrain(rw http.ResponseWriter, _ *http.Request) {
	s.mu.Lock()
	t := s.w.Env.Terrain
	s.mu.Unlock()
	var b bytes.Buffer
	le := binary.LittleEndian
	binary.Write(&b, le, [2]int32{int32(t.NX), int32(t.NY)})
	binary.Write(&b, le, [3]float32{float32(t.Cell), float32(t.OriginX), float32(t.OriginY)})
	binary.Write(&b, le, t.H)
	b.Write(t.S)
	// Water level per cell (NaN = dry), padded to a 4-byte boundary.
	for b.Len()%4 != 0 {
		b.WriteByte(0)
	}
	if s.wEnv().Water != nil {
		binary.Write(&b, le, s.wEnv().Water)
	}
	rw.Header().Set("Content-Type", "application/octet-stream")
	rw.Write(b.Bytes())
}

func (s *server) wEnv() *env.Environment { return s.w.Env }

func (s *server) handleProps(rw http.ResponseWriter, _ *http.Request) {
	s.mu.Lock()
	e := s.w.Env
	s.mu.Unlock()
	rw.Header().Set("Content-Type", "application/json")
	rw.Write(e.PropsJSON())
}

// handleTopology returns the fixed skin mesh of a vehicle type plus the
// camera points; all instances of a type share it.
func (s *server) handleTopology(rw http.ResponseWriter, r *http.Request) {
	d, err := vehicle.Lookup(r.URL.Query().Get("def"))
	if err != nil {
		http.Error(rw, err.Error(), http.StatusNotFound)
		return
	}
	v := vehicle.New(d, Vec3{}, 0)
	tris := make([]int32, 0, len(v.Body.Tris)*3)
	mats := make([]int, 0, len(v.Body.Tris))    // ints: []uint8 would encode as base64
	triPart := make([]int, 0, len(v.Body.Tris)) // body part of each triangle (per-panel paint)
	for _, t := range v.Body.Tris {
		tris = append(tris, t.A, t.B, t.C)
		mats = append(mats, int(t.Material))
		triPart = append(triPart, t.Part)
	}
	eye, hood := v.CameraPoints()
	sh := d.Shape
	rest := make([]float32, 0, len(v.Body.Nodes)*3)
	for _, n := range v.Body.Nodes {
		rest = append(rest, float32(n.Rest.X), float32(n.Rest.Y), float32(n.Rest.Z))
	}
	b := v.Build()
	// Per node: part index and whether it belongs to a bolted (pull-off-able) part.
	nodePart := make([]int, len(v.Body.Nodes))
	bolt := make([]byte, len(v.Body.Nodes))
	for i, n := range v.Body.Nodes {
		nodePart[i] = n.Part
		bolt[i] = '0'
		if _, _, ok := v.PartAt(int32(i)); ok {
			bolt[i] = '1'
		}
	}
	// Wheels at rest (for previews): hub, radius, width.
	var wheels [][5]float64
	for _, wh := range v.Wheels {
		if wh.Detached { // removed in this configuration
			continue
		}
		h := wh.RestHub()
		if wh.Def.Single { // a centre wheel: one wheel, both halves' width
			if wh.Side == 1 {
				continue
			}
			wheels = append(wheels, [5]float64{h.X, h.Y, h.Z, wh.Def.Radius, 2 * wh.Def.Width})
			continue
		}
		wheels = append(wheels, [5]float64{h.X, h.Y, h.Z, wh.Def.Radius, wh.Def.Width})
	}
	writeJSON(rw, map[string]any{
		"struts": tipStruts(v), "buttonReach": buttonReach,
		"wheels": wheels, "nodePart": nodePart, "bolt": string(bolt), "removed": v.RemovedNodes(), "hidden": hiddenTris(v),
		"def": d.ID, "name": d.Name, "nodes": len(v.Body.Nodes), "tris": tris, "mats": mats, "triPart": triPart,
		"color": d.Color, "eye": eye, "hood": hood, "rest": rest, "rust": d.HasExtra("rust"),
		"anchors": b.Anchors, "decor": b.Decor, "lattices": b.Lattices, "interior": d.Look.Cabin,
		"rim": d.Look.RimColor, "spokes": d.Look.Spokes,
		"length": sh.Wheelbase + sh.FrontOverhang + sh.RearOverhang,
	})
}

type frameRequest struct {
	Input struct {
		Throttle, Brake, Steer, Clutch, Handbrake float64
	} `json:"input"`
	Cmds []struct {
		Cmd string  `json:"cmd"`
		Arg string  `json:"arg"`
		Val float64 `json:"val"`
	} `json:"cmds"`
	// Interaction mode (O key): start / move / release a grab.
	Grab *struct {
		Start *struct {
			Kind  string `json:"kind"`
			ID    int32  `json:"id"`
			Node  int32  `json:"node"`
			Wheel int    `json:"wheel"`
			Whole bool   `json:"whole"`
		} `json:"start"`
		Target   [3]float64 `json:"target"`
		Spin     float64    `json:"spin"`
		Strength float64    `json:"strength"`
		Release  bool       `json:"release"`
	} `json:"grab"`
	// On foot (Forest of the Forgotten): movement relative to the look yaw.
	Walk *struct {
		F, S float64
		Run  bool
		Yaw  float64
	} `json:"walk"`
	Fly    *flyInput `json:"fly"`    // flying the plane (plane.go)
	Need   []int32   `json:"need"`   // rigid vehicles whose shape the client lacks: send them in full
	Client string    `json:"client"` // id of the browser tab sending the frame
	Focus  *bool     `json:"focus"`  // whether that tab has keyboard focus (absent: assumed)
	Repair bool      `json:"repair"` // repair key held
	Refuel bool      `json:"refuel"` // refuel key held
}

type wheelState struct {
	P   [3]float32 `json:"p"`
	Q   [4]float32 `json:"q"`
	R   float32    `json:"r"`
	W   float32    `json:"w"`
	Off bool       `json:"off,omitempty"`
	// Hide: the second half of a centre wheel (AxleDef.Single); the first
	// half is sent with the whole wheel's width and drawn as the wheel.
	Hide bool `json:"hide,omitempty"`
}

type vehicleState struct {
	ID      int32        `json:"id"`
	Def     string       `json:"def"`
	Nodes   []float32    `json:"nodes"`
	Vis     string       `json:"vis"` // '1' visible, '0' torn off, per triangle
	Off     []int32      `json:"off"` // nodes that left with detached parts
	Steer   float32      `json:"steer"`
	Wheels  []wheelState `json:"wheels"`
	Asleep  bool         `json:"asleep,omitempty"` // not moving: the client may reuse its mesh
	Towing  int32        `json:"towing,omitempty"` // the vehicle coupled to this one (truck <-> trailer)
	Traffic bool         `json:"traffic,omitempty"`
	Paint   *[3]float32  `json:"paint,omitempty"` // traffic cars' own colour
	Head    bool         `json:"head,omitempty"`  // headlights switched on
	High    bool         `json:"high,omitempty"`  // high beams
	Tip     *tipState    `json:"tip,omitempty"`   // dump truck tipping body
	Smoke   *smokeState  `json:"smoke,omitempty"` // engine smoke from real damage
	Nitro   bool         `json:"nitro,omitempty"` // nitro burning right now (exhaust flames)
	// Pose is the body frame (centre x, y, z, rotation w, x, y, z). A rigid
	// vehicle (gliding distant traffic, or parked and asleep) keeps its
	// shape: its nodes and skin are left out and the client places the
	// shape it already has (refreshed in full every rigidRefresh frames).
	Pose  [7]float32 `json:"pose"`
	Rigid bool       `json:"rigid,omitempty"`
}

// rigidRefresh: a rigid vehicle's full shape is still sent every this many
// frames (so a client that has just joined, or reloaded the map, gets it).
const rigidRefresh = 30

// smokeState: where an engine smokes from, how much (0..1) and what kind
// (steam, oil, black).
type smokeState struct {
	P    [3]float32 `json:"p"`
	K    float32    `json:"k"`
	Kind string     `json:"kind"`
}

// tipState is a dump truck's tipper for the client: ram extension, the
// command running (+1 raising, -1 lowering), the body angle and how long
// each button (raise, lower) still shows pressed.
type tipState struct {
	Pos     float32    `json:"pos"`
	Cmd     int        `json:"cmd"`
	Angle   float32    `json:"angle"`
	Pressed [2]float32 `json:"pressed"`
}

type debrisState struct {
	ID     int32     `json:"id"`
	Owner  int32     `json:"owner"`           // vehicle it came from (its livery stays on it)
	Cargo  bool      `json:"cargo,omitempty"` // a piece of load (rock): drawn as a lump, not from the vehicle mesh
	Def    string    `json:"def"`
	Name   string    `json:"name"`
	Orig   []int32   `json:"orig,omitempty"`
	Nodes  []float32 `json:"nodes"`
	Wheel  any       `json:"wheel,omitempty"`
	Asleep bool      `json:"asleep"`
}

func f3(v Vec3) [3]float32 { return [3]float32{float32(v.X), float32(v.Y), float32(v.Z)} }
func f4(q Quat) [4]float32 {
	return [4]float32{float32(q.W), float32(q.X), float32(q.Y), float32(q.Z)}
}

func (s *server) handleFrame(rw http.ResponseWriter, r *http.Request) {
	var req frameRequest
	if r.Method == http.MethodPost {
		json.NewDecoder(r.Body).Decode(&req)
	}
	s.framing.Add(1) // the physics loop waits for this frame (see simLoop)
	defer s.framing.Add(-1)
	s.mu.Lock()
	defer s.mu.Unlock()
	for _, c := range req.Cmds {
		s.command(c.Cmd, c.Arg, c.Val)
	}
	w := s.w
	if !s.controls(&req) { // another tab is driving: this one only watches
		req.Input = frameRequest{}.Input
		req.Grab, req.Walk, req.Fly = nil, nil, nil
		req.Repair, req.Refuel = false, false
	} else if g := req.Grab; g != nil {
		target := V(g.Target[0], g.Target[1], g.Target[2])
		strength := g.Strength
		if strength <= 0 {
			strength = world.DefaultStrength
		}
		switch {
		case g.Release:
			w.EndGrab()
		case g.Start != nil:
			w.StartGrab(world.GrabRequest{Kind: g.Start.Kind, ID: g.Start.ID, Node: g.Start.Node,
				Wheel: g.Start.Wheel, Whole: g.Start.Whole}, target, strength)
		default:
			w.UpdateGrab(target, g.Spin, strength)
		}
	}
	in := req.Input
	if !s.controlling {
		// keep the driving tab's controls as they are
	} else if s.walker != nil {
		dt := s.frameDt()
		if wk := req.Walk; wk != nil {
			s.walker.Step(w.Env, s.footprints(), Clamp(wk.F, -1, 1), Clamp(wk.S, -1, 1), wk.Run, wk.Yaw, dt)
		}
	} else if s.flying { // the car waits with the handbrake on
		w.With(s.player, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Handbrake: 1} })
	} else {
		w.With(s.player, func(v *vehicle.Vehicle) {
			v.Input = vehicle.Input{
				Throttle: Clamp(in.Throttle, 0, 1), Brake: Clamp(in.Brake, 0, 1), Steer: Clamp(in.Steer, -1, 1),
				Clutch: Clamp(in.Clutch, 0, 1), Handbrake: Clamp(in.Handbrake, 0, 1),
			}
		})
	}
	s.updateForest(w, req.Repair)
	s.updateTraffic(w)

	resp := map[string]any{
		"map": s.mapName, "mapVersion": s.mapVersion, "player": s.player,
		"paused": w.Paused, "timeScale": w.TimeScale, "simTime": w.SimTime(),
	}
	if time.Now().Before(s.statusUntil) {
		resp["status"] = s.status
	}
	towing := map[int32]int32{}
	for _, id := range w.IDs() {
		if o := w.Coupled(id); o != 0 {
			towing[id] = o
		}
	}
	for _, e := range w.TakeEvents() {
		if e.Kind == "unhitched" && e.Vehicle == s.player {
			s.say(e.Name)
		}
	}
	inReach := w.TrailerInReach(s.player) != 0
	night := world.IsNight(w.Hour()) // read before w.With: the world lock is not re-entrant
	var vs []vehicleState
	s.frameN++
	need := map[int32]bool{}
	for _, id := range req.Need {
		need[id] = true
	}
	for _, id := range w.IDs() {
		asleep := w.VehicleAsleep(id)
		rigid := id != s.player && (asleep || w.VehicleKinematic(id)) && (s.frameN+int(id))%rigidRefresh != 0 && !need[id]
		w.With(id, func(v *vehicle.Vehicle) {
			st := vehicleState{ID: id, Def: v.Def.ID, Nodes: make([]float32, 0, len(v.Body.Nodes)*3), Asleep: asleep, Towing: towing[id]}
			if c := s.traffic.IsTraffic(id); c != nil {
				v.Lights.Head = night // traffic drives with dipped lights after dark
			}
			st.Head, st.High = v.Lights.Head, v.Lights.High
			st.Pose = [7]float32{float32(v.Frame.C.X), float32(v.Frame.C.Y), float32(v.Frame.C.Z),
				float32(v.Frame.Q.W), float32(v.Frame.Q.X), float32(v.Frame.Q.Y), float32(v.Frame.Q.Z)}
			st.Rigid = rigid
			_, _, st.Nitro = v.Nitro()
			if p, k, kind := v.EngineSmoke(); k > 0 {
				st.Smoke = &smokeState{P: f3(p), K: float32(k), Kind: kind}
			}
			if v.HasTipper() {
				pos, c := v.TipperState()
				pr := v.ButtonPressed()
				st.Tip = &tipState{Pos: float32(pos), Cmd: c, Angle: float32(v.TipperAngle()), Pressed: [2]float32{float32(pr[0]), float32(pr[1])}}
			}
			if c := s.traffic.IsTraffic(id); c != nil {
				st.Traffic = true
				if c.Tint {
					p := c.Paint
					st.Paint = &p
				}
			}
			for i := range v.Body.Nodes {
				if rigid {
					break // the client already has the shape
				}
				p := v.Body.Nodes[i].Pos
				st.Nodes = append(st.Nodes, float32(p.X), float32(p.Y), float32(p.Z))
			}
			for i := range v.Body.Nodes {
				if v.Body.Nodes[i].Disabled {
					st.Off = append(st.Off, int32(i))
				}
			}
			st.Steer = float32(v.Telemetry().SteerAngle)
			if !rigid {
				vis := make([]byte, len(v.Body.Tris))
				for i := range v.Body.Tris {
					vis[i] = '0'
					if v.Body.TriVisible(&v.Body.Tris[i]) {
						vis[i] = '1'
					}
				}
				st.Vis = string(vis)
			}
			for _, wh := range v.Wheels {
				ws := wheelState{
					P: f3(wh.HubPos), Q: f4(wh.Rot.Mul(QuatFromAxisAngle(V(0, 1, 0), wh.Angle))),
					R: float32(wh.Def.Radius), W: float32(wh.Def.Width), Off: wh.Detached,
				}
				if wh.Def.Single { // one centre wheel: draw the first half as the whole wheel
					ws.W *= 2
					ws.Hide = wh.Side == 1
				}
				st.Wheels = append(st.Wheels, ws)
			}
			vs = append(vs, st)
			if id == s.player {
				resp["telemetry"] = telemetryJSON(v)
				if v.HitchNode() >= 0 {
					resp["tow"] = map[string]any{"coupled": towing[id], "inReach": inReach}
				}
				// Secret achievement: touching the world boundary on any map
				// except the testing map. Unlocks (and notifies) only once.
				if v.BoundaryHit {
					v.BoundaryHit = false
					if w.Env.Achievements {
						if first, _ := s.ach.Unlock(achievements.EndOfWorld.ID); first {
							s.newAch = append(s.newAch, achievementJSON(achievements.EndOfWorld))
						}
					}
				}
			}
		})
	}
	resp["vehicles"] = vs
	resp["traffic"] = s.trafficJSON(w)
	s.updateFuel(w, req.Refuel, resp)
	var ds []debrisState
	for _, d := range w.Debris() {
		st := debrisState{ID: d.ID, Owner: d.Owner, Cargo: d.Cargo, Def: d.Def, Name: d.Name, Orig: d.Orig, Asleep: d.Asleep()}
		for _, n := range d.Body.Nodes {
			st.Nodes = append(st.Nodes, float32(n.Pos.X), float32(n.Pos.Y), float32(n.Pos.Z))
		}
		if d.Wheel != nil {
			st.Wheel = d.Wheel
		}
		ds = append(ds, st)
	}
	resp["debris"] = ds
	var dm []map[string]any
	for _, d := range w.Dummies() {
		nodes := make([]float32, 0, len(d.Body.Nodes)*3)
		for _, n := range d.Body.Nodes {
			nodes = append(nodes, float32(n.Pos.X), float32(n.Pos.Y), float32(n.Pos.Z))
		}
		e := map[string]any{"id": d.ID, "nodes": nodes}
		if d.Seat != nil {
			e["seat"] = d.Seat
		}
		dm = append(dm, e)
	}
	resp["dummies"] = dm
	if g := w.CurrentGrab(); g != nil {
		resp["grab"] = g
	}
	s.stepPlane(w, req.Fly, resp)
	s.stepAir(w, resp)
	if s.walker != nil { // on foot (any map)
		of := map[string]any{"pos": f3(s.walker.Pos), "yaw": s.walker.Yaw, "eye": forest.EyeHeight}
		if id, ok := s.reachableCar(); ok {
			w.With(id, func(v *vehicle.Vehicle) { of["door"] = v.Def.Name })
		}
		resp["onfoot"] = of
	}
	s.updateMissions(w, resp)
	s.updateCampaign(w, resp)
	s.updateChallenges(w, resp)
	s.updateJobs(w, resp)
	s.updateTasks(w, resp)
	s.forestJSON(w, resp)
	resp["achievements"] = s.ach.List()
	resp["mapAchievements"] = w.Env.Achievements
	if len(s.newAch) > 0 {
		resp["unlocked"] = s.newAch
		s.newAch = nil
	}
	writeJSON(rw, resp)
}

// updateMissions advances the secret missions by the simulated time since
// the last frame and adds their state to the frame response.
func (s *server) updateMissions(w *world.World, resp map[string]any) {
	now := w.SimTime()
	dt := now - s.missionT
	s.missionT = now
	if dt < 0 || dt > 1 {
		dt = 0
	}
	hour := w.Hour()
	var p *missions.Player
	if s.campaign.Active() < 0 { // secret missions rest while a campaign mission runs
		w.With(s.player, func(v *vehicle.Vehicle) { p = missions.PlayerOf(v) })
	}
	view, events := s.missions.Update(missions.Ctx{Env: w.Env, Map: s.mapName, Night: world.IsNight(hour), Dt: dt, Player: p})
	for _, e := range events {
		switch e.Kind {
		case "achievement":
			if d, ok := achievements.Lookup(e.ID); ok {
				s.newAch = append(s.newAch, achievementJSON(d))
			}
			continue
		case "reward":
			if e.ID == missions.RewardSparrowTuned {
				w.Upgrades[missions.SparrowDef] = true // next Sparrow spawned is the tuned one
				e.Text += " (spawn a Sparrow to drive it)"
			}
		}
		s.missionEv = append(s.missionEv, e)
	}
	resp["hour"] = hour
	resp["night"] = world.IsNight(hour)
	resp["mission"] = view
	if len(s.missionEv) > 0 {
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, s.missionEv...)
		s.missionEv = nil
	}
	resp["secrets"] = s.missions.Catalog()
	resp["unlocks"] = s.prog.Unlocks
	resp["sparrowKm"] = s.prog.Distance(missions.SparrowDef)
}

func telemetryJSON(v *vehicle.Vehicle) map[string]any {
	t := v.Telemetry()
	nitroOn, nitroCharge, _ := v.Nitro()
	var wheels []map[string]any
	surfaces := make([]string, 0, len(v.Wheels))
	maxSlip, contact := 0.0, 0
	for i, wd := range v.Damage.Wheels {
		wh := v.Wheels[i]
		wheels = append(wheels, map[string]any{"toe": wd.Toe, "camber": wd.Camber, "flat": wd.Flat,
			"broken": wd.Broken, "spring": wd.Spring, "off": wh.Detached})
		if wh.Contact {
			contact++
			maxSlip = math.Max(maxSlip, math.Max(math.Abs(wh.Result.SlipRatio)-0.12, math.Abs(wh.Result.SlipAngle)-0.1))
			surfaces = append(surfaces, env.Surfaces[wh.Surface].Name)
		}
	}
	var engineParts any // per-component engine damage (nil: no combustion engine)
	if v.HasEngineParts() {
		engineParts = v.Damage.EngineParts
	}
	return map[string]any{
		"engineParts": engineParts,
		"pos":         f3(t.Pos), "rot": f4(t.Rot), "speed": t.Speed, "rpm": t.RPM, "redline": t.RedlineRPM,
		"gear": t.Gear, "automatic": t.Automatic, "throttle": t.Throttle, "brake": t.Brake, "clutch": t.Clutch,
		"engineHealth": t.EngineHealth, "engineTemp": t.EngineTemp, "coolant": t.Coolant,
		"damage": t.Damage, "latG": t.LatG, "longG": t.LongG, "abs": t.ABSActive, "tcs": t.TCSActive,
		"esc": v.ESCActive(), "structure": v.Damage.Structure,
		"running": v.EngineRunning(), "misfire": v.EngineMisfire(), "oil": v.OilLevel(),
		"odometer": t.Odometer, "parts": v.Damage.Parts, "wheels": wheels, "detached": detachedParts(v),
		"slip": maxSlip, "contact": contact, "surfaces": surfaces, "ignition": !v.KeyOff, "noExhaust": v.NoExhaust,
		"fuel": v.Fuel, "tank": v.Def.Tank(), "fuelRate": v.FuelRate, "diesel": v.Def.Diesel(),
		"nitro": nitroCharge, "nitroOn": nitroOn,
		"options": map[string]bool{
			"abs": v.Assists.ABS, "tcs": v.Assists.TCS, "steer_assist": v.Assists.SteerAssist, "esc": v.Assists.ESC,
			"arcade_reverse": v.Assists.ArcadeReverse, "automatic": v.PT.Automatic,
			"diff_lock": v.DiffLocked(), "auto_clutch": v.PT.AutoClutch,
		},
	}
}

// command executes a menu/key command. Called with s.mu held.
func (s *server) command(cmd, arg string, val float64) {
	w := s.w
	if s.planeCommand(cmd) {
		return
	}
	if s.walker != nil && s.forest == nil {
		switch cmd {
		case "recover", "respawn", "park", "trailer", "hitch", "ignition", "seat_dummy", "teleport", "shift_up", "shift_down", "option":
			s.say("Get in a vehicle first (" + "Enter at its door)")
			return
		}
	}
	switch cmd {
	case "shift_up":
		w.With(s.player, func(v *vehicle.Vehicle) { v.ShiftUp() })
	case "shift_down":
		w.With(s.player, func(v *vehicle.Vehicle) {
			n := v.PT.Refused
			v.ShiftDown()
			if v.PT.Refused > n {
				s.say("Too fast for a lower gear: it would over-rev the engine")
			}
		})
	case "enter_exit":
		s.enterExit()
	case "plane": // P: the plane, on this map's runway
		s.takePlane()
	case "recover":
		if s.blockedInForest("recover") || s.blockedByCampaign() {
			return
		}
		w.Reset(s.player, false)
		s.say("Vehicle repaired and set upright")
	case "respawn":
		if s.blockedInForest("respawn") || s.blockedByCampaign() {
			return
		}
		w.Reset(s.player, true)
		s.say("Vehicle repaired and returned to spawn")
	case "option":
		w.With(s.player, func(v *vehicle.Vehicle) {
			var on bool
			switch arg {
			case "abs":
				v.Assists.ABS = !v.Assists.ABS
				on = v.Assists.ABS
			case "tcs":
				v.Assists.TCS = !v.Assists.TCS
				on = v.Assists.TCS
			case "esc":
				v.Assists.ESC = !v.Assists.ESC
				on = v.Assists.ESC
			case "steer_assist":
				v.Assists.SteerAssist = !v.Assists.SteerAssist
				on = v.Assists.SteerAssist
			case "arcade_reverse":
				v.Assists.ArcadeReverse = !v.Assists.ArcadeReverse
				on = v.Assists.ArcadeReverse
			case "automatic":
				v.SetAutomatic(!v.PT.Automatic)
				on = v.PT.Automatic
			case "diff_lock":
				v.SetDiffLock(!v.DiffLocked())
				on = v.DiffLocked()
			case "auto_clutch":
				v.PT.AutoClutch = !v.PT.AutoClutch
				on = v.PT.AutoClutch
			default:
				return
			}
			s.say(fmt.Sprintf("%s: %v", arg, map[bool]string{true: "on", false: "off"}[on]))
		})
	case "pause":
		w.Paused = !w.Paused
		s.say(map[bool]string{true: "Physics paused", false: "Physics running"}[w.Paused])
	case "timescale":
		s.timeScale = Clamp(val, 0.05, 1)
		w.TimeScale = s.timeScale
	case "vehicle":
		if s.blockedInForest("vehicle") {
			return
		}
		pos, yaw, ok := s.playerPose()
		if s.walker != nil { // on foot: the new vehicle appears in front of you and you get in
			yaw = s.walker.Yaw
			pos = s.walker.Pos.Add(V(math.Cos(yaw), math.Sin(yaw), 0).Scale(4))
			ok = true
		}
		if !ok {
			return
		}
		if s.lockedNotice(arg) {
			return
		}
		if d, err := vehicle.Lookup(arg); err == nil && d.Category == vehicle.CategoryTrailer {
			s.say("A trailer can't be driven: spawn it from the vehicle menu and tow it with a truck")
			return
		}
		id, err := w.SpawnAt(arg, pos, yaw)
		if err != nil {
			s.say(err.Error())
			return
		}
		if s.walker != nil {
			s.parked = append(s.parked, s.player) // the car you walked away from stays where it is
			s.walker = nil
		} else {
			w.Remove(s.player)
		}
		s.player = id
		w.With(id, func(v *vehicle.Vehicle) { s.say("Driving " + v.Def.Name) })
	case "park":
		if s.blockedInForest("park") || s.lockedNotice(arg) {
			return
		}
		pos, yaw, ok := s.playerPose()
		if !ok {
			return
		}
		ahead := pos.Add(V(math.Cos(yaw), math.Sin(yaw), 0).Scale(15))
		id, err := w.SpawnAt(arg, ahead, yaw+math.Pi/2)
		if err != nil {
			s.say(err.Error())
			return
		}
		w.With(id, func(v *vehicle.Vehicle) { v.Input.Handbrake = 1 })
		s.parked = append(s.parked, id)
		s.say(fmt.Sprintf("Parked a crash target ahead (%d parked)", len(s.parked)))
	case "trailer": // park a trailer behind the player
		if s.blockedInForest("trailer") || s.walker != nil {
			return
		}
		id, err := w.SpawnTrailer(arg, s.player)
		if err != nil {
			s.say(err.Error())
			return
		}
		s.parked = append(s.parked, id)
		canTow := false
		w.With(s.player, func(v *vehicle.Vehicle) { canTow = v.HitchNode() >= 0 })
		if canTow {
			s.say("Trailer parked behind you: reverse up to it and press K to hitch")
		} else {
			s.say("Trailer parked behind you. Only trucks can tow it (pick one in the vehicle menu, J)")
		}
	case "traffic": // traffic settings (JSON), from the menu
		var set traffic.Settings
		if err := json.Unmarshal([]byte(arg), &set); err != nil {
			return
		}
		s.trafficSet = set.Normalize()
		if s.forest != nil {
			return
		}
		was := s.traffic.Settings().Enabled
		s.traffic.Apply(s.trafficSet)
		switch {
		case set.Enabled && !was && !s.traffic.Available():
			s.say("Traffic is on, but this map has no roads for it")
		case set.Enabled && !was:
			s.say("Traffic on")
		case !set.Enabled && was:
			s.say("Traffic off")
		}
	case "fuel_rate": // menu: fuel use off (0), realistic (1), game (6), fast (15)
		s.fuelScale = Clamp(val, 0, 20)
		w.With(s.player, func(v *vehicle.Vehicle) { v.FuelScale = s.fuelScale })
	case "fuel_delivery": // menu: a can of fuel brought to you
		got := 0.0
		w.With(s.player, func(v *vehicle.Vehicle) { got = v.Refuel(15) })
		if got > 0 {
			s.say(fmt.Sprintf("Emergency fuel delivered: %.0f L", got))
		} else {
			s.say("Your tank is full")
		}
	case "hitch": // K: hitch / unhitch the trailer
		if s.walker != nil {
			return
		}
		if o := w.Unhitch(s.player); o != 0 {
			s.say("Trailer unhitched: the jockey wheel is down and its brake is on")
			return
		}
		if _, err := w.Hitch(s.player); err != nil {
			s.say(strings.ToUpper(err.Error()[:1]) + err.Error()[1:])
			return
		}
		s.say("Trailer hitched (K to unhitch)")
	case "dummy": // crash test dummy 12 m ahead of the player
		pos, yaw, ok := s.playerPose()
		if !ok {
			return
		}
		ahead := pos.Add(V(math.Cos(yaw), math.Sin(yaw), 0).Scale(12))
		w.SpawnDummy(ahead, yaw+math.Pi)
		s.say(fmt.Sprintf("Crash test dummy spawned (%d/%d)", len(w.Dummies()), world.MaxDummies))
	case "time": // set the time of day (hours)
		if s.forest != nil {
			s.say("The night here doesn't end.")
			return
		}
		w.SetHour(val)
		s.say(fmt.Sprintf("Time set to %02d:%02d", int(val)%24, int(math.Mod(val, 1)*60)))
	case "goto": // developer: move the player to "x,y,yaw"
		var x, y, yaw float64
		if _, err := fmt.Sscanf(arg, "%g,%g,%g", &x, &y, &yaw); err != nil || !s.dev {
			return
		}
		if s.walker != nil {
			s.walker.Pos = V(x, y, w.Env.Terrain.Height(x, y))
			s.walker.Yaw = yaw
			return
		}
		def := "sedan"
		w.With(s.player, func(v *vehicle.Vehicle) { def = s.freeDef(v.Def.ID) })
		if id, err := w.SpawnAt(def, V(x, y, 0), yaw); err == nil {
			w.Remove(s.player)
			s.player = id
		}
	case "launch": // developer: set the player's forward speed (m/s)
		if s.dev {
			w.With(s.player, func(v *vehicle.Vehicle) { v.Launch(val) })
		}
	case "abort_mission":
		s.missions.Abort("Mission abandoned.")
		s.campaign.Abort("Mission abandoned.")
		s.jobs.Abort("Mission abandoned.")
	case "challenge_start": // the Challenges page: play challenge val
		s.startChallenge(int(val))
	case "challenge_abort":
		s.challenges.Abort("Challenge abandoned.")
	case "job_start": // the Missions page: play mission val
		s.startJob(int(val))
	case "job_abort":
		s.jobs.Abort("Mission abandoned.")
	case "task_start": // the Tasks page: start task arg on this map
		if s.campaign.Active() >= 0 || s.challenges.Active() >= 0 || s.jobs.Active() >= 0 {
			s.say("Finish or abandon the running mission or challenge first")
			return
		}
		if err := s.tasks.Start(w.Env, s.mapName, arg, s.taskPlayer(w)); err != nil {
			s.say(err.Error())
		}
	case "task_abort":
		s.tasks.Abort("Task abandoned.")
	case "campaign_start": // the campaign screen: play mission val (0-based)
		s.startCampaign(int(val))
	case "campaign_abort":
		s.campaign.Abort("Mission abandoned.")
	case "tipper": // a dump truck's control buttons (arg raise | lower, val = truck id), pressed on foot
		s.pressTipper(int32(val), arg == "raise")
	case "lights": // L: headlights (arg head | high | on | off)
		if s.walker != nil {
			return
		}
		w.With(s.player, func(v *vehicle.Vehicle) {
			if !v.SetLights(arg) {
				s.say("No battery: the lights are dead")
			}
		})
	case "nitro": // Ё (Backquote): nitro on / off
		if s.walker != nil {
			return
		}
		w.With(s.player, func(v *vehicle.Vehicle) {
			switch {
			case v.Def.Powertrain.Engine.Electric:
				s.say("No nitro on an electric motor")
			case v.ToggleNitro():
				s.say("Nitro ON (floor it)")
			default:
				if _, c, _ := v.Nitro(); c <= 0.02 {
					s.say("Nitro bottle empty: it refills while switched off")
				} else {
					s.say("Nitro off")
				}
			}
		})
	case "ignition": // I: the driver's ignition switch
		if s.walker != nil {
			s.say("You're on foot")
			return
		}
		w.With(s.player, func(v *vehicle.Vehicle) {
			v.KeyOff = !v.KeyOff
			if v.KeyOff {
				s.say("Ignition off: engine stopped (I to start)")
			} else {
				s.say("Ignition on")
			}
		})
	case "seat_dummy": // V: a dummy in the driver's seat (toggle); "next": the next free seat
		s.seatDummy(arg == "next")
	case "clear_dummies":
		w.ClearDummies()
	case "clear_debris":
		w.ClearDebris()
	case "clear_parked":
		for _, id := range s.parked {
			w.Remove(id)
		}
		s.parked = nil
	case "teleport":
		if s.blockedInForest("teleport") {
			return
		}
		sp := w.Env.SafeSpawn(w.Env.SpawnByName(arg))
		def := "sedan"
		w.With(s.player, func(v *vehicle.Vehicle) { def = s.freeDef(v.Def.ID) })
		if id, err := w.SpawnAt(def, sp.Pos, sp.Yaw); err == nil {
			w.Remove(s.player)
			s.player = id
			s.say("Teleported to " + sp.Name)
		}
	case "map":
		def := "sedan"
		w.With(s.player, func(v *vehicle.Vehicle) { def = v.Def.ID })
		if err := s.loadMap(arg, def); err != nil {
			s.say(err.Error())
			return
		}
		s.say("Loaded map " + arg)
	}
}

func (s *server) playerPose() (Vec3, float64, bool) {
	var pos Vec3
	var yaw float64
	ok := s.w.With(s.player, func(v *vehicle.Vehicle) {
		pos = v.Frame.C
		f := v.Frame.Dir(V(1, 0, 0))
		yaw = math.Atan2(f.Y, f.X)
	})
	return pos, yaw, ok
}

func writeJSON(rw http.ResponseWriter, v any) {
	rw.Header().Set("Content-Type", "application/json")
	rw.Header().Set("Cache-Control", "no-store")
	json.NewEncoder(rw).Encode(v)
}

// detachedParts lists parts that have physically come off the vehicle.
func detachedParts(v *vehicle.Vehicle) []string {
	count, gone := map[int]int{}, map[int]int{}
	removed := map[int32]bool{} // taken off by the configuration: not lost
	for _, i := range v.RemovedNodes() {
		removed[i] = true
	}
	for i, n := range v.Body.Nodes {
		if removed[int32(i)] {
			continue
		}
		count[n.Part]++
		if n.Disabled {
			gone[n.Part]++
		}
	}
	var out []string
	for p, g := range gone {
		if g*2 > count[p] {
			out = append(out, vehicle.Part(p).String())
		}
	}
	return out
}

// --- Forest of the Forgotten ---------------------------------------------------

// blockedInForest refuses commands that would replace or magically repair
// the mode's vehicles (ghost cars must be repaired by hand).
func (s *server) blockedInForest(cmd string) bool {
	if s.forest == nil {
		return false
	}
	switch cmd {
	case "recover", "respawn":
		if s.walker == nil && s.forest.Car(s.player) == nil {
			return false // the Ridgeback can be recovered as usual
		}
		s.say("Nothing out here gets fixed that easily.")
	default:
		s.say("The forest keeps what it has. (Not available in this mode.)")
	}
	return true
}

// frameDt is the simulated time since the last walker update.
// controls reports whether a frame's controls apply: frames from the tab
// with keyboard focus always do (it becomes the driver), and so do those
// of the driving tab, or of any tab once no tab has had focus for a
// second (a single unfocused window still steers its own car).
func (s *server) controls(req *frameRequest) bool {
	now := time.Now()
	focused := req.Focus == nil || *req.Focus
	if focused {
		s.driver, s.driverSeen = req.Client, now
	}
	s.controlling = focused || req.Client == s.driver || now.Sub(s.driverSeen) > time.Second
	return s.controlling
}

func (s *server) frameDt() float64 {
	now := s.w.SimTime()
	dt := now - s.walkT
	s.walkT = now
	return Clamp(dt, 0, 0.25) // slow frames still move you (capped)
}

// footprints are the plan-view boxes of all vehicles (walker collision,
// door reach).
func (s *server) footprints() []forest.Footprint {
	var out []forest.Footprint
	for _, id := range s.w.IDs() {
		s.w.With(id, func(v *vehicle.Vehicle) {
			sh := v.Def.Shape
			f := v.Frame.Dir(V(1, 0, 0))
			f.Z = 0
			if f.Len() < 1e-6 {
				return
			}
			out = append(out, forest.Footprint{ID: id, C: v.Frame.C, Fwd: f.Norm(),
				HalfLen: sh.Wheelbase/2 + math.Max(sh.FrontOverhang, sh.RearOverhang), HalfWide: sh.HalfWidth})
		})
	}
	return out
}

// reachableCar returns the vehicle whose side the walker can reach.
func (s *server) reachableCar() (int32, bool) {
	best, bestGap := int32(0), forest.DoorReach
	for _, f := range s.footprints() {
		trailer := false
		s.w.With(f.ID, func(v *vehicle.Vehicle) { trailer = v.Def.Category == vehicle.CategoryTrailer })
		if trailer {
			continue
		}
		if g := f.Gap(s.walker.Pos); g < bestGap {
			best, bestGap = f.ID, g
		}
	}
	return best, best != 0
}

// buttonReach is how far from a tipper button a player on foot can press it.
const buttonReach = 2.2

// pressTipper presses a dump truck's raise (green) or lower (red) button.
// The buttons are on the outside of the chassis: you have to get out and
// walk up to them.
func (s *server) pressTipper(id int32, raise bool) {
	if s.walker == nil {
		s.say("The tipper buttons are outside: get out of the truck (Enter) and walk up to them")
		return
	}
	eye := s.walker.Pos.Add(V(0, 0, 1.6))
	s.w.With(id, func(v *vehicle.Vehicle) {
		if !v.HasTipper() {
			return
		}
		if d := v.TipperButton(raise).Sub(eye).Len(); d > buttonReach+0.6 {
			s.say("Walk up to the control panel to press its buttons")
			return
		}
		dir := -1
		if raise {
			dir = 1
		}
		s.say(v.OperateTipper(dir))
	})
}

// enterExit climbs out of the current vehicle, or into the one in reach.
func (s *server) enterExit() {
	w := s.w
	if s.boardPlane() {
		return
	}
	if s.walker != nil {
		id, ok := s.reachableCar()
		if !ok {
			s.say("Walk up to a vehicle's door to get in")
			return
		}
		locked := false
		w.With(id, func(v *vehicle.Vehicle) { locked = vehicle.LockedFor(v.Def.ID, s.prog.Has) })
		if locked && id != s.campaign.Vehicle() && id != s.jobs.Vehicle() {
			var hint string
			w.With(id, func(v *vehicle.Vehicle) { hint = v.Def.Name + " isn't yours yet: " + vehicle.LockHint(v.Def.ID) })
			s.say("🔒 The " + hint)
			return
		}
		if s.traffic.Release(id) { // you took a traffic car: its driver is gone
			s.parked = append(s.parked, id)
		}
		s.walker, s.player = nil, id
		w.With(id, func(v *vehicle.Vehicle) {
			v.Input = vehicle.Input{}
			if s.forest == nil {
				s.say("You get into the " + v.Def.Name)
			}
		})
		if s.forest != nil {
			if g := s.forest.Car(id); g != nil && g.State == forest.Dormant {
				s.say("You climb in. It's cold, and it smells of old rain.")
			}
		}
		return
	}
	var pos, left, fwd Vec3
	var speed, hw float64
	w.With(s.player, func(v *vehicle.Vehicle) {
		pos, speed, hw = v.Frame.C, v.Frame.V.Len(), v.Def.Shape.HalfWidth
		left, fwd = v.Frame.Dir(V(0, 1, 0)), v.Frame.Dir(V(1, 0, 0))
		v.Input = vehicle.Input{Handbrake: 1}
	})
	if speed > 3 {
		s.say("Stop first.")
		return
	}
	// Driver's side if there's room and the door opens, else the other side.
	var jam map[string]bool
	w.With(s.player, func(v *vehicle.Vehicle) {
		jam = map[string]bool{}
		for _, d := range v.Damage.Structure.JammedDoors {
			jam[d] = true
		}
	})
	sides, msg := []float64{1, -1}, "You get out (Enter at a door to get back in)"
	if jam["door_fl"] && !jam["door_fr"] {
		sides, msg = []float64{-1, 1}, "The driver's door is jammed: you climb out the other side"
	} else if jam["door_fl"] && jam["door_fr"] {
		msg = "Both front doors are jammed: you kick out through the window"
	}
	for i, side := range sides {
		p := pos.Add(left.Scale(side * (hw + 0.6))).Sub(fwd.Scale(0.2))
		p.Z = w.Env.Terrain.Height(p.X, p.Y)
		if len(w.Env.SideContacts(p.Add(V(0, 0, 1)), 0.3, nil)) == 0 || i == len(sides)-1 {
			s.walker = &forest.Walker{Pos: p, Yaw: math.Atan2(fwd.Y, fwd.X)}
			s.walkT = w.SimTime()
			if s.forest == nil {
				s.say(msg)
			}
			return
		}
	}
}

// updateForest advances the ghost cars.
func (s *server) updateForest(w *world.World, repair bool) {
	if s.forest == nil {
		return
	}
	now := w.SimTime()
	dt := Clamp(now-s.forestT, 0, 0.25)
	s.forestT = now
	c := forest.Ctx{Dt: dt, Walker: s.walker, Repair: repair}
	if s.walker == nil {
		c.Inside = s.player
	} else if s.ridgeback != 0 {
		w.With(s.ridgeback, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Handbrake: 1} })
	}
	s.forestEv = append(s.forestEv, s.forest.Update(c)...)
}

// forestJSON adds the mode's state to the frame.
func (s *server) forestJSON(w *world.World, resp map[string]any) {
	if s.forest == nil {
		return
	}
	fr := map[string]any{"cars": s.forest.Cars, "bound": s.forest.BoundCount()}
	if g := s.forest.Car(s.player); g != nil && s.walker == nil {
		fr["inside"] = g
	}
	if len(s.forestEv) > 0 {
		fr["events"] = s.forestEv
		s.forestEv = nil
	}
	if s.walker != nil {
		fr["walker"] = map[string]any{"pos": f3(s.walker.Pos), "yaw": s.walker.Yaw, "eye": forest.EyeHeight}
		if id, ok := s.reachableCar(); ok {
			name := "the car"
			w.With(id, func(v *vehicle.Vehicle) { name = v.Def.Name })
			if g := s.forest.Car(id); g != nil {
				name = "the abandoned car"
				if g.State == forest.BoundS {
					name = "your ghost car"
				}
			}
			fr["door"] = name
		}
		for _, g := range s.forest.Cars {
			var p Vec3
			w.With(g.VehicleID, func(v *vehicle.Vehicle) { p = v.Frame.C })
			if g.Known && math.Hypot(p.X-s.walker.Pos.X, p.Y-s.walker.Pos.Y) < forest.RepairReach+2 {
				fr["canRepair"] = true
			}
		}
	}
	resp["forest"] = fr
}

// seatDummy toggles a crash test dummy in the player vehicle's driver seat,
// or (next) adds one to the next free seat.
func (s *server) seatDummy(next bool) {
	w := s.w
	var seats []vehicle.Seat
	var name string
	if !w.With(s.player, func(v *vehicle.Vehicle) { seats, name = v.Seats(), v.Def.Name }) {
		return
	}
	taken := map[int]bool{}
	for _, d := range w.Occupants(s.player) {
		taken[d.Seat.Seat] = true
	}
	if !next {
		if taken[0] {
			w.UnseatDummies(s.player, 0)
			s.say("Dummy removed from the driver's seat")
			return
		}
		if _, err := w.SeatDummy(s.player, 0); err != nil {
			s.say(err.Error())
			return
		}
		s.say(fmt.Sprintf("Crash test dummy in the driver's seat of the %s (V again to remove)", name))
		return
	}
	for i := range seats {
		if !taken[i] {
			if _, err := w.SeatDummy(s.player, i); err == nil {
				s.say(fmt.Sprintf("Crash test dummy in the %s seat", strings.ReplaceAll(seats[i].Name, "_", " ")))
			}
			return
		}
	}
	n := w.UnseatDummies(s.player, -1)
	s.say(fmt.Sprintf("All seats were full: removed %d dummies", n))
}

// updateTraffic drives the AI traffic by the simulated time since the last
// frame, around the player (or the player on foot).
func (s *server) updateTraffic(w *world.World) {
	now := w.SimTime()
	dt := now - s.trafficT
	s.trafficT = now
	if dt <= 0 || dt > 1 {
		return
	}
	var focus Vec3
	if s.walker != nil {
		focus = s.walker.Pos
	} else if !w.With(s.player, func(v *vehicle.Vehicle) { focus = v.Frame.C }) {
		return
	}
	s.traffic.Update(dt, focus, s.player)
}

// trafficJSON reports the traffic state and the traffic lights near the
// player: for each road through a junction its direction, width and
// light (g, y or r).
func (s *server) trafficJSON(w *world.World) map[string]any {
	set := s.traffic.Settings()
	out := map[string]any{"enabled": set.Enabled, "count": len(s.traffic.Cars()), "target": s.traffic.Target(),
		"available": s.traffic.Available() && s.forest == nil}
	var focus Vec3
	w.With(s.player, func(v *vehicle.Vehicle) { focus = v.Frame.C })
	n := w.Env.Net()
	now := w.SimTime()
	var sig []map[string]any
	for j := range n.Junctions {
		jn := &n.Junctions[j]
		if !jn.Signal || math.Hypot(jn.Pos.X-focus.X, jn.Pos.Y-focus.Y) > 350 {
			continue
		}
		var roads []map[string]any
		for _, r := range jn.Refs {
			_, t := n.Frame(r.Road, r.S)
			green, amber := n.SignalState(j, r.Road, now)
			st := "r"
			if green {
				st = "g"
			} else if amber {
				st = "y"
			}
			roads = append(roads, map[string]any{"dir": [2]float64{t.X, t.Y}, "w": n.Width(r.Road), "st": st})
		}
		sig = append(sig, map[string]any{"p": [3]float64{jn.Pos.X, jn.Pos.Y, jn.Pos.Z}, "box": n.JunctionWidth(j) / 2, "roads": roads})
	}
	out["signals"] = sig
	return out
}

// updateFuel applies the fuel-use setting to the player's vehicle, fills
// the tank while the refuel key is held at a pump (stopped), and adds the
// pump hint, nearest station and low-fuel warnings to the frame.
func (s *server) updateFuel(w *world.World, refuel bool, resp map[string]any) {
	now := w.SimTime()
	dt := Clamp(now-s.fuelT, 0, 0.25)
	s.fuelT = now
	if s.walker != nil {
		return
	}
	var pos Vec3
	var speed, fuel, tank float64
	if !w.With(s.player, func(v *vehicle.Vehicle) {
		v.FuelScale = s.fuelScale
		pos, speed, fuel, tank = v.Frame.C, v.Frame.V.Len(), v.Fuel, v.Def.Tank()
	}) || tank == 0 {
		return
	}
	info := map[string]any{}
	if p, d, ok := w.Env.NearestFuel(pos); ok {
		info["station"] = d
		info["dir"] = [2]float64{p.X - pos.X, p.Y - pos.Y}
		if d < env.FuelReach {
			info["atPump"] = true
			if refuel && speed < 0.5 && fuel < tank {
				w.With(s.player, func(v *vehicle.Vehicle) { s.pumped += v.Refuel(1.5 * dt) }) // 1.5 L/s
				info["filling"] = true
			}
		}
	}
	switch {
	case fuel <= 0 && !s.fuelWarned:
		s.say("Out of fuel! Push on to a petrol station, or call a delivery from the menu (Tab)")
		s.fuelWarned = true
	case fuel > 0.5:
		s.fuelWarned = false
	}
	resp["fuelInfo"] = info
}

// hiddenTris lists the skin triangles a configuration removed (windows).
func hiddenTris(v *vehicle.Vehicle) []int {
	var out []int
	for i, t := range v.Body.Tris {
		if t.Hidden {
			out = append(out, i)
		}
	}
	return out
}

// handleParts lists every removable component of a vehicle configuration
// (?id=sedan@...), by category, for the disassembly menu.
func handleParts(rw http.ResponseWriter, r *http.Request) {
	d, err := vehicle.Lookup(r.URL.Query().Get("id"))
	if err != nil {
		http.Error(rw, err.Error(), http.StatusNotFound)
		return
	}
	writeJSON(rw, map[string]any{"parts": vehicle.RemovableParts(d), "removed": d.Removed})
}

// tipStruts lists a vehicle's hydraulic rams (node pairs) for the client.
func tipStruts(v *vehicle.Vehicle) [][2]int32 { return v.Struts() }
