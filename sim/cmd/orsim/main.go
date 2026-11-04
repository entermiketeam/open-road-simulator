// Command orsim runs the simulation headless: scripted test scenarios with
// printed metrics, a performance benchmark, and PNG wireframe snapshots of
// vehicle bodies (beams coloured by plastic deformation) for inspection.
//
//	orsim -scenario accel -vehicle sports
//	orsim -scenario crash -vehicle sedan -speed 60 -png crash.png
//	orsim -scenario all
//	orsim -bench 8
package main

import (
	"flag"
	"fmt"
	"image"
	"image/color"
	"image/png"
	"math"
	"os"
	"strings"
	"time"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

func main() {
	scenario := flag.String("scenario", "accel", "accel|brake|skidpad|crash|jump|bumps|offroad|all")
	vid := flag.String("vehicle", "sedan", "vehicle id or 'all'")
	speed := flag.Float64("speed", 50, "crash/brake speed (km/h)")
	out := flag.String("png", "", "write a wireframe snapshot of the final state")
	bench := flag.Int("bench", 0, "benchmark N vehicles for 10 simulated seconds")
	flag.Parse()

	if *bench > 0 {
		runBench(*bench)
		return
	}
	ids := []string{*vid}
	if *vid == "all" {
		ids = vehicle.IDs()
	}
	scs := []string{*scenario}
	if *scenario == "all" {
		scs = []string{"accel", "brake", "skidpad", "crash", "jump", "bumps"}
	}
	for _, id := range ids {
		for _, sc := range scs {
			w := newWorld("proving_ground")
			v := runScenario(w, sc, id, *speed)
			if *out != "" && v != nil {
				name := *out
				if len(ids) > 1 || len(scs) > 1 {
					name = strings.TrimSuffix(name, ".png") + "_" + id + "_" + sc + ".png"
				}
				if err := snapshot(v, name); err != nil {
					fmt.Fprintln(os.Stderr, err)
					os.Exit(1)
				}
			}
		}
	}
}

func newWorld(m string) *world.World {
	w, err := world.New(m)
	if err != nil {
		panic(err)
	}
	return w
}

func spawn(w *world.World, id string, x, y, yaw float64) *vehicle.Vehicle {
	vid, err := w.SpawnAt(id, V(x, y, w.Env.Terrain.Height(x, y)), yaw)
	if err != nil {
		panic(err)
	}
	return w.Vehicle(vid)
}

// stepFor advances the world, calling ctl at 100 Hz.
func stepFor(w *world.World, seconds float64, ctl func(t float64) bool) {
	const frame = 0.01
	for t := 0.0; t < seconds; t += frame {
		if ctl != nil && !ctl(t) {
			return
		}
		w.Step(frame)
	}
}

func runScenario(w *world.World, sc, id string, speedKmh float64) *vehicle.Vehicle {
	fmt.Printf("== %s / %s\n", id, sc)
	switch sc {
	case "accel":
		v := spawn(w, id, -130, -85, 0)
		stepFor(w, 1, nil)
		v.Input.Throttle = 1
		t60, t100 := 0.0, 0.0
		stepFor(w, 30, func(tt float64) bool {
			s := v.ForwardSpeed() * 3.6
			if t60 == 0 && s >= 60 {
				t60 = tt
			}
			if s >= 100 {
				t100 = tt
				return false
			}
			return v.Frame.C.X < 135
		})
		tl := v.Telemetry()
		fmt.Printf("0-60 km/h %.1f s, 0-100 km/h %s, final %.0f km/h in gear %d\n", t60, fmtT(t100), tl.Speed*3.6, tl.Gear)
		return v
	case "brake":
		v := spawn(w, id, -130, -85, 0)
		stepFor(w, 0.5, nil)
		v.Launch(speedKmh / 3.6)
		x0 := v.Frame.C.X
		v.Input.Brake = 1
		stepFor(w, 10, func(float64) bool { return v.ForwardSpeed() > 0.2 })
		fmt.Printf("%.0f-0 km/h in %.1f m (ABS %v)\n", speedKmh, v.Frame.C.X-x0, v.Assists.ABS)
		return v
	case "skidpad":
		// Constant-radius circle (r ≈ 30 m) driven by a simple speed and
		// path controller; reports steady-state lateral acceleration.
		v := spawn(w, id, 30, -22, 0)
		stepFor(w, 0.5, nil)
		center := V(30, 0, 0)
		const r = 22.0
		target := 5.0
		maxLat := 0.0
		var win []float64
		stepFor(w, 60, func(t float64) bool {
			p := v.Frame.C
			rel := p.Sub(center)
			dist := math.Hypot(rel.X, rel.Y)
			fwd := v.Frame.Dir(V(1, 0, 0))
			tangent := V(-rel.Y, rel.X, 0).Scale(1 / dist) // counter-clockwise
			heading := math.Atan2(fwd.Y, fwd.X)
			want := math.Atan2(tangent.Y, tangent.X) + Clamp((dist-r)*0.08, -0.4, 0.4)
			err := math.Remainder(want-heading, 2*math.Pi)
			v.Input.Steer = Clamp(err*2.5+0.35, -1, 1)
			sp := v.ForwardSpeed()
			v.Input.Throttle = Clamp(0.25+(target-sp)*0.8, 0, 1)
			v.Input.Brake = Clamp((sp-target-1)*0.3, 0, 1)
			if t > 4 {
				target += 0.0025 // +0.25 m/s per second until grip runs out
				// 1 s rolling average of the true lateral acceleration
				// (measured in the body frame) while holding the line.
				if math.Abs(dist-r) < 2 {
					win = append(win, math.Abs(v.Telemetry().LatG))
					if len(win) > 100 {
						win = win[1:]
						avg := 0.0
						for _, x := range win {
							avg += x
						}
						maxLat = math.Max(maxLat, avg/100)
					}
				} else {
					win = win[:0]
				}
			}
			return !(math.Abs(dist-r) > 6 && t > 6) // slid wide: limit reached
		})
		fmt.Printf("max steady lateral acceleration on r=22 m: %.2f g\n", maxLat)
		return v
	case "crash":
		v := spawn(w, id, 90, 20, 0)
		stepFor(w, 0.5, nil)
		v.Launch(speedKmh / 3.6)
		peak := 0.0
		stepFor(w, 2.5, func(float64) bool {
			peak = math.Max(peak, -v.Telemetry().LongG)
			return true
		})
		reportDamage(v)
		fmt.Printf("rebound speed %.1f km/h, peak decel %.0f g (100 Hz filtered)\n", -v.ForwardSpeed()*3.6, peak)
		return v
	case "jump":
		v := spawn(w, id, -45, 60, 0)
		stepFor(w, 0.5, nil)
		v.Launch(60 / 3.6)
		maxZ := 0.0
		stepFor(w, 6, func(float64) bool {
			maxZ = math.Max(maxZ, v.Frame.C.Z)
			v.Input.Throttle = 0.3
			return true
		})
		fmt.Printf("max height %.1f m, landed at x=%.0f\n", maxZ, v.Frame.C.X)
		reportDamage(v)
		return v
	case "bumps":
		v := spawn(w, id, -130, 0, 0)
		stepFor(w, 0.5, nil)
		v.Launch(50 / 3.6)
		maxTravel := 0.0
		stepFor(w, 6, func(float64) bool {
			v.Input.Throttle = 0.25
			for _, wh := range v.Wheels {
				maxTravel = math.Max(maxTravel, wh.S/wh.Def.Travel)
			}
			return true
		})
		fmt.Printf("washboard at 50 km/h: max travel used %.0f%%, speed now %.0f km/h\n", maxTravel*100, v.ForwardSpeed()*3.6)
		reportDamage(v)
		return v
	}
	fmt.Println("unknown scenario", sc)
	return nil
}

func fmtT(t float64) string {
	if t == 0 {
		return "n/a"
	}
	return fmt.Sprintf("%.1f s", t)
}

func reportDamage(v *vehicle.Vehicle) {
	d := v.Damage
	fmt.Printf("overall damage %.0f%%, engine health %.0f%%\n", d.Overall*100, v.PT.Engine.Health*100)
	for p, name := range vehicle.PartNames() {
		if d.Parts[p] > 0.02 {
			extra := ""
			if d.Detached[p] {
				extra = " (detached)"
			}
			fmt.Printf("  %-13s %3.0f%%%s\n", name, d.Parts[p]*100, extra)
		}
	}
	for i, wd := range d.Wheels {
		if math.Abs(wd.Toe) > 0.005 || math.Abs(wd.Camber) > 0.005 || wd.Flat || wd.Broken {
			fmt.Printf("  wheel %d: toe %+.1f° camber %+.1f° flat=%v broken=%v\n", i, wd.Toe*180/math.Pi, wd.Camber*180/math.Pi, wd.Flat, wd.Broken)
		}
	}
}

func runBench(n int) {
	w := newWorld("proving_ground")
	for i := 0; i < n; i++ {
		v := spawn(w, vehicle.IDs()[i%len(vehicle.IDs())], -120+float64(i%4)*12, -80+float64(i/4)*12, 0)
		v.Input.Throttle = 0.3
		v.Input.Steer = 0.2
	}
	t0 := time.Now()
	stepFor(w, 10, nil)
	el := time.Since(t0).Seconds()
	fmt.Printf("%d vehicles: 10 s simulated in %.2f s wall (%.1fx real time)\n", n, el, 10/el)
}

// --- PNG wireframe ------------------------------------------------------

func snapshot(v *vehicle.Vehicle, path string) error {
	const W, H = 1200, 900
	img := image.NewRGBA(image.Rect(0, 0, W, H))
	for i := range img.Pix {
		img.Pix[i] = 255
	}
	b := v.Body
	c := v.Frame.C
	inv := v.Frame.Q.Conj()
	local := make([]Vec3, len(b.Nodes))
	for i := range b.Nodes {
		local[i] = inv.Rotate(b.Nodes[i].Pos.Sub(c))
	}
	// Three views: side (x,z), top (x,y), front (y,z).
	type view struct {
		ox, oy int
		px     func(p Vec3) (float64, float64)
	}
	scale := 110.0
	views := []view{
		{W / 2, 230, func(p Vec3) (float64, float64) { return p.X, p.Z }},
		{W / 2, 640, func(p Vec3) (float64, float64) { return p.X, p.Y }},
	}
	for _, vw := range views {
		for i := range b.Beams {
			bm := &b.Beams[i]
			if bm.Broken {
				continue
			}
			strain := math.Abs(bm.Rest-bm.Rest0) / bm.Rest0
			col := color.RGBA{60, 60, 60, 255}
			if strain > 0.005 {
				t := math.Min(1, strain*5)
				col = color.RGBA{uint8(80 + 175*t), uint8(80 * (1 - t)), 0, 255}
			}
			ax, ay := vw.px(local[bm.A])
			bx, by := vw.px(local[bm.B])
			line(img, vw.ox+int(ax*scale), vw.oy-int(ay*scale), vw.ox+int(bx*scale), vw.oy-int(by*scale), col)
		}
		for _, wh := range v.Wheels {
			h := inv.Rotate(wh.HubPos.Sub(c))
			hx, hy := vw.px(h)
			circle(img, vw.ox+int(hx*scale), vw.oy-int(hy*scale), int(wh.Def.Radius*scale), color.RGBA{0, 90, 200, 255})
		}
	}
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	fmt.Println("wrote", path)
	return png.Encode(f, img)
}

func line(img *image.RGBA, x0, y0, x1, y1 int, c color.RGBA) {
	dx, dy := abs(x1-x0), -abs(y1-y0)
	sx, sy := 1, 1
	if x0 > x1 {
		sx = -1
	}
	if y0 > y1 {
		sy = -1
	}
	e := dx + dy
	for i := 0; i < 4000; i++ {
		img.SetRGBA(x0, y0, c)
		if x0 == x1 && y0 == y1 {
			return
		}
		e2 := 2 * e
		if e2 >= dy {
			e += dy
			x0 += sx
		}
		if e2 <= dx {
			e += dx
			y0 += sy
		}
	}
}

func circle(img *image.RGBA, cx, cy, r int, c color.RGBA) {
	for a := 0.0; a < 2*math.Pi; a += 0.01 {
		img.SetRGBA(cx+int(float64(r)*math.Cos(a)), cy+int(float64(r)*math.Sin(a)), c)
	}
}

func abs(x int) int {
	if x < 0 {
		return -x
	}
	return x
}
