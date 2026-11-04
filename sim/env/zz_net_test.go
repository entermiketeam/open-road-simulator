package env

import (
	"fmt"
	"testing"
	"time"
)

func TestZZNet(t *testing.T) {
	for _, name := range MapNames[10:] {
		t0 := time.Now()
		e, err := Build(name)
		if err != nil {
			t.Fatal(err)
		}
		bt := time.Since(t0)
		n := e.Net()
		sig := 0
		for _, j := range n.Junctions {
			if j.Signal {
				sig++
			}
		}
		total := 0.0
		for _, r := range n.Roads {
			total += r.Len
		}
		fmt.Printf("%-13s build %v roads %2d (%.1f km) junctions %3d signals %2d markings %5d props %d spawns %d\n", name, bt.Round(time.Millisecond), len(e.Roads), total/1000, len(n.Junctions), sig, len(n.Markings()), len(e.Boxes)+len(e.Cylinders), len(e.Spawns))
	}
}
