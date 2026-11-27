package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

func BenchmarkPathgridGetCellCost(b *testing.B) {
	p := pathing.NewGrid(pathing.GridConfig{WorldWidth: 1856, WorldHeight: 1856})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		p.GetCellCost(pathing.GridCoord{14, 5}, l)
	}
}

func BenchmarkPathgridSetCellTile(b *testing.B) {
	p := pathing.NewGrid(pathing.GridConfig{WorldWidth: 1856, WorldHeight: 1856})
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		p.SetCellTile(pathing.GridCoord{14, 5}, 1)
	}
}

func BenchmarkHexAStar(b *testing.B) {
	cols, rows := uint(32), uint(16)
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * cols,
		WorldHeight: 32 * rows,
	})
	l := pathing.MakeGridLayer([8]uint8{1, 0, 1, 3, 0, 0, 0, 0})

	// A few walls and weighted tiles so the search has real choices.
	for y := uint(2); y < rows-2; y++ {
		g.SetCellTile(pathing.GridCoord{X: int(cols / 2), Y: int(y)}, 1)
	}
	g.SetCellTile(pathing.GridCoord{X: int(cols / 2), Y: int(rows / 2)}, 2)
	for y := uint(0); y < rows; y++ {
		g.SetCellTile(pathing.GridCoord{X: 5, Y: int(y)}, 3)
	}

	a := pathing.NewHexAStar(pathing.HexAStarConfig{NumCols: cols, NumRows: rows})
	from := pathing.GridCoord{X: 1, Y: 1}
	to := pathing.GridCoord{X: int(cols) - 2, Y: int(rows) - 2}

	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		r := a.BuildPath(g, from, to, l)
		if r.Partial {
			b.Fatal("unexpected partial result")
		}
	}
}
