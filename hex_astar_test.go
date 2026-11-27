package pathing_test

import (
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

// hexLayer makes tile tag 1 a wall,
// tag 2 a plain cost-1 tile and tag 3 a weighted cost-4 tile.
var hexLayer = pathing.MakeGridLayer([8]uint8{1, 0, 1, 4, 0, 0, 0, 0})

// makeHexGrid builds a grid from ASCII rows.
// Markers:
//   - '#' / 'x' — wall (tag 1, blocked by the layer)
//   - '.' / 'A' / '$' — plain passable tile (tag 2, cost 1)
//   - 'w' — weighted passable tile (tag 3, cost 4)
//   - 'b' — plain tile additionally marked with the blocked bit
//
// offset shifts the whole map inside the grid so the same map
// can be exercised at different absolute coordinates.
func makeHexGrid(t *testing.T, rows []string, offset pathing.GridCoord) *pathing.Grid {
	t.Helper()

	numRows := len(rows)
	numCols := len(rows[0])
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols+offset.X),
		WorldHeight: 32 * uint(numRows+offset.Y),
	})

	for y, row := range rows {
		for x, marker := range row {
			c := pathing.GridCoord{X: x + offset.X, Y: y + offset.Y}
			switch marker {
			case '#', 'x':
				g.SetCellTile(c, 1)
			case '.', 'A', '$':
				g.SetCellTile(c, 2)
			case 'w':
				g.SetCellTile(c, 3)
			case 'b':
				g.SetCellTile(c, 2)
				g.SetCellIsBlocked(c, true)
			}
		}
	}

	return g
}

func findMarker(rows []string, marker byte) pathing.GridCoord {
	for y, row := range rows {
		for x := 0; x < len(row); x++ {
			if row[x] == marker {
				return pathing.GridCoord{X: x, Y: y}
			}
		}
	}
	return pathing.GridCoord{}
}

// validateHexPath checks that the returned path starts at from,
// every consecutive pair is a real odd-r hex edge, every entered
// tile is passable and the reported cost equals the sum of the
// entered-tile layer costs.
func validateHexPath(t *testing.T, g *pathing.Grid, l pathing.GridLayer, from pathing.GridCoord, r pathing.HexPathResult) {
	t.Helper()

	if len(r.Path) == 0 {
		t.Fatal("expected a non-empty path")
	}
	if r.Path[0] != from {
		t.Fatalf("path must start at %v, got %v", from, r.Path[0])
	}
	if r.Path[len(r.Path)-1] != r.Finish {
		t.Fatalf("path end %v must equal Finish %v", r.Path[len(r.Path)-1], r.Finish)
	}

	cost := 0
	prev := r.Path[0]
	for _, c := range r.Path[1:] {
		if !hexAdjacent(prev, c) {
			t.Fatalf("path contains a non-adjacent step: %v -> %v", prev, c)
		}
		cellCost := g.GetCellCost(c, l)
		if cellCost == 0 {
			t.Fatalf("path enters an impassable tile %v", c)
		}
		cost += int(cellCost)
		prev = c
	}
	if cost != r.Cost {
		t.Fatalf("reported cost %d differs from the tile cost sum %d", r.Cost, cost)
	}
}

// hexAdjacent reports whether two coordinates share a hex edge
// according to the odd-r neighbor table.
func hexAdjacent(a, b pathing.GridCoord) bool {
	for d := pathing.HexDirNE; d <= pathing.HexDirNW; d++ {
		if pathing.HexNeighbor(a, d) == b {
			return true
		}
	}
	return false
}

func TestHexNeighbors(t *testing.T) {
	// Even row: diagonal neighbors bend to the left.
	even := pathing.GridCoord{X: 2, Y: 2}
	evenWant := [6]pathing.GridCoord{
		pathing.HexDirNE: {X: 2, Y: 1},
		pathing.HexDirE:  {X: 3, Y: 2},
		pathing.HexDirSE: {X: 2, Y: 3},
		pathing.HexDirSW: {X: 1, Y: 3},
		pathing.HexDirW:  {X: 1, Y: 2},
		pathing.HexDirNW: {X: 1, Y: 1},
	}
	for d, want := range &evenWant {
		have := pathing.HexNeighbor(even, pathing.HexDirection(d))
		if have != want {
			t.Fatalf("even row %v dir %s: have %v, want %v", even, pathing.HexDirection(d), have, want)
		}
		if have.HexMove(pathing.HexDirection(d).Reversed()) != even {
			t.Fatalf("reverse move mismatch for %s", pathing.HexDirection(d))
		}
	}

	// Odd row: diagonal neighbors bend to the right.
	odd := pathing.GridCoord{X: 2, Y: 3}
	oddWant := [6]pathing.GridCoord{
		pathing.HexDirNE: {X: 3, Y: 2},
		pathing.HexDirE:  {X: 3, Y: 3},
		pathing.HexDirSE: {X: 3, Y: 4},
		pathing.HexDirSW: {X: 2, Y: 4},
		pathing.HexDirW:  {X: 1, Y: 3},
		pathing.HexDirNW: {X: 2, Y: 2},
	}
	for d, want := range &oddWant {
		have := pathing.HexNeighbor(odd, pathing.HexDirection(d))
		if have != want {
			t.Fatalf("odd row %v dir %s: have %v, want %v", odd, pathing.HexDirection(d), have, want)
		}
		if have.HexMove(pathing.HexDirection(d).Reversed()) != odd {
			t.Fatalf("reverse move mismatch for %s", pathing.HexDirection(d))
		}
	}

	// Six distinct neighbors.
	seen := map[pathing.GridCoord]bool{}
	for d := pathing.HexDirNE; d <= pathing.HexDirNW; d++ {
		c := pathing.HexNeighbor(even, d)
		if seen[c] {
			t.Fatalf("duplicate neighbor %v", c)
		}
		seen[c] = true
	}
}

func TestHexDistance(t *testing.T) {
	tests := []struct {
		a, b pathing.GridCoord
		want int
	}{
		{pathing.GridCoord{X: 2, Y: 2}, pathing.GridCoord{X: 1, Y: 1}, 1}, // cross-parity diagonal edge
		{pathing.GridCoord{X: 2, Y: 3}, pathing.GridCoord{X: 2, Y: 2}, 1}, // cross-parity diagonal edge
		{pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 0, Y: 1}, 1}, // odd-r: same-column rows share an edge
		{pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 1, Y: 0}, 1},
		{pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 2, Y: 0}, 2},
		{pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 0, Y: 2}, 2},
		{pathing.GridCoord{X: 1, Y: 1}, pathing.GridCoord{X: 4, Y: 3}, 4},
		{pathing.GridCoord{X: 3, Y: 0}, pathing.GridCoord{X: 0, Y: 4}, 5},
	}
	for _, test := range tests {
		have := pathing.HexDistance(test.a, test.b)
		if have != test.want {
			t.Fatalf("HexDistance(%v, %v): have %d, want %d", test.a, test.b, have, test.want)
		}
		// Distance is symmetric.
		if pathing.HexDistance(test.b, test.a) != test.want {
			t.Fatalf("HexDistance is not symmetric for %v, %v", test.a, test.b)
		}
	}

	// A same-column stack must never be confused with the square-grid
	// Manhattan metric on specific parity pairs.
	if pathing.HexDistance(pathing.GridCoord{X: 0, Y: 1}, pathing.GridCoord{X: 0, Y: 2}) != 1 {
		t.Fatal("odd-row to even-row same-column tiles must be adjacent")
	}

	// HexDistance must match a plain BFS hop count over an unblocked grid.
	rows := []string{
		"........",
		"........",
		"........",
		"........",
		"........",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	for y := 0; y < len(rows); y++ {
		for x := 0; x < len(rows[0]); x++ {
			from := pathing.GridCoord{X: x, Y: y}
			hops := hexBFSDistances(g, from)
			for target, want := range hops {
				if have := pathing.HexDistance(from, target); have != want {
					t.Fatalf("HexDistance(%v, %v): have %d, want BFS %d", from, target, have, want)
				}
			}
		}
	}
}

// hexBFSDistances computes the hop distance from start to every reachable
// tile using the public HexNeighbor table and Grid bounds.
func hexBFSDistances(g *pathing.Grid, start pathing.GridCoord) map[pathing.GridCoord]int {
	dist := map[pathing.GridCoord]int{start: 0}
	queue := []pathing.GridCoord{start}
	for len(queue) != 0 {
		cur := queue[0]
		queue = queue[1:]
		for d := pathing.HexDirNE; d <= pathing.HexDirNW; d++ {
			next := pathing.HexNeighbor(cur, d)
			if next.X < 0 || next.Y < 0 || next.X >= g.NumCols() || next.Y >= g.NumRows() {
				continue
			}
			if _, ok := dist[next]; ok {
				continue
			}
			dist[next] = dist[cur] + 1
			queue = append(queue, next)
		}
	}
	return dist
}

func TestHexAStarDiagonalStep(t *testing.T) {
	// A single cross-parity diagonal step must be found as one edge,
	// not as a square-grid two-step detour.
	rows := []string{
		"...",
		"...",
		"...",
	}

	cases := []struct {
		from, to pathing.GridCoord
	}{
		{pathing.GridCoord{X: 2, Y: 2}, pathing.GridCoord{X: 1, Y: 1}}, // even -> odd, NW
		{pathing.GridCoord{X: 2, Y: 1}, pathing.GridCoord{X: 2, Y: 2}}, // odd -> even, SW
	}
	for _, c := range cases {
		g := makeHexGrid(t, rows, pathing.GridCoord{})
		a := pathing.NewHexAStar(pathing.HexAStarConfig{})
		r := a.BuildPath(g, c.from, c.to, hexLayer)
		if r.Partial {
			t.Fatalf("%v -> %v: unexpected partial result", c.from, c.to)
		}
		wantPath := []pathing.GridCoord{c.from, c.to}
		if !hexPathsEqual(r.Path, wantPath) {
			t.Fatalf("%v -> %v: have path %v, want %v", c.from, c.to, r.Path, wantPath)
		}
		if r.Cost != 1 {
			t.Fatalf("%v -> %v: have cost %d, want 1", c.from, c.to, r.Cost)
		}
		validateHexPath(t, g, hexLayer, c.from, r)
	}
}

func TestHexAStarSameCoord(t *testing.T) {
	rows := []string{"...", "..."}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})
	from := pathing.GridCoord{X: 1, Y: 1}
	r := a.BuildPath(g, from, from, hexLayer)
	if r.Partial {
		t.Fatal("same-coord path must not be partial")
	}
	if r.Cost != 0 {
		t.Fatalf("same-coord cost: have %d, want 0", r.Cost)
	}
	if !hexPathsEqual(r.Path, []pathing.GridCoord{from}) {
		t.Fatalf("same-coord path: have %v, want single-tile path", r.Path)
	}
	if r.Finish != from {
		t.Fatalf("same-coord finish: have %v, want %v", r.Finish, from)
	}
}

func TestHexAStarSingleRow(t *testing.T) {
	rows := []string{"......"}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := pathing.GridCoord{X: 1, Y: 0}
	to := pathing.GridCoord{X: 5, Y: 0}
	r := a.BuildPath(g, from, to, hexLayer)
	if r.Partial {
		t.Fatal("single-row path must not be partial")
	}
	wantPath := []pathing.GridCoord{
		{X: 1, Y: 0}, {X: 2, Y: 0}, {X: 3, Y: 0}, {X: 4, Y: 0}, {X: 5, Y: 0},
	}
	if !hexPathsEqual(r.Path, wantPath) {
		t.Fatalf("single-row path: have %v, want %v", r.Path, wantPath)
	}
	if r.Cost != 4 {
		t.Fatalf("single-row cost: have %d, want 4", r.Cost)
	}
	validateHexPath(t, g, hexLayer, from, r)
}

func TestHexAStarSingleColumn(t *testing.T) {
	// In odd-r a single column still forms a chain of vertical edges:
	// every two consecutive same-column rows share an edge.
	rows := []string{".", ".", ".", "."}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 0, Y: 3}
	r := a.BuildPath(g, from, to, hexLayer)
	if r.Partial {
		t.Fatal("single-column vertical path must not be partial in odd-r")
	}
	wantPath := []pathing.GridCoord{
		{X: 0, Y: 0}, {X: 0, Y: 1}, {X: 0, Y: 2}, {X: 0, Y: 3},
	}
	if !hexPathsEqual(r.Path, wantPath) {
		t.Fatalf("single-column path: have %v, want %v", r.Path, wantPath)
	}
	if r.Cost != 3 {
		t.Fatalf("single-column cost: have %d, want 3", r.Cost)
	}
	validateHexPath(t, g, hexLayer, from, r)
}

func TestHexAStarOneCell(t *testing.T) {
	// A 1x1 grid: the only possible answer is the tile itself.
	g := makeHexGrid(t, []string{"."}, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})
	from := pathing.GridCoord{}

	r := a.BuildPath(g, from, from, hexLayer)
	if r.Partial || r.Cost != 0 {
		t.Fatalf("1x1 same-tile: partial=%v cost=%d", r.Partial, r.Cost)
	}
	if !hexPathsEqual(r.Path, []pathing.GridCoord{from}) {
		t.Fatalf("1x1 same-tile path: %v", r.Path)
	}

	// Any other target is unreachable from an isolated tile.
	r2 := a.BuildPath(g, from, pathing.GridCoord{X: 1, Y: 0}, hexLayer)
	if !r2.Partial || r2.Finish != from || r2.Cost != 0 {
		t.Fatalf("1x1 unreachable: partial=%v finish=%v cost=%d", r2.Partial, r2.Finish, r2.Cost)
	}
	if !hexPathsEqual(r2.Path, []pathing.GridCoord{from}) {
		t.Fatalf("1x1 unreachable path: %v", r2.Path)
	}
}

func TestHexAStarOutOfBoundsGoal(t *testing.T) {
	g := makeHexGrid(t, []string{"...", "..."}, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})
	from := pathing.GridCoord{X: 1, Y: 0}

	for _, to := range []pathing.GridCoord{
		{X: 3, Y: 0}, // past the right edge
		{X: -1, Y: 0},
		{X: 0, Y: 5}, // past the bottom edge
	} {
		r := a.BuildPath(g, from, to, hexLayer)
		if !r.Partial {
			t.Fatalf("out-of-bounds goal %v: expected partial, got %v", to, r.Path)
		}
		for _, c := range r.Path {
			if c.X < 0 || c.Y < 0 || c.X >= g.NumCols() || c.Y >= g.NumRows() {
				t.Fatalf("fallback path to %v leaves the grid: %v", to, c)
			}
		}
		validateHexPath(t, g, hexLayer, from, r)
	}
}

func TestHexAStarTwoCells(t *testing.T) {
	// The smallest non-trivial grid: a single hex edge.
	rows := []string{".", "."}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})
	r := a.BuildPath(g, pathing.GridCoord{Y: 0}, pathing.GridCoord{Y: 1}, hexLayer)
	if r.Partial || r.Cost != 1 {
		t.Fatalf("two-cell grid: partial=%v cost=%d", r.Partial, r.Cost)
	}
	if !hexPathsEqual(r.Path, []pathing.GridCoord{{Y: 0}, {Y: 1}}) {
		t.Fatalf("two-cell grid path: %v", r.Path)
	}
}

func TestHexAStarBoundaries(t *testing.T) {
	// A narrow 2-column grid: the edge alternation between the rows
	// must never lead outside of the grid.
	rows := []string{
		"..",
		"..",
		"..",
		"..",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 1, Y: 3}
	r := a.BuildPath(g, from, to, hexLayer)
	if r.Partial {
		t.Fatalf("narrow-grid path must not be partial: %v", r.Path)
	}
	for _, c := range r.Path {
		if c.X < 0 || c.Y < 0 || c.X >= g.NumCols() || c.Y >= g.NumRows() {
			t.Fatalf("path leaves the grid: %v", c)
		}
	}
	validateHexPath(t, g, hexLayer, from, r)
	if r.Cost != pathing.HexDistance(from, to) {
		t.Fatalf("unweighted cost %d must equal hex distance %d", r.Cost, pathing.HexDistance(from, to))
	}
}

func TestHexAStarUnreachable(t *testing.T) {
	// Start is sealed inside a ring of walls.
	rows := []string{
		".........",
		".###.....",
		".#A#.....",
		".###.....",
		"........$",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := findMarker(rows, 'A')
	to := findMarker(rows, '$')
	r := a.BuildPath(g, from, to, hexLayer)
	if !r.Partial {
		t.Fatal("expected a partial result for an unreachable destination")
	}
	if r.Finish != from {
		t.Fatalf("sealed start finish: have %v, want %v", r.Finish, from)
	}
	if r.Cost != 0 {
		t.Fatalf("sealed start cost: have %d, want 0", r.Cost)
	}
	validateHexPath(t, g, hexLayer, from, r)
}

func TestHexAStarGoalBlocked(t *testing.T) {
	rows := []string{
		"....",
		".A.b",
		"....",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := findMarker(rows, 'A')
	to := findMarker(rows, 'b')
	r := a.BuildPath(g, from, to, hexLayer)
	if !r.Partial {
		t.Fatal("expected a partial result when the destination tile is blocked")
	}
	// The closest reachable tiles are one edge away.
	if pathing.HexDistance(from, r.Finish) != 1 {
		t.Fatalf("expected fallback one edge away, got %v", r.Finish)
	}
	validateHexPath(t, g, hexLayer, from, r)
}

func TestHexAStarWeighted(t *testing.T) {
	// Two equally short (3 edges) routes exist from A to $.
	// One route walks through the weighted 'w' tile (cost 4),
	// the other only through cost-1 tiles.
	rows := []string{
		"....",
		".A..",
		"..w.",
		"...$",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := findMarker(rows, 'A') // (1,1)
	to := findMarker(rows, '$')   // (3,3)

	r := a.BuildPath(g, from, to, hexLayer)
	if r.Partial {
		t.Fatal("weighted path must not be partial")
	}
	if r.Cost != 3 {
		t.Fatalf("weighted route cost: have %d, want 3", r.Cost)
	}
	for _, c := range r.Path {
		if g.GetCellTile(c) == 3 {
			t.Fatalf("path must avoid the weighted tile, but contains %v", c)
		}
	}
	validateHexPath(t, g, hexLayer, from, r)

	// Raising the plain-tile cost above the weighted one flips the choice:
	// walking through 'w' now becomes the cheapest 3-edge route.
	expensivePlain := pathing.MakeGridLayer([8]uint8{1, 0, 10, 4, 0, 0, 0, 0})
	r2 := a.BuildPath(g, from, to, expensivePlain)
	if r2.Partial {
		t.Fatal("reweighted path must not be partial")
	}
	// One weighted tile + two plain tiles.
	if r2.Cost != 4+10+10 {
		t.Fatalf("reweighted route cost: have %d, want %d", r2.Cost, 4+10+10)
	}
	enteredWeight := false
	for _, c := range r2.Path[1:] {
		if g.GetCellTile(c) == 3 {
			enteredWeight = true
		}
	}
	if !enteredWeight {
		t.Fatalf("reweighted path was expected to use the weighted tile: %v", r2.Path)
	}
	validateHexPath(t, g, expensivePlain, from, r2)
}

func TestHexAStarBlockedBit(t *testing.T) {
	// The Grid blocked bit must be honored, not only the tile tag.
	rows := []string{
		".....",
		".A.b.",
		"...$.",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})

	from := findMarker(rows, 'A')
	to := findMarker(rows, '$')
	r := a.BuildPath(g, from, to, hexLayer)
	if r.Partial {
		t.Fatalf("path around a blocked tile must not be partial: %v", r.Path)
	}
	for _, c := range r.Path {
		if g.GetCellIsBlocked(c) {
			t.Fatalf("path enters a blocked tile %v", c)
		}
	}
	validateHexPath(t, g, hexLayer, from, r)

	// A layer that assigns a positive cost to blocked tiles can traverse them.
	flyingLayer := pathing.MakeGridLayerWithBlocked(
		[8]uint8{1, 0, 1, 1, 0, 0, 0, 0},
		[8]uint8{0, 0, 1, 0, 0, 0, 0, 0},
	)
	if g.GetCellCost(findMarker(rows, 'b'), flyingLayer) == 0 {
		t.Fatal("test setup: blocked tile expected to be passable under the flying layer")
	}
	r2 := a.BuildPath(g, from, to, flyingLayer)
	if r2.Partial {
		t.Fatalf("flying path must not be partial: %v", r2.Path)
	}
	validateHexPath(t, g, flyingLayer, from, r2)
}

func TestHexAStarParityWithOffsets(t *testing.T) {
	// The same map shifted to an odd global row must keep producing
	// the one-edge diagonal answer: parity must be computed from the
	// global row, not from the local search-box row.
	// A (1,1) and $ (1,2) share an edge: on the odd row it's a HexDirSW
	// step, on an even row it would be a HexDirSE step. This makes the pair
	// sensitive to the global row parity under any vertical offset.
	rows := []string{
		"...",
		".A.",
		".$.",
	}
	from0 := findMarker(rows, 'A')
	to0 := findMarker(rows, '$')

	offsets := []pathing.GridCoord{
		{X: 0, Y: 0},
		{X: 0, Y: 1}, // flips the parity of every row
		{X: 0, Y: 2},
		{X: 7, Y: 3},
		{X: 600, Y: 321}, // exercises findPathOrigin and large coordinates
	}
	for _, offset := range offsets {
		g := makeHexGrid(t, rows, offset)
		a := pathing.NewHexAStar(pathing.HexAStarConfig{})
		from := from0.Add(offset)
		to := to0.Add(offset)
		r := a.BuildPath(g, from, to, hexLayer)
		if r.Partial {
			t.Fatalf("offset %v: unexpected partial result", offset)
		}
		if !hexPathsEqual(r.Path, []pathing.GridCoord{from, to}) {
			t.Fatalf("offset %v: have path %v, want direct edge %v -> %v", offset, r.Path, from, to)
		}
		if r.Cost != 1 {
			t.Fatalf("offset %v: have cost %d, want 1", offset, r.Cost)
		}
		validateHexPath(t, g, hexLayer, from, r)
	}
}

func TestHexAStarDeterminism(t *testing.T) {
	rows := []string{
		"..........",
		".A........",
		"..ww......",
		".......#..",
		".........$",
	}
	g := makeHexGrid(t, rows, pathing.GridCoord{})
	a := pathing.NewHexAStar(pathing.HexAStarConfig{})
	from := findMarker(rows, 'A')
	to := findMarker(rows, '$')

	first := a.BuildPath(g, from, to, hexLayer)
	for i := 0; i < 5; i++ {
		r := a.BuildPath(g, from, to, hexLayer)
		if !hexPathsEqual(r.Path, first.Path) || r.Cost != first.Cost || r.Partial != first.Partial {
			t.Fatalf("build %d is not deterministic:\nfirst: %v (cost %d)\nhave:  %v (cost %d)",
				i, first.Path, first.Cost, r.Path, r.Cost)
		}
	}
}

func TestHexAStarMatchesDijkstra(t *testing.T) {
	rng := rand.New(rand.NewSource(1337))
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 1, 2, 5, 0, 0, 0})

	for iter := 0; iter < 60; iter++ {
		cols := 2 + rng.Intn(7)
		rowsN := 2 + rng.Intn(6)
		g := pathing.NewGrid(pathing.GridConfig{
			WorldWidth:  32 * uint(cols),
			WorldHeight: 32 * uint(rowsN),
		})

		var passable []pathing.GridCoord
		for y := 0; y < rowsN; y++ {
			for x := 0; x < cols; x++ {
				c := pathing.GridCoord{X: x, Y: y}
				switch rng.Intn(10) {
				case 0, 1:
					g.SetCellTile(c, 1) // wall
				case 2:
					g.SetCellTile(c, 2) // cost 1
				case 3:
					g.SetCellTile(c, 3) // cost 2
				case 4:
					g.SetCellTile(c, 4) // cost 5
				default:
					g.SetCellTile(c, 2)
				}
				if g.GetCellCost(c, layer) != 0 {
					passable = append(passable, c)
				}
			}
		}
		if len(passable) < 2 {
			continue
		}

		a := pathing.NewHexAStar(pathing.HexAStarConfig{})
		for _, from := range passable {
			wantCosts := hexDijkstraCosts(g, layer, from)
			for _, to := range passable {
				r := a.BuildPath(g, from, to, layer)
				want, reachable := wantCosts[to]

				if !reachable {
					if !r.Partial {
						t.Fatalf("iter %d %v -> %v: expected partial, got full path %v", iter, from, to, r.Path)
					}
					continue
				}

				if r.Partial {
					t.Fatalf("iter %d %v -> %v: unexpected partial path %v", iter, from, to, r.Path)
				}
				if r.Cost != want {
					t.Fatalf("iter %d %v -> %v: A* cost %d, Dijkstra cost %d", iter, from, to, r.Cost, want)
				}
				validateHexPath(t, g, layer, from, r)
			}
		}
	}
}

// hexDijkstraCosts is an independent reference implementation using the
// public HexNeighbor table. It returns the minimum entering-tile cost
// from start to every reachable coordinate.
func hexDijkstraCosts(g *pathing.Grid, l pathing.GridLayer, start pathing.GridCoord) map[pathing.GridCoord]int {
	const inf = int(^uint(0) >> 1)
	dist := map[pathing.GridCoord]int{start: 0}
	visited := map[pathing.GridCoord]bool{}

	for {
		var cur pathing.GridCoord
		best := inf
		for c, d := range dist {
			if !visited[c] && d < best {
				best = d
				cur = c
			}
		}
		if best == inf {
			break
		}
		visited[cur] = true

		for d := pathing.HexDirNE; d <= pathing.HexDirNW; d++ {
			next := pathing.HexNeighbor(cur, d)
			if next.X < 0 || next.Y < 0 || next.X >= g.NumCols() || next.Y >= g.NumRows() {
				continue
			}
			cellCost := g.GetCellCost(next, l)
			if cellCost == 0 {
				continue
			}
			newDist := best + int(cellCost)
			if old, ok := dist[next]; !ok || newDist < old {
				dist[next] = newDist
			}
		}
	}

	return dist
}

func hexPathsEqual(a, b []pathing.GridCoord) bool {
	if len(a) != len(b) {
		return false
	}
	for i := range a {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}
