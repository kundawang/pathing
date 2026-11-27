package pathing_test

import (
	"math/rand"
	"sort"
	"strings"
	"testing"

	"github.com/quasilyte/pathing"
)

// kpathResultSteps returns a printable form of the returned path steps.
func kpathResultSteps(r pathing.KPathsResult) []string {
	result := make([]string, len(r.Paths))
	for i := range r.Paths {
		result[i] = r.Paths[i].Steps.String()
	}
	return result
}

// replayKPath walks the path from the given coord, making sure that
// every step lands on a traversable cell and that no cell is visited twice.
// It returns the visited coordinates (including the start) and the replayed cost.
func replayKPath(t *testing.T, g *pathing.Grid, from pathing.GridCoord, l pathing.GridLayer, p pathing.KPath) ([]pathing.GridCoord, int) {
	t.Helper()

	coords := []pathing.GridCoord{from}
	seen := map[pathing.GridCoord]struct{}{from: {}}
	pos := from
	cost := 0

	steps := p.Steps
	for steps.HasNext() {
		d := steps.Next()
		next := pos.Move(d)
		if uint(next.X) >= uint(g.NumCols()) || uint(next.Y) >= uint(g.NumRows()) {
			t.Fatalf("path step goes out of bounds: %v -> %v", pos, next)
		}
		cellCost := int(g.GetCellCost(next, l))
		if cellCost == 0 {
			t.Fatalf("path visits an untraversable cell %v", next)
		}
		if _, ok := seen[next]; ok {
			t.Fatalf("path visits %v more than once: %v", next, coords)
		}
		seen[next] = struct{}{}
		cost += cellCost
		pos = next
		coords = append(coords, pos)
	}

	if cost != p.Cost {
		t.Fatalf("reported cost %d differs from the replayed cost %d (path %v)", p.Cost, cost, coords)
	}
	return coords, cost
}

func TestBuildKPathsSymmetricDetour(t *testing.T) {
	// The middle row is blocked except for the A/B cells, so there are
	// exactly two shortest routes: one above the obstacle and one below it.
	parse := testParseGrid(t, []string{
		".....",
		".....",
		"AxxxB",
		".....",
		".....",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 2)
	if len(get.Paths) != 2 {
		t.Fatalf("expected 2 paths, got %d: %v", len(get.Paths), kpathResultSteps(get))
	}

	// Upper route is reported first: the tie-break compares Y before X.
	wantSteps := []string{
		"{Up,Right,Right,Right,Right,Down}",
		"{Down,Right,Right,Right,Right,Up}",
	}
	wantCosts := []int{6, 6}
	for i := range get.Paths {
		if get.Paths[i].Cost != wantCosts[i] {
			t.Fatalf("path %d cost: have %d, want %d", i, get.Paths[i].Cost, wantCosts[i])
		}
		if get.Paths[i].Steps.String() != wantSteps[i] {
			t.Fatalf("path %d steps: have %s, want %s", i, get.Paths[i].Steps.String(), wantSteps[i])
		}
		replayKPath(t, parse.grid, parse.start, layer, get.Paths[i])
	}

	// The order must be stable across repeated calls.
	for i := 0; i < 20; i++ {
		again := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 2)
		if len(again.Paths) != 2 {
			t.Fatalf("run %d: expected 2 paths, got %d", i, len(again.Paths))
		}
		for j := range again.Paths {
			if again.Paths[j].Steps.String() != wantSteps[j] || again.Paths[j].Cost != wantCosts[j] {
				t.Fatalf("run %d path %d is unstable: have (%s, %d), want (%s, %d)",
					i, j, again.Paths[j].Steps.String(), again.Paths[j].Cost, wantSteps[j], wantCosts[j])
			}
		}
	}

	// Asking for more paths must never reorder the first two.
	more := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 10)
	if len(more.Paths) <= 2 {
		t.Fatalf("expected more than 2 paths, got %d", len(more.Paths))
	}
	for i := 0; i < 2; i++ {
		if more.Paths[i].Steps.String() != wantSteps[i] || more.Paths[i].Cost != wantCosts[i] {
			t.Fatalf("K=10 changed path %d: have (%s, %d)", i, more.Paths[i].Steps.String(), more.Paths[i].Cost)
		}
	}
	for i := 1; i < len(more.Paths); i++ {
		if more.Paths[i-1].Cost > more.Paths[i].Cost {
			t.Fatalf("paths are not sorted by cost: %v", kpathResultSteps(more))
		}
	}
}

func TestBuildKPathsSingleRoute(t *testing.T) {
	parse := testParseGrid(t, []string{
		"xxxxx",
		"xA..x",
		"xxx.x",
		"x...x",
		"x.xxx",
		"x..Bx",
		"xxxxx",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 5)
	if len(get.Paths) != 1 {
		t.Fatalf("expected a single path, got %d", len(get.Paths))
	}
	if get.Paths[0].Cost != 10 {
		t.Fatalf("cost: have %d, want 10", get.Paths[0].Cost)
	}
	coords, _ := replayKPath(t, parse.grid, parse.start, layer, get.Paths[0])
	if coords[len(coords)-1] != parse.dest {
		t.Fatalf("path ends at %v, want %v", coords[len(coords)-1], parse.dest)
	}
	if got := get.Paths[0].Steps.String(); got != "{Right,Right,Down,Down,Left,Left,Down,Down,Right,Right}" {
		t.Fatalf("unexpected steps: %s", got)
	}
}

func TestBuildKPathsUnreachable(t *testing.T) {
	parse := testParseGrid(t, []string{
		"Axx",
		"xxx",
		"xxB",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 3)
	if len(get.Paths) != 0 {
		t.Fatalf("expected no paths, got %v", kpathResultSteps(get))
	}
}

func TestBuildKPathsSameCoord(t *testing.T) {
	parse := testParseGrid(t, []string{
		"....",
		".A..",
		"....",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	get := astar.BuildKPaths(parse.grid, parse.start, parse.start, layer, 3)
	if len(get.Paths) != 1 {
		t.Fatalf("expected a single path, got %d", len(get.Paths))
	}
	if get.Paths[0].Cost != 0 {
		t.Fatalf("cost: have %d, want 0", get.Paths[0].Cost)
	}
	if get.Paths[0].Steps.Len() != 0 {
		t.Fatalf("expected an empty path, got %s", get.Paths[0].Steps.String())
	}
}

func TestBuildKPathsInvalidK(t *testing.T) {
	parse := testParseGrid(t, []string{
		"A...",
		"....",
		"...B",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	for _, k := range []int{0, -1, -100} {
		get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, k)
		if len(get.Paths) != 0 {
			t.Fatalf("k=%d: expected no paths, got %v", k, kpathResultSteps(get))
		}
	}

	// An invalid K takes precedence over the from==to special case.
	get := astar.BuildKPaths(parse.grid, parse.start, parse.start, layer, 0)
	if len(get.Paths) != 0 {
		t.Fatalf("k=0 from==to: expected no paths, got %v", kpathResultSteps(get))
	}
}

func TestBuildKPathsInvalidCoords(t *testing.T) {
	parse := testParseGrid(t, []string{
		"A...",
		"....",
		"...B",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	badCoords := []pathing.GridCoord{
		{X: parse.numCols, Y: 0},
		{X: 0, Y: parse.numRows},
		{X: -1, Y: 0},
		{X: 0, Y: -1},
	}
	for _, c := range badCoords {
		if got := astar.BuildKPaths(parse.grid, c, parse.dest, layer, 2); len(got.Paths) != 0 {
			t.Fatalf("from=%v: expected no paths, got %v", c, kpathResultSteps(got))
		}
		if got := astar.BuildKPaths(parse.grid, parse.start, c, layer, 2); len(got.Paths) != 0 {
			t.Fatalf("to=%v: expected no paths, got %v", c, kpathResultSteps(got))
		}
	}

	// Both endpoints are out of bounds even when they're equal.
	for _, c := range badCoords {
		if got := astar.BuildKPaths(parse.grid, c, c, layer, 2); len(got.Paths) != 0 {
			t.Fatalf("from==to=%v out of bounds: expected no paths, got %v", c, kpathResultSteps(got))
		}
	}

	// A blocked destination is unreachable.
	parse.grid.SetCellIsBlocked(parse.dest, true)
	if got := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 2); len(got.Paths) != 0 {
		t.Fatalf("blocked destination: expected no paths, got %v", kpathResultSteps(got))
	}
}

func TestBuildKPathsWeighted(t *testing.T) {
	parse := testParseGrid(t, []string{
		"Aw..",
		".w..",
		"..w.",
		"...B",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 5, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	const k = 8
	get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, k)
	verifyKPathSet(t, parse, layer, k, get)

	wantCosts := bruteForceKPathCosts(parse, layer, parse.start, parse.dest, k)
	haveCosts := make([]int, len(get.Paths))
	for i := range get.Paths {
		haveCosts[i] = get.Paths[i].Cost
	}
	if len(haveCosts) != len(wantCosts) {
		t.Fatalf("costs count: have %v, want %v", haveCosts, wantCosts)
	}
	for i := range wantCosts {
		if haveCosts[i] != wantCosts[i] {
			t.Fatalf("costs mismatch:\nhave: %v\nwant: %v", haveCosts, wantCosts)
		}
	}
}

func TestBuildKPathsMatchesBruteForce(t *testing.T) {
	maps := [][]string{
		{
			"....",
			"....",
			"....",
			"....",
		},
		{
			"..x.",
			".x..",
			"..x.",
			".x..",
		},
		{
			".w..",
			"..x.",
			"w.x.",
			"..w.",
		},
	}
	layers := []pathing.GridLayer{
		pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0}),
		pathing.MakeGridLayer([8]uint8{1, 0, 2, 5, 0, 0, 0, 0}),
		pathing.MakeGridLayer([8]uint8{4, 0, 2, 7, 0, 0, 0, 0}),
	}

	for mi, m := range maps {
		parse := testParseGrid(t, m)
		// These test maps have no A/B markers; pick the endpoints explicitly.
		parse.start = pathing.GridCoord{X: 0, Y: 0}
		parse.dest = pathing.GridCoord{X: parse.numCols - 1, Y: parse.numRows - 1}
		for li, layer := range layers {
			const k = 6
			astar := pathing.NewAStar(pathing.AStarConfig{
				NumCols: uint(parse.numCols),
				NumRows: uint(parse.numRows),
			})
			get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, k)
			verifyKPathSet(t, parse, layer, k, get)

			wantCosts := bruteForceKPathCosts(parse, layer, parse.start, parse.dest, k)
			haveCosts := make([]int, len(get.Paths))
			for i := range get.Paths {
				haveCosts[i] = get.Paths[i].Cost
			}
			if len(haveCosts) != len(wantCosts) {
				t.Fatalf("map %d layer %d: costs count: have %v, want %v", mi, li, haveCosts, wantCosts)
			}
			for i := range wantCosts {
				if haveCosts[i] != wantCosts[i] {
					t.Fatalf("map %d layer %d: costs mismatch:\nhave: %v\nwant: %v", mi, li, haveCosts, wantCosts)
				}
			}
		}
	}
}

// verifyKPathSet checks the general BuildKPaths invariants:
// at most k paths, sorted costs, loopless, distinct and ending at the destination.
func verifyKPathSet(t *testing.T, parse testGrid, layer pathing.GridLayer, k int, get pathing.KPathsResult) {
	t.Helper()

	if len(get.Paths) > k {
		t.Fatalf("returned %d paths, K is %d", len(get.Paths), k)
	}
	seenSteps := map[string]struct{}{}
	for i := range get.Paths {
		coords, _ := replayKPath(t, parse.grid, parse.start, layer, get.Paths[i])
		if len(coords) == 0 || coords[len(coords)-1] != parse.dest {
			t.Fatalf("path %d ends at %v, want %v", i, coords[len(coords)-1], parse.dest)
		}
		key := get.Paths[i].Steps.String()
		if _, ok := seenSteps[key]; ok {
			t.Fatalf("path %d is a duplicate: %s", i, key)
		}
		seenSteps[key] = struct{}{}
		if i > 0 && get.Paths[i-1].Cost > get.Paths[i].Cost {
			t.Fatalf("paths are not sorted by cost: %v", kpathResultSteps(get))
		}
	}
}

// bruteForceKPathCosts enumerates all loopless paths on a small grid
// and returns the costs of the k cheapest ones, sorted ascending.
func bruteForceKPathCosts(parse testGrid, layer pathing.GridLayer, from, to pathing.GridCoord, k int) []int {
	var costs []int

	if uint(from.X) >= uint(parse.numCols) || uint(from.Y) >= uint(parse.numRows) {
		return costs
	}
	if uint(to.X) >= uint(parse.numCols) || uint(to.Y) >= uint(parse.numRows) {
		return costs
	}
	if parse.grid.GetCellCost(to, layer) == 0 {
		return costs
	}

	visited := make(map[pathing.GridCoord]struct{}, parse.numCols*parse.numRows)
	visited[from] = struct{}{}

	var dfs func(pos pathing.GridCoord, cost int)
	dfs = func(pos pathing.GridCoord, cost int) {
		if pos == to {
			costs = append(costs, cost)
			return
		}
		offsets := [...]pathing.GridCoord{
			{X: 1}, {Y: 1}, {X: -1}, {Y: -1},
		}
		for _, offset := range offsets {
			next := pos.Add(offset)
			if uint(next.X) >= uint(parse.numCols) || uint(next.Y) >= uint(parse.numRows) {
				continue
			}
			if _, ok := visited[next]; ok {
				continue
			}
			cellCost := int(parse.grid.GetCellCost(next, layer))
			if cellCost == 0 {
				continue
			}
			visited[next] = struct{}{}
			dfs(next, cost+cellCost)
			delete(visited, next)
		}
	}
	dfs(from, 0)

	sort.Ints(costs)
	if len(costs) > k {
		costs = costs[:k]
	}
	return costs
}

func TestBuildKPathsBuildPathUnaffected(t *testing.T) {
	parse := testParseGrid(t, []string{
		".A........",
		"..  ......",
		"...... ...",
		"...... ...",
		"......   .",
		"..........",
		".........$",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	before := astar.BuildPath(parse.grid, parse.start, parse.dest, layer)
	if before.Partial {
		t.Fatalf("unexpected partial BuildPath result")
	}

	kpaths := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 5)
	if len(kpaths.Paths) == 0 {
		t.Fatalf("expected at least one K path")
	}
	// There can be multiple equally cheap paths, so compare the costs
	// instead of the exact step sequences.
	if before.Cost != kpaths.Paths[0].Cost {
		t.Fatalf("the cheapest K path cost should match BuildPath:\nhave: %d\nBuildPath: %d",
			kpaths.Paths[0].Cost, before.Cost)
	}

	after := astar.BuildPath(parse.grid, parse.start, parse.dest, layer)
	if after.Steps.String() != before.Steps.String() ||
		after.Finish != before.Finish ||
		after.Cost != before.Cost ||
		after.Partial != before.Partial {
		t.Fatalf("BuildPath changed after BuildKPaths: before=%+v after=%+v", before, after)
	}

	// K paths built twice from the same state must be identical.
	again := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 5)
	if len(again.Paths) != len(kpaths.Paths) {
		t.Fatalf("unstable K paths count: have %d, want %d", len(again.Paths), len(kpaths.Paths))
	}
	for i := range again.Paths {
		if again.Paths[i].Steps.String() != kpaths.Paths[i].Steps.String() ||
			again.Paths[i].Cost != kpaths.Paths[i].Cost {
			t.Fatalf("run-to-run instability at path %d", i)
		}
	}
}

func TestBuildKPathsLargeK(t *testing.T) {
	parse := testParseGrid(t, []string{
		"A..",
		"...",
		"..B",
	})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(parse.numCols),
		NumRows: uint(parse.numRows),
	})

	// There are finitely many loopless paths; a huge K must just return
	// all of them without hanging or failing.
	get := astar.BuildKPaths(parse.grid, parse.start, parse.dest, layer, 1000)
	total := bruteForceKPathCosts(parse, layer, parse.start, parse.dest, 1000000)
	if len(get.Paths) != len(total) {
		t.Fatalf("expected all %d paths, got %d", len(total), len(get.Paths))
	}
	verifyKPathSet(t, parse, layer, len(get.Paths), get)
}

func TestBuildKPathsRandomized(t *testing.T) {
	rng := rand.New(rand.NewSource(1))
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 4, 0, 0, 0, 0})

	const numCols = 5
	const numRows = 5
	for iter := 0; iter < 200; iter++ {
		rows := make([]string, numRows)
		for y := 0; y < numRows; y++ {
			row := make([]byte, numCols)
			for x := 0; x < numCols; x++ {
				switch {
				case rng.Intn(4) == 0:
					row[x] = 'x' // Wall
				case rng.Intn(3) == 0:
					row[x] = 'w' // Weighted
				default:
					row[x] = '.'
				}
			}
			rows[y] = string(row)
		}

		from := pathing.GridCoord{X: rng.Intn(numCols), Y: rng.Intn(numRows)}
		to := pathing.GridCoord{X: rng.Intn(numCols), Y: rng.Intn(numRows)}

		parse := testParseGrid(t, rows)
		parse.start = from
		parse.dest = to
		// Make sure neither endpoint is a wall: the test maps don't
		// guarantee that the randomly picked cells are traversable.
		parse.grid.SetCellTile(from, 0)
		parse.grid.SetCellTile(to, 0)

		astar := pathing.NewAStar(pathing.AStarConfig{
			NumCols: numCols,
			NumRows: numRows,
		})

		const k = 10
		get := astar.BuildKPaths(parse.grid, from, to, layer, k)
		verifyKPathSet(t, parse, layer, k, get)

		wantCosts := bruteForceKPathCosts(parse, layer, from, to, k)
		haveCosts := make([]int, len(get.Paths))
		for i := range get.Paths {
			haveCosts[i] = get.Paths[i].Cost
		}
		if len(haveCosts) != len(wantCosts) {
			t.Fatalf("iteration %d, from=%v to=%v:\nhave costs: %v\nwant costs: %v\nmap:\n%s",
				iter, from, to, haveCosts, wantCosts, strings.Join(rows, "\n"))
		}
		for i := range wantCosts {
			if haveCosts[i] != wantCosts[i] {
				t.Fatalf("iteration %d, from=%v to=%v:\nhave costs: %v\nwant costs: %v\nmap:\n%s",
					iter, from, to, haveCosts, wantCosts, strings.Join(rows, "\n"))
			}
		}

		// Querying again must produce exactly the same paths.
		again := astar.BuildKPaths(parse.grid, from, to, layer, k)
		if len(again.Paths) != len(get.Paths) {
			t.Fatalf("iteration %d: unstable paths count %d != %d", iter, len(again.Paths), len(get.Paths))
		}
		for i := range again.Paths {
			if again.Paths[i].Steps.String() != get.Paths[i].Steps.String() ||
				again.Paths[i].Cost != get.Paths[i].Cost {
				t.Fatalf("iteration %d: unstable path %d", iter, i)
			}
		}
	}
}
