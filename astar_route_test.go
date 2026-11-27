package pathing_test

import (
	"strings"
	"testing"
	"time"

	"github.com/quasilyte/pathing"
)

// replayRoute walks a route from its start, verifying every segment
// along the way. It returns the visited cells (including the start)
// and the teleport entries in their traversal order.
func replayRoute(t *testing.T, route pathing.Route, start pathing.GridCoord, g *pathing.Grid, l pathing.GridLayer) ([]pathing.GridCoord, []pathing.GridCoord) {
	t.Helper()

	visited := []pathing.GridCoord{start}
	var teleports []pathing.GridCoord

	pos := start
	route.Rewind()
	for route.HasNext() {
		seg := route.Next()

		if seg.From != pos {
			t.Fatalf("segment does not continue the route: prev end %+v, segment from %+v", pos, seg.From)
		}

		if seg.Teleport {
			teleports = append(teleports, seg.From)
			pos = seg.To
			visited = append(visited, pos)
			continue
		}

		path := seg.Path
		path.Rewind()
		if !path.HasNext() {
			t.Fatal("move segment contains an empty path")
		}
		for path.HasNext() {
			d := path.Next()
			pos = pos.Move(d)
			if g.GetCellCost(pos, l) == 0 {
				t.Fatalf("route steps on a blocked cell %+v", pos)
			}
			visited = append(visited, pos)
		}
	}

	return visited, teleports
}

// buildWallGrid creates a grid with two open regions separated by a
// full-height wall column. The only way across is a directed teleport.
//
// Layout (rows x cols):
//
//	################
//	#A...#.........#
//	#....#.........#
//	#....#........$#
//	################
//
// '#' is the outer frame + the wall column; column 6 separates
// the left region (cols 1..5) from the right region (cols 7..14).
func buildWallGrid(t *testing.T) (*pathing.Grid, pathing.GridLayer, pathing.GridCoord, pathing.GridCoord) {
	t.Helper()

	const cols = 16
	const rows = 5
	grid := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * cols,
		WorldHeight: 32 * rows,
	})
	for y := 0; y < rows; y++ {
		for x := 0; x < cols; x++ {
			c := pathing.GridCoord{X: x, Y: y}
			if x == 0 || y == 0 || x == cols-1 || y == rows-1 || x == 6 {
				grid.SetCellTile(c, 1) // blocked tile tag
			}
		}
	}

	layer := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
	start := pathing.GridCoord{X: 1, Y: 1}
	goal := pathing.GridCoord{X: 14, Y: 3}
	return grid, layer, start, goal
}

func TestBuildRoutePortalForward(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	// A one-way portal from a left-region entry to a right-region exit.
	entry := pathing.GridCoord{X: 5, Y: 1}
	exit := pathing.GridCoord{X: 7, Y: 1}
	portals := []pathing.Teleport{
		{Entry: entry, Exit: exit, Fee: 3},
	}

	result := astar.BuildRoute(grid, start, goal, layer, portals)
	if result.Partial {
		t.Fatalf("expected a full route, got partial (finish=%+v)", result.Finish)
	}
	if result.Finish != goal {
		t.Fatalf("expected finish %+v, got %+v", goal, result.Finish)
	}

	visited, used := replayRoute(t, result.Route, start, grid, layer)
	if visited[len(visited)-1] != goal {
		t.Fatalf("route does not end at the goal: last=%+v", visited[len(visited)-1])
	}
	if len(used) != 1 || used[0] != entry {
		t.Fatalf("expected exactly one teleport use at %+v, got %+v", entry, used)
	}

	// The teleport step must be explicitly represented in the route.
	result.Route.Rewind()
	var sawTeleport bool
	for result.Route.HasNext() {
		seg := result.Route.Next()
		if seg.Teleport {
			sawTeleport = true
			if seg.From != entry || seg.To != exit || seg.Fee != 3 {
				t.Fatalf("unexpected teleport segment: %+v", seg)
			}
		}
	}
	if !sawTeleport {
		t.Fatal("route contains no explicit teleport step")
	}

	// Cost check:
	// walk start->entry: 4 cells of cost 1
	// teleport: fee 3 + exit terrain cost 1
	// walk exit->goal: (14-7)+(3-1)=9 cells of cost 1
	// total: 4 + (3+1) + 9 = 17
	wantCost := 17
	if result.Cost != wantCost {
		t.Fatalf("cost mismatch: have %d, want %d", result.Cost, wantCost)
	}
}

func TestBuildRoutePortalReverseUnreachable(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	// Same one-way portal, but now traveling from the right region back.
	portals := []pathing.Teleport{
		{Entry: pathing.GridCoord{X: 5, Y: 1}, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 3},
	}

	result := astar.BuildRoute(grid, goal, start, layer, portals)
	if !result.Partial {
		t.Fatal("expected a partial result when the portal only points the other way")
	}
	// The fallback must stay inside the right region: it can never cross the wall.
	if result.Finish.X < 7 {
		t.Fatalf("fallback leaked across the one-way wall: %+v", result.Finish)
	}

	// No teleport step may appear in the partial route.
	result.Route.Rewind()
	for result.Route.HasNext() {
		seg := result.Route.Next()
		if seg.Teleport {
			t.Fatal("unexpected teleport in a route that cannot use it")
		}
	}
}

func TestBuildRouteNoPortalUnchanged(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	// Without teleports the wall makes the goal unreachable.
	result := astar.BuildRoute(grid, start, goal, layer, nil)
	if !result.Partial {
		t.Fatal("expected a partial result without portals")
	}
	plain := astar.BuildPath(grid, start, goal, layer)
	if result.Cost != plain.Cost || result.Finish != plain.Finish || result.Partial != plain.Partial {
		t.Fatalf("empty-portal route diverges from BuildPath: route=%+v path=%+v", result, plain)
	}

	// And on an open map (no wall) the route must match BuildPath exactly.
	open := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 8, WorldHeight: 32 * 4})
	from := pathing.GridCoord{X: 1, Y: 1}
	to := pathing.GridCoord{X: 6, Y: 2}
	routeResult := astar.BuildRoute(open, from, to, layer, nil)
	pathResult := astar.BuildPath(open, from, to, layer)
	if routeResult.Partial != pathResult.Partial || routeResult.Cost != pathResult.Cost || routeResult.Finish != pathResult.Finish {
		t.Fatalf("open-map empty-portal route diverges from BuildPath")
	}
}

func TestBuildRouteCheapestOfMultiplePortals(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	// Two one-way portals cross the wall. The far entry is geometrically
	// closer to the goal, but its fee makes it more expensive overall.
	portals := []pathing.Teleport{
		{Entry: pathing.GridCoord{X: 5, Y: 1}, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 1},
		{Entry: pathing.GridCoord{X: 5, Y: 3}, Exit: pathing.GridCoord{X: 7, Y: 3}, Fee: 10},
	}

	result := astar.BuildRoute(grid, start, goal, layer, portals)
	if result.Partial {
		t.Fatalf("expected a full route, got partial (finish=%+v)", result.Finish)
	}
	_, used := replayRoute(t, result.Route, start, grid, layer)
	wantEntry := pathing.GridCoord{X: 5, Y: 1}
	if len(used) != 1 || used[0] != wantEntry {
		t.Fatalf("expected the cheap portal %+v to be used, got %+v", wantEntry, used)
	}

	// walk 4 + (fee 1 + exit 1) + walk 9 = 15
	if result.Cost != 15 {
		t.Fatalf("cost mismatch: have %d, want 15", result.Cost)
	}

	// Flip the fees: the second portal must win now despite being
	// reachable through a longer walk, proving no geometric pruning happens.
	portals[0].Fee = 20
	portals[1].Fee = 0
	result = astar.BuildRoute(grid, start, goal, layer, portals)
	if result.Partial {
		t.Fatalf("expected a full route, got partial (finish=%+v)", result.Finish)
	}
	_, used = replayRoute(t, result.Route, start, grid, layer)
	wantEntry = pathing.GridCoord{X: 5, Y: 3}
	if len(used) != 1 || used[0] != wantEntry {
		t.Fatalf("expected the now-cheap portal %+v to be used, got %+v", wantEntry, used)
	}
	// walk to (5,3): |5-1|+|3-1|=6 ; portal fee 0 + exit 1 ; walk (7,3)->(14,3): 7
	// total: 6 + 1 + 7 = 14
	if result.Cost != 14 {
		t.Fatalf("cost mismatch: have %d, want 14", result.Cost)
	}
}

func TestBuildRouteDistantPortalNotPruned(t *testing.T) {
	// A long map: the portal entry is far away from the goal in terms of
	// Manhattan distance, but it is the only crossing. A heuristic-driven
	// search that pruned on geometry could miss it; Dijkstra must not.
	const cols = 30
	const rows = 4
	grid := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * cols, WorldHeight: 32 * rows})
	for y := 0; y < rows; y++ {
		for x := 0; x < cols; x++ {
			if x == 15 {
				grid.SetCellTile(pathing.GridCoord{X: x, Y: y}, 1)
			}
		}
	}
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{})

	start := pathing.GridCoord{X: 1, Y: 3}
	goal := pathing.GridCoord{X: 28, Y: 0}
	entry := pathing.GridCoord{X: 14, Y: 0} // far corner of the left region
	exit := pathing.GridCoord{X: 16, Y: 0}

	result := astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{
		{Entry: entry, Exit: exit, Fee: 5},
	})
	if result.Partial {
		t.Fatalf("distant portal route was pruned: finish=%+v", result.Finish)
	}
	if result.Finish != goal {
		t.Fatalf("expected finish %+v, got %+v", goal, result.Finish)
	}
	visited, used := replayRoute(t, result.Route, start, grid, layer)
	if len(used) != 1 || used[0] != entry {
		t.Fatalf("expected the distant portal to be used, got %+v", used)
	}
	// walk start->entry: 16 ; fee 5 + exit 1 ; walk exit->goal: 12
	wantCost := 16 + 5 + 1 + 12
	if result.Cost != wantCost {
		t.Fatalf("cost mismatch: have %d, want %d", result.Cost, wantCost)
	}
	if visited[len(visited)-1] != goal {
		t.Fatal("route does not reach the goal")
	}
}

func TestBuildRouteInvalidTeleports(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	good := pathing.Teleport{
		Entry: pathing.GridCoord{X: 5, Y: 1},
		Exit:  pathing.GridCoord{X: 7, Y: 1},
		Fee:   2,
	}
	portals := []pathing.Teleport{
		// Out-of-bounds entry.
		{Entry: pathing.GridCoord{X: 99, Y: 0}, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 1},
		// Out-of-bounds exit.
		{Entry: pathing.GridCoord{X: 5, Y: 1}, Exit: pathing.GridCoord{X: 200, Y: 1}, Fee: 1},
		// Blocked entry (inside the wall column).
		{Entry: pathing.GridCoord{X: 6, Y: 2}, Exit: pathing.GridCoord{X: 7, Y: 2}, Fee: 1},
		// Blocked exit (inside the wall column).
		{Entry: pathing.GridCoord{X: 5, Y: 2}, Exit: pathing.GridCoord{X: 6, Y: 2}, Fee: 1},
		// Entry equals exit.
		{Entry: pathing.GridCoord{X: 5, Y: 2}, Exit: pathing.GridCoord{X: 5, Y: 2}, Fee: 1},
		// Negative fee.
		{Entry: pathing.GridCoord{X: 5, Y: 2}, Exit: pathing.GridCoord{X: 7, Y: 2}, Fee: -5},
		// The only valid portal.
		good,
	}

	result := astar.BuildRoute(grid, start, goal, layer, portals)
	if result.Partial {
		t.Fatalf("valid portal should still be usable, got partial (finish=%+v)", result.Finish)
	}
	_, used := replayRoute(t, result.Route, start, grid, layer)
	if len(used) != 1 || used[0] != good.Entry {
		t.Fatalf("expected only the valid portal to be used, got %+v", used)
	}
}

func TestBuildRouteAllTeleportsInvalid(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	portals := []pathing.Teleport{
		{Entry: pathing.GridCoord{X: 6, Y: 1}, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 1},
		{Entry: pathing.GridCoord{X: 5, Y: 1}, Exit: pathing.GridCoord{X: 5, Y: 1}, Fee: 1},
	}
	result := astar.BuildRoute(grid, start, goal, layer, portals)
	if !result.Partial {
		t.Fatal("expected partial result when every portal is invalid")
	}
}

func TestBuildRouteZeroFeeCycle(t *testing.T) {
	// Two zero-fee portals form a directed cycle. The search must still
	// terminate and return the cheapest route to the goal.
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	entryA := pathing.GridCoord{X: 5, Y: 1}
	exitA := pathing.GridCoord{X: 7, Y: 1}
	// A return portal on the right side creates the cycle.
	entryB := pathing.GridCoord{X: 7, Y: 1}
	exitB := pathing.GridCoord{X: 5, Y: 1}

	portals := []pathing.Teleport{
		{Entry: entryA, Exit: exitA, Fee: 0},
		{Entry: entryB, Exit: exitB, Fee: 0},
	}

	done := make(chan struct{})
	go func() {
		defer close(done)
		result := astar.BuildRoute(grid, start, goal, layer, portals)
		if result.Partial {
			t.Errorf("expected a full route through the zero-fee cycle, got partial")
			return
		}
		if result.Finish != goal {
			t.Errorf("expected finish %+v, got %+v", goal, result.Finish)
			return
		}
		// The cycle is never part of an optimal route: the portal is used once.
		_, used := replayRoute(t, result.Route, start, grid, layer)
		if len(used) != 1 || used[0] != entryA {
			t.Errorf("expected a single forward portal use, got %+v", used)
		}
		// walk 4 + (fee 0 + exit 1) + walk 9 = 14
		if result.Cost != 14 {
			t.Errorf("cost mismatch: have %d, want 14", result.Cost)
		}
	}()

	select {
	case <-done:
	case <-time.After(2 * time.Second):
		t.Fatal("BuildRoute did not terminate on a zero-fee portal cycle")
	}
}

func TestBuildRouteTerrainCostAndFee(t *testing.T) {
	// Costed terrain on both sides of the wall: the route cost must add
	// the exit-cell terrain cost to the fee, matching the documented rule.
	grid, _, start, goal := buildWallGrid(t)

	// Tag the portal exit and a few right-region cells as tile 2 (cost 4).
	exit := pathing.GridCoord{X: 7, Y: 1}
	grid.SetCellTile(exit, 2)
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 4, 0, 0, 0, 0, 0})

	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})
	entry := pathing.GridCoord{X: 5, Y: 1}
	result := astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{
		{Entry: entry, Exit: exit, Fee: 6},
	})
	if result.Partial {
		t.Fatalf("expected a full route, got partial (finish=%+v)", result.Finish)
	}
	// walk start->entry: 4 plain cells = 4
	// teleport: fee 6 + exit terrain 4 = 10
	// walk exit->goal: 9 more plain cells = 9
	// total: 23
	if result.Cost != 23 {
		t.Fatalf("cost mismatch: have %d, want 23", result.Cost)
	}
}

func TestBuildRouteBlockedStart(t *testing.T) {
	grid, layer, _, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})
	blocked := pathing.GridCoord{X: 6, Y: 1} // inside the wall
	result := astar.BuildRoute(grid, blocked, goal, layer, []pathing.Teleport{
		{Entry: blocked, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 1},
	})
	if !result.Partial {
		t.Fatal("expected a partial result when the start cell is blocked")
	}
	if result.Finish != blocked {
		t.Fatalf("expected finish to stay at the blocked start, got %+v", result.Finish)
	}
}

func TestBuildRouteReuseNoAllocs(t *testing.T) {
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})
	portals := []pathing.Teleport{
		{Entry: pathing.GridCoord{X: 5, Y: 1}, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 3},
	}

	// Prime the lazy workspace so all subsequent calls reuse it.
	astar.BuildRoute(grid, start, goal, layer, portals)

	allocs := testing.AllocsPerRun(10, func() {
		result := astar.BuildRoute(grid, start, goal, layer, portals)
		if result.Partial {
			t.Fatal("unexpected partial result")
		}
	})
	if allocs != 0 {
		t.Fatalf("expected 0 allocations per reused BuildRoute call, got %.2f", allocs)
	}
}

func TestBuildRouteChainedTeleports(t *testing.T) {
	// Two one-way portals must be traversable in a chain: the first
	// exit leads to the second entry, and both jumps end up in the route.
	grid, layer, start, goal := buildWallGrid(t)
	astar := pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(grid.NumCols()),
		NumRows: uint(grid.NumRows()),
	})

	first := pathing.Teleport{
		Entry: pathing.GridCoord{X: 5, Y: 1},
		Exit:  pathing.GridCoord{X: 7, Y: 1},
		Fee:   1,
	}
	// A second portal that hops inside the right region.
	second := pathing.Teleport{
		Entry: pathing.GridCoord{X: 7, Y: 1},
		Exit:  pathing.GridCoord{X: 13, Y: 1},
		Fee:   2,
	}

	result := astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{first, second})
	if result.Partial {
		t.Fatalf("expected a full chained route, got partial (finish=%+v)", result.Finish)
	}
	_, used := replayRoute(t, result.Route, start, grid, layer)
	if len(used) != 2 || used[0] != first.Entry || used[1] != second.Entry {
		t.Fatalf("expected both portals to be used in order, got %+v", used)
	}

	// walk start->first entry: 4
	// first jump: fee 1 + exit terrain 1
	// second jump: fee 2 + exit terrain 1
	// walk (13,1)->(14,3): 1+2 = 3
	// total: 4 + 2 + 3 + 3 = 12
	if result.Cost != 12 {
		t.Fatalf("cost mismatch: have %d, want 12", result.Cost)
	}
}

func TestBuildRouteWalkBeatsExpensivePortal(t *testing.T) {
	// An open map where walking and a portal both connect start and goal.
	// The expensive portal must be ignored in favor of the plain walk.
	grid := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 10, WorldHeight: 32 * 3})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{})

	start := pathing.GridCoord{X: 1, Y: 1}
	goal := pathing.GridCoord{X: 8, Y: 1}
	// Walking costs 7. The portal exits next to the goal but its fee is huge.
	result := astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{
		{Entry: start, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 100},
	})
	if result.Partial {
		t.Fatal("expected a full route")
	}
	_, used := replayRoute(t, result.Route, start, grid, layer)
	if len(used) != 0 {
		t.Fatalf("expected no teleport use, got %+v", used)
	}
	if result.Cost != 7 {
		t.Fatalf("expected walk cost 7, got %d", result.Cost)
	}

	// A cheap portal on the same map must win instead.
	result = astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{
		{Entry: start, Exit: pathing.GridCoord{X: 7, Y: 1}, Fee: 1},
	})
	if result.Partial {
		t.Fatal("expected a full route")
	}
	_, used = replayRoute(t, result.Route, start, grid, layer)
	if len(used) != 1 {
		t.Fatalf("expected the cheap portal to be used, got %+v", used)
	}
	// fee 1 + exit terrain 1 + one final walk cell = 3
	if result.Cost != 3 {
		t.Fatalf("expected portal cost 3, got %d", result.Cost)
	}
}

func TestBuildRouteLongWalkSegmentSplitting(t *testing.T) {
	// A straight corridor whose first walk run is longer than GridPath's
	// 56-step capacity: it must be split into consecutive move segments
	// while remaining fully replayable and correctly costed.
	const cols = 120
	grid := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * cols, WorldHeight: 32})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 0, 0, 0, 0, 0, 0})
	astar := pathing.NewAStar(pathing.AStarConfig{})

	start := pathing.GridCoord{X: 0, Y: 0}
	goal := pathing.GridCoord{X: cols - 1, Y: 0}
	entry := pathing.GridCoord{X: 60, Y: 0} // 60-step walk from the start: exceeds 56
	exit := pathing.GridCoord{X: 110, Y: 0}

	result := astar.BuildRoute(grid, start, goal, layer, []pathing.Teleport{
		{Entry: entry, Exit: exit, Fee: 0},
	})
	if result.Partial {
		t.Fatalf("expected a full route, got partial (finish=%+v)", result.Finish)
	}

	visited, used := replayRoute(t, result.Route, start, grid, layer)
	if visited[len(visited)-1] != goal {
		t.Fatal("route does not reach the goal")
	}
	if len(used) != 1 || used[0] != entry {
		t.Fatalf("expected one portal use, got %+v", used)
	}

	// The 60-cell walk is split into 56 + 4, then one teleport, then a
	// 9-cell walk: 3 move segments plus 1 teleport segment in total.
	numMove, numTeleport := 0, 0
	result.Route.Rewind()
	for result.Route.HasNext() {
		seg := result.Route.Next()
		if seg.Teleport {
			numTeleport++
		} else {
			numMove++
			if seg.Path.Len() > 56 {
				t.Fatalf("move segment exceeds the GridPath capacity: %d", seg.Path.Len())
			}
		}
	}
	if numMove != 3 || numTeleport != 1 {
		t.Fatalf("expected 3 move + 1 teleport segments, got %d move + %d teleport", numMove, numTeleport)
	}
	// 60 walk + (fee 0 + exit 1) + 9 walk = 70
	if result.Cost != 70 {
		t.Fatalf("cost mismatch: have %d, want 70", result.Cost)
	}
}

func TestBuildRouteSameAsPlainOnNoPortalMaps(t *testing.T) {
	// On a regular map without any portal, BuildRoute(non-empty-but-unusable)
	// must still produce the same optimum as BuildPath. Here every portal is
	// irrelevant because its entry is never on the start/goal connected area.
	grid := pathing.NewGrid(pathing.GridConfig{WorldWidth: 32 * 9, WorldHeight: 32 * 5})
	layer := pathing.MakeGridLayer([8]uint8{1, 0, 2, 3, 0, 0, 0, 0})
	for _, c := range []pathing.GridCoord{{X: 4, Y: 0}, {X: 4, Y: 1}, {X: 4, Y: 2}} {
		grid.SetCellTile(c, 3)
	}
	astar := pathing.NewAStar(pathing.AStarConfig{})
	from := pathing.GridCoord{X: 1, Y: 1}
	to := pathing.GridCoord{X: 7, Y: 3}

	plain := astar.BuildPath(grid, from, to, layer)
	routed := astar.BuildRoute(grid, from, to, layer, []pathing.Teleport{
		{Entry: pathing.GridCoord{X: 0, Y: 4}, Exit: pathing.GridCoord{X: 8, Y: 4}, Fee: 1},
	})
	if routed.Partial != plain.Partial || routed.Cost != plain.Cost || routed.Finish != plain.Finish {
		t.Fatalf("routed result %+v differs from plain %+v", routed, plain)
	}
}

func TestRouteStringAndMakeRoute(t *testing.T) {
	route := pathing.MakeRoute(
		pathing.RouteSegment{
			From: pathing.GridCoord{X: 1, Y: 1},
			To:   pathing.GridCoord{X: 2, Y: 1},
			Path: pathing.MakeGridPath(pathing.DirRight),
		},
		pathing.RouteSegment{
			From:     pathing.GridCoord{X: 2, Y: 1},
			To:       pathing.GridCoord{X: 9, Y: 1},
			Teleport: true,
			Fee:      4,
		},
	)
	if route.Len() != 2 {
		t.Fatalf("expected len 2, got %d", route.Len())
	}
	s := route.String()
	if !strings.Contains(s, "Right") || !strings.Contains(s, "teleport") || !strings.Contains(s, "fee=4") {
		t.Fatalf("unexpected route string: %s", s)
	}

	// Iterator semantics: rewind replays the whole route again.
	route.Rewind()
	count := 0
	for route.HasNext() {
		_ = route.Next()
		count++
	}
	if count != 2 {
		t.Fatalf("expected 2 iterations, got %d", count)
	}
	route.Rewind()
	if !route.HasNext() || route.Next().Teleport {
		t.Fatal("rewind did not restore the first move segment")
	}
}
