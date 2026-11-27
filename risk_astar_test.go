package pathing_test

import (
	"fmt"
	"math/rand"
	"testing"

	"github.com/quasilyte/pathing"
)

func newRiskTestGrid(cols, rows int, tiles map[[2]int]uint8) *pathing.Grid {
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  uint(cols * 32),
		WorldHeight: uint(rows * 32),
	})
	for pos, tag := range tiles {
		g.SetCellTile(pathing.GridCoord{X: pos[0], Y: pos[1]}, tag)
	}
	return g
}

func riskTestLayer() pathing.GridLayer {
	return pathing.MakeGridLayer([8]uint8{1, 1, 0, 0, 0, 0, 0, 0})
}

// pathWalk computes the total cost and risk of the path, also verifying
// that it actually leads to the reported finish coordinate.
func pathWalk(t *testing.T, g *pathing.Grid, from pathing.GridCoord, l pathing.GridLayer, risk pathing.RiskFunc, steps pathing.GridPath) (pathing.GridCoord, int, int) {
	t.Helper()

	pos := from
	cost := 0
	riskTotal := 0
	for steps.HasNext() {
		pos = pos.Move(steps.Next())
		c := g.GetCellCost(pos, l)
		if c == 0 {
			t.Fatalf("path goes through a blocked cell %v", pos)
		}
		cost += int(c)
		if risk != nil {
			r := risk(pos)
			if r < 0 {
				r = 0
			}
			riskTotal += r
		}
	}
	return pos, cost, riskTotal
}

func TestRiskAStarBudgetSwitching(t *testing.T) {
	// The direct route is short but crosses two risky cells.
	// The detour is two steps longer but completely safe.
	g := newRiskTestGrid(6, 3, nil)
	l := riskTestLayer()

	risk := func(c pathing.GridCoord) int {
		if c.Y == 0 && (c.X == 1 || c.X == 2) {
			return 10
		}
		return 0
	}

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 3, Y: 0}

	tests := []struct {
		name     string
		maxRisk  int
		wantCost int
		wantRisk int
	}{
		{name: "generous_budget", maxRisk: 100, wantCost: 3, wantRisk: 20},
		{name: "exact_budget", maxRisk: 20, wantCost: 3, wantRisk: 20},
		{name: "tight_budget", maxRisk: 19, wantCost: 5, wantRisk: 0},
		{name: "zero_budget", maxRisk: 0, wantCost: 5, wantRisk: 0},
		{name: "negative_budget", maxRisk: -5, wantCost: 5, wantRisk: 0},
	}

	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 6, NumRows: 3})
	for _, test := range tests {
		t.Run(test.name, func(t *testing.T) {
			result := astar.BuildPath(g, from, to, l, risk, test.maxRisk)
			if result.Partial {
				t.Fatalf("unexpected partial path: %v", result.Finish)
			}
			if result.Finish != to {
				t.Fatalf("finish mismatch: have %v, want %v", result.Finish, to)
			}
			if result.Cost != test.wantCost {
				t.Fatalf("cost mismatch: have %d, want %d (steps=%s)", result.Cost, test.wantCost, result.Steps.String())
			}
			if result.Risk != test.wantRisk {
				t.Fatalf("risk mismatch: have %d, want %d (steps=%s)", result.Risk, test.wantRisk, result.Steps.String())
			}
			if result.Risk > test.maxRisk && result.Risk > 0 {
				t.Fatalf("risk budget exceeded: %d > %d", result.Risk, test.maxRisk)
			}
			finish, cost, riskTotal := pathWalk(t, g, from, l, risk, result.Steps)
			if finish != to {
				t.Fatalf("path finish mismatch: have %v, want %v", finish, to)
			}
			if cost != result.Cost || riskTotal != result.Risk {
				t.Fatalf("reported values mismatch: cost=%d/%d risk=%d/%d", result.Cost, cost, result.Risk, riskTotal)
			}
		})
	}

	// A plain AStar doesn't know about the risk and takes the short route.
	plain := pathing.NewAStar(pathing.AStarConfig{NumCols: 6, NumRows: 3})
	plainResult := plain.BuildPath(g, from, to, l)
	if plainResult.Cost != 3 {
		t.Fatalf("plain AStar cost mismatch: have %d, want 3", plainResult.Cost)
	}
}

func TestRiskAStarKeepsMultipleLabels(t *testing.T) {
	// The X cell can be reached in two incomparable ways:
	//   - cheap but risky: cost 2, risk 10 (through the guarded cell R)
	//   - long but safe:   cost 4, risk 0  (around the guard)
	// The goal can only be entered from X and adds 10 more risk.
	// So with a budget of 20 the cheap state wins, while with a budget
	// of 15 only the safe state can reach the goal.
	//
	//   .  .  .  x
	//   A  R  X  G
	//   .  .  .  x
	g := newRiskTestGrid(4, 3, map[[2]int]uint8{
		{3, 0}: 2, // Blocked.
		{3, 2}: 2, // Blocked.
	})
	l := riskTestLayer()

	risk := func(c pathing.GridCoord) int {
		if (c.X == 1 && c.Y == 1) || (c.X == 3 && c.Y == 1) {
			return 10
		}
		return 0
	}

	from := pathing.GridCoord{X: 0, Y: 1}
	to := pathing.GridCoord{X: 3, Y: 1}

	tests := []struct {
		name     string
		maxRisk  int
		wantCost int
		wantRisk int
	}{
		{name: "cheap_state_fits", maxRisk: 20, wantCost: 3, wantRisk: 20},
		{name: "only_safe_state_fits", maxRisk: 15, wantCost: 5, wantRisk: 10},
	}
	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 4, NumRows: 3})
	for _, test := range tests {
		t.Run(test.name, func(t *testing.T) {
			result := astar.BuildPath(g, from, to, l, risk, test.maxRisk)
			if result.Partial {
				t.Fatalf("expected a full path, got a partial one: %v", result.Finish)
			}
			if result.Finish != to {
				t.Fatalf("finish mismatch: have %v, want %v", result.Finish, to)
			}
			if result.Cost != test.wantCost {
				t.Fatalf("cost mismatch: have %d, want %d (steps=%s)", result.Cost, test.wantCost, result.Steps.String())
			}
			if result.Risk != test.wantRisk {
				t.Fatalf("risk mismatch: have %d, want %d (steps=%s)", result.Risk, test.wantRisk, result.Steps.String())
			}
			finish, cost, riskTotal := pathWalk(t, g, from, l, risk, result.Steps)
			if finish != to || cost != test.wantCost || riskTotal != test.wantRisk {
				t.Fatalf("path mismatch: finish=%v cost=%d risk=%d", finish, cost, riskTotal)
			}
		})
	}
}

func TestRiskAStarUnreachableWithinBudget(t *testing.T) {
	g := newRiskTestGrid(3, 1, nil)
	l := riskTestLayer()

	risk := func(c pathing.GridCoord) int {
		if c.X == 1 {
			return 10
		}
		return 0
	}

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 2, Y: 0}

	result := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 3, NumRows: 1}).
		BuildPath(g, from, to, l, risk, 5)
	if !result.Partial {
		t.Fatal("expected a partial path")
	}
	if result.Finish != from {
		t.Fatalf("finish mismatch: have %v, want %v", result.Finish, from)
	}
	if result.Cost != 0 || result.Risk != 0 {
		t.Fatalf("unexpected values: cost=%d risk=%d", result.Cost, result.Risk)
	}
	if result.Steps.Len() != 0 {
		t.Fatalf("expected an empty path, got %s", result.Steps.String())
	}
}

func TestRiskAStarZeroRisk(t *testing.T) {
	// A wall in the middle; both algorithms should find the same route.
	g := newRiskTestGrid(6, 4, map[[2]int]uint8{
		{1, 1}: 2,
		{2, 1}: 2,
		{3, 1}: 2,
		{3, 2}: 2,
		{4, 2}: 2,
	})
	l := riskTestLayer()

	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 5, Y: 3}

	zeroRisk := func(c pathing.GridCoord) int { return 0 }

	riskAStar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 6, NumRows: 4})
	plainAStar := pathing.NewAStar(pathing.AStarConfig{NumCols: 6, NumRows: 4})
	for _, maxRisk := range []int{0, 1, 1000} {
		have := riskAStar.BuildPath(g, from, to, l, zeroRisk, maxRisk)
		want := plainAStar.BuildPath(g, from, to, l)
		if have.Partial != want.Partial {
			t.Fatalf("maxRisk=%d: partial mismatch: have %v, want %v", maxRisk, have.Partial, want.Partial)
		}
		if have.Cost != want.Cost {
			t.Fatalf("maxRisk=%d: cost mismatch: have %d, want %d", maxRisk, have.Cost, want.Cost)
		}
		if have.Risk != 0 {
			t.Fatalf("maxRisk=%d: risk mismatch: have %d, want 0", maxRisk, have.Risk)
		}
		if have.Steps.Len() != want.Steps.Len() {
			t.Fatalf("maxRisk=%d: path length mismatch: have %d, want %d", maxRisk, have.Steps.Len(), want.Steps.Len())
		}
	}
}

func TestRiskAStarInvalidCoords(t *testing.T) {
	g := newRiskTestGrid(4, 4, nil)
	l := riskTestLayer()
	risk := func(c pathing.GridCoord) int { return 0 }

	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 4, NumRows: 4})

	tests := []struct {
		name string
		from pathing.GridCoord
		to   pathing.GridCoord
	}{
		{name: "start_out_of_bounds", from: pathing.GridCoord{X: -1, Y: 0}, to: pathing.GridCoord{X: 2, Y: 2}},
		{name: "start_out_of_bounds_y", from: pathing.GridCoord{X: 0, Y: 4}, to: pathing.GridCoord{X: 2, Y: 2}},
		{name: "goal_out_of_bounds", from: pathing.GridCoord{X: 0, Y: 0}, to: pathing.GridCoord{X: 4, Y: 2}},
		{name: "goal_out_of_bounds_y", from: pathing.GridCoord{X: 0, Y: 0}, to: pathing.GridCoord{X: 2, Y: -1}},
	}
	for _, test := range tests {
		t.Run(test.name, func(t *testing.T) {
			result := astar.BuildPath(g, test.from, test.to, l, risk, 10)
			if !result.Partial {
				t.Fatal("expected a partial path")
			}
			if result.Finish != test.from {
				t.Fatalf("finish mismatch: have %v, want %v", result.Finish, test.from)
			}
			if result.Steps.Len() != 0 {
				t.Fatalf("expected an empty path, got %s", result.Steps.String())
			}
			if result.Cost != 0 || result.Risk != 0 {
				t.Fatalf("unexpected values: cost=%d risk=%d", result.Cost, result.Risk)
			}
		})
	}

	t.Run("same_start_and_goal", func(t *testing.T) {
		c := pathing.GridCoord{X: 2, Y: 2}
		result := astar.BuildPath(g, c, c, l, risk, 0)
		if result.Partial {
			t.Fatal("didn't expect a partial path")
		}
		if result.Finish != c {
			t.Fatalf("finish mismatch: have %v, want %v", result.Finish, c)
		}
		if result.Steps.Len() != 0 || result.Cost != 0 || result.Risk != 0 {
			t.Fatalf("unexpected result: steps=%s cost=%d risk=%d", result.Steps.String(), result.Cost, result.Risk)
		}
	})

	t.Run("blocked_goal", func(t *testing.T) {
		blockedGrid := newRiskTestGrid(4, 4, map[[2]int]uint8{
			{3, 0}: 2, // Tag 2 is blocked in the riskTestLayer.
		})
		result := astar.BuildPath(blockedGrid, pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 3, Y: 0}, l, risk, 10)
		if !result.Partial {
			t.Fatal("expected a partial path")
		}
		// Just like AStar, we get as close to the goal as possible.
		if result.Finish != (pathing.GridCoord{X: 2, Y: 0}) {
			t.Fatalf("finish mismatch: have %v, want {2 0}", result.Finish)
		}
		if result.Cost != 2 {
			t.Fatalf("cost mismatch: have %d, want 2", result.Cost)
		}
	})
}

func TestRiskAStarNilRisk(t *testing.T) {
	g := newRiskTestGrid(4, 1, nil)
	l := riskTestLayer()
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 3, Y: 0}

	result := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 4, NumRows: 1}).
		BuildPath(g, from, to, l, nil, 0)
	if result.Partial {
		t.Fatal("expected a full path")
	}
	if result.Cost != 3 || result.Risk != 0 {
		t.Fatalf("unexpected result: cost=%d risk=%d", result.Cost, result.Risk)
	}
}

func TestRiskAStarNegativeRiskClamped(t *testing.T) {
	g := newRiskTestGrid(4, 1, nil)
	l := riskTestLayer()
	risk := func(c pathing.GridCoord) int { return -100 }

	result := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 4, NumRows: 1}).
		BuildPath(g, pathing.GridCoord{X: 0, Y: 0}, pathing.GridCoord{X: 3, Y: 0}, l, risk, 0)
	if result.Partial {
		t.Fatal("expected a full path")
	}
	if result.Cost != 3 || result.Risk != 0 {
		t.Fatalf("unexpected result: cost=%d risk=%d", result.Cost, result.Risk)
	}
}

func TestRiskAStarGoalRiskCounted(t *testing.T) {
	g := newRiskTestGrid(4, 1, nil)
	l := riskTestLayer()
	risk := func(c pathing.GridCoord) int {
		if c.X == 3 {
			return 5
		}
		return 0
	}
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 3, Y: 0}

	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 4, NumRows: 1})
	result := astar.BuildPath(g, from, to, l, risk, 5)
	if result.Partial || result.Cost != 3 || result.Risk != 5 {
		t.Fatalf("unexpected result: cost=%d risk=%d partial=%v", result.Cost, result.Risk, result.Partial)
	}

	// The goal can't be entered without exceeding the budget.
	result = astar.BuildPath(g, from, to, l, risk, 4)
	if !result.Partial {
		t.Fatal("expected a partial path")
	}
	if result.Finish != (pathing.GridCoord{X: 2, Y: 0}) {
		t.Fatalf("finish mismatch: have %v, want {2 0}", result.Finish)
	}
	if result.Risk != 0 {
		t.Fatalf("risk mismatch: have %d, want 0", result.Risk)
	}
}

func TestRiskAStarDeterministic(t *testing.T) {
	// There are two equal-length routes around the wall.
	g := newRiskTestGrid(3, 3, map[[2]int]uint8{
		{1, 1}: 2, // Blocked cell right in the middle.
	})
	l := riskTestLayer()
	risk := func(c pathing.GridCoord) int { return 0 }

	from := pathing.GridCoord{X: 1, Y: 0}
	to := pathing.GridCoord{X: 1, Y: 2}

	var want string
	for i := 0; i < 10; i++ {
		astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 3, NumRows: 3})
		result := astar.BuildPath(g, from, to, l, risk, 0)
		if result.Partial {
			t.Fatal("expected a full path")
		}
		if result.Cost != 4 || result.Risk != 0 {
			t.Fatalf("unexpected result: cost=%d risk=%d", result.Cost, result.Risk)
		}
		have := result.Steps.String()
		if i == 0 {
			want = have
		} else if have != want {
			t.Fatalf("non-deterministic path: have %s, want %s", have, want)
		}
	}

	// Re-using the same object must give the same result too.
	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 3, NumRows: 3})
	for i := 0; i < 10; i++ {
		result := astar.BuildPath(g, from, to, l, risk, 0)
		if result.Steps.String() != want {
			t.Fatalf("non-deterministic path after reuse: have %s, want %s", result.Steps.String(), want)
		}
	}
}

func TestRiskMap(t *testing.T) {
	m := pathing.NewRiskMap(4, 3)
	if m.GetRisk(pathing.GridCoord{X: 1, Y: 1}) != 0 {
		t.Fatal("default risk must be 0")
	}
	m.SetRisk(pathing.GridCoord{X: 1, Y: 1}, 7)
	if m.GetRisk(pathing.GridCoord{X: 1, Y: 1}) != 7 {
		t.Fatal("risk value was not assigned")
	}
	m.SetRisk(pathing.GridCoord{X: 1, Y: 1}, -3)
	if m.GetRisk(pathing.GridCoord{X: 1, Y: 1}) != 0 {
		t.Fatal("negative risk must be clamped to 0")
	}
	m.SetRisk(pathing.GridCoord{X: 100, Y: 100}, 5) // Must not panic.
	if m.GetRisk(pathing.GridCoord{X: 100, Y: 100}) != 0 {
		t.Fatal("out-of-bounds risk must be 0")
	}
}

// bruteForceRiskPath enumerates all the simple paths and finds the
// cheapest one that fits into the risk budget.
func bruteForceRiskPath(g *pathing.Grid, from, to pathing.GridCoord, l pathing.GridLayer, risk pathing.RiskFunc, maxRisk int) (int, bool) {
	bestCost := -1
	visited := map[pathing.GridCoord]bool{from: true}

	var dfs func(pos pathing.GridCoord, cost, riskTotal int)
	dfs = func(pos pathing.GridCoord, cost, riskTotal int) {
		if pos == to {
			if bestCost == -1 || cost < bestCost {
				bestCost = cost
			}
			return
		}
		for _, offset := range []pathing.GridCoord{{X: 1}, {Y: 1}, {X: -1}, {Y: -1}} {
			next := pos.Add(offset)
			if visited[next] {
				continue
			}
			cellCost := g.GetCellCost(next, l)
			if cellCost == 0 {
				continue
			}
			nextRisk := riskTotal + risk(next)
			if nextRisk > maxRisk {
				continue
			}
			visited[next] = true
			dfs(next, cost+int(cellCost), nextRisk)
			delete(visited, next)
		}
	}

	dfs(from, 0, 0)
	return bestCost, bestCost != -1
}

func TestRiskAStarOptimality(t *testing.T) {
	rng := rand.New(rand.NewSource(7))

	const numCols = 5
	const numRows = 5

	numBudgetBound := 0
	numSwitched := 0
	for iter := 0; iter < 300; iter++ {
		// Distinct tile tags get distinct movement costs; tag 3 is blocked.
		tiles := make(map[[2]int]uint8, numCols*numRows)
		risks := make([][]int, numRows)
		for y := 0; y < numRows; y++ {
			risks[y] = make([]int, numCols)
			for x := 0; x < numCols; x++ {
				tag := uint8(0)
				switch {
				case rng.Intn(10) < 2:
					tag = 3 // Blocked
				case rng.Intn(2) == 0:
					tag = 1 // Costs 2
				}
				tiles[[2]int{x, y}] = tag
				risks[y][x] = rng.Intn(6)
			}
		}

		from := pathing.GridCoord{X: 0, Y: 0}
		to := pathing.GridCoord{X: numCols - 1, Y: numRows - 1}
		tiles[[2]int{0, 0}] = 0
		tiles[[2]int{numCols - 1, numRows - 1}] = 0
		risks[0][0] = 0

		g := newRiskTestGrid(numCols, numRows, tiles)
		l := pathing.MakeGridLayer([8]uint8{1, 2, 3, 0})
		risk := func(c pathing.GridCoord) int { return risks[c.Y][c.X] }

		maxRisk := rng.Intn(30)

		wantCost, feasible := bruteForceRiskPath(g, from, to, l, risk, maxRisk)

		astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: numCols, NumRows: numRows})
		result := astar.BuildPath(g, from, to, l, risk, maxRisk)

		if feasible != !result.Partial {
			t.Fatalf("iter %d: feasibility mismatch: brute=%v partial=%v (maxRisk=%d)", iter, feasible, result.Partial, maxRisk)
		}
		plain := pathing.NewAStar(pathing.AStarConfig{NumCols: numCols, NumRows: numRows}).BuildPath(g, from, to, l)
		if result.Partial {
			if !plain.Partial {
				numBudgetBound++
			}
			continue
		}
		if result.Cost != wantCost {
			t.Fatalf("iter %d: cost mismatch: have %d, want %d (maxRisk=%d)", iter, result.Cost, wantCost, maxRisk)
		}
		if !plain.Partial && result.Cost != plain.Cost {
			numSwitched++
		}
		if result.Risk > maxRisk {
			t.Fatalf("iter %d: risk budget exceeded: %d > %d", iter, result.Risk, maxRisk)
		}
		finish, cost, riskTotal := pathWalk(t, g, from, l, risk, result.Steps)
		if finish != to {
			t.Fatalf("iter %d: path finish mismatch: have %v, want %v", iter, finish, to)
		}
		if cost != result.Cost || riskTotal != result.Risk {
			t.Fatalf("iter %d: reported values mismatch: cost=%d/%d risk=%d/%d", iter, result.Cost, cost, result.Risk, riskTotal)
		}
	}

	// Make sure the test data actually exercises the risk constraint;
	// otherwise it would just repeat the zero-risk comparison.
	if numBudgetBound == 0 {
		t.Fatal("test data is not informative: no budget-bound iterations")
	}
	if numSwitched == 0 {
		t.Fatal("test data is not informative: no budgets that changed the route")
	}
}

func ExampleRiskAStar() {
	// A 1x6 corridor with a guard near the start.
	g := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  6 * 32,
		WorldHeight: 32,
	})
	l := pathing.MakeGridLayer([8]uint8{1})

	exposure := pathing.NewRiskMap(6, 1)
	exposure.SetRisk(pathing.GridCoord{X: 1, Y: 0}, 10)
	exposure.SetRisk(pathing.GridCoord{X: 2, Y: 0}, 10)

	astar := pathing.NewRiskAStar(pathing.RiskAStarConfig{NumCols: 6, NumRows: 1})
	from := pathing.GridCoord{X: 0, Y: 0}
	to := pathing.GridCoord{X: 5, Y: 0}

	// Enough exposure budget to go through the guarded cells.
	p := astar.BuildPath(g, from, to, l, exposure.GetRisk, 20)
	fmt.Println(p.Steps.String(), p.Cost, p.Risk)

	// Not enough budget; the goal can't be reached.
	// The path is partial and ends as close to the goal as possible.
	p = astar.BuildPath(g, from, to, l, exposure.GetRisk, 9)
	fmt.Println(p.Steps.String(), p.Cost, p.Risk, p.Partial)

	// Output:
	// {Right,Right,Right,Right,Right} 5 20
	// {} 0 0 true
}
