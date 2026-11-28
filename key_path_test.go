package pathing_test

import (
	"testing"

	"github.com/quasilyte/pathing"
)

// parsedKeyMap is a small ASCII map holder for the key-aware tests.
type parsedKeyMap struct {
	grid  *pathing.Grid
	rules *pathing.KeyDoorRules
	layer pathing.GridLayer
	start pathing.GridCoord
	goal  pathing.GridCoord
}

// parseKeyMap builds a grid from an ASCII layout.
//
//   - '#' is a wall tile
//   - 'w' is a high-cost tile
//   - 'S' is the start
//   - 'G' is the goal
//   - everything else is a plain tile
//
// The key and door rules are assigned separately by every test.
func parseKeyMap(t *testing.T, rows []string) *parsedKeyMap {
	t.Helper()

	numCols := len(rows[0])
	numRows := len(rows)

	grid := pathing.NewGrid(pathing.GridConfig{
		WorldWidth:  32 * uint(numCols),
		WorldHeight: 32 * uint(numRows),
	})

	var start, goal pathing.GridCoord
	foundStart := false
	foundGoal := false

	for y, row := range rows {
		if len(row) != numCols {
			t.Fatalf("row %d has %d columns, want %d", y, len(row), numCols)
		}
		for x, marker := range row {
			c := pathing.GridCoord{X: x, Y: y}
			switch marker {
			case '#':
				grid.SetCellTile(c, 1)
			case 'w':
				grid.SetCellTile(c, 2)
			case 'S':
				start = c
				foundStart = true
			case 'G':
				goal = c
				foundGoal = true
			}
		}
	}
	if !foundStart {
		t.Fatal("no start found")
	}
	if !foundGoal {
		t.Fatal("no goal found")
	}

	return &parsedKeyMap{
		grid:  grid,
		rules: pathing.NewKeyDoorRulesForGrid(grid),
		layer: pathing.MakeGridLayer([8]uint8{0: 1, 1: 0, 2: 5}),
		start: start,
		goal:  goal,
	}
}

// replayKeyPath walks the path from the start, validating the terrain,
// the door rules and the picked keys along the way.
// Unlike the regular path replay, it allows the same cell to be
// visited more than once (with different key sets).
func replayKeyPath(t *testing.T, m *parsedKeyMap, start pathing.GridCoord, p pathing.GridPath, initial pathing.KeySet) (visited []pathing.GridCoord, keys pathing.KeySet, cost int) {
	t.Helper()

	keys = initial.With(m.rules.GetCellKey(start))
	pos := start

	p.Rewind()
	for p.HasNext() {
		next := pos.Move(p.Next())

		if next.X < 0 || next.Y < 0 || next.X >= m.grid.NumCols() || next.Y >= m.grid.NumRows() {
			t.Fatalf("path steps out of the grid: %+v", next)
		}
		terrainCost := m.grid.GetCellCost(next, m.layer)
		if terrainCost == 0 {
			t.Fatalf("path steps on a blocked cell %+v", next)
		}
		if door := m.rules.GetCellDoor(next); door != pathing.NoKey && !keys.Has(door) {
			t.Fatalf("path enters the %d-colored door at %+v without the key (keys=%v)", door, next, keys)
		}
		keys = keys.With(m.rules.GetCellKey(next))
		cost += int(terrainCost)
		visited = append(visited, next)
		pos = next
	}

	return visited, keys, cost
}

func coords(xy ...int) []pathing.GridCoord {
	result := make([]pathing.GridCoord, 0, len(xy)/2)
	for i := 0; i+1 < len(xy); i += 2 {
		result = append(result, pathing.GridCoord{X: xy[i], Y: xy[i+1]})
	}
	return result
}

func assertVisited(t *testing.T, have, want []pathing.GridCoord) {
	t.Helper()
	if len(have) != len(want) {
		t.Fatalf("visited cells count mismatch:\nhave: %+v\nwant: %+v", have, want)
	}
	for i := range want {
		if have[i] != want[i] {
			t.Fatalf("visited cell %d mismatch:\nhave: %+v\nwant: %+v", i, have, want)
		}
	}
}

func newKeyTestAStar(g *pathing.Grid) *pathing.AStar {
	return pathing.NewAStar(pathing.AStarConfig{
		NumCols: uint(g.NumCols()),
		NumRows: uint(g.NumRows()),
	})
}

// The fixed "return to the start" map:
//
//	######
//	#K####
//	.SD..G
//	######
//	######
//
// The key is in a dead-end cell above the start, so it can only be entered
// from the start and can only be left back to the start. The door is the
// only connection between the left and the right map parts.
//
// The only full route is:
// S -> K -> S -> D -> ... -> G
//
// It visits the start cell twice; a search that remembers only the visited
// cell coordinates (without the key state) can't build it.
const returnToStartMap = `
######
#K####
.SD..G
######
######
`

func returnToStartRows() []string {
	return []string{
		"######",
		"#K####",
		".SD..G",
		"######",
		"######",
	}
}

func TestKeyPathReturnToStart(t *testing.T) {
	m := parseKeyMap(t, returnToStartRows())
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 2, Y: 2}, 1)

	astar := newKeyTestAStar(m.grid)

	// The rule-unaware pathfinder still ignores the door rules;
	// this also checks that BuildPath behavior is not affected.
	plain := astar.BuildPath(m.grid, m.start, m.goal, m.layer)
	if plain.Partial {
		t.Fatalf("expected the plain path to reach the goal, got partial")
	}
	if plain.Cost != 4 || plain.Steps.Len() != 4 {
		t.Fatalf("plain path: have (cost=%d len=%d), want (cost=4 len=4)", plain.Cost, plain.Steps.Len())
	}

	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathOK {
		t.Fatalf("status: have %v, want %v", result.Status, pathing.KeyPathOK)
	}
	if result.Partial {
		t.Fatal("full path is unexpectedly marked as partial")
	}
	if result.Finish != m.goal {
		t.Fatalf("finish: have %+v, want %+v", result.Finish, m.goal)
	}
	if result.Cost != 6 {
		t.Fatalf("cost: have %d, want 6", result.Cost)
	}

	visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
	assertVisited(t, visited, coords(
		1, 1, // the key
		1, 2, // back to the start
		2, 2, // the door
		3, 2,
		4, 2,
		5, 2, // the goal
	))
	if cost != result.Cost {
		t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
	}
	if !keys.Has(1) || keys.Len() != 1 {
		t.Fatalf("keys: have %v (len=%d), want the 1-colored key only", keys, keys.Len())
	}
	if result.Keys != keys {
		t.Fatalf("reported keys %v do not match the replayed keys %v", result.Keys, keys)
	}

	// The search must not modify the grid.
	tags, blocked := snapshotGrid(m.grid)
	_ = astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	tags2, blocked2 := snapshotGrid(m.grid)
	for i := range tags {
		if tags[i] != tags2[i] || blocked[i] != blocked2[i] {
			c := pathing.GridCoord{X: i % m.grid.NumCols(), Y: i / m.grid.NumCols()}
			t.Fatalf("cell %+v was modified: have (tag=%d blocked=%v), want (tag=%d blocked=%v)",
				c, tags2[i], blocked2[i], tags[i], blocked[i])
		}
	}
}

func snapshotGrid(g *pathing.Grid) (tags []uint8, blocked []bool) {
	numCells := g.NumCols() * g.NumRows()
	tags = make([]uint8, numCells)
	blocked = make([]bool, numCells)
	for y := 0; y < g.NumRows(); y++ {
		for x := 0; x < g.NumCols(); x++ {
			i := y*g.NumCols() + x
			tags[i], blocked[i] = g.GetCellTile2(pathing.GridCoord{X: x, Y: y})
		}
	}
	return tags, blocked
}

func TestKeyPathInitialKeys(t *testing.T) {
	m := parseKeyMap(t, returnToStartRows())
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 2, Y: 2}, 1)

	astar := newKeyTestAStar(m.grid)
	result := astar.BuildKeyPathWithKeys(m.grid, m.start, m.goal, m.layer, m.rules, pathing.KeySet(0).With(1))
	if result.Status != pathing.KeyPathOK {
		t.Fatalf("status: have %v, want %v", result.Status, pathing.KeyPathOK)
	}
	if result.Cost != 4 {
		t.Fatalf("cost: have %d, want 4", result.Cost)
	}

	visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.KeySet(0).With(1))
	assertVisited(t, visited, coords(2, 2, 3, 2, 4, 2, 5, 2))
	if cost != result.Cost {
		t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
	}
	if !keys.Has(1) || keys.Len() != 1 {
		t.Fatalf("keys: have %v (len=%d), want only the 1-colored key", keys, keys.Len())
	}
	if result.Keys != keys {
		t.Fatalf("reported keys %v do not match the replayed keys %v", result.Keys, keys)
	}
}

func TestKeyPathMissingKey(t *testing.T) {
	m := parseKeyMap(t, returnToStartRows())
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 2, Y: 2}, 2) // no 2-colored key exists

	astar := newKeyTestAStar(m.grid)
	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)

	if result.Status != pathing.KeyPathNoPath {
		t.Fatalf("status: have %v, want %v", result.Status, pathing.KeyPathNoPath)
	}
	if !result.Partial {
		t.Fatal("no-path result must be partial")
	}
	if result.Steps.Len() != 0 {
		t.Fatalf("steps: have %d, want 0", result.Steps.Len())
	}
	if result.Finish != m.start {
		t.Fatalf("finish: have %+v, want the start %+v", result.Finish, m.start)
	}
	// Determinism: the second call must give the same answer.
	result2 := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result2.Status != result.Status || result2.Finish != result.Finish || result2.Cost != result.Cost {
		t.Fatalf("non-deterministic result: %+v vs %+v", result, result2)
	}
}

func TestKeyPathInvalidQueries(t *testing.T) {
	m := parseKeyMap(t, returnToStartRows())
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 2, Y: 2}, 1)
	astar := newKeyTestAStar(m.grid)

	t.Run("invalid_start", func(t *testing.T) {
		for _, from := range []pathing.GridCoord{
			{X: -1, Y: 1},
			{X: 1, Y: -1},
			{X: m.grid.NumCols(), Y: 1},
			{X: 1, Y: m.grid.NumRows()},
		} {
			result := astar.BuildKeyPath(m.grid, from, m.goal, m.layer, m.rules)
			if result.Status != pathing.KeyPathInvalidStart {
				t.Fatalf("from %+v: status have %v, want %v", from, result.Status, pathing.KeyPathInvalidStart)
			}
			if !result.Partial || result.Steps.Len() != 0 {
				t.Fatalf("from %+v: expected a partial empty result, got %+v", from, result)
			}
		}
	})

	t.Run("invalid_goal", func(t *testing.T) {
		for _, to := range []pathing.GridCoord{
			{X: -1, Y: 1},
			{X: m.grid.NumCols(), Y: 1},
			{X: 1, Y: m.grid.NumRows()},
		} {
			result := astar.BuildKeyPath(m.grid, m.start, to, m.layer, m.rules)
			if result.Status != pathing.KeyPathInvalidGoal {
				t.Fatalf("to %+v: status have %v, want %v", to, result.Status, pathing.KeyPathInvalidGoal)
			}
			if !result.Partial || result.Steps.Len() != 0 {
				t.Fatalf("to %+v: expected a partial empty result, got %+v", to, result)
			}
		}
	})

	t.Run("blocked_goal", func(t *testing.T) {
		m.grid.SetCellTile(m.goal, 1) // a wall
		result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
		if result.Status != pathing.KeyPathGoalBlocked {
			t.Fatalf("status have %v, want %v", result.Status, pathing.KeyPathGoalBlocked)
		}
		if !result.Partial || result.Steps.Len() != 0 {
			t.Fatalf("expected a partial empty result, got %+v", result)
		}
	})

	t.Run("same_start_and_goal", func(t *testing.T) {
		start := pathing.GridCoord{X: 2, Y: 2}
		result := astar.BuildKeyPath(m.grid, start, start, m.layer, m.rules)
		if result.Status != pathing.KeyPathOK || result.Partial {
			t.Fatalf("expected a full zero-length path, got %+v", result)
		}
		if result.Steps.Len() != 0 || result.Cost != 0 || result.Finish != start {
			t.Fatalf("unexpected zero-length result: %+v", result)
		}

		// The start cell key (if any) is collected even for a zero-length path.
		keyCell := pathing.GridCoord{X: 1, Y: 1}
		result = astar.BuildKeyPath(m.grid, keyCell, keyCell, m.layer, m.rules)
		if result.Status != pathing.KeyPathOK || !result.Keys.Has(1) {
			t.Fatalf("expected the start key to be collected, got %+v", result)
		}
	})
}

func TestKeyPathNilRules(t *testing.T) {
	m := parseKeyMap(t, []string{
		"......",
		".S..w.",
		".ww..G",
		"######",
	})
	m.layer = pathing.MakeGridLayer([8]uint8{0: 1, 1: 0, 2: 3})

	astar := newKeyTestAStar(m.grid)
	plain := astar.BuildPath(m.grid, m.start, m.goal, m.layer)
	keyed := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, nil)

	if keyed.Status != pathing.KeyPathOK || keyed.Partial {
		t.Fatalf("expected a full path, got %+v", keyed)
	}
	if keyed.Cost != plain.Cost {
		t.Fatalf("cost: have %d, want %d", keyed.Cost, plain.Cost)
	}
	if keyed.Finish != plain.Finish {
		t.Fatalf("finish: have %+v, want %+v", keyed.Finish, plain.Finish)
	}
	if keyed.Steps.String() != plain.Steps.String() {
		t.Fatalf("steps: have %s, want %s", keyed.Steps.String(), plain.Steps.String())
	}
}

// The "state revisit" map:
//
//	######
//	#K#...
//	S..D.G
//
// The corridor cell (1,2) is passed twice: first without the key,
// then with the key. A coordinate-only search would consider the second
// visit a loop.
func TestKeyPathStateRevisit(t *testing.T) {
	m := parseKeyMap(t, []string{
		"######",
		"#K#...",
		"S..D.G",
	})
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 3, Y: 2}, 1)

	astar := newKeyTestAStar(m.grid)
	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathOK || result.Partial {
		t.Fatalf("expected a full path, got %+v", result)
	}
	if result.Cost != 7 {
		t.Fatalf("cost: have %d, want 7", result.Cost)
	}

	visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
	assertVisited(t, visited, coords(
		1, 2, // the first visit to the corridor cell
		1, 1, // the key
		1, 2, // the second visit to the same cell, now with the key
		2, 2,
		3, 2, // the door
		4, 2,
		5, 2, // the goal
	))
	if cost != result.Cost {
		t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
	}
	if result.Keys != keys || !keys.Has(1) || keys.Len() != 1 {
		t.Fatalf("keys: reported %v, replayed %v", result.Keys, keys)
	}
}

// The "repeated pickup" map:
//
//	########
//	#K#..#..
//	S..D.D.G
//
// There are two 1-colored keys; the second one is picked up when the key
// is already collected. The same key opens both 1-colored doors.
func TestKeyPathRepeatedPickup(t *testing.T) {
	m := parseKeyMap(t, []string{
		"########",
		"#K#..#..",
		"S..D.D.G",
	})
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellKey(pathing.GridCoord{X: 4, Y: 2}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 3, Y: 2}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 5, Y: 2}, 1)

	astar := newKeyTestAStar(m.grid)
	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathOK || result.Partial {
		t.Fatalf("expected a full path, got %+v", result)
	}
	if result.Cost != 9 {
		t.Fatalf("cost: have %d, want 9", result.Cost)
	}

	visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
	assertVisited(t, visited, coords(
		1, 2,
		1, 1, // the first key
		1, 2,
		2, 2,
		3, 2, // the first door
		4, 2, // the second key (already collected)
		5, 2, // the second door, opened by the same key
		6, 2,
		7, 2, // the goal
	))
	if cost != result.Cost {
		t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
	}
	if keys.Len() != 1 || !keys.Has(1) {
		t.Fatalf("keys: have %v (len=%d), want the single 1-colored key", keys, keys.Len())
	}
	if result.Keys != keys {
		t.Fatalf("reported keys %v do not match the replayed keys %v", result.Keys, keys)
	}
}

// The cost-based map:
//
//	##########
//	#S...D..G#
//	#wwwwwwww#
//	##########
//	##########
//
// The direct route is shorter, but its plain tiles are twice as expensive
// as the swamp tiles of the longer detour. The pathfinder must return the
// cheapest route, not the shortest one.
func TestKeyPathLowestCost(t *testing.T) {
	rows := []string{
		"##########",
		"#S...D..G#",
		"#wwwwwwww#",
		"##########",
	}

	t.Run("cheapest_is_the_longer_one", func(t *testing.T) {
		m := parseKeyMap(t, rows)
		m.layer = pathing.MakeGridLayer([8]uint8{0: 2, 1: 0, 2: 1})
		m.rules.SetCellKey(pathing.GridCoord{X: 2, Y: 1}, 1)
		m.rules.SetCellDoor(pathing.GridCoord{X: 5, Y: 1}, 1)

		astar := newKeyTestAStar(m.grid)
		result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
		if result.Status != pathing.KeyPathOK || result.Partial {
			t.Fatalf("expected a full path, got %+v", result)
		}

		// 8 swamp cells (cost 1) + the goal plain cell (cost 2).
		if result.Cost != 10 {
			t.Fatalf("cost: have %d, want 10 (the cheap detour)", result.Cost)
		}
		if result.Steps.Len() != 9 {
			t.Fatalf("steps: have %d, want 9 (the longer detour)", result.Steps.Len())
		}

		visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
		if keys.Len() != 0 {
			t.Fatalf("the detour must not pick the key up, keys=%v", keys)
		}
		if cost != result.Cost {
			t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
		}
		for _, c := range visited {
			if c == (pathing.GridCoord{X: 5, Y: 1}) {
				t.Fatalf("the locked door was entered without a key")
			}
		}
	})

	t.Run("door_route_when_the_detour_is_blocked", func(t *testing.T) {
		blockedRows := []string{
			"##########",
			"#S...D..G#",
			"##########",
			"##########",
		}
		m := parseKeyMap(t, blockedRows)
		m.layer = pathing.MakeGridLayer([8]uint8{0: 2, 1: 0, 2: 1})
		m.rules.SetCellKey(pathing.GridCoord{X: 2, Y: 1}, 1)
		m.rules.SetCellDoor(pathing.GridCoord{X: 5, Y: 1}, 1)

		astar := newKeyTestAStar(m.grid)
		result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
		if result.Status != pathing.KeyPathOK || result.Partial {
			t.Fatalf("expected a full path, got %+v", result)
		}
		// 7 plain cells, cost 2 each.
		if result.Cost != 14 {
			t.Fatalf("cost: have %d, want 14", result.Cost)
		}
		if result.Steps.Len() != 7 {
			t.Fatalf("steps: have %d, want 7", result.Steps.Len())
		}

		visited, _, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
		assertVisited(t, visited, coords(
			2, 1, // the key
			3, 1,
			4, 1,
			5, 1, // the door
			6, 1,
			7, 1,
			8, 1, // the goal
		))
		if cost != result.Cost {
			t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
		}
	})
}

func TestKeyDoorRules(t *testing.T) {
	rules := pathing.NewKeyDoorRules(4, 3)

	if rules.NumCols() != 4 || rules.NumRows() != 3 {
		t.Fatalf("size: have %dx%d, want 4x3", rules.NumCols(), rules.NumRows())
	}

	c := pathing.GridCoord{X: 2, Y: 1}
	rules.SetCellRule(c, pathing.KeyDoorRule{Key: 3, Door: 5})
	if rule := rules.GetCellRule(c); rule.Key != 3 || rule.Door != 5 {
		t.Fatalf("rule: have %+v, want {Key:3 Door:5}", rule)
	}

	// Out-of-range colors are normalized to NoKey.
	rules.SetCellRule(c, pathing.KeyDoorRule{Key: 99, Door: pathing.MaxKeyColors + 1})
	if rule := rules.GetCellRule(c); rule.Key != pathing.NoKey || rule.Door != pathing.NoKey {
		t.Fatalf("out-of-range colors must be normalized, have %+v", rule)
	}

	// Default is "no key and no door".
	if rule := rules.GetCellRule(pathing.GridCoord{X: 0, Y: 0}); rule != (pathing.KeyDoorRule{}) {
		t.Fatalf("default rule: have %+v, want a zero rule", rule)
	}

	// Out-of-bounds access is safe and reports a zero rule.
	oob := pathing.GridCoord{X: -1, Y: 5}
	rules.SetCellRule(oob, pathing.KeyDoorRule{Key: 1, Door: 1})
	if rule := rules.GetCellRule(oob); rule != (pathing.KeyDoorRule{}) {
		t.Fatalf("out-of-bounds rule: have %+v, want a zero rule", rule)
	}

	// KeySet operations.
	var set pathing.KeySet
	if !set.IsEmpty() || set.Len() != 0 {
		t.Fatalf("zero set: have %v (len=%d)", set, set.Len())
	}
	set = set.With(2).With(2).With(4)
	if set.Len() != 2 || !set.Has(2) || !set.Has(4) || set.Has(1) || set.Has(3) {
		t.Fatalf("set: have %v (len=%d)", set, set.Len())
	}
	if set.With(pathing.NoKey) != set || set.With(9) != set {
		t.Fatal("invalid colors must not change the key set")
	}
	if pathing.KeySet(0).Has(pathing.NoKey) {
		t.Fatal("NoKey must never be reported as collected")
	}
}

// The multi-color chain map:
//
//	###########
//	#.###.#####	x=1: key1, x=5: key2
//	S........G#	x=2: door1, x=6: door2
//	#.###.#####
//	###########
//
// The 1-colored key is in a dead-end next to the start. The 1-colored door
// is on the main corridor; behind it, at x=5, the 2-colored key is found,
// and that key opens the last door before the goal.
// A search that only remembers the visited coordinates can't solve it.
func TestKeyPathColorChain(t *testing.T) {
	m := parseKeyMap(t, []string{
		"###########",
		"#.###.#####",
		"S........G#",
		"#.###.#####",
		"###########",
	})
	key1 := pathing.GridCoord{X: 1, Y: 1}
	key2 := pathing.GridCoord{X: 5, Y: 1}
	door1 := pathing.GridCoord{X: 2, Y: 2}
	door2 := pathing.GridCoord{X: 6, Y: 2}
	m.rules.SetCellKey(key1, 1)
	m.rules.SetCellKey(key2, 2)
	m.rules.SetCellDoor(door1, 1)
	m.rules.SetCellDoor(door2, 2)

	astar := newKeyTestAStar(m.grid)
	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathOK || result.Partial {
		t.Fatalf("expected a full path, got %+v", result)
	}
	if result.Cost != 13 {
		t.Fatalf("cost: have %d, want 13", result.Cost)
	}

	visited, keys, cost := replayKeyPath(t, m, m.start, result.Steps, pathing.NoKeys)
	assertVisited(t, visited, coords(
		1, 2,
		1, 1, // the 1-colored key
		1, 2,
		2, 2, // the 1-colored door
		3, 2,
		4, 2,
		5, 2,
		5, 1, // the 2-colored key
		5, 2,
		6, 2, // the 2-colored door
		7, 2,
		8, 2,
		9, 2, // the goal
	))
	if cost != result.Cost {
		t.Fatalf("replayed cost %d does not match the reported cost %d", cost, result.Cost)
	}
	if keys.Len() != 2 || !keys.Has(1) || !keys.Has(2) {
		t.Fatalf("keys: have %v (len=%d), want keys 1 and 2", keys, keys.Len())
	}
	if result.Keys != keys {
		t.Fatalf("reported keys %v do not match the replayed keys %v", result.Keys, keys)
	}

	// Removing the second key makes the goal unreachable.
	m.rules.SetCellKey(key2, pathing.NoKey)
	result = astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathNoPath || !result.Partial {
		t.Fatalf("expected a no-path result without the second key, got %+v", result)
	}
	if result.Steps.Len() != 0 {
		t.Fatalf("no-path steps: have %d, want 0", result.Steps.Len())
	}
}

// pathingMaxPathLenForTest mirrors the unexported gridPathMaxLen constant.
const pathingMaxPathLenForTest = (16 - 2) * 4

// A straight corridor that is longer than what GridPath can store.
// The path exists and has a known cost, but it can't be represented
// as a GridPath, so the result must report that explicitly.
func TestKeyPathTooLong(t *testing.T) {
	const numCols = pathingMaxPathLenForTest + 6
	const numRows = 3

	walls := make([]byte, numCols)
	open := make([]byte, numCols)
	for i := range walls {
		walls[i] = '#'
		open[i] = '.'
	}
	open[0] = 'S'
	open[numCols-1] = 'G'
	rows := []string{
		string(walls),
		string(open),
		string(walls),
	}

	m := parseKeyMap(t, rows)
	astar := newKeyTestAStar(m.grid)

	result := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if result.Status != pathing.KeyPathTooLong {
		t.Fatalf("status: have %v, want %v", result.Status, pathing.KeyPathTooLong)
	}
	if !result.Partial {
		t.Fatal("a too-long path must be partial")
	}
	if result.Steps.Len() != 0 {
		t.Fatalf("steps: have %d, want 0", result.Steps.Len())
	}
	if want := numCols - 1; result.Cost != want {
		t.Fatalf("cost: have %d, want %d", result.Cost, want)
	}
	if result.Finish != m.goal {
		t.Fatalf("finish: have %+v, want %+v", result.Finish, m.goal)
	}

	// A distance that exactly fits the limit must produce a full path.
	to := pathing.GridCoord{X: pathingMaxPathLenForTest, Y: 1}
	result = astar.BuildKeyPath(m.grid, m.start, to, m.layer, m.rules)
	if result.Status != pathing.KeyPathOK || result.Partial {
		t.Fatalf("exact-fit path: expected a full path, got %+v", result)
	}
	if result.Steps.Len() != pathingMaxPathLenForTest {
		t.Fatalf("exact-fit steps: have %d, want %d", result.Steps.Len(), pathingMaxPathLenForTest)
	}
}

// Repeated calls must be deterministic and must not leak state
// between different queries; the workspace is reused internally.
func TestKeyPathReuse(t *testing.T) {
	m := parseKeyMap(t, []string{
		"########",
		"#K#..#..",
		"S..D.D.G",
	})
	m.rules.SetCellKey(pathing.GridCoord{X: 1, Y: 1}, 1)
	m.rules.SetCellDoor(pathing.GridCoord{X: 3, Y: 2}, 1)

	astar := newKeyTestAStar(m.grid)
	first := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if first.Status != pathing.KeyPathOK {
		t.Fatalf("first query: expected a full path, got %+v", first)
	}

	// An unrelated no-path query in between.
	unreachable := astar.BuildKeyPath(m.grid, m.goal, pathing.GridCoord{X: 0, Y: 3}, m.layer, m.rules)
	if unreachable.Status != pathing.KeyPathInvalidGoal {
		t.Fatalf("second query: status have %v, want %v", unreachable.Status, pathing.KeyPathInvalidGoal)
	}

	// The same query as the first one must produce an identical result.
	second := astar.BuildKeyPath(m.grid, m.start, m.goal, m.layer, m.rules)
	if second.Status != first.Status || second.Partial != first.Partial ||
		second.Finish != first.Finish || second.Cost != first.Cost ||
		second.Steps.String() != first.Steps.String() || second.Keys != first.Keys {
		t.Fatalf("reused pathfinder results mismatch:\nhave: %+v\nwant: %+v", second, first)
	}
}
