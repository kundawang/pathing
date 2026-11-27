package pathing

import (
	"math"
)

// RiskFunc reports how risky it is to enter the given grid cell.
//
// The returned value must not be negative; negative values are treated as 0.
// The start cell is never entered, so its risk is not counted. The risk is
// counted for every other cell of the path, including the destination cell.
//
// A nil RiskFunc is equivalent to a function that always returns 0.
type RiskFunc func(c GridCoord) int

// RiskMap is a simple per-cell risk storage that can be used as a RiskFunc
// source via its Get method.
//
// A zero value is not ready to use; use NewRiskMap to create it.
// Cells that were never assigned have a risk of 0.
type RiskMap struct {
	risks   []int
	numCols int
	numRows int
}

// NewRiskMap creates a risk map for a grid with the given dimensions.
func NewRiskMap(numCols, numRows int) *RiskMap {
	if numCols < 0 {
		numCols = 0
	}
	if numRows < 0 {
		numRows = 0
	}
	return &RiskMap{
		risks:   make([]int, numCols*numRows),
		numCols: numCols,
		numRows: numRows,
	}
}

// SetRisk assigns a non-negative risk value to the given cell.
// Negative values are clamped to 0.
// Out-of-bounds coordinates are ignored.
func (m *RiskMap) SetRisk(c GridCoord, risk int) {
	if uint(c.X) >= uint(m.numCols) || uint(c.Y) >= uint(m.numRows) {
		return
	}
	if risk < 0 {
		risk = 0
	}
	m.risks[int(c.Y)*m.numCols+int(c.X)] = risk
}

// GetRisk returns the risk value of the given cell.
// Out-of-bounds coordinates have a risk of 0.
func (m *RiskMap) GetRisk(c GridCoord) int {
	if uint(c.X) >= uint(m.numCols) || uint(c.Y) >= uint(m.numRows) {
		return 0
	}
	return m.risks[int(c.Y)*m.numCols+int(c.X)]
}

// RiskBuildPathResult is a RiskAStar.BuildPath() method return value.
//
// It embeds BuildPathResult, so the usual Steps, Finish, Cost and Partial
// fields are available. Risk is an additional accumulated risk value.
type RiskBuildPathResult struct {
	BuildPathResult

	// Risk is a total risk of the returned path.
	// It never exceeds the risk budget passed to BuildPath.
	Risk int
}

// RiskAStar implements an A* search pathfinding algorithm with a hard
// upper bound on the accumulated cell risk.
//
// A regular AStar optimizes a single value (the movement cost). RiskAStar
// keeps the movement cost and the risk as two independent values: it
// finds a path with the lowest possible movement cost among all the paths
// whose total risk does not exceed the given limit. The two values are
// never combined into a single weighted score, so the risk limit can't be
// exceeded even when that would allow a much cheaper path.
//
// A cell can be reached by several paths that are not comparable: one may
// be cheaper but riskier, while another one is safer but longer. All such
// non-dominated (cost, risk) states are kept during the search, because a
// more expensive state can be the only one that can still reach the goal
// without exceeding the risk budget.
//
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type RiskAStar struct {
	frontier   riskFrontier
	labels     []riskLabel
	cellLabels *riskLabelMap
}

// RiskAStarConfig is a NewRiskAStar() function parameter.
// See AStarConfig for more details; the fields have the same meaning.
type RiskAStarConfig struct {
	// NumCols and NumRows are size hints for the RiskAStar constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If you keep them at 0, the max amount of the working space will be allocated.
	// It's like a size hint: the constructor may allocate a smaller working area
	// if the grids you're going operate on are small.
	NumCols uint
	NumRows uint
}

type riskLabel struct {
	coord  GridCoord
	cost   int
	risk   int
	f      int // cost + heuristic; the primary priority
	weight int // the number of steps; used to respect the path length limit
	parent int32
	dir    Direction
	alive  bool
}

// NewRiskAStar creates a ready-to-use RiskAStar object.
func NewRiskAStar(config RiskAStarConfig) *RiskAStar {
	if config.NumCols == 0 {
		config.NumCols = gridMapSide
	}
	if config.NumRows == 0 {
		config.NumRows = gridMapSide
	}

	coordMapCols := gridMapSide
	if int(config.NumCols) < coordMapCols {
		coordMapCols = int(config.NumCols)
	}
	coordMapRows := gridMapSide
	if int(config.NumRows) < coordMapRows {
		coordMapRows = int(config.NumRows)
	}

	return &RiskAStar{
		frontier:   riskFrontier{elems: make([]int32, 0, 32)},
		cellLabels: newRiskLabelMap(coordMapCols, coordMapRows),
	}
}

// BuildPath attempts to find a path between the two coordinates.
// It will use a provided Grid in combination with a GridLayer.
// The Grid is expected to store the tile tags and the GridLayer is
// used to interpret these tags.
//
// The risk function assigns a non-negative risk to every visited cell.
// Only the paths with a total risk not exceeding maxRisk are considered.
// Among them, the path with the lowest movement cost is returned.
//
// A negative maxRisk is treated as 0.
//
// If the goal can't be reached within the risk budget (or can't be
// reached at all), a partial path to the closest reachable cell is
// returned with Partial set to true, just like AStar does. If the start
// or the goal is out of the grid bounds, an empty partial path is returned
// with Finish set to from.
func (astar *RiskAStar) BuildPath(g *Grid, from, to GridCoord, l GridLayer, risk RiskFunc, maxRisk int) RiskBuildPathResult {
	var result RiskBuildPathResult
	if !g.containsCoord(from) || !g.containsCoord(to) {
		result.Finish = from
		result.Partial = true
		return result
	}
	if from == to {
		result.Finish = to
		return result
	}
	if maxRisk < 0 {
		maxRisk = 0
	}

	origin := findPathOrigin(from)

	localStart := from.Sub(origin)
	localGoal := to.Sub(origin)

	frontier := &astar.frontier
	frontier.Reset()

	astar.labels = astar.labels[:0]

	cellLabels := astar.cellLabels
	cellLabels.Reset()

	startIdx := astar.addLabel(riskLabel{
		coord:  localStart,
		f:      localStart.Dist(localGoal),
		parent: -1,
		alive:  true,
	})
	startKey := cellLabels.packCoord(localStart)
	if !cellLabels.containsCoord(localStart) {
		// The configured working area is too small for this start coord.
		result.Finish = from
		result.Partial = true
		return result
	}
	startLabels := cellLabels.get(startKey)
	startLabels = append(startLabels, startIdx)
	cellLabels.set(startKey, startLabels)
	astar.heapPush(startIdx)

	shortestDist := localStart.Dist(localGoal)
	fallbackIdx := startIdx
	goalIdx := int32(-1)

	for !frontier.IsEmpty() {
		idx := astar.heapPop()
		current := astar.labels[idx]
		if !current.alive {
			// This label was dominated by another label for the same cell.
			continue
		}

		if current.coord == localGoal {
			goalIdx = idx
			break
		}

		dist := localGoal.Dist(current.coord)
		if astar.betterFallback(current, dist, astar.labels[fallbackIdx], shortestDist) {
			shortestDist = dist
			fallbackIdx = idx
		}

		if current.weight >= gridPathMaxLen {
			continue
		}

		for dir, offset := range &neighborOffsets {
			next := current.coord.Add(offset)

			cx := uint(next.X) + uint(origin.X)
			cy := uint(next.Y) + uint(origin.Y)
			if cx >= g.numCols || cy >= g.numRows {
				continue
			}

			nextCellCost := g.getCellCost(cx, cy, l)
			if nextCellCost == 0 {
				continue
			}

			nextCellRisk := 0
			if risk != nil {
				nextCellRisk = risk(next.Add(origin))
				if nextCellRisk < 0 {
					nextCellRisk = 0
				}
			}

			// Check the budget in a way that can't overflow.
			if nextCellRisk > maxRisk-current.risk {
				continue
			}

			newCost := current.cost + int(nextCellCost)
			newRisk := current.risk + nextCellRisk
			newWeight := current.weight + 1
			if newWeight > gridPathMaxLen {
				continue
			}

			if !cellLabels.containsCoord(next) {
				// Outside of the search window. Such cells can't be reached
				// within the max path length, and negative local coordinates
				// would collide with the last cell of the previous row.
				continue
			}
			key := cellLabels.packCoord(next)
			f := newCost + localGoal.Dist(next)
			label := riskLabel{
				coord:  next,
				cost:   newCost,
				risk:   newRisk,
				f:      f,
				weight: newWeight,
				parent: idx,
				dir:    Direction(dir),
				alive:  true,
			}
			if !astar.insertLabel(key, label) {
				continue
			}

			astar.heapPush(int32(len(astar.labels) - 1))
		}
	}

	if goalIdx != -1 {
		goal := astar.labels[goalIdx]
		result.Steps = astar.constructPath(startIdx, goalIdx)
		result.Finish = to
		result.Cost = goal.cost
		result.Risk = goal.risk
		return result
	}

	fallback := astar.labels[fallbackIdx]
	result.Steps = astar.constructPath(startIdx, fallbackIdx)
	result.Finish = fallback.coord.Add(origin)
	result.Cost = fallback.cost
	result.Risk = fallback.risk
	result.Partial = true
	return result
}

func (astar *RiskAStar) addLabel(label riskLabel) int32 {
	idx := int32(len(astar.labels))
	astar.labels = append(astar.labels, label)
	return idx
}

// betterFallback reports whether the candidate label is a better partial
// path endpoint than the current one. The primary criterion is the
// distance to the goal; the ties are resolved by cost and risk to keep
// the result deterministic.
func (astar *RiskAStar) betterFallback(candidate riskLabel, candidateDist int, current riskLabel, currentDist int) bool {
	if candidateDist != currentDist {
		return candidateDist < currentDist
	}
	if candidate.cost != current.cost {
		return candidate.cost < current.cost
	}
	if candidate.risk != current.risk {
		return candidate.risk < current.risk
	}
	return false
}

// insertLabel adds a new label for the given cell unless it is dominated
// by one of the existing labels. The dominated labels are removed from
// the cell.
//
// Label A dominates label B when A's cost, risk and step count are all
// less than or equal to B's. Any continuation of B can then be used with A
// instead, without spending more movement points, more risk, or more steps.
// Equal labels are considered dominated, so the first one wins.
func (astar *RiskAStar) insertLabel(key uint, label riskLabel) bool {
	labels := astar.cellLabels.get(key)

	for _, idx := range labels {
		other := &astar.labels[idx]
		if other.cost <= label.cost && other.risk <= label.risk && other.weight <= label.weight {
			return false
		}
	}

	out := labels[:0]
	for _, idx := range labels {
		other := &astar.labels[idx]
		if label.cost <= other.cost && label.risk <= other.risk && label.weight <= other.weight {
			other.alive = false
		} else {
			out = append(out, idx)
		}
	}

	idx := astar.addLabel(label)
	out = append(out, idx)
	astar.cellLabels.set(key, out)
	return true
}

// constructPath builds a path from startIdx to endIdx by walking the
// parent links. The directions are collected from the goal towards
// the start, which is the order expected by GridPath.
func (astar *RiskAStar) constructPath(startIdx, endIdx int32) GridPath {
	var result GridPath
	for idx := endIdx; idx != startIdx && idx >= 0; {
		label := astar.labels[idx]
		result.push(label.dir)
		idx = label.parent
	}
	return result
}

// riskFrontier is a binary min-heap of label indexes.
// It uses a strict total order, so the search result doesn't depend on
// the heap implementation details when several labels have equal scores.
type riskFrontier struct {
	elems []int32
}

func (h *riskFrontier) IsEmpty() bool { return len(h.elems) == 0 }

func (h *riskFrontier) Reset() { h.elems = h.elems[:0] }

func (astar *RiskAStar) labelLess(a, b int32) bool {
	la := &astar.labels[a]
	lb := &astar.labels[b]
	if la.f != lb.f {
		return la.f < lb.f
	}
	if la.risk != lb.risk {
		return la.risk < lb.risk
	}
	if la.cost != lb.cost {
		return la.cost < lb.cost
	}
	return a < b
}

func (astar *RiskAStar) heapPush(idx int32) {
	h := &astar.frontier
	h.elems = append(h.elems, idx)
	i := len(h.elems) - 1
	for i > 0 {
		j := (i - 1) / 2
		if !astar.labelLess(h.elems[i], h.elems[j]) {
			break
		}
		h.elems[i], h.elems[j] = h.elems[j], h.elems[i]
		i = j
	}
}

func (astar *RiskAStar) heapPop() int32 {
	h := &astar.frontier
	top := h.elems[0]

	n := len(h.elems) - 1
	h.elems[0] = h.elems[n]
	h.elems = h.elems[:n]

	i := 0
	for {
		l := 2*i + 1
		if l >= n {
			break
		}
		smallest := l
		if r := l + 1; r < n && astar.labelLess(h.elems[r], h.elems[l]) {
			smallest = r
		}
		if !astar.labelLess(h.elems[smallest], h.elems[i]) {
			break
		}
		h.elems[i], h.elems[smallest] = h.elems[smallest], h.elems[i]
		i = smallest
	}

	return top
}

func (g *Grid) containsCoord(c GridCoord) bool {
	return uint(c.X) < g.numCols && uint(c.Y) < g.numRows
}

// riskLabelMap stores a list of label indexes for every grid cell.
// Like coordMap, it uses generations to avoid clearing the entire
// array on every Reset call.
type riskLabelMap struct {
	elems   [][]int32
	gens    []uint32
	gen     uint32
	numCols int
	numRows int
}

func newRiskLabelMap(numCols, numRows int) *riskLabelMap {
	size := numRows * numCols
	return &riskLabelMap{
		elems:   make([][]int32, size),
		gens:    make([]uint32, size),
		gen:     1,
		numCols: numCols,
		numRows: numRows,
	}
}

func (m *riskLabelMap) containsCoord(c GridCoord) bool {
	return uint(c.X) < uint(m.numCols) && uint(c.Y) < uint(m.numRows)
}

func (m *riskLabelMap) validKey(k uint) bool {
	return k < uint(len(m.elems))
}

func (m *riskLabelMap) get(k uint) []int32 {
	if !m.validKey(k) {
		return nil
	}
	if m.gens[k] != m.gen {
		m.gens[k] = m.gen
		m.elems[k] = m.elems[k][:0]
	}
	return m.elems[k]
}

func (m *riskLabelMap) set(k uint, labels []int32) {
	if m.validKey(k) {
		m.elems[k] = labels
		m.gens[k] = m.gen
	}
}

func (m *riskLabelMap) Reset() {
	if m.gen == math.MaxUint32 {
		for i := range m.gens {
			m.gens[i] = 0
			m.elems[i] = m.elems[i][:0]
		}
		m.gen = 1
	} else {
		m.gen++
	}
}

func (m *riskLabelMap) packCoord(c GridCoord) uint {
	return uint((c.Y * m.numCols) + c.X)
}
