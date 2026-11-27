package pathing

import (
	"sort"
)

// KPath is a single path returned by AStar.BuildKPaths.
type KPath struct {
	// Steps is the path itself.
	//
	// The path is loopless: no grid cell is visited more than once.
	Steps GridPath

	// Cost is the total movement cost of the path.
	//
	// It's computed the same way as BuildPathResult.Cost:
	// every entered cell adds its GridLayer cost to the total,
	// the starting cell cost is not counted.
	Cost int
}

// KPathsResult is a BuildKPaths() method return value.
type KPathsResult struct {
	// Paths contains at most K distinct loopless paths
	// between the requested coordinates.
	//
	// The paths are sorted by Cost in ascending order.
	// Paths with equal costs are ordered deterministically
	// by comparing their coordinate sequences;
	// Y is compared before X.
	//
	// An empty slice means that there are no paths
	// that could be built (e.g. the destination is unreachable).
	Paths []KPath
}

// BuildKPaths attempts to find up to k distinct loopless paths between
// the two coordinates, sorted by their total cost.
//
// It uses the same Grid and GridLayer semantics as BuildPath:
// a cell cost of 0 means that the cell can't be traversed,
// any other value is a cost of entering that cell.
// The starting cell cost is not counted, the destination cell cost is.
// The start cell is allowed to be blocked (just like in BuildPath),
// the destination cell must be traversable.
//
// Unlike BuildPath, this method never returns partial results:
// if the destination is unreachable, the result is empty.
//
// Every returned path is loopless, so the same cell is never visited twice.
// Different paths always have different step sequences.
//
// Since GridPath can only store gridPathMaxLen steps, paths that are longer
// than that can't be returned. They are skipped and the search continues,
// so the returned paths are still the cheapest representable ones.
//
// The original BuildPath method is not affected by this query.
//
// Special cases with a well-defined result:
//
//   - k <= 0: an empty result
//   - from or to is outside of the grid: an empty result (even if from == to)
//   - from == to: a single empty path with a zero cost
//   - a blocked or unreachable destination: an empty result
//
// BuildKPaths allocates memory for the result and its working maps,
// so it is not as cheap as a single BuildPath call.
func (astar *AStar) BuildKPaths(g *Grid, from, to GridCoord, l GridLayer, k int) KPathsResult {
	var result KPathsResult
	if k <= 0 {
		return result
	}

	if uint(from.X) >= g.numCols || uint(from.Y) >= g.numRows {
		return result
	}
	if uint(to.X) >= g.numCols || uint(to.Y) >= g.numRows {
		return result
	}

	if from == to {
		result.Paths = append(result.Paths, KPath{})
		return result
	}

	if g.getCellCost(uint(to.X), uint(to.Y), l) == 0 {
		return result
	}

	// A path can't be shorter than the Manhattan distance between the
	// endpoints. If that distance alone exceeds the GridPath capacity,
	// there can be no representable path at all.
	if from.Dist(to) > gridPathMaxLen {
		return result
	}

	builder := astar.kpaths
	if builder == nil {
		builder = newKpathBuilder()
		astar.kpaths = builder
	}
	builder.reset(g, l, to)
	return builder.build(from, k)
}

type kpathEdge struct {
	from GridCoord
	to   GridCoord
}

// kpathBuilder holds the working state of a single BuildKPaths call.
// It implements Yen's K shortest loopless paths algorithm.
type kpathBuilder struct {
	g  *Grid
	l  GridLayer
	to GridCoord

	// Dijkstra workspace.
	dist map[GridCoord]int
	prev map[GridCoord]GridCoord
	heap kpathNodeHeap

	// Yen's edge/node removals for a single spur search.
	blockedNodes map[GridCoord]struct{}
	blockedEdges map[kpathEdge]struct{}

	// Candidates that were generated but are not accepted yet.
	candidates kpathCandidateHeap

	// seen contains packed representations of all paths that were
	// added to the candidate set or accepted. It's used to deduplicate
	// the candidates that can be generated from different spur nodes.
	seen map[string]struct{}
}

func newKpathBuilder() *kpathBuilder {
	return &kpathBuilder{
		dist:         make(map[GridCoord]int),
		prev:         make(map[GridCoord]GridCoord),
		blockedNodes: make(map[GridCoord]struct{}),
		blockedEdges: make(map[kpathEdge]struct{}),
		seen:         make(map[string]struct{}),
	}
}

func (b *kpathBuilder) reset(g *Grid, l GridLayer, to GridCoord) {
	b.g = g
	b.l = l
	b.to = to
	b.candidates.Reset()
}

func (b *kpathBuilder) build(from GridCoord, k int) KPathsResult {
	var result KPathsResult

	clearKpathMap(b.seen)

	// A is the list of the shortest paths found so far.
	// It's kept in the order in which the paths were accepted.
	var foundPaths [][]GridCoord

	b.clearForbidden()
	firstPath, firstCost, ok := b.shortestPath(from)
	if !ok {
		return result
	}
	foundPaths = append(foundPaths, firstPath)
	b.seen[kpathKey(firstPath)] = struct{}{}

	// The accepted paths that can be represented by GridPath.
	// Note that a too-long path is still a part of foundPaths:
	// the next candidates are derived from it, but it is not returned.
	var output []kpathFound
	if len(firstPath)-1 <= gridPathMaxLen {
		output = append(output, kpathFound{nodes: firstPath, cost: firstCost})
	}

	for len(output) < k {
		prev := foundPaths[len(foundPaths)-1]

		// rootCost is the cost of entering all cells of prev[0:i],
		// not counting the starting cell itself.
		rootCost := 0
		for i := 0; i < len(prev)-1; i++ {
			if i > 0 {
				rootCost += b.cellCost(prev[i])
			}

			spurNode := prev[i]

			b.clearForbidden()
			for j := 0; j < i; j++ {
				b.blockedNodes[prev[j]] = struct{}{}
			}
			for _, p := range foundPaths {
				if len(p) <= i+1 {
					continue
				}
				if kpathHasPrefix(p, prev, i+1) {
					b.blockedEdges[kpathEdge{from: p[i], to: p[i+1]}] = struct{}{}
				}
			}

			spurPath, spurCost, ok := b.shortestPath(spurNode)
			if !ok {
				continue
			}

			// A spur path always starts with the spur node itself,
			// so it's not appended a second time.
			candidate := make([]GridCoord, 0, i+len(spurPath))
			candidate = append(candidate, prev[:i+1]...)
			candidate = append(candidate, spurPath[1:]...)

			key := kpathKey(candidate)
			if _, dup := b.seen[key]; dup {
				continue
			}
			b.seen[key] = struct{}{}
			b.candidates.Push(kpathCandidate{
				nodes: candidate,
				cost:  rootCost + spurCost,
			})
		}

		if b.candidates.IsEmpty() {
			break
		}

		next := b.candidates.Pop()
		foundPaths = append(foundPaths, next.nodes)
		if len(next.nodes)-1 <= gridPathMaxLen {
			output = append(output, kpathFound{nodes: next.nodes, cost: next.cost})
		}
	}

	// Yen's algorithm accepts the paths in a non-decreasing cost order,
	// but the order inside an equal-cost group depends on the search
	// internals. Sort the result to make it deterministic and independent
	// of the discovery order.
	sort.Slice(output, func(i, j int) bool {
		if output[i].cost != output[j].cost {
			return output[i].cost < output[j].cost
		}
		return kpathLess(output[i].nodes, output[j].nodes)
	})

	result.Paths = make([]KPath, len(output))
	for i := range output {
		result.Paths[i] = KPath{
			Steps: kpathToGridPath(output[i].nodes),
			Cost:  output[i].cost,
		}
	}
	return result
}

type kpathFound struct {
	nodes []GridCoord
	cost  int
}

func (b *kpathBuilder) cellCost(c GridCoord) int {
	return int(b.g.getCellCost(uint(c.X), uint(c.Y), b.l))
}

func (b *kpathBuilder) clearForbidden() {
	clearKpathMap(b.blockedNodes)
	clearKpathMap(b.blockedEdges)
}

// shortestPath runs a Dijkstra search from start to b.to.
// The b.blockedNodes and b.blockedEdges sets are respected.
func (b *kpathBuilder) shortestPath(start GridCoord) ([]GridCoord, int, bool) {
	clearKpathMap(b.dist)
	clearKpathMap(b.prev)
	b.heap.Reset()

	b.dist[start] = 0
	b.heap.Push(kpathNode{coord: start, dist: 0})

	for !b.heap.IsEmpty() {
		current := b.heap.Pop()

		dist, ok := b.dist[current.coord]
		if !ok || dist != current.dist {
			// A stale heap entry.
			continue
		}
		if current.coord == b.to {
			return b.reconstructPath(start), dist, true
		}

		for _, offset := range &neighborOffsets {
			next := current.coord.Add(offset)
			if uint(next.X) >= b.g.numCols || uint(next.Y) >= b.g.numRows {
				continue
			}
			if _, blocked := b.blockedNodes[next]; blocked {
				continue
			}
			if _, blocked := b.blockedEdges[kpathEdge{from: current.coord, to: next}]; blocked {
				continue
			}

			cellCost := b.g.getCellCost(uint(next.X), uint(next.Y), b.l)
			if cellCost == 0 {
				continue
			}

			nextDist := dist + int(cellCost)
			if oldDist, ok := b.dist[next]; ok && nextDist >= oldDist {
				continue
			}
			b.dist[next] = nextDist
			b.prev[next] = current.coord
			b.heap.Push(kpathNode{coord: next, dist: nextDist})
		}
	}

	return nil, 0, false
}

func (b *kpathBuilder) reconstructPath(start GridCoord) []GridCoord {
	reversed := make([]GridCoord, 0, 8)
	for c := b.to; ; c = b.prev[c] {
		reversed = append(reversed, c)
		if c == start {
			break
		}
	}

	nodes := make([]GridCoord, len(reversed))
	for i := range reversed {
		nodes[len(reversed)-1-i] = reversed[i]
	}
	return nodes
}

func clearKpathMap[K comparable, V any](m map[K]V) {
	for k := range m {
		delete(m, k)
	}
}

func kpathHasPrefix(a, b []GridCoord, n int) bool {
	for i := 0; i < n; i++ {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}

// kpathLess compares two paths lexicographically.
// Y is compared before X to keep the ordering stable and intuitive
// (a route that goes up tends to be reported before a route that goes down).
func kpathLess(a, b []GridCoord) bool {
	n := len(a)
	if len(b) < n {
		n = len(b)
	}
	for i := 0; i < n; i++ {
		if a[i].Y != b[i].Y {
			return a[i].Y < b[i].Y
		}
		if a[i].X != b[i].X {
			return a[i].X < b[i].X
		}
	}
	return len(a) < len(b)
}

// kpathKey returns an unambiguous string representation of the path.
// It's used for the path deduplication.
func kpathKey(nodes []GridCoord) string {
	buf := make([]byte, 0, len(nodes)*8)
	for _, c := range nodes {
		x := uint64(uint32(c.X))
		y := uint64(uint32(c.Y))
		buf = append(buf,
			byte(x), byte(x>>8), byte(x>>16), byte(x>>24),
			byte(y), byte(y>>8), byte(y>>16), byte(y>>24))
	}
	return string(buf)
}

// kpathToGridPath converts a node sequence into a GridPath.
// The nodes length must not exceed gridPathMaxLen+1.
func kpathToGridPath(nodes []GridCoord) GridPath {
	var p GridPath
	// GridPath stores the steps in the reversed order internally,
	// so the directions are pushed starting from the destination end.
	for i := len(nodes) - 1; i > 0; i-- {
		p.push(kpathStepDirection(nodes[i-1], nodes[i]))
	}
	p.Rewind()
	return p
}

func kpathStepDirection(from, to GridCoord) Direction {
	switch {
	case to.X > from.X:
		return DirRight
	case to.X < from.X:
		return DirLeft
	case to.Y > from.Y:
		return DirDown
	default:
		return DirUp
	}
}

type kpathNode struct {
	coord GridCoord
	dist  int
}

type kpathNodeHeap struct {
	elems []kpathNode
}

func (h *kpathNodeHeap) Reset() {
	h.elems = h.elems[:0]
}

func (h *kpathNodeHeap) IsEmpty() bool {
	return len(h.elems) == 0
}

func (h *kpathNodeHeap) Push(n kpathNode) {
	h.elems = append(h.elems, n)
	i := len(h.elems) - 1
	for i > 0 {
		parent := (i - 1) / 2
		if !h.less(i, parent) {
			break
		}
		h.elems[i], h.elems[parent] = h.elems[parent], h.elems[i]
		i = parent
	}
}

func (h *kpathNodeHeap) Pop() kpathNode {
	last := len(h.elems) - 1
	top := h.elems[0]
	h.elems[0] = h.elems[last]
	h.elems = h.elems[:last]

	i := 0
	for {
		l := 2*i + 1
		if l >= len(h.elems) {
			break
		}
		smallest := l
		if r := l + 1; r < len(h.elems) && h.less(r, l) {
			smallest = r
		}
		if !h.less(smallest, i) {
			break
		}
		h.elems[i], h.elems[smallest] = h.elems[smallest], h.elems[i]
		i = smallest
	}

	return top
}

func (h *kpathNodeHeap) less(i, j int) bool {
	a := h.elems[i]
	b := h.elems[j]
	if a.dist != b.dist {
		return a.dist < b.dist
	}
	if a.coord.Y != b.coord.Y {
		return a.coord.Y < b.coord.Y
	}
	return a.coord.X < b.coord.X
}

type kpathCandidate struct {
	nodes []GridCoord
	cost  int
}

type kpathCandidateHeap struct {
	elems []kpathCandidate
}

func (h *kpathCandidateHeap) Reset() {
	h.elems = h.elems[:0]
}

func (h *kpathCandidateHeap) IsEmpty() bool {
	return len(h.elems) == 0
}

func (h *kpathCandidateHeap) Push(c kpathCandidate) {
	h.elems = append(h.elems, c)
	i := len(h.elems) - 1
	for i > 0 {
		parent := (i - 1) / 2
		if !h.less(i, parent) {
			break
		}
		h.elems[i], h.elems[parent] = h.elems[parent], h.elems[i]
		i = parent
	}
}

func (h *kpathCandidateHeap) Pop() kpathCandidate {
	last := len(h.elems) - 1
	top := h.elems[0]
	h.elems[0] = h.elems[last]
	h.elems = h.elems[:last]

	i := 0
	for {
		l := 2*i + 1
		if l >= len(h.elems) {
			break
		}
		smallest := l
		if r := l + 1; r < len(h.elems) && h.less(r, l) {
			smallest = r
		}
		if !h.less(smallest, i) {
			break
		}
		h.elems[i], h.elems[smallest] = h.elems[smallest], h.elems[i]
		i = smallest
	}

	return top
}

func (h *kpathCandidateHeap) less(i, j int) bool {
	a := h.elems[i]
	b := h.elems[j]
	if a.cost != b.cost {
		return a.cost < b.cost
	}
	return kpathLess(a.nodes, b.nodes)
}
