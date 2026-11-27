package pathing

import "math"

// routeParent describes how a cell was reached during a portal-aware search.
type routeParent struct {
	// prev is the cell from which this cell was reached.
	// It is not read for the route origin cell.
	prev int

	// dir is a forward movement direction index (0..3, matching neighborOffsets)
	// or routeEdgeTeleport when the cell was reached through a teleport.
	dir int8

	// fee is the paid teleport fee; it is only meaningful for a teleport edge.
	fee int
}

const routeEdgeTeleport = int8(-1)

type routeNode struct {
	cell int
	cost int64
}

// routeWorkspace holds the reusable portal-search working memory.
// It is allocated lazily on the first BuildRoute call and re-used afterwards,
// keeping the repeated calls allocation-free, just like BuildPath.
type routeWorkspace struct {
	numCols int
	numRows int

	// g holds the best known cost of reaching every cell.
	// A routeUnreached value means the cell was never visited.
	g      []int64
	parent []routeParent

	// Reusable buffers for the path reconstruction.
	edgeCell []int
	edgeDir  []int8
	edgeFee  []int

	frontier *minheap[routeNode]
}

const routeUnreached = math.MaxInt64

func (astar *AStar) ensureRouteWorkspace(numCols, numRows int) *routeWorkspace {
	ws := astar.route
	size := numCols * numRows
	if ws == nil {
		ws = &routeWorkspace{
			numCols:  numCols,
			numRows:  numRows,
			g:        make([]int64, size),
			parent:   make([]routeParent, size),
			frontier: newMinheap[routeNode](64),
		}
		astar.route = ws
	}
	if ws.numCols != numCols || ws.numRows != numRows {
		// The grid dimensions changed: re-grow the working area.
		ws.numCols = numCols
		ws.numRows = numRows
		ws.g = make([]int64, size)
		ws.parent = make([]routeParent, size)
	}
	for i := range ws.g {
		ws.g[i] = routeUnreached
	}
	ws.frontier.Reset()
	ws.edgeCell = ws.edgeCell[:0]
	ws.edgeDir = ws.edgeDir[:0]
	ws.edgeFee = ws.edgeFee[:0]
	return ws
}

// BuildRoute is like BuildPath, but it also considers the given directed,
// cost-weighted teleport edges.
//
// A teleport allows jumping from its Entry cell to its Exit cell in a single
// step. The total cost of a teleport step is the Exit cell terrain cost plus
// the teleport Fee. The Entry cell terrain cost is paid exactly like for any
// other traversed cell, upon entering it.
//
// Teleports are one-way and any number of them may be provided. The search is
// a cost-based Dijkstra, so a route is never discarded because of the geometric
// distance between a portal entry and its exit: the cheapest combination of
// walks and teleport jumps is always returned.
//
// Invalid teleports are silently ignored:
//
//   - Entry or Exit is outside of the grid bounds
//   - Entry or Exit is not traversable by the given GridLayer (cost of 0)
//   - Entry is equal to Exit
//   - Fee is negative
//
// A zero-fee teleport (including a zero-fee cycle) never causes a non-terminating
// search: cells are only re-queued when a strictly lower cost is found.
//
// When teleports is empty, the call is equivalent to BuildPath and the default
// AStar behavior is preserved exactly.
func (astar *AStar) BuildRoute(g *Grid, from, to GridCoord, l GridLayer, teleports []Teleport) RouteResult {
	if len(teleports) == 0 {
		r := astar.BuildPath(g, from, to, l)
		var route Route
		route.push(RouteSegment{
			From: from,
			To:   r.Finish,
			Path: r.Steps,
		})
		return RouteResult{
			Route:   route,
			Finish:  r.Finish,
			Cost:    r.Cost,
			Partial: r.Partial,
		}
	}

	if from == to {
		var route Route
		return RouteResult{Route: route, Finish: to}
	}

	numCols := g.NumCols()
	numRows := g.NumRows()
	ws := astar.ensureRouteWorkspace(numCols, numRows)

	// Reject an out-of-bounds or blocked origin right away.
	if g.GetCellCost(from, l) == 0 {
		return RouteResult{Finish: from, Partial: true}
	}

	startCell := from.Y*numCols + from.X
	goalCell := to.Y*numCols + to.X

	// A goal outside of the grid can never be reached.
	goalReachable := to.X >= 0 && to.Y >= 0 && to.X < numCols && to.Y < numRows

	ws.g[startCell] = 0
	ws.frontier.Push(0, routeNode{cell: startCell, cost: 0})

	// Fallback bookkeeping, mirroring BuildPath's partial-result semantics.
	shortestDist := from.Dist(to)
	fallbackCell := startCell
	fallbackCost := 0

	found := false
	var goalCost int64

	for !ws.frontier.IsEmpty() {
		current := ws.frontier.Pop()

		// Lazy deletion: a stale entry with a cost higher than the
		// best known cost for this cell is ignored.
		if current.cost != ws.g[current.cell] {
			continue
		}

		if goalReachable && current.cell == goalCell {
			goalCost = current.cost
			found = true
			break
		}

		curX := current.cell % numCols
		curY := current.cell / numCols
		curCoord := GridCoord{X: curX, Y: curY}

		if dist := to.Dist(curCoord); dist < shortestDist {
			shortestDist = dist
			fallbackCell = current.cell
			fallbackCost = int(current.cost)
		}

		// 1. Axial neighbor edges.
		for dirIndex, offset := range &neighborOffsets {
			nx := curX + offset.X
			ny := curY + offset.Y
			if nx < 0 || ny < 0 || nx >= numCols || ny >= numRows {
				continue
			}
			terrainCost := g.getCellCost(uint(nx), uint(ny), l)
			if terrainCost == 0 {
				continue
			}
			nextCell := ny*numCols + nx
			newCost := current.cost + int64(terrainCost)
			if newCost >= ws.g[nextCell] {
				continue
			}
			ws.g[nextCell] = newCost
			ws.parent[nextCell] = routeParent{prev: current.cell, dir: int8(dirIndex)}
			ws.frontier.Push(int(newCost), routeNode{cell: nextCell, cost: newCost})
		}

		// 2. Directed teleport edges originating from this cell.
		for i := range teleports {
			tp := &teleports[i]
			if tp.Entry != curCoord {
				continue
			}
			if tp.Fee < 0 || tp.Entry == tp.Exit {
				continue
			}
			exit := tp.Exit
			if exit.X < 0 || exit.Y < 0 || exit.X >= numCols || exit.Y >= numRows {
				continue
			}
			exitTerrain := g.getCellCost(uint(exit.X), uint(exit.Y), l)
			if exitTerrain == 0 {
				continue
			}
			exitCell := exit.Y*numCols + exit.X
			newCost := current.cost + int64(tp.Fee) + int64(exitTerrain)
			if newCost >= ws.g[exitCell] {
				continue
			}
			ws.g[exitCell] = newCost
			ws.parent[exitCell] = routeParent{
				prev: current.cell,
				dir:  routeEdgeTeleport,
				fee:  tp.Fee,
			}
			ws.frontier.Push(int(newCost), routeNode{cell: exitCell, cost: newCost})
		}
	}

	if !found {
		route, _ := astar.reconstructRoute(ws, numCols, startCell, fallbackCell)
		fallback := GridCoord{X: fallbackCell % numCols, Y: fallbackCell / numCols}
		return RouteResult{
			Route:   route,
			Finish:  fallback,
			Cost:    fallbackCost,
			Partial: true,
		}
	}

	route, truncated := astar.reconstructRoute(ws, numCols, startCell, goalCell)
	return RouteResult{
		Route:   route,
		Finish:  to,
		Cost:    int(goalCost),
		Partial: truncated,
	}
}

// reconstructRoute walks the parent chain from finish back to start and turns
// it into a forward-ordered Route, grouping axial moves into GridPath segments
// and keeping every teleport jump as its own explicit segment.
// The boolean result reports whether the fixed-size route storage overflowed.
func (astar *AStar) reconstructRoute(ws *routeWorkspace, numCols, start, finish int) (Route, bool) {
	// Collect the edges in the backward order first.
	cell := finish
	for cell != start {
		p := ws.parent[cell]
		ws.edgeCell = append(ws.edgeCell, cell)
		ws.edgeDir = append(ws.edgeDir, p.dir)
		ws.edgeFee = append(ws.edgeFee, p.fee)
		cell = p.prev
	}

	var route Route
	coordOf := func(c int) GridCoord {
		return GridCoord{X: c % numCols, Y: c / numCols}
	}

	curCoord := coordOf(start)
	groupStart := curCoord
	var moveBuffer [gridPathMaxLen]Direction
	moveCount := 0
	truncated := false

	flushMoves := func() {
		if moveCount == 0 {
			return
		}
		var path GridPath
		// GridPath iteration is reversed relative to the push order,
		// hence push the directions backwards.
		for i := moveCount - 1; i >= 0; i-- {
			path.push(moveBuffer[i])
		}
		path.Rewind()
		if !route.push(RouteSegment{
			From: groupStart,
			To:   curCoord,
			Path: path,
		}) {
			truncated = true
		}
		moveCount = 0
		groupStart = curCoord
	}

	// Replay the collected edges in the forward order.
	for i := len(ws.edgeCell) - 1; i >= 0; i-- {
		dir := ws.edgeDir[i]
		if dir == routeEdgeTeleport {
			flushMoves()

			entry := curCoord
			exit := coordOf(ws.edgeCell[i])
			if !route.push(RouteSegment{
				From:     entry,
				To:       exit,
				Teleport: true,
				Fee:      ws.edgeFee[i],
			}) {
				truncated = true
			}
			curCoord = exit
			groupStart = curCoord
			continue
		}

		d := Direction(dir)
		if moveCount == len(moveBuffer) {
			// A single walk run exceeds the GridPath capacity:
			// split it into several consecutive move segments.
			flushMoves()
		}
		moveBuffer[moveCount] = d
		moveCount++
		curCoord = curCoord.Move(d)
	}
	flushMoves()

	route.Rewind()
	return route, truncated
}
