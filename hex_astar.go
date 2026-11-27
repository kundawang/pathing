package pathing

// HexAStar implements an A* search on a pointy-top hex tile map that
// uses the "odd-r" offset coordinates.
//
// It reuses the Grid blocking and terrain costs: a cell whose GridLayer
// cost resolves to 0 (either via its tile tag or via the blocked bit) is
// impassable, any other value is the cost of entering that cell.
//
// Unlike the square-grid AStar, the search expands six neighbors per tile,
// taking the row parity into account for the diagonal offsets.
//
// You must use NewHexAStar() function to obtain an instance of this type.
// Once created, you should re-use it to build paths.
// Do not throw the instance away after building the path once.
type HexAStar struct {
	frontier *minheap[astarCoord]
	costmap  *coordMap
	pathmap  *coordMap
	pathBuf  []GridCoord
}

// HexAStarConfig is a NewHexAStar() function parameter.
type HexAStarConfig struct {
	// NumCols and NumRows are size hints for the HexAStar constructor.
	// Grid.NumCols() and Grid.NumRows() methods will come in handy to initialize these.
	// If you keep them at 0, the max amount of the working space will be allocated.
	// It's like a size hint: the constructor may allocate a smaller working area
	// if the grids you're going to operate on are small.
	NumCols uint
	NumRows uint
}

// HexPathResult is a HexAStar.BuildPath() method return value.
type HexPathResult struct {
	// Path is the constructed path expressed as grid coordinates,
	// including both the start and the finish coordinates.
	// The path is therefore one element longer than the number of taken steps.
	// On a partial result it ends at the closest reachable tile.
	Path []GridCoord

	// Finish is where the constructed path ends.
	// It equals the requested destination for a complete path;
	// for a partial result it holds the closest reachable coordinate.
	Finish GridCoord

	// Cost is the path final movement cost. It's the sum of the GridLayer
	// costs of every entered tile (the start tile is never counted).
	Cost int

	// Whether this is a partial path result.
	// This happens if the destination can't be reached
	// or if it's too far away.
	Partial bool
}

// NewHexAStar creates a ready-to-use HexAStar object.
func NewHexAStar(config HexAStarConfig) *HexAStar {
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

	return &HexAStar{
		frontier: newMinheap[astarCoord](32),
		pathmap:  newCoordMap(coordMapCols, coordMapRows),
		costmap:  newCoordMap(coordMapCols, coordMapRows),
		pathBuf:  make([]GridCoord, 0, gridPathMaxLen+1),
	}
}

// BuildPath attempts to find a path between the two coordinates
// on an odd-r offset hex grid.
//
// It will use a provided Grid in combination with a GridLayer, exactly like
// the square-grid algorithms: the Grid stores the tile tags and the blocked
// bits while the GridLayer interprets them into traversal costs.
//
// The returned Path is ordered from the start coordinate to the finish
// coordinate and carries the minimum total movement cost.
func (astar *HexAStar) BuildPath(g *Grid, from, to GridCoord, l GridLayer) HexPathResult {
	result := HexPathResult{Finish: from}
	if from == to {
		result.Path = []GridCoord{from}
		return result
	}

	origin := findPathOrigin(from)

	localStart := from.Sub(origin)
	localGoal := to.Sub(origin)

	frontier := astar.frontier
	frontier.Reset()

	pathmap := astar.pathmap
	pathmap.Reset()

	costmap := astar.costmap
	costmap.Reset()

	frontier.Push(0, astarCoord{Coord: localStart})

	shortestDist := 0xffffffff
	var fallbackCoord GridCoord
	var fallbackCost int
	foundPath := false
	for !frontier.IsEmpty() {
		current := frontier.Pop()

		if current.Coord == localGoal {
			result.Path = astar.constructHexPath(localStart, localGoal, pathmap, origin)
			result.Finish = to
			result.Cost = int(current.Cost)
			foundPath = true
			break
		}
		if current.Weight > gridPathMaxLen {
			break
		}

		dist := HexDistance(localGoal, current.Coord)
		if dist < shortestDist {
			shortestDist = dist
			fallbackCoord = current.Coord
			fallbackCost = int(current.Cost)
		}

		parity := hexRowParity(current.Coord.Y + origin.Y)
		offsets := &hexNeighborOffsets[parity]

		currentCost, _ := costmap.Get(costmap.packCoord(current.Coord))
		for _, offset := range offsets {
			next := current.Coord.Add(offset)
			cx := uint(next.X) + uint(origin.X)
			cy := uint(next.Y) + uint(origin.Y)
			if cx >= g.numCols || cy >= g.numRows {
				continue
			}
			nextCellCost := g.getCellCost(cx, cy, l)
			if nextCellCost == 0 {
				continue
			}
			newNextCost := currentCost + uint32(nextCellCost)
			k := costmap.packCoord(next)
			oldNextCost, ok := costmap.Get(k)
			if ok && newNextCost >= oldNextCost {
				continue
			}
			costmap.Set(k, newNextCost)
			priority := newNextCost + uint32(HexDistance(localGoal, next))
			nextWeighted := astarCoord{
				Coord:  next,
				Cost:   int32(newNextCost),
				Weight: int32(current.Weight + 1),
			}
			frontier.Push(int(priority), nextWeighted)
			// Store the packed parent coordinate; constructHexPath walks
			// the parent chain back to the start.
			pathmap.Set(k, PackCoord(current.Coord))
		}
	}

	if !foundPath {
		result.Path = astar.constructHexPath(localStart, fallbackCoord, pathmap, origin)
		result.Finish = fallbackCoord.Add(origin)
		result.Cost = fallbackCost
		result.Partial = true
	}

	return result
}

// constructHexPath rebuilds the coordinate chain from the start up to the
// given local target using the parent links stored in pathmap.
// The scratch buffer is kept on the HexAStar instance and reused between
// calls; a fresh slice is returned so the result stays valid after
// the next BuildPath call.
func (astar *HexAStar) constructHexPath(from, to GridCoord, pathmap *coordMap, origin GridCoord) []GridCoord {
	reversed := astar.pathBuf[:0]
	pos := to
	for {
		reversed = append(reversed, pos.Add(origin))
		if pos == from {
			break
		}
		parentPacked, ok := pathmap.Get(pathmap.packCoord(pos))
		if !ok {
			// Defensive guard: a tile without a parent can only be the start.
			break
		}
		pos = UnpackCoord(parentPacked)
	}

	path := make([]GridCoord, len(reversed))
	for i, c := range reversed {
		path[len(reversed)-1-i] = c
	}
	astar.pathBuf = reversed[:0]
	return path
}
