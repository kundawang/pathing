package pathing

// KeyPathStatus describes a BuildKeyPath() outcome.
//
// A status is always deterministic for a given query, so callers
// can distinguish a "no route" answer from a malformed query.
type KeyPathStatus int

const (
	// KeyPathOK means that a full path was built.
	KeyPathOK KeyPathStatus = iota

	// KeyPathNoPath means that the destination could not be reached.
	// This includes the cases where the required key is missing.
	// The result is partial and contains no steps.
	KeyPathNoPath

	// KeyPathInvalidStart means that the start coordinate is outside
	// of the grid. The result is partial and contains no steps.
	KeyPathInvalidStart

	// KeyPathInvalidGoal means that the destination coordinate is
	// outside of the grid. The result is partial and contains no steps.
	KeyPathInvalidGoal

	// KeyPathGoalBlocked means that the destination is inside the grid,
	// but its terrain cost is 0 (it can't be entered).
	// The result is partial and contains no steps.
	KeyPathGoalBlocked

	// KeyPathTooLong means that a path was found, but it does not fit
	// into a GridPath (its length exceeds gridPathMaxLen). The result
	// has no steps, but the Cost and Finish fields are still valid.
	KeyPathTooLong
)

func (s KeyPathStatus) String() string {
	switch s {
	case KeyPathOK:
		return "OK"
	case KeyPathNoPath:
		return "NoPath"
	case KeyPathInvalidStart:
		return "InvalidStart"
	case KeyPathInvalidGoal:
		return "InvalidGoal"
	case KeyPathGoalBlocked:
		return "GoalBlocked"
	case KeyPathTooLong:
		return "TooLong"
	default:
		return "Unknown"
	}
}

// KeyPathResult is a BuildKeyPath() method return value.
type KeyPathResult struct {
	// Steps is the path that was built.
	// It's empty for all non-KeyPathOK statuses.
	Steps GridPath

	// Finish is where the path ends.
	// For a full path it's equal to the requested destination.
	Finish GridCoord

	// Cost is the total movement cost of the path.
	// Every entered cell adds its GridLayer cost to the total.
	// The starting cell cost is not counted; the destination cost is.
	// Doors and key pickups add no extra cost by themselves.
	Cost int

	// Partial reports whether the result is not a complete usable path.
	// It's true for every status except KeyPathOK.
	Partial bool

	// Status is a machine-readable path building outcome.
	Status KeyPathStatus

	// Keys is the set of the collected keys after the whole path
	// (or after the search if the path is partial) is replayed.
	Keys KeySet
}

// BuildKeyPath is like BuildPath, but it also respects the per-cell
// key and door rules.
//
// A key cell can be entered without any restrictions; entering it
// automatically picks its key up. Picking a key up does not cost any
// movement points, and the key is not consumed when a matching door
// is opened. Picking the same key color again has no effect.
//
// A door cell can only be entered when the matching key color is
// already collected; otherwise the cell behaves like a wall.
// Locked door cells the character can't open may be revisited later
// after the necessary key is found. This is why the same cell can be
// visited more than once by the resulting path: every (cell, keys)
// pair is a distinct search state.
//
// The behavior of the regular BuildPath is not affected by this method,
// the Grid is never modified by it.
//
// Special cases with a well-defined result:
//
//   - from == to (and both are inside the grid): an empty path,
//     status KeyPathOK, cost 0 (this mirrors BuildPath)
//   - the start cell can have any terrain cost and can even be locked;
//     its key (if any) is collected, its door (if any) is ignored
//   - the destination must be enterable; a destination with a 0 terrain
//     cost gives KeyPathGoalBlocked
//   - coordinates outside of the grid give KeyPathInvalidStart or
//     KeyPathInvalidGoal (the start coordinate is checked first)
//   - an unreachable destination (including a missing key case)
//     gives KeyPathNoPath
//   - a shortest path that exceeds the GridPath capacity gives
//     KeyPathTooLong (the cost is still reported)
//
// A nil rules object is a valid input; it means "no keys and no doors".
// In that case the method builds a normal cost-based path.
func (astar *AStar) BuildKeyPath(g *Grid, from, to GridCoord, l GridLayer, rules *KeyDoorRules) KeyPathResult {
	return astar.BuildKeyPathWithKeys(g, from, to, l, rules, NoKeys)
}

// BuildKeyPathWithKeys is like BuildKeyPath, but it also allows
// the caller to specify the keys that are already collected
// before the path starts. This can be useful for a character
// that keeps its keys between several pathfinding calls.
//
// The initial keys are not consumed by the path; they only make
// the matching doors enterable from the very beginning.
func (astar *AStar) BuildKeyPathWithKeys(g *Grid, from, to GridCoord, l GridLayer, rules *KeyDoorRules, initialKeys KeySet) KeyPathResult {
	var result KeyPathResult
	result.Keys = initialKeys

	numCols := g.NumCols()
	numRows := g.NumRows()

	if from.X < 0 || from.Y < 0 || from.X >= numCols || from.Y >= numRows {
		result.Status = KeyPathInvalidStart
		result.Partial = true
		result.Finish = from
		return result
	}
	if to.X < 0 || to.Y < 0 || to.X >= numCols || to.Y >= numRows {
		result.Status = KeyPathInvalidGoal
		result.Partial = true
		result.Finish = from
		return result
	}

	cellID := func(c GridCoord) int { return c.Y*numCols + c.X }

	startCell := cellID(from)
	goalCell := cellID(to)

	// This is the same special case as in BuildPath:
	// a zero-length path, the destination is not validated.
	if from == to {
		key, _ := rules.cellRule(from.X, from.Y)
		result.Finish = to
		result.Status = KeyPathOK
		result.Keys = initialKeys.With(key)
		return result
	}

	if g.GetCellCost(to, l) == 0 {
		result.Status = KeyPathGoalBlocked
		result.Partial = true
		result.Finish = from
		return result
	}

	proj := buildKeyProjection(rules, initialKeys)
	numStates := proj.numStates

	startStateIdx := proj.initialState
	startKey, _ := rules.cellRule(from.X, from.Y)
	if bit := proj.bitOf[startKey]; bit != keyNoBit {
		startStateIdx |= 1 << bit
	}
	startState := uint64(startCell)*uint64(numStates) + uint64(startStateIdx)

	ws := astar.ensureKeyPathWorkspace()
	ws.reset()
	frontier := ws.frontier

	frontier.Push(0, keyPathNode{state: startState, cost: 0})
	ws.cells[startState] = keyPathCellInfo{
		cost:   0,
		parent: keyPathNoParent,
		dir:    DirNone,
	}

	goalState := uint64(0)
	found := false

	for !frontier.IsEmpty() {
		current := frontier.Pop()

		info, ok := ws.cells[current.state]
		if !ok || info.done || info.cost != current.cost {
			// An unknown or stale queue entry.
			continue
		}
		info.done = true
		ws.cells[current.state] = info

		curCell := int(current.state / uint64(numStates))
		curStateIdx := int(current.state % uint64(numStates))

		if curCell == goalCell {
			goalState = current.state
			found = true
			break
		}

		curX := curCell % numCols
		curY := curCell / numCols
		curKeys := proj.baseKeys | proj.stateToKeys[curStateIdx]

		for dir, offset := range &neighborOffsets {
			nx := curX + offset.X
			ny := curY + offset.Y
			if nx < 0 || ny < 0 || nx >= numCols || ny >= numRows {
				continue
			}

			terrainCost := g.getCellCost(uint(nx), uint(ny), l)
			if terrainCost == 0 {
				continue
			}

			key, door := rules.cellRule(nx, ny)
			if door != NoKey && !curKeys.Has(door) {
				continue
			}

			nextStateIdx := curStateIdx
			if bit := proj.bitOf[key]; bit != keyNoBit {
				nextStateIdx |= 1 << bit
			}

			nextCell := ny*numCols + nx
			nextState := uint64(nextCell)*uint64(numStates) + uint64(nextStateIdx)
			nextCost := current.cost + int(terrainCost)

			oldInfo, ok := ws.cells[nextState]
			if ok && nextCost >= oldInfo.cost {
				continue
			}
			ws.cells[nextState] = keyPathCellInfo{
				cost:   nextCost,
				parent: current.state,
				dir:    Direction(dir),
			}

			h := to.Dist(GridCoord{X: nx, Y: ny})
			frontier.Push(nextCost+h, keyPathNode{state: nextState, cost: nextCost})
		}
	}

	if !found {
		result.Status = KeyPathNoPath
		result.Partial = true
		result.Finish = from
		result.Keys = proj.baseKeys | proj.stateToKeys[startStateIdx]
		return result
	}

	goalInfo := ws.cells[goalState]
	goalStateIdx := int(goalState % uint64(numStates))

	result.Finish = to
	result.Cost = goalInfo.cost
	result.Keys = proj.baseKeys | proj.stateToKeys[goalStateIdx]

	// Count the steps before building the actual path.
	// GridPath can't store more than gridPathMaxLen steps,
	// so an over-long path should be reported instead of being
	// silently truncated to a different route.
	numSteps := 0
	for state := goalState; state != startState; {
		info := ws.cells[state]
		numSteps++
		state = info.parent
	}
	if numSteps > gridPathMaxLen {
		result.Status = KeyPathTooLong
		result.Partial = true
		return result
	}

	var path GridPath
	for state := goalState; state != startState; {
		info := ws.cells[state]
		path.push(info.dir)
		state = info.parent
	}
	path.Rewind()

	result.Steps = path
	result.Status = KeyPathOK
	return result
}

// NoKeys is an empty KeySet. It's mostly useful for readability
// as a BuildKeyPathWithKeys initial key set argument.
const NoKeys KeySet = 0

const keyNoBit = uint8(0xff)

const keyPathNoParent = ^uint64(0)

type keyPathNode struct {
	state uint64
	cost  int
}

type keyPathCellInfo struct {
	cost   int
	parent uint64
	dir    Direction
	done   bool
}

// keyPathWorkspace is a reusable BuildKeyPath working area.
// It's allocated lazily on the first use, so the regular
// AStar users don't pay for it.
type keyPathWorkspace struct {
	cells    map[uint64]keyPathCellInfo
	frontier *minheap[keyPathNode]
}

func (astar *AStar) ensureKeyPathWorkspace() *keyPathWorkspace {
	ws := astar.keys
	if ws == nil {
		ws = &keyPathWorkspace{
			cells:    make(map[uint64]keyPathCellInfo),
			frontier: newMinheap[keyPathNode](64),
		}
		astar.keys = ws
	}
	return ws
}

func (ws *keyPathWorkspace) reset() {
	// Go 1.20 doesn't have the clear() builtin yet,
	// so delete the entries explicitly.
	// Keeping the map capacity makes the repeated calls cheaper.
	for k := range ws.cells {
		delete(ws.cells, k)
	}
	ws.frontier.Reset()
}

type keyProjection struct {
	// numStates is 2^numPickable, at least 1.
	numStates int

	// bitOf maps a key color to its key set bit (0..7),
	// or to keyNoBit when this key is never found on the map.
	bitOf [MaxKeyColors + 1]uint8

	// stateToKeys maps a compact state index to the full KeySet.
	stateToKeys []KeySet

	// initialState is a compact state index for the initial keys.
	initialState int

	// baseKeys contains the initial keys that can't be picked
	// on the map, so they are not a part of a compact state index.
	baseKeys KeySet
}

// buildKeyProjection computes the compact key state space for a query.
//
// Only the key colors that can actually be found on the map are a part
// of the state index; all other initial keys are a constant baseKeys part.
// This keeps the state space small even when many colors are used
// by the doors and initial keys.
func buildKeyProjection(rules *KeyDoorRules, initialKeys KeySet) keyProjection {
	var p keyProjection
	for i := range &p.bitOf {
		p.bitOf[i] = keyNoBit
	}

	pickableMask := KeySet(0)
	numPickable := 0
	if rules != nil {
		for _, c := range rules.keys {
			color := KeyColor(c)
			if !isKnownKeyColor(color) || p.bitOf[color] != keyNoBit {
				continue
			}
			p.bitOf[color] = uint8(numPickable)
			pickableMask |= KeySet(keyColorBit(color))
			numPickable++
		}
	}

	p.numStates = 1 << numPickable
	p.stateToKeys = make([]KeySet, p.numStates)
	for state := 0; state < p.numStates; state++ {
		var keys KeySet
		for color := KeyColor(1); color <= MaxKeyColors; color++ {
			bit := p.bitOf[color]
			if bit != keyNoBit && state&(1<<bit) != 0 {
				keys |= KeySet(keyColorBit(color))
			}
		}
		p.stateToKeys[state] = keys
	}

	p.baseKeys = initialKeys & ^pickableMask

	initialState := 0
	for color := KeyColor(1); color <= MaxKeyColors; color++ {
		bit := p.bitOf[color]
		if bit != keyNoBit && initialKeys.Has(color) {
			initialState |= 1 << bit
		}
	}
	p.initialState = initialState

	return p
}
