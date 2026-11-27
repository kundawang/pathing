package pathing

import (
	"fmt"
	"strings"
)

// maxRouteSegments is the maximum amount of segments a Route can hold.
// A single segment is either a GridPath (one or more axial moves) or
// a directed teleport step.
const maxRouteSegments = 64

// Teleport is a directed, cost-weighted map edge.
//
// A teleport allows an entity standing on the Entry cell to jump
// to the Exit cell in a single path step, paying the Fee on top of
// the Exit cell terrain cost.
//
// Teleports are one-way: an Exit never implies a way back.
// Several teleports may share an Entry or an Exit; the pathfinder
// picks the combination producing the lowest total cost.
//
// A teleport is considered invalid (and therefore ignored) if any
// of the following is true:
//
//   - Entry or Exit is outside of the grid bounds
//   - Entry or Exit is not traversable by the given GridLayer
//   - Entry is equal to Exit
//   - Fee is negative
type Teleport struct {
	Entry GridCoord
	Exit  GridCoord
	Fee   int
}

// RouteSegment is a single piece of a Route.
//
// A segment is either a GridPath holding one or more axial moves
// (Teleport is false) or a directed teleport step (Teleport is true).
//
// For a teleport segment, From is the portal entry, To is its exit
// and Path is empty. The segment is self-contained: it does not
// require any external teleport collection to be replayed.
type RouteSegment struct {
	From GridCoord
	To   GridCoord
	Path GridPath

	// Teleport reports whether this segment is a directed teleport jump.
	Teleport bool

	// Fee is the teleport fee; it is only meaningful for a teleport segment.
	Fee int
}

// Route is a constructed path that may contain directed teleport steps.
//
// The segments are stored in the traversal order: the first segment
// starts at the route origin and the last segment ends at its finish.
//
// Like GridPath, Route has a value semantics and can be copied
// by a simple assignment. It never allocates on its own.
type Route struct {
	segments [maxRouteSegments]RouteSegment
	len      int
	pos      int
}

// MakeRoute creates a Route from the given segments.
func MakeRoute(segments ...RouteSegment) Route {
	var result Route
	for _, s := range segments {
		if result.len >= maxRouteSegments {
			break
		}
		result.segments[result.len] = s
		result.len++
	}
	result.Rewind()
	return result
}

// Len returns the number of segments in the route.
// It's not affected by the iterator state.
func (r *Route) Len() int { return r.len }

// HasNext reports whether the route has more segments to iterate over.
func (r *Route) HasNext() bool { return r.pos < r.len }

// Rewind resets the iterator and allows the route to be traversed again.
func (r *Route) Rewind() { r.pos = 0 }

// Peek returns the next segment without advancing the iterator.
func (r *Route) Peek() RouteSegment {
	if r.pos >= r.len {
		return RouteSegment{}
	}
	return r.segments[r.pos]
}

// Next returns the next segment and advances the iterator.
func (r *Route) Next() RouteSegment {
	if r.pos >= r.len {
		return RouteSegment{}
	}
	s := r.segments[r.pos]
	r.pos++
	return s
}

func (r *Route) push(s RouteSegment) bool {
	if r.len >= maxRouteSegments {
		return false
	}
	r.segments[r.len] = s
	r.len++
	return true
}

// String returns a debug-print version of the route.
// Move segments are rendered as their GridPath string and teleport
// segments as an "entry->exit(fee=N)" jump.
func (r Route) String() string {
	parts := make([]string, 0, r.len)
	for i := 0; i < r.len; i++ {
		s := r.segments[i]
		if s.Teleport {
			parts = append(parts, fmt.Sprintf("teleport(%+v->%+v,fee=%d)", s.From, s.To, s.Fee))
			continue
		}
		parts = append(parts, s.Path.String())
	}
	return "{" + strings.Join(parts, ",") + "}"
}

// RouteResult is a BuildRoute() method return value.
type RouteResult struct {
	// Route is the constructed route. It may contain teleport steps.
	Route Route

	// Finish is where the constructed route ends.
	// For a full result it equals the requested destination;
	// for a partial result it's the closest reachable cell.
	Finish GridCoord

	// Cost is the route total movement cost.
	// It includes every traversed cell terrain cost and every teleport fee.
	Cost int

	// Partial reports whether the destination could not be reached.
	Partial bool
}
