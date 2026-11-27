package pathing

import "strconv"

// HexDirection is an enumeration of the six movement directions
// on a pointy-top hex tile map that uses the "odd-r" offset coordinates.
//
// The direction names assume the screen-like coordinate system
// used by GridCoord: the X axis grows to the right and the Y axis grows down.
type HexDirection int

const (
	HexDirNE HexDirection = iota
	HexDirE
	HexDirSE
	HexDirSW
	HexDirW
	HexDirNW
)

// String returns a short direction name, like "NE" or "E".
func (d HexDirection) String() string {
	switch d {
	case HexDirNE:
		return "NE"
	case HexDirE:
		return "E"
	case HexDirSE:
		return "SE"
	case HexDirSW:
		return "SW"
	case HexDirW:
		return "W"
	case HexDirNW:
		return "NW"
	default:
		return "HexDirection(" + strconv.Itoa(int(d)) + ")"
	}
}

// Reversed returns an opposite hex direction.
// For instance, HexDirNE becomes HexDirSW.
func (d HexDirection) Reversed() HexDirection {
	switch d {
	case HexDirNE:
		return HexDirSW
	case HexDirE:
		return HexDirW
	case HexDirSE:
		return HexDirNW
	case HexDirSW:
		return HexDirNE
	case HexDirW:
		return HexDirE
	case HexDirNW:
		return HexDirSE
	default:
		return d
	}
}

// hexNeighborOffsets contains the six odd-r neighbor coordinate offsets.
// The first index is the row parity: 0 for even rows, 1 for odd rows.
// The second index is a HexDirection value.
//
// On an even row the diagonal (NW/NE/SW/SE) neighbors are shifted to the left,
// while on an odd row they are shifted to the right.
//
//	even row (y%2 == 0)          odd row (y%2 == 1)
//	  (x-1,y-1) (x,y-1)             (x,y-1) (x+1,y-1)
//	 (x-1,y)     (x+1,y)           (x-1,y)   (x+1,y)
//	  (x-1,y+1) (x,y+1)             (x,y+1) (x+1,y+1)
var hexNeighborOffsets = [2][6]GridCoord{
	// Even row.
	{
		HexDirNE: {X: 0, Y: -1},
		HexDirE:  {X: 1, Y: 0},
		HexDirSE: {X: 0, Y: 1},
		HexDirSW: {X: -1, Y: 1},
		HexDirW:  {X: -1, Y: 0},
		HexDirNW: {X: -1, Y: -1},
	},
	// Odd row.
	{
		HexDirNE: {X: 1, Y: -1},
		HexDirE:  {X: 1, Y: 0},
		HexDirSE: {X: 1, Y: 1},
		HexDirSW: {X: 0, Y: 1},
		HexDirW:  {X: -1, Y: 0},
		HexDirNW: {X: 0, Y: -1},
	},
}

// hexRowParity returns 0 for even rows and 1 for odd rows.
// Unlike a simple y%2 expression, it also works for negative coordinates.
func hexRowParity(y int) int {
	return y & 1
}

// HexNeighbor returns a coordinate adjacent to c in the given direction
// on an odd-r offset hex grid.
//
// Note that the coordinates are not validated: just like GridCoord.Move,
// the result may point outside of a Grid. An invalid direction leaves
// the coordinate unchanged.
func HexNeighbor(c GridCoord, d HexDirection) GridCoord {
	if d < 0 || int(d) >= len(hexNeighborOffsets[0]) {
		return c
	}
	return c.Add(hexNeighborOffsets[hexRowParity(c.Y)][d])
}

// HexMove translates the coordinate one step towards the given direction
// on an odd-r offset hex grid.
//
// Note that the coordinates are not validated.
// It's possible to get an out-of-bounds coordinate that
// will not belong to a Grid.
func (c GridCoord) HexMove(d HexDirection) GridCoord {
	return HexNeighbor(c, d)
}

// hexToCube converts an odd-r offset coordinate into a pair of cube
// coordinates (x and z; the third cube coordinate y is implied as -x-z).
// Cube coordinates make the hex distance calculation straightforward.
// See the "odd-r offset to cube" conversion for the pointy-top layout.
func hexToCube(c GridCoord) (int, int) {
	cubeX := c.X - (c.Y-(c.Y&1))/2
	cubeZ := c.Y
	return cubeX, cubeZ
}

// HexDistance returns a number of hex tiles between the two coordinates
// on an odd-r offset hex grid. Two diagonally adjacent tiles (one step
// through a shared edge across two different rows) have a distance of 1,
// unlike the Manhattan distance used by the square Grid algorithms.
func HexDistance(a, b GridCoord) int {
	ax, az := hexToCube(a)
	bx, bz := hexToCube(b)
	ay := -ax - az
	by := -bx - bz
	return (intabs(ax-bx) + intabs(ay-by) + intabs(az-bz)) / 2
}
