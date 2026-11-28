package pathing

import (
	"math/bits"
)

// KeyColor identifies a key or a door color.
//
// NoKey (zero value) means "no key" or "no door".
// Valid colors are 1..MaxKeyColors.
// The actual meaning of every color is up to the user;
// what matters for the pathfinding is that a door can only be
// entered when the matching key color was collected.
type KeyColor uint8

// NoKey is a special KeyColor value that means "no key" or "no door".
const NoKey KeyColor = 0

// MaxKeyColors is the maximum amount of distinct key colors
// supported by the key-aware pathfinding.
// It's limited because the collected key set is stored as a bitmask.
const MaxKeyColors = 8

func isKnownKeyColor(c KeyColor) bool {
	return uint(c) >= 1 && uint(c) <= MaxKeyColors
}

// KeySet is a bitset of the collected key colors.
// The zero value means that no keys were collected.
//
// KeySet is a value type, it can be copied freely.
type KeySet uint8

// Has reports whether the key of the given color is collected.
// NoKey and out-of-range colors are never reported as collected.
func (s KeySet) Has(c KeyColor) bool {
	if !isKnownKeyColor(c) {
		return false
	}
	return uint8(s)&keyColorBit(c) != 0
}

// With returns a key set that includes the given key color.
// If the color is already present, the result is unchanged.
// NoKey and out-of-range colors don't change the set.
func (s KeySet) With(c KeyColor) KeySet {
	if !isKnownKeyColor(c) {
		return s
	}
	return s | KeySet(keyColorBit(c))
}

// Len returns the number of distinct collected key colors.
func (s KeySet) Len() int {
	return bits.OnesCount8(uint8(s))
}

// IsEmpty reports whether the set contains no keys.
func (s KeySet) IsEmpty() bool {
	return s == 0
}

func keyColorBit(c KeyColor) uint8 {
	return 1 << (uint8(c) - 1)
}

// KeyDoorRule describes the key and door rules of a single grid cell.
//
// Key is the key that can be picked up when the cell is entered.
// Door is the door color that must be opened to enter the cell.
// Both can be NoKey, meaning that there is no key or no door.
//
// A cell can have both a key and a door.
// In that case, the door is checked before the cell is entered,
// and the key is picked up after the cell is entered.
type KeyDoorRule struct {
	Key  KeyColor
	Door KeyColor
}

// KeyDoorRules stores per-cell key and door rules.
//
// It's a separate object so the Grid itself is never modified
// by the key-aware pathfinding and can still be used by the
// regular (key-agnostic) pathfinders.
//
// KeyDoorRules must not be modified while a path is being built;
// it is allowed to modify it between the pathfinding calls.
type KeyDoorRules struct {
	numCols int
	numRows int

	keys  []uint8
	doors []uint8
}

// NewKeyDoorRules creates a KeyDoorRules for a grid of the given size.
//
// The size usually comes from Grid.NumCols() and Grid.NumRows().
// It's OK to create rules for a smaller grid than the one that will
// be used during the pathfinding; reads outside of the rules bounds
// are treated as "no key and no door".
func NewKeyDoorRules(numCols, numRows int) *KeyDoorRules {
	if numCols < 0 {
		numCols = 0
	}
	if numRows < 0 {
		numRows = 0
	}

	size := numCols * numRows
	return &KeyDoorRules{
		numCols: numCols,
		numRows: numRows,
		keys:    make([]uint8, size),
		doors:   make([]uint8, size),
	}
}

// NewKeyDoorRulesForGrid creates key and door rules
// that match the given grid dimensions.
func NewKeyDoorRulesForGrid(g *Grid) *KeyDoorRules {
	return NewKeyDoorRules(g.NumCols(), g.NumRows())
}

// NumCols returns the number of columns these rules cover.
func (r *KeyDoorRules) NumCols() int { return r.numCols }

// NumRows returns the number of rows these rules cover.
func (r *KeyDoorRules) NumRows() int { return r.numRows }

// SetCellRule assigns both the key and the door rule of a cell.
// Out-of-bounds coordinates are ignored.
//
// Colors outside the 1..MaxKeyColors range are treated as NoKey.
func (r *KeyDoorRules) SetCellRule(c GridCoord, rule KeyDoorRule) {
	i, ok := r.cellIndex(c)
	if !ok {
		return
	}
	r.keys[i] = normalizeKeyColor(rule.Key)
	r.doors[i] = normalizeKeyColor(rule.Door)
}

// SetCellKey assigns the key color of a cell.
// It does not change the door rule of that cell.
// Out-of-bounds coordinates are ignored.
func (r *KeyDoorRules) SetCellKey(c GridCoord, key KeyColor) {
	i, ok := r.cellIndex(c)
	if !ok {
		return
	}
	r.keys[i] = normalizeKeyColor(key)
}

// SetCellDoor assigns the door color of a cell.
// It does not change the key rule of that cell.
// Out-of-bounds coordinates are ignored.
func (r *KeyDoorRules) SetCellDoor(c GridCoord, door KeyColor) {
	i, ok := r.cellIndex(c)
	if !ok {
		return
	}
	r.doors[i] = normalizeKeyColor(door)
}

// GetCellRule returns the key and door rule of a cell.
// Out-of-bounds coordinates return a zero rule.
func (r *KeyDoorRules) GetCellRule(c GridCoord) KeyDoorRule {
	key, door := r.cellRule(c.X, c.Y)
	return KeyDoorRule{Key: key, Door: door}
}

// GetCellKey returns the key color of a cell.
// Out-of-bounds coordinates return NoKey.
func (r *KeyDoorRules) GetCellKey(c GridCoord) KeyColor {
	key, _ := r.cellRule(c.X, c.Y)
	return key
}

// GetCellDoor returns the door color of a cell.
// Out-of-bounds coordinates return NoKey.
func (r *KeyDoorRules) GetCellDoor(c GridCoord) KeyColor {
	_, door := r.cellRule(c.X, c.Y)
	return door
}

func (r *KeyDoorRules) cellIndex(c GridCoord) (int, bool) {
	if uint(c.X) >= uint(r.numCols) || uint(c.Y) >= uint(r.numRows) {
		return 0, false
	}
	return c.Y*r.numCols + c.X, true
}

// cellRule is a nil-safe internal accessor used by the pathfinder.
// A nil rules object means that there are no keys and no doors.
func (r *KeyDoorRules) cellRule(x, y int) (KeyColor, KeyColor) {
	if r == nil {
		return NoKey, NoKey
	}
	if uint(x) >= uint(r.numCols) || uint(y) >= uint(r.numRows) {
		return NoKey, NoKey
	}
	i := y*r.numCols + x
	return KeyColor(r.keys[i]), KeyColor(r.doors[i])
}

func normalizeKeyColor(c KeyColor) uint8 {
	if !isKnownKeyColor(c) {
		return uint8(NoKey)
	}
	return uint8(c)
}
