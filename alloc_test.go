package cp

import "testing"

// A resting pile keeps every contact alive, so each step runs the narrow
// phase and a handler lookup for every touching pair. Neither should
// allocate. Circles on a segment floor cover the circle-circle and
// circle-segment pairs; overlapping polygons still allocate in EPA, which is
// a separate cost.
func TestStepAllocatesNothingForRestingCircles(t *testing.T) {
	space := restingPile(200, smallCircle)

	allocs := testing.AllocsPerRun(10, func() { space.Step(1.0 / 60.0) })

	if allocs != 0 {
		t.Fatalf("%.0f allocations a step for 200 resting circles; want 0", allocs)
	}
}

// Every arbiter looks up its handler each step: three lookups once a
// wildcard handler exists.
func TestLookupHandlerAllocatesNothing(t *testing.T) {
	space := NewSpace()
	space.NewCollisionHandler(1, 2)
	space.NewWildcardCollisionHandler(3)

	allocs := testing.AllocsPerRun(100, func() {
		space.LookupHandler(2, 1, space.defaultHandler)
		space.LookupHandler(3, WILDCARD_COLLISION_TYPE, &CollisionHandlerDoNothing)
		space.LookupHandler(4, 5, space.defaultHandler)
	})

	if allocs != 0 {
		t.Fatalf("%.0f allocations for three handler lookups; want 0", allocs)
	}
}
