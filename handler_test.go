package cp

import "testing"

// A handler registered for (A, B) also handles a (B, A) pair, and its
// callbacks get the shapes in the order the handler named the types.
func TestHandlerForSwappedTypesSeesShapesInItsOwnOrder(t *testing.T) {
	space := NewSpace()
	space.SetGravity(Vector{0, -100})
	ground := space.AddShape(NewSegment(space.StaticBody, Vector{-10, 0}, Vector{10, 0}, 0))
	ground.SetCollisionType(2)
	ball := space.AddBody(NewBody(1, MomentForCircle(1, 0, 1, Vector{})))
	ball.SetPosition(Vector{0, 3})
	space.AddShape(NewCircle(ball, 1, Vector{})).SetCollisionType(1)
	var begins int
	var first *Shape
	handler := space.NewCollisionHandler(2, 1)
	handler.BeginFunc = func(arb *Arbiter, _ *Space, _ any) bool {
		begins++
		first, _ = arb.Shapes()
		return true
	}

	for range 60 {
		space.Step(1.0 / 60.0)
	}

	if begins != 1 || first != ground {
		t.Fatalf("begin ran %d times, ground first: %v; want once with the ground first", begins, first == ground)
	}
}

func TestNewCollisionHandlerReturnsTheExistingHandlerForSwappedTypes(t *testing.T) {
	space := NewSpace()
	first := space.NewCollisionHandler(1, 2)

	second := space.NewCollisionHandler(2, 1)

	if second != first {
		t.Fatal("NewCollisionHandler(2, 1) made a second handler; want the one made for (1, 2)")
	}
}

func TestLookupHandlerFindsAWildcardHandler(t *testing.T) {
	space := NewSpace()
	wildcard := space.NewWildcardCollisionHandler(3)

	got := space.LookupHandler(3, WILDCARD_COLLISION_TYPE, nil)

	if got != wildcard {
		t.Fatal("LookupHandler(3, wildcard) missed the wildcard handler for 3")
	}
}

func TestLookupHandlerReturnsTheDefaultForUnregisteredTypes(t *testing.T) {
	space := NewSpace()
	space.NewCollisionHandler(1, 2)
	fallback := &CollisionHandler{}

	got := space.LookupHandler(1, 3, fallback)

	if got != fallback {
		t.Fatal("LookupHandler(1, 3) found a handler; only (1, 2) is registered")
	}
}
