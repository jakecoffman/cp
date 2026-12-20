package cp

import "testing"

// restingPile drops n bodies on a floor in rows of 40 and steps until they
// rest. A resting pile keeps every contact alive, so each step runs the
// narrow phase and a handler lookup for every touching pair.
func restingPile(n int, shape func(body *Body) *Shape) *Space {
	space := NewSpace()
	space.SetGravity(Vector{0, -100})
	floor := space.AddShape(NewSegment(space.StaticBody, Vector{-1000, 0}, Vector{1000, 0}, 0))
	floor.SetFriction(1)
	for i := range n {
		body := space.AddBody(NewBody(1, 1))
		body.SetPosition(Vector{float64(i%40)*10 - 200, 5 + float64(i/40)*10})
		space.AddShape(shape(body)).SetFriction(1)
	}
	for range 120 {
		space.Step(1.0 / 60.0)
	}
	return space
}

func smallCircle(body *Body) *Shape {
	body.SetMoment(MomentForCircle(1, 0, 5, Vector{}))
	return NewCircle(body, 5, Vector{})
}

func smallBox(body *Body) *Shape {
	body.SetMoment(MomentForBox(1, 9.5, 9.5))
	return NewBox(body, 9.5, 9.5, 0)
}

func benchmarkStep(b *testing.B, space *Space) {
	b.ReportAllocs()
	b.ResetTimer()
	for range b.N {
		space.Step(1.0 / 60.0)
	}
}

func BenchmarkStepRestingCircles(b *testing.B) {
	benchmarkStep(b, restingPile(1000, smallCircle))
}

func BenchmarkStepRestingBoxes(b *testing.B) {
	benchmarkStep(b, restingPile(1000, smallBox))
}

func BenchmarkStepRestingCirclesWithWildcardHandler(b *testing.B) {
	space := restingPile(1000, smallCircle)
	space.NewWildcardCollisionHandler(0)
	benchmarkStep(b, space)
}
