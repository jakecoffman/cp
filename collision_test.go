package cp

import "testing"

// Collide puts the shapes in type order before it runs the collision
// function. ShapesCollide undoes that, so its normal always points from its
// first argument to its second.
func TestShapesCollideNormalPointsFromTheFirstShape(t *testing.T) {
	circle := NewCircle(NewBody(1, 1), 1, Vector{})
	box := NewBox(NewBody(1, 1), 2, 2, 0)
	box.Body().SetPosition(Vector{1.5, 0})
	circle.CacheBB()
	box.CacheBB()

	circleFirst := ShapesCollide(circle, box)
	boxFirst := ShapesCollide(box, circle)

	if circleFirst.Count != 1 || circleFirst.Normal.Dot(Vector{1, 0}) < 0.999 {
		t.Errorf("circle first: %d contacts, normal %v; want 1 contact, normal (1, 0)", circleFirst.Count, circleFirst.Normal)
	}
	if boxFirst.Count != 1 || boxFirst.Normal.Dot(Vector{-1, 0}) < 0.999 {
		t.Errorf("box first: %d contacts, normal %v; want 1 contact, normal (-1, 0)", boxFirst.Count, boxFirst.Normal)
	}
}
