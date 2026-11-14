//! A round along an edge whose end face runs on smoothly past the round's contact: a 2 mm flat
//! end face continuing tangentially onto an R20 arc, the edge beside it rounded R6. Where the
//! arc leans outward, the round's rail on the rounded face stops short of the flat's edge, so
//! its end is solved on the face's edge beyond (the arc's), and the end rib is left to the
//! global merge, which cuts the round across the flat and the arc. Before, the rail end was
//! left 0.404 mm inside the face (a slit that splits nothing) and the round failed (SMLib
//! 1001). Where the arc leans inward the old end serves and is kept. Found porting the Mini
//! VMC Motor Mount (Fillet 5).

use solidcore_record::profile::{Loop2, Region2, Seg2};
use solidcore_record::{Plane, Vec2, Vec3};
use solidcraft_kernel::*;

/// A prism 19 deep (along +Y) over a 60 x 60 profile whose left side runs from a 2 mm flat
/// onto an R20 arc turned by 30 degrees: outward (`outward`) or inward.
fn prism(outward: bool) -> Body {
    let s = if outward { 1.0 } else { -1.0 };
    // exactly where the arc ends (20 - 10 sqrt 3): a rounded point leaves the flat and the arc
    // meeting at a slight kink, and the inward round then takes the flat alone.
    let top = Vec2::new(-s * (20.0 - 10.0 * 3f64.sqrt()), 12.0);
    let pts = [Vec2::new(0.0, 2.0), Vec2::new(0.0, 0.0), Vec2::new(60.0, 0.0), Vec2::new(60.0, 60.0), Vec2::new(top.x, 60.0), top];
    let mut segs: Vec<Seg2> = pts.windows(2).map(|w| Seg2::Line { a: w[0], b: w[1] }).collect();
    let sixth = std::f64::consts::FRAC_PI_6;
    segs.push(if outward {
        Seg2::Arc { center: Vec2::new(-20.0, 2.0), radius: 20.0, start: sixth, sweep: -sixth }
    } else {
        Seg2::Arc { center: Vec2::new(20.0, 2.0), radius: 20.0, start: 5.0 * sixth, sweep: sixth }
    });
    let plane = Plane { origin: Vec3::ZERO, x: Vec3::new(-1.0, 0.0, 0.0), y: Vec3::Z };
    let region = Region2 { outer: Loop2 { segs }, holes: vec![] };
    extrude(&plane, &[region], 0.0, 19.0).unwrap().remove(0)
}

/// The edge along the bottom of the y = 19 face rounded R6: a valid closed body, the round
/// taking about (1 - pi/4) r^2 per unit of its 60 mm length (the round's end over the end
/// face adds under 1%).
fn assert_round_builds(outward: bool) {
    let body = prism(outward);
    let before = measure_mass(&body).unwrap().volume;
    let round = fillet(&body, &[Vec3::new(-30.0, 19.0, 0.0)], 6.0).unwrap_or_else(|e| panic!("outward {outward}: the R6 round builds: {e}"));
    assert!(round.validity().is_empty(), "outward {outward}: {:?}", round.validity());
    let after = measure_mass(&round).unwrap().volume;
    let expected = (1.0 - std::f64::consts::FRAC_PI_4) * 36.0 * 60.0;
    let removed = before - after;
    assert!((removed - expected).abs() <= 0.01 * expected, "outward {outward}: removed {removed} vs {expected}");
    // The end correction is ~0.074 mm^3 of the ~463.5 removed: far inside this 1% window,
    // so a round that stops at the flat's old boundary would pass the volume check alone.
    // Pin the end shape instead: just past x = 0 (the flat's edge, on the outward lean) the
    // round must have cut to y ~ 18.66, not left the unrounded 19 wall; just inside it, the
    // 18 mm wall must remain.
    if outward {
        let cut = Vec3::new(0.05, 18.9, 4.0);
        let kept = Vec3::new(0.05, 18.0, 4.0);
        assert_eq!(body.classify_point(cut).unwrap(), PointClass::Inside, "outward: the prism holds the end corner");
        assert_eq!(round.classify_point(cut).unwrap(), PointClass::Outside, "outward: the round cuts past the flat's edge");
        assert_eq!(round.classify_point(kept).unwrap(), PointClass::Inside, "outward: the round keeps the wall inside the flat's edge");
    }
}

#[test]
fn a_round_ending_on_a_flat_that_runs_onto_an_outward_arc_builds() {
    assert_round_builds(true);
}

#[test]
fn a_round_ending_on_a_flat_that_runs_onto_an_inward_arc_builds() {
    assert_round_builds(false);
}

/// The outward prism with the arc kinked off the flat by `kink` degrees (RC-MM-F5b): the arc
/// leaves the flat's top turned outward instead of tangent, so the end face is not smooth
/// there and the round's end is a cliff overflow. The smooth-end gate still moves the rail end
/// onto the arc's edge; the End must then be built against the flat's edge, where it stayed
/// before the gate, or SMLib fails (1001). Same 60 x 60 profile, the arc R20 up to y = 12.
fn kinked_prism(kink: f64) -> Body {
    let k = kink.to_radians();
    let center = Vec2::new(-20.0 * k.cos(), 2.0 - 20.0 * k.sin());
    let top_angle = ((12.0 - center.y) / 20.0).asin();
    let top = Vec2::new(center.x + 20.0 * top_angle.cos(), center.y + 20.0 * top_angle.sin());
    let pts = [Vec2::new(0.0, 2.0), Vec2::new(0.0, 0.0), Vec2::new(60.0, 0.0), Vec2::new(60.0, 60.0), Vec2::new(top.x, 60.0), top];
    let mut segs: Vec<Seg2> = pts.windows(2).map(|w| Seg2::Line { a: w[0], b: w[1] }).collect();
    segs.push(Seg2::Arc { center, radius: 20.0, start: top_angle, sweep: k - top_angle });
    let plane = Plane { origin: Vec3::ZERO, x: Vec3::new(-1.0, 0.0, 0.0), y: Vec3::Z };
    let region = Region2 { outer: Loop2 { segs }, holes: vec![] };
    extrude(&plane, &[region], 0.0, 19.0).unwrap().remove(0)
}

/// The kinked prism's bottom edge at y = 19 rounded R6: a valid closed body, the round taking
/// (1 - pi/4) r^2 per unit length within 1%, and the volume left the one 8289a0c09 (before
/// the smooth-end gate) built for the same case through the CLI, to 0.01 mm^3.
fn assert_kinked_round_builds(kink: f64, volume_before_the_gate: f64) {
    let body = kinked_prism(kink);
    let before = measure_mass(&body).unwrap().volume;
    let round = fillet(&body, &[Vec3::new(-30.0, 19.0, 0.0)], 6.0).unwrap_or_else(|e| panic!("kink {kink}: the R6 round builds: {e}"));
    assert!(round.validity().is_empty(), "kink {kink}: {:?}", round.validity());
    let after = measure_mass(&round).unwrap().volume;
    let expected = (1.0 - std::f64::consts::FRAC_PI_4) * 36.0 * 60.0;
    let removed = before - after;
    assert!((removed - expected).abs() <= 0.01 * expected, "kink {kink}: removed {removed} vs {expected}");
    assert!((after - volume_before_the_gate).abs() <= 0.01, "kink {kink}: volume {after} vs {volume_before_the_gate} before the gate");
}

#[test]
fn a_round_ending_on_a_flat_kinked_onto_an_outward_arc_builds() {
    assert_kinked_round_builds(2.5, 71059.594);
}

#[test]
fn a_round_ending_on_a_flat_barely_kinked_onto_an_outward_arc_builds() {
    assert_kinked_round_builds(0.001, 70545.234);
}
