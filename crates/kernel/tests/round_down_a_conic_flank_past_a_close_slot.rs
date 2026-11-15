//! A round along a tangent chain that runs from a side face over an earlier corner round, down
//! a conic flank onto a 2 mm foot flat, past a motor slot closer to the flank than the round's
//! radius: the Mini VMC Motor Mount's outline (Fillet 4 R6, RC-MM-F4c). The chain's round
//! overflows into the slot, so the overflowing rounds go first, and each picked edge was first
//! classified alone. Alone, the chain's edge on the earlier round ends on that round's tangent
//! seam with the side, where the ball touches it at one point, and the session failed (SMLib
//! 1001) though the chain builds when rounded together. Equal rounds on a smooth picked chain
//! are now classified together, as they are built.

use solidcore_record::profile::{Loop2, Region2, Seg2};
use solidcore_record::{Plane, Vec2, Vec3};
use solidcraft_kernel::*;

/// rho 0.4 as the weight of the rational quadratic Bezier's apex.
const W: f64 = 0.4 / 0.6;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// The outline 19 deep along +Y: an 80 wide block over two conic flanks down to a 64 wide 2 mm
/// foot, with one 5.75 wide motor slot 5.625 mm in from the flank (sketch x = -world X).
fn mount() -> Body {
    let line = |a: Vec2, b: Vec2| Seg2::Line { a, b };
    let outer = vec![
        Seg2::Conic { a: v(-19.1, -17.5505), apex: v(-11.1, -37.5), b: v(-11.1, -69.5), w: W },
        line(v(-11.1, -69.5), v(-11.1, -71.5)),
        line(v(-11.1, -71.5), v(52.9, -71.5)),
        line(v(52.9, -71.5), v(52.9, -69.5)),
        Seg2::Conic { a: v(52.9, -69.5), apex: v(52.9, -37.5), b: v(60.9, -17.5505), w: W },
        line(v(60.9, -17.5505), v(60.9, 47.5)),
        line(v(60.9, 47.5), v(-19.1, 47.5)),
        line(v(-19.1, 47.5), v(-19.1, -17.5505)),
    ];
    let pi = std::f64::consts::PI;
    let slot = vec![
        line(v(47.275, -57.0), v(47.275, -65.0)),
        Seg2::Arc { center: v(44.4, -65.0), radius: 2.875, start: 0.0, sweep: -pi },
        line(v(41.525, -65.0), v(41.525, -57.0)),
        Seg2::Arc { center: v(44.4, -57.0), radius: 2.875, start: pi, sweep: -pi },
    ];
    let plane = Plane { origin: Vec3::ZERO, x: Vec3::new(-1.0, 0.0, 0.0), y: Vec3::Z };
    let region = Region2 { outer: Loop2 { segs: outer }, holes: vec![Loop2 { segs: slot }] };
    extrude(&plane, &[region], 0.0, 19.0).unwrap().remove(0)
}

#[test]
fn a_round_down_a_conic_flank_past_a_close_slot_builds() {
    let block = mount();
    // Fillet 1: the flank's top corner, so the chain below runs on from the side onto the conic.
    let cornered = fillet(&block, &[Vec3::new(-60.9, 9.5, -17.5505)], 6.0).expect("the corner round builds");
    assert!(cornered.validity().is_empty(), "{:?}", cornered.validity());
    // Fillet 4: the y = 19 chain from the side down the corner round, the conic and the foot's
    // flat (the tangent chain the app picks from the side edge).
    let chain = [Vec3::new(-60.9, 19.0, 0.0), Vec3::new(-60.9, 19.0, -17.5505), Vec3::new(-55.3, 19.0, -41.115), Vec3::new(-52.9, 19.0, -70.5)];
    let round = fillet(&cornered, &chain, 6.0).unwrap_or_else(|e| panic!("the R6 chain round builds: {e}"));
    assert!(round.validity().is_empty(), "{:?}", round.validity());
    let (before, after) = (measure_mass(&cornered).unwrap().volume, measure_mass(&round).unwrap().volume);
    assert!(after < before, "the round removes material: {after} vs {before}");
    // The round cuts the side's y = 19 edge and the conic's, and leaves the wall 6 mm in.
    for (p, class) in [
        (Vec3::new(-60.6, 18.9, 0.0), PointClass::Outside),
        (Vec3::new(-60.6, 12.5, 0.0), PointClass::Inside),
        (Vec3::new(-55.0, 18.9, -41.115), PointClass::Outside),
    ] {
        assert_eq!(cornered.classify_point(p).unwrap(), PointClass::Inside, "{p:?} is in the block");
        assert_eq!(round.classify_point(p).unwrap(), class, "{p:?} after the round");
    }
}
