//! A small round along a tangent chain that runs from the top edge over two earlier corner
//! rounds, down a side and onto a conic flank, the flank cut back by a wedge: the Mini VMC
//! Motor Mount's Fillet 3 (R0.81) once its flanks are the exact conics (RC-MM-F3d). One end
//! of a cross-section curve on the flank's conic round lies on the round and its cutting
//! plane well inside tolerance, but the Newton steps onto the plane stall just above their
//! own 1e-10 residual on a surface evaluated as its net, and the session failed (SMLib 1001).
//! An end that lands within the net's tolerance of the plane is now accepted.

use solidcore_record::profile::{Loop2, Region2, Seg2};
use solidcore_record::{Plane, Vec2, Vec3};
use solidcraft_kernel::*;

/// rho 0.4 as the weight of the rational quadratic Bezier's apex.
const W: f64 = 0.4 / 0.6;

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

/// The outline 19 deep along +Y: an 80 wide block over two conic flanks down to a 64 wide 2 mm
/// foot (sketch x = -world X), its left top and flank corners rounded R6, then a wedge cut
/// through the left flank.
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
    let plane = Plane { origin: Vec3::ZERO, x: Vec3::new(-1.0, 0.0, 0.0), y: Vec3::Z };
    let region = Region2 { outer: Loop2 { segs: outer }, holes: vec![] };
    let block = extrude(&plane, &[region], 0.0, 19.0).unwrap().remove(0);
    let cornered = fillet(&block, &[Vec3::new(-60.9, 9.5, 47.5), Vec3::new(-60.9, 9.5, -17.5505)], 6.0).expect("the corner rounds build");
    // the wedge: sketch (x, y) on x = -62 is world (-62, -x, y), cut through +X
    let wplane = Plane { origin: Vec3::new(-62.0, 0.0, 0.0), x: Vec3::new(0.0, -1.0, 0.0), y: Vec3::Z };
    let wedge = vec![line(v(3.0, -72.5), v(-13.3, -72.5)), line(v(-13.3, -72.5), v(3.0, -18.1667)), line(v(3.0, -18.1667), v(3.0, -72.5))];
    let tool = extrude(&wplane, &[Region2 { outer: Loop2 { segs: wedge }, holes: vec![] }], -200.0, 0.0).unwrap().remove(0);
    let cut = boolean(&cornered, &tool, BoolOp::Cut).unwrap().expect("the wedge leaves a body");
    assert!(cut.validity().is_empty(), "{:?}", cut.validity());
    cut
}

#[test]
fn a_small_round_along_a_chain_onto_a_cut_conic_flank_builds() {
    let body = mount();
    // Fillet 3: the y = 0 top edge, with the tangent chain the app propagates from it.
    let chain = tangent_chain(&body, &[Vec3::new(-35.0, 0.0, 47.5)]).expect("the chain");
    assert!(chain.len() > 2, "the chain runs on over the corner rounds: {chain:?}");
    let round = fillet(&body, &chain, 0.81).unwrap_or_else(|e| panic!("the R0.81 chain round builds: {e}"));
    assert!(round.validity().is_empty(), "{:?}", round.validity());
    let (before, after) = (measure_mass(&body).unwrap().volume, measure_mass(&round).unwrap().volume);
    assert!(after < before, "the round removes material: {after} vs {before}");
    // the top edge's corner goes, the block 0.81 in stays
    for (p, class) in [(Vec3::new(-35.0, 0.1, 47.4), PointClass::Outside), (Vec3::new(-35.0, 1.0, 46.5), PointClass::Inside)] {
        assert_eq!(body.classify_point(p).unwrap(), PointClass::Inside, "{p:?} is in the block");
        assert_eq!(round.classify_point(p).unwrap(), class, "{p:?} after the round");
    }
}
