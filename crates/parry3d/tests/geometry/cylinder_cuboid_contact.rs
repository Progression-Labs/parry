use parry3d::math::{Pose, Vector};
use parry3d::query::{self, ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use parry3d::shape::{Cuboid, Cylinder};

// Issue #157.
#[test]
fn cylinder_cuboid_contact() {
    let cyl = Cylinder::new(0.925, 0.5);
    let cyl_at = Pose::translation(10.97, 0.925, 61.02);
    let cuboid = Cuboid::new(Vector::new(0.05, 0.75, 0.5));
    let cuboid_at = Pose::translation(11.50, 0.75, 60.5);
    let distance = query::details::distance_support_map_support_map(
        &cyl_at.inv_mul(&cuboid_at),
        &cyl,
        &cuboid,
    );

    let intersecting = query::details::intersection_test_support_map_support_map(
        &cyl_at.inv_mul(&cuboid_at),
        &cyl,
        &cuboid,
    );

    let contact = query::details::contact_support_map_support_map(
        &cyl_at.inv_mul(&cuboid_at),
        &cyl,
        &cuboid,
        10.0,
    );

    assert!(distance == 0.0);
    assert!(intersecting);
    assert!(contact.is_some());
}

/// Set down on a floor so that it just touches it, a cylinder is in contact with it from above:
/// the normal is no less right for the distance being under the rounding of the coordinates.
#[test]
fn cylinder_touching_a_wide_floor() {
    for half in [1.0, 10.0, 100.0, 1000.0] {
        let floor = Cuboid::new(Vector::new(half, 0.1, half));
        let near = [6e-8, -6e-8, 1e-6, -1e-6, 1e-5, -1e-5, 1e-4, -1e-4];
        for gap in (-60..=30).map(|i| i as f32 * 5e-4).chain(near) {
            for (radius, half_height) in [(0.25, 0.87), (0.3, 0.8685), (0.4, 0.9)] {
                for (x, z) in [
                    (0.0, 0.0),
                    (0.2, 0.0),
                    (0.35, 0.245),
                    (-0.321, 0.7),
                    (0.61, -0.53),
                ] {
                    let cyl = Cylinder::new(half_height, radius);
                    let down = -0.1 - (half_height + gap);
                    let pos12 = Pose::translation(x * half, down, z * half);
                    let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
                    DefaultQueryDispatcher
                        .contact_manifolds(&pos12, &cyl, &floor, 0.015, &mut manifolds, &mut None)
                        .unwrap();
                    let at =
                        format!("{gap} over a floor {half}, {radius} by {half_height} at {x}, {z}");
                    let [manifold] = &manifolds[..] else {
                        panic!("{at}: {} manifolds", manifolds.len());
                    };
                    let normal = manifold.local_n1;
                    assert!(normal.y < -0.99, "{at}: {normal}");
                    let deepest = manifold.find_deepest_contact().expect(&at);
                    let off = (deepest.dist - gap).abs();
                    assert!(off < 1e-5 * half.max(1.0), "{at}: {}", deepest.dist);
                }
            }
        }
    }
}
