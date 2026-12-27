use crate::math::{Pose, Real, Vector, VectorExt, DIM};
use crate::query::epa::EPA;
use crate::query::gjk::{self, CsoPoint, GJKResult, VoronoiSimplex};
use crate::query::Contact;
use crate::shape::SupportMap;

/// Contact between support-mapped shapes (`Cuboid`, `ConvexHull`, etc.)
pub fn contact_support_map_support_map<G1, G2>(
    pos12: &Pose,
    g1: &G1,
    g2: &G2,
    prediction: Real,
) -> Option<Contact>
where
    G1: ?Sized + SupportMap,
    G2: ?Sized + SupportMap,
{
    let simplex = &mut VoronoiSimplex::new();
    match contact_support_map_support_map_with_params(pos12, g1, g2, prediction, simplex, None) {
        GJKResult::ClosestPoints(point1, point2_1, normal1) => {
            let dist = (point2_1 - point1).dot(normal1);
            let point2 = pos12.inverse_transform_point(point2_1);
            let normal2 = pos12.rotation.inverse() * -normal1;
            Some(Contact::new(point1, point2, normal1, normal2, dist))
        }
        GJKResult::NoIntersection(_) => None,
        GJKResult::Intersection => unreachable!(),
        GJKResult::Proximity(_) => unreachable!(),
    }
}

/// Contact between support-mapped shapes (`Cuboid`, `ConvexHull`, etc.)
///
/// This allows a more fine grained control other the underlying GJK algorigtm.
/// The vector-typed result is the vector that should be passed as `init` for
/// subsequent executions of the algorithm. It is also the contact
/// normal (that points toward the outside of the first solid).
pub fn contact_support_map_support_map_with_params<G1, G2>(
    pos12: &Pose,
    g1: &G1,
    g2: &G2,
    prediction: Real,
    simplex: &mut VoronoiSimplex,
    init_dir: Option<Vector>,
) -> GJKResult
where
    G1: ?Sized + SupportMap,
    G2: ?Sized + SupportMap,
{
    let dir = if let Some(init_dir) = init_dir {
        init_dir
    } else if let Some(init_dir) = (pos12.translation).try_normalize() {
        init_dir
    } else {
        Vector::X
    };

    simplex.reset(CsoPoint::from_shapes(pos12, g1, g2, dir));

    let cpts = gjk::closest_points(pos12, g1, g2, prediction, true, simplex);
    if cpts != GJKResult::Intersection {
        return checked_where_touching(pos12, g1, g2, prediction, simplex, cpts);
    }

    // The point is inside of the CSO: use the fallback algorithm
    let mut epa = EPA::new();
    if let Some((p1, p2, n)) = epa.closest_points(pos12, g1, g2, simplex) {
        let found = GJKResult::ClosestPoints(p1, p2, n);
        return checked_where_touching(pos12, g1, g2, prediction, simplex, found);
    }

    // Everything failed
    GJKResult::NoIntersection(Vector::X)
}

/// `found`, or where its normal is wrong because the distance it gives is next to nothing, the
/// contact with the right one.
///
/// Both GJK and EPA read the normal off a vector as long as the distance between the shapes. Where
/// that is no longer than the rounding of the shapes' coordinates it points anywhere: a cylinder
/// whose base is exactly on a floor 200 m wide was in contact with it sideways. And where the
/// origin is on a face of the simplex EPA starts from, inside the shapes' difference, EPA may stop
/// at that face: the same cylinder 20 mm into the middle of the floor.
///
/// Whether a normal is right is known however short the distance: the shapes are apart along it by
/// that distance, and along no other by more. Where they are not, they are moved a little along
/// each axis in turn, and of the normals found there the one they are furthest apart along is taken.
fn checked_where_touching<G1, G2>(
    pos12: &Pose,
    g1: &G1,
    g2: &G2,
    prediction: Real,
    simplex: &mut VoronoiSimplex,
    found: GJKResult,
) -> GJKResult
where
    G1: ?Sized + SupportMap,
    G2: ?Sized + SupportMap,
{
    let GJKResult::ClosestPoints(p1, p2, normal) = found else {
        return found;
    };
    let scale = (0..simplex.dimension() + 1)
        .map(|i| simplex.point(i).point.length())
        .fold(1.0, Real::max);
    let rounding = gjk::eps_tol() * scale;
    let apart_along = |n: Vector| -n.dot(CsoPoint::from_shapes(pos12, g1, g2, n).point);
    if (p2 - p1).dot(normal).abs() > rounding || apart_along(normal) >= -2.0 * rounding {
        return found;
    }

    let mut best = (apart_along(normal), p1, p2, normal);
    // The further apart, the truer the normal: far enough for most at first.
    for moved in [100.0 * rounding, 1.0e3 * rounding, 1.0e4 * rounding] {
        for axis in 0..DIM * 2 {
            let mut by = Vector::ZERO;
            by.vset(axis / 2, if axis % 2 == 0 { moved } else { -moved });
            let mut apart = *pos12;
            apart.translation += by;
            simplex.reset(CsoPoint::from_shapes(&apart, g1, g2, by / moved));
            let reach = prediction + moved;
            let there = match gjk::closest_points(&apart, g1, g2, reach, true, simplex) {
                GJKResult::ClosestPoints(p1, p2, n) => Some((p1, p2, n)),
                GJKResult::Intersection => EPA::new().closest_points(&apart, g1, g2, simplex),
                _ => None,
            };
            if let Some((p1, p2, n)) = there {
                let along = apart_along(n);
                if along > best.0 {
                    best = (along, p1, p2 - by, n);
                }
            }
        }
        if best.0 >= -2.0 * rounding {
            break;
        }
    }
    let (along, p1, p2, n) = best;
    // The points were found with the shapes apart: as far from each other as those are here.
    GJKResult::ClosestPoints(p1, p2 + n * (along - (p2 - p1).dot(n)), n)
}

#[cfg(all(test, feature = "dim2"))]
mod test {
    use crate::bounding_volume::Aabb;
    use crate::math::{Pose, Vector};
    use crate::query::contact;
    use crate::shape::{Cuboid, Segment};

    /// Regression test for <https://github.com/dimforge/parry/issues/415>: a segment overlapping
    /// a cuboid must report a penetrating contact. An absolute tolerance used in EPA's `FaceId`
    /// construction used to spuriously reject valid faces (and make `contact` return `None`) when
    /// using `f64` precision with large coordinates.
    ///
    /// NOTE: this is not in the `tests` directory since we want it for both f32 and f64 versions.
    #[test]
    fn contact_segment_cuboid_issue_415() {
        let segment = Segment {
            a: Vector::new(60.0, 10.0),
            b: Vector::new(10.0, 0.0),
        };
        let aabb = Aabb {
            mins: Vector::new(40.0, -50.0),
            maxs: Vector::new(60.0, 150.0),
        };
        let cuboid = Cuboid::new(aabb.half_extents());
        let pos_cuboid = Pose::from_translation(aabb.center());

        let contact = contact(&Pose::IDENTITY, &segment, &pos_cuboid, &cuboid, 1.0)
            .unwrap()
            .expect("the overlapping segment and cuboid must report a contact");
        assert!(
            contact.dist < 0.0,
            "expected a penetrating contact, got dist = {}",
            contact.dist
        );
    }
}
