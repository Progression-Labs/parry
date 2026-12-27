use parry3d::math::{Pose, Vector};
use parry3d::query::{self, ShapeCastOptions};
use parry3d::shape::{Ball, Capsule, Cuboid, Cylinder, Shape, Triangle};

/// A cylinder standing upright and swept level over a box's top edge, its flat bottom a few
/// millimetres to a few centimetres above the box's top, never touches it. The GJK ray cast
/// stalled on the two parallel flat faces and returned its lower bound as a hit, with a made-up
/// normal: a third of these casts hit, at clearances up to 14.5 cm (a character's capsule-less
/// controller could not step up a riser its step was meant to take).
#[test]
fn cylinder_swept_over_a_box_edge_does_not_hit_it() {
    let cylinder = Cylinder::new(0.8685, 0.24);
    let step = Cuboid::new(Vector::new(10.0, 0.15, 2.0));
    let step_at = Pose::from_translation(Vector::new(0.0, 0.15, -7.0));
    let mut hits = vec![];
    for xi in 0..20 {
        for ci in 1..240 {
            let clearance = ci as f32 * 0.00125;
            for zi in 0..10 {
                let at = Pose::from_translation(Vector::new(
                    xi as f32 * 0.0007,
                    0.30 + clearance + 0.8685,
                    -4.70 - zi as f32 * 0.006,
                ));
                let hit = query::cast_shapes(
                    &at,
                    Vector::new(0.0, 0.0, -1.0),
                    &cylinder,
                    &step_at,
                    Vector::ZERO,
                    &step,
                    ShapeCastOptions::with_max_time_of_impact(0.165),
                )
                .unwrap();
                if hit.is_some() {
                    hits.push(clearance);
                }
            }
        }
    }
    assert!(
        hits.is_empty(),
        "{} casts over the edge hit it, at clearances up to {:?} m",
        hits.len(),
        hits.iter().cloned().reduce(f32::max)
    );
}

/// The same cylinder swept with its bottom below the box's top hits the box's face where it
/// meets it.
#[test]
fn cylinder_swept_into_a_box_face_hits_it_there() {
    let cylinder = Cylinder::new(0.8685, 0.24);
    let step = Cuboid::new(Vector::new(10.0, 0.15, 2.0));
    let step_at = Pose::from_translation(Vector::new(0.0, 0.15, -7.0));
    for below in [0.01f32, 0.05, 0.15, 0.29] {
        let at = Pose::from_translation(Vector::new(0.0, 0.30 - below + 0.8685, -4.0));
        let hit = query::cast_shapes(
            &at,
            Vector::new(0.0, 0.0, -1.0),
            &cylinder,
            &step_at,
            Vector::ZERO,
            &step,
            ShapeCastOptions::with_max_time_of_impact(2.0),
        )
        .unwrap()
        .unwrap_or_else(|| panic!("{below} m below the top: missed the face"));
        // The cylinder's front, 0.24 ahead of its axis, meets the face 1 m on at z -5.
        assert!(
            (hit.time_of_impact - 0.76).abs() < 2.0e-3,
            "{below} m below the top: hit at {}",
            hit.time_of_impact
        );
    }
}

/// Casts from random places in random directions at a box: every hit is where the shapes touch,
/// with nothing touched before it, and every miss never touches.
#[test]
fn casts_at_a_box_hit_where_they_touch_and_miss_where_they_do_not() {
    let step = Cuboid::new(Vector::new(10.0, 0.15, 2.0));
    let step_at = Pose::from_translation(Vector::new(0.0, 0.15, -7.0));
    let shapes: [(&str, Box<dyn Shape>); 4] = [
        ("cylinder", Box::new(Cylinder::new(0.8685, 0.24))),
        ("capsule", Box::new(Capsule::new_y(0.6, 0.24))),
        ("cuboid", Box::new(Cuboid::new(Vector::new(0.3, 0.5, 0.2)))),
        ("ball", Box::new(Ball::new(0.05))),
    ];
    let mut seed = 12345u64;
    let mut random = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f32 / (1u64 << 53) as f32
    };
    for (name, shape) in &shapes {
        for _ in 0..3000 {
            let from = Vector::new(
                random() * 4.0 - 2.0,
                random() * 2.0 - 0.5,
                -8.5 + random() * 8.0,
            );
            let mut dir = Vector::new(random() - 0.5, (random() - 0.5) * 0.6, random() - 0.5);
            if random() < 0.5 {
                dir.y = 0.0;
            }
            let dir = dir.normalize();
            let distance_at = |t: f32| {
                let at = Pose::from_translation(from + dir * t);
                query::contact(&at, shape.as_ref(), &step_at, &step, 10.0)
                    .unwrap()
                    .map_or(10.0, |c| c.dist)
            };
            if distance_at(0.0) <= 0.0 {
                continue;
            }
            let longest = 3.0;
            match query::cast_shapes(
                &Pose::from_translation(from),
                dir,
                shape.as_ref(),
                &step_at,
                Vector::ZERO,
                &step,
                ShapeCastOptions::with_max_time_of_impact(longest),
            )
            .unwrap()
            {
                Some(hit) => {
                    let t = hit.time_of_impact;
                    assert!(
                        distance_at(t) <= 5.0e-3,
                        "{name} from {from} along {dir}: hit at {t} {} apart",
                        distance_at(t)
                    );
                    for i in 0..50 {
                        let s = t * i as f32 / 50.0;
                        assert!(
                            distance_at(s) > -1.0e-3,
                            "{name} from {from} along {dir}: hit at {t}, touched at {s}"
                        );
                    }
                }
                None => {
                    for i in 0..=150 {
                        let s = longest * i as f32 / 150.0;
                        assert!(
                            distance_at(s) > -1.0e-3,
                            "{name} from {from} along {dir}: missed, touched at {s}"
                        );
                    }
                }
            }
        }
    }
}

/// A cylinder standing a skin's width or a little more over a floor, cast straight down onto it
/// with that skin as its target distance, hits it with the floor's normal, and never so late
/// that the cylinder itself would touch the floor: a character's ground check. A stalled cast
/// went on from its lower bound measuring the distance to the dilated cylinder, 7 mm off beside
/// the flat face, and took its normal at the touch, up to 85 degrees off the vertical (a
/// character lost the ground for a tick on a flat floor).
///
/// The plain ray cast on the dilated cylinder (not stalled) still lands up to 8 mm late, inside
/// the skin, in 132 of these 12200 casts, as it does without the stall's fix (5332 of them off
/// by over 1 mm there): printed, not held.
#[test]
fn cylinder_cast_down_onto_a_floor_hits_it() {
    // As a character controller casts: kept a skin's width off what it meets.
    const SKIN: f32 = 0.015;
    let cylinder = Cylinder::new(0.8685, 0.24);
    let floor = Cuboid::new(Vector::new(10.0, 0.5, 160.0));
    let floor_at = Pose::from_translation(Vector::new(0.0, -0.5, -150.0));
    let (mut wrong, mut late) = (vec![], 0);
    for ci in 0..=60 {
        let clearance = SKIN + ci as f32 * 0.0005;
        for zi in 0..200 {
            let at = Pose::from_translation(Vector::new(
                0.0,
                0.8685 + clearance,
                -0.6 - zi as f32 * 0.0013,
            ));
            let hit = query::cast_shapes(
                &at,
                Vector::new(0.0, -1.0, 0.0),
                &cylinder,
                &floor_at,
                Vector::ZERO,
                &floor,
                ShapeCastOptions {
                    max_time_of_impact: 0.05 + SKIN,
                    target_distance: SKIN,
                    ..ShapeCastOptions::default()
                },
            )
            .unwrap();
            let error = hit.map(|h| h.time_of_impact - (clearance - SKIN));
            match hit {
                Some(h) if h.normal1.y < -0.999 && error.unwrap().abs() < SKIN => {
                    if error.unwrap().abs() > 1.0e-3 {
                        late += 1;
                    }
                }
                other => wrong.push((
                    clearance,
                    at.translation.z,
                    other.map(|h| (h.time_of_impact, h.normal1)),
                )),
            }
        }
    }
    std::println!("{late} of 12200 casts down onto the floor hit over 1 mm off its skin");
    assert!(
        wrong.is_empty(),
        "{} of 12200 casts down onto the floor missed, hit off the vertical or past the skin, e.g. {:?}",
        wrong.len(),
        &wrong[..wrong.len().min(5)]
    );
}

/// A cylinder cast down, straight or slanted, onto a floor from metres to kilometres wide hits it
/// where it is, with its normal, at its very middle too: there the ray cast stalled before it had
/// got anywhere and made up a miss or a normal (a character standing in the middle of a 200 m
/// floor had no ground).
#[test]
fn cylinder_cast_down_onto_a_wide_floor_hits_it() {
    let mut wrong = vec![];
    let mut cast = 0;
    for half in [1.0f32, 10.0, 100.0, 1000.0] {
        let [a, b, c] = [(-2.0, -1.0), (0.0, 2.0), (2.0, -1.0)]
            .map(|(x, z)| Vector::new(x * half, 0.0, z * half));
        let floors: [(&str, f32, Box<dyn Shape>); 2] = [
            (
                "box",
                -0.5,
                Box::new(Cuboid::new(Vector::new(half, 0.5, half))),
            ),
            ("triangle", 0.0, Box::new(Triangle::new(a, b, c))),
        ];
        for (name, down, floor) in &floors {
            for (radius, half_height) in [(0.306, 0.8685), (0.3, 0.87), (0.25, 0.75)] {
                let body = Cylinder::new(half_height, radius);
                for off in [0.0, 1e-6, -1e-5, 1e-4, -1e-2, 0.3 * half] {
                    for i in 1..=100 {
                        // Every half a millimetre, and a hair off the skin a character rests at.
                        let gap = match i % 5 {
                            0 => 0.015 + (i as f32 - 50.0) * 2e-9,
                            _ => i as f32 * 5e-4,
                        };
                        for dir in [Vector::new(0.0, -1.0, 0.0), Vector::new(0.6, -0.8, 0.0)] {
                            let hit = query::cast_shapes(
                                &Pose::translation(0.0, *down, 0.0),
                                Vector::ZERO,
                                floor.as_ref(),
                                &Pose::translation(off, half_height + gap, off * 0.7),
                                dir,
                                &body,
                                ShapeCastOptions {
                                    max_time_of_impact: 0.1,
                                    stop_at_penetration: false,
                                    ..ShapeCastOptions::default()
                                },
                            )
                            .unwrap();
                            cast += 1;
                            let there = hit.is_some_and(|h| {
                                h.normal1.y > 0.99
                                    && (h.time_of_impact * dir.y + gap).abs() < 1.2e-3 + 1e-6 * half
                            });
                            if !there {
                                let hit = hit.map(|h| (h.time_of_impact, h.normal1));
                                wrong.push(format!("{name} {half}, {off} off, {gap} up: {hit:?}"));
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} of {cast}, e.g. {:#?}",
        wrong.len(),
        &wrong[..wrong.len().min(5)]
    );
}
