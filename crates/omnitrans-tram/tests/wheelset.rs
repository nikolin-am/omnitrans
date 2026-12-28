use omnitrans_tram::contact::Rail;
use omnitrans_tram::track::{Element, Route, Segment};
use omnitrans_tram::wheelset::{Input, Params, State};

const DT: f64 = 0.001;

fn run(s: &mut State, p: &Params, rail: Rail, route: &Route, input: Input, seconds: f64) {
    for _ in 0..(seconds / DT) as usize {
        s.step(p, &rail, route, input, DT);
        assert!(s.v.is_finite() && s.y.abs() < 0.1, "diverged: {s:?}");
    }
}

/// Klingel: a free coned wheelset snakes with wavelength 2 pi sqrt(e r / conicity).
#[test]
fn a_free_wheelset_snakes_at_klingels_wavelength() {
    let p = Params {
        mass: 100.0,
        yaw_inertia: 50.0,
        lateral: (0.0, 0.0),
        yaw: (0.0, 0.0),
        ..Params::default()
    };
    let route = Route::default();
    let mut s = State {
        y: 0.001,
        ..State::rolling(1.0, &p)
    };
    let mut crossings = Vec::new();
    let mut last = s.y;
    for _ in 0..60_000 {
        s.step(&p, &Rail::DRY, &route, Input::default(), DT);
        if last > 0.0 && s.y <= 0.0 {
            crossings.push(s.s);
        }
        last = s.y;
    }
    let measured = crossings[1] - crossings[0];
    let klingel = std::f64::consts::TAU * (p.half_base * p.radius / p.conicity).sqrt();
    assert!(
        (measured / klingel - 1.0).abs() < 0.05,
        "{measured} against {klingel}"
    );
}

#[test]
fn a_tight_curve_puts_a_softly_held_wheelset_on_its_flange() {
    // pure rolling would need 0.1 m of offset in this curve: far past the free play
    let p = Params {
        lateral: (1.0e5, 2.0e4),
        yaw: (1.0e5, 2.0e4),
        ..Params::default()
    };
    let route = Route::new(&[
        Element::Plain(Segment::straight(5.0)),
        Element::Plain(Segment::transition(10.0, 0.0, 1.0 / 25.0)),
        Element::Plain(Segment::arc(60.0, 25.0)),
    ]);
    let mut s = State::rolling(4.0, &p);
    run(&mut s, &p, Rail::DRY, &route, Input::default(), 10.0);
    // a left curve: the outer rail is the right one
    assert!(s.y < -p.clearance * 0.5, "{s:?}");
    assert!(s.y > -p.clearance - 0.005, "{s:?}");
}

#[test]
fn hard_braking_locks_the_wheels_on_a_wet_rail_only() {
    let p = Params::default();
    let route = Route::default();
    let input = Input {
        drive: 0.0,
        brake: 7_000.0,
    };
    let after = |rail| {
        let mut s = State::rolling(10.0, &p);
        run(&mut s, &p, rail, &route, input, 1.0);
        s
    };
    let (dry, wet) = (after(Rail::DRY), after(Rail::WET));
    assert!(dry.omega * p.radius > 0.9 * dry.v, "{dry:?}");
    assert_eq!(wet.omega, 0.0, "{wet:?}");
    assert!(wet.v > dry.v);
}

#[test]
fn it_starts_from_rest() {
    let p = Params::default();
    let mut s = State::default();
    let input = Input {
        drive: 1_500.0,
        brake: 0.0,
    };
    run(&mut s, &p, Rail::DRY, &Route::default(), input, 3.0);
    // torque / radius, on the mass and the turning axle
    let mass = p.moved_mass + p.spin_inertia / (p.radius * p.radius);
    assert!(
        (s.v - 3.0 * 1_500.0 / p.radius / mass).abs() < 0.02,
        "{s:?}"
    );
}
