use omnitrans_tram::bogie::{Bogie, State};
use omnitrans_tram::contact::Rail;
use omnitrans_tram::track::{Element, Route, Segment};
use omnitrans_tram::vehicles;
use omnitrans_tram::wheelset::Input;

const DT: f64 = 0.001;

fn cars() -> [(&'static str, Bogie); 5] {
    [
        ("4N", vehicles::konstal_4n()),
        ("105N", vehicles::konstal_105n()),
        ("KT4", vehicles::tatra_kt4()),
        ("T3", vehicles::tatra_t3()),
        ("KTM-5M3", vehicles::ktm_5m3()),
    ]
}

fn run(s: &mut State, b: &Bogie, route: &Route, seconds: f64) {
    for _ in 0..(seconds / DT) as usize {
        s.step(b, &Rail::DRY, route, [Input::default(); 2], DT);
        assert!(
            s.v.is_finite() && s.axles.iter().all(|w| w.y.abs() < 0.05),
            "{s:?}"
        );
    }
}

#[test]
fn in_a_curve_the_leading_wheelset_runs_on_the_outer_flange() {
    let route = Route::new(&[
        Element::Plain(Segment::straight(5.0)),
        Element::Plain(Segment::transition(10.0, 0.0, 1.0 / 25.0)),
        Element::Plain(Segment::arc(200.0, 25.0)),
    ]);
    let mut forces = Vec::new();
    for (name, b) in cars() {
        let mut s = State::rolling(5.0, &b);
        run(&mut s, &b, &route, 8.0);
        let [lead, trail] = s.flange_forces(&b);
        println!(
            "{name}: leading {:.1} kN, trailing {:.1} kN, speed {:.2} m/s",
            lead / 1e3,
            trail / 1e3,
            s.v
        );
        // a left curve: the outer rail is the right one, and it pushes to the left
        assert!(lead > 0.0, "{name}: {s:?}");
        // coasting: the curve takes speed off
        assert!(s.v < 4.9, "{name}: {s:?}");
        forces.push(lead);
    }
    // the long rigid wheelbase of the two-axle car fights the curve hardest
    assert!(forces[0] > forces[1], "{forces:?}");
}

#[test]
fn on_straight_track_a_small_offset_dies_away_at_tram_speed() {
    for (name, b) in cars() {
        let mut s = State::rolling(10.0, &b);
        s.y = 0.003;
        for w in &mut s.axles {
            w.y = 0.003;
        }
        run(&mut s, &b, &Route::default(), 6.0);
        assert!(s.axles.iter().all(|w| w.y.abs() < 0.001), "{name}: {s:?}");
    }
}
