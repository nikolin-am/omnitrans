use omnitrans_tram::bogie::{Bogie, State};
use omnitrans_tram::contact::Rail;
use omnitrans_tram::drive::{Drive, KTM_5M3, Pedal, Spec, TATRA_T3};
use omnitrans_tram::track::Route;
use omnitrans_tram::vehicles;

const DT: f64 = 0.001;

/// Run until `done`, returning the time taken and the highest current.
fn run(
    car: &Bogie,
    s: &mut State,
    d: &mut Drive,
    pedal: Pedal,
    done: impl Fn(&State) -> bool,
) -> (f64, f64) {
    let route = Route::default();
    let mut peak: f64 = 0.0;
    for tick in 0..120_000 {
        let torques = d.step(pedal, s.axles.map(|w| w.omega), DT);
        s.step(car, &Rail::DRY, &route, torques, DT);
        peak = peak.max(d.current);
        if tick % 1000 == 0 {
            println!(
                "{:>3} s  {:>5.1} km/h  {:>4.0} A  step {}",
                tick / 1000,
                s.v * 3.6,
                d.current,
                d.position
            );
        }
        if done(s) {
            return (f64::from(tick + 1) * DT, peak);
        }
    }
    panic!("not reached: {s:?} {d:?}");
}

/// Start to 30 km/h, run up to 40, brake to 10; the mean rates against the data sheet's.
fn check(car: Bogie, spec: Spec, start: std::ops::Range<f64>, stop: std::ops::Range<f64>) {
    let (mut s, mut d) = (State::rolling(0.0, &car), Drive::new(spec));

    let (t, peak) = run(&car, &mut s, &mut d, Pedal::Power(5), |s| s.v >= 30.0 / 3.6);
    let a = s.v / t;
    println!("0-30 km/h: {t:.1} s, {a:.2} m/s2, peak {peak:.0} A");
    assert!(start.contains(&a), "{a}");
    assert!(peak < 320.0, "{peak}");

    run(&car, &mut s, &mut d, Pedal::Power(5), |s| s.v >= 40.0 / 3.6);
    let v = s.v;
    let (t, peak) = run(&car, &mut s, &mut d, Pedal::Brake(4), |s| s.v <= 10.0 / 3.6);
    let a = (v - s.v) / t;
    println!("40-10 km/h: {t:.1} s, {a:.2} m/s2, peak {peak:.0} A");
    assert!(stop.contains(&a), "{a}");
    assert!(peak < 320.0, "{peak}");
}

#[test]
fn a_tatra_t3_starts_and_brakes() {
    check(vehicles::tatra_t3(), TATRA_T3, 1.0..1.8, 0.9..1.7);
}

#[test]
fn a_ktm_5m3_starts_and_brakes_near_its_data_sheet() {
    // 1.5 and 1.52 m/s2
    check(vehicles::ktm_5m3(), KTM_5M3, 1.1..1.8, 1.1..1.8);
}
