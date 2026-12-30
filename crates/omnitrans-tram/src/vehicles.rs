//! Running gear of real cars. Each figure says whether it is from a source or assumed.
//!
//! Sources: transportszynowy.pl (105N data and construction), tramwar.pl (N/4N),
//! trampicturebook.de (KT4D, Cottbus), eltroll2.ru (71-605). Track gauge is standard unless
//! a car says otherwise.

use crate::bogie::Bogie;
use crate::wheelset::Params;

const G: f64 = 9.81;

/// Assumed for all: conicity, flange play, contact, wheelset and frame masses, stiffnesses.
fn gear(car_mass: f64, frames: f64, wheel: f64, wheelbase: f64) -> Bogie {
    let per_frame = car_mass / frames;
    let wheelset = Params {
        mass: 700.0,
        moved_mass: per_frame,
        yaw_inertia: 400.0,
        spin_inertia: 50.0,
        radius: wheel / 2.0,
        axle_load: per_frame * G / 2.0,
        // no primary springs on the 105N: only rubber in the wheels, so very stiff
        lateral: (1.0e7, 5.0e4),
        yaw: (1.0e7, 5.0e4),
        ..Params::default()
    };
    Bogie {
        wheelset,
        wheelbase,
        frame_mass: per_frame - 2.0 * wheelset.mass,
        frame_inertia: 2_000.0,
    }
}

/// Konstal 4N: two axles in the car itself, no bogies. 13 t and 3.0 m wheelbase (source);
/// wheel 0.70 m (assumed).
pub fn konstal_4n() -> Bogie {
    Bogie {
        // the whole car turns with the frame: mass * length^2 / 12, length 10.4 m
        frame_inertia: 13_000.0 * 10.4 * 10.4 / 12.0,
        ..gear(13_000.0, 1.0, 0.70, 3.0)
    }
}

/// One bogie of a Konstal 105N: 16.5 t car, 654 mm wheels, 1.9 m wheelbase (source).
pub fn konstal_105n() -> Bogie {
    gear(16_500.0, 2.0, 0.654, 1.9)
}

/// One bogie of a Tatra KT4D: 19.75 t car, 630 mm new wheels, 1.9 m wheelbase (source).
pub fn tatra_kt4() -> Bogie {
    gear(19_750.0, 2.0, 0.630, 1.9)
}

/// One bogie of a Tatra T3: 16 t car (source); 700 mm wheels and 1.9 m wheelbase (assumed).
pub fn tatra_t3() -> Bogie {
    gear(16_000.0, 2.0, 0.70, 1.9)
}

/// One bogie of a KTM-5M3: 18 t car, 4.7 t bogie, 1524 mm gauge (source); 700 mm wheels
/// and 1.94 m wheelbase (assumed).
pub fn ktm_5m3() -> Bogie {
    let mut b = gear(18_000.0, 2.0, 0.70, 1.94);
    b.wheelset.half_base = 0.797;
    // sprung on coil springs (source); how stiffly is assumed
    b.wheelset.lateral = (6.0e6, 4.0e4);
    b.wheelset.yaw = (6.0e6, 4.0e4);
    b
}
