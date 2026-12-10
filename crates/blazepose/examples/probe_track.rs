//! Tracking probe: replay still frames through the live `poll` path, each
//! repeated N times, and print whether a pose comes out. Checks that a track
//! ends when the player leaves and comes back when they return.
//!   cargo run -p blazepose --example probe_track -- <in.png>:<frames> ...
//! With a single `--scan <png>...` argument list, prints the one-shot
//! detection result of each image instead (to sort frames with / without a
//! person).

fn load(path: &str) -> (Vec<u8>, u32, u32) {
    let img = image::open(path)
        .unwrap_or_else(|e| panic!("{path}: {e}"))
        .to_rgb8();
    let (w, h) = img.dimensions();
    (img.into_raw(), w, h)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut bp = blazepose::BlazePose::new().expect("blazepose init");
    if args.first().map(String::as_str) == Some("--scan") {
        for path in &args[1..] {
            let (rgb, w, h) = load(path);
            let found = bp
                .detect(&rgb, w, h, blazepose::PixelLayout::Rgb888)
                .expect("detect");
            match found {
                Some(p) => println!("PERSON presence={:.2} {path}", p.presence),
                None => println!("EMPTY {path}"),
            }
        }
        return;
    }
    let mut frame = 0;
    for spec in &args {
        let (path, n) = spec.rsplit_once(':').expect("<png>:<frames>");
        let n: u32 = n.parse().expect("frame count");
        let (rgb, w, h) = load(path);
        let mut out = String::new();
        for _ in 0..n {
            let pose = bp
                .poll(&rgb, w, h, blazepose::PixelLayout::Rgb888)
                .expect("poll");
            out.push(if pose.is_some() { '#' } else { '.' });
            frame += 1;
        }
        println!("{out}  <- {n} x {path} (up to frame {frame})");
    }
}
