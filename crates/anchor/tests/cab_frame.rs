//! [`anchor::cab_frame`] must hand back a head position in VPX's player
//! frame wherever the camera sits.
//!
//! Same synthetic cabinet as `pose_conventions.rs`. World frame: `+X` to the
//! player's right, `+Y` up out of the playfield, `+Z` from the lockbar's
//! screen edge toward the backbox. VPX's player frame is then
//! `(world X, world Z, world Y)`.

use anchor::{CameraIntrinsics, LineSeg, cab_frame, geometry_from_lines};

const LOCKBAR_MM: f32 = 610.0;
const HALF: f64 = LOCKBAR_MM as f64 / 2.0;
const BAR_DEPTH: f64 = 60.0;
const RAIL_LEN: f64 = 900.0;

const W: u32 = 1920;
const H: u32 = 1080;
const FX: f64 = 1081.0;

type V3 = (f64, f64, f64);

fn sub(a: V3, b: V3) -> V3 {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}
fn dot(a: V3, b: V3) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}
fn scale(a: V3, k: f64) -> V3 {
    (a.0 * k, a.1 * k, a.2 * k)
}
fn add(a: V3, b: V3) -> V3 {
    (a.0 + b.0, a.1 + b.1, a.2 + b.2)
}

#[derive(Clone, Copy)]
struct Cam {
    incline_deg: f64,
    pos: V3,
    /// Turn about world +Y; 0 looks toward the backbox, 180 at the player.
    yaw_deg: f64,
    pitch_deg: f64,
    roll_deg: f64,
}

impl Cam {
    /// World point in this camera's coordinates (x right, y down, z ahead).
    fn to_cam(self, p: V3) -> V3 {
        let (sy, cy) = self.yaw_deg.to_radians().sin_cos();
        let (sp, cp) = self.pitch_deg.to_radians().sin_cos();
        let (sr, cr) = self.roll_deg.to_radians().sin_cos();
        let f1 = (sy, 0.0, cy);
        let r1 = (cy, 0.0, -sy);
        let u1 = (0.0, 1.0, 0.0);
        let f2 = add(scale(f1, cp), scale(u1, -sp));
        let u2 = add(scale(f1, sp), scale(u1, cp));
        let r3 = add(scale(r1, cr), scale(u2, sr));
        let u3 = add(scale(r1, -sr), scale(u2, cr));
        let d = sub(p, self.pos);
        (dot(d, r3), -dot(d, u3), dot(d, f2))
    }

    fn project(self, p: V3) -> (f32, f32) {
        let (x, y, z) = self.to_cam(p);
        assert!(z > 1.0, "point behind the camera");
        (
            (FX * x / z + f64::from(W) * 0.5) as f32,
            (FX * y / z + f64::from(H) * 0.5) as f32,
        )
    }

    fn rail_far(self, x: f64) -> V3 {
        let (s, c) = self.incline_deg.to_radians().sin_cos();
        (x, RAIL_LEN * s, RAIL_LEN * c)
    }

    /// The four lines as an annotator draws them: left and right as they
    /// appear in the image.
    fn frame(self) -> anchor::CabFrame {
        let seg = |a: V3, b: V3| -> LineSeg {
            let (pa, pb) = (self.project(a), self.project(b));
            [[pa.0, pa.1], [pb.0, pb.1]]
        };
        let mut left = seg((-HALF, 0.0, 0.0), self.rail_far(-HALF));
        let mut right = seg((HALF, 0.0, 0.0), self.rail_far(HALF));
        if left[0][0] > right[0][0] {
            std::mem::swap(&mut left, &mut right);
        }
        let player = seg((-HALF, 0.0, -BAR_DEPTH), (HALF, 0.0, -BAR_DEPTH));
        let screen = seg((-HALF, 0.0, 0.0), (HALF, 0.0, 0.0));
        let geom = geometry_from_lines(left, right, player, screen, W, H).expect("valid lines");
        let intr = CameraIntrinsics {
            fx: FX as f32,
            fy: FX as f32,
            cx: W as f32 * 0.5,
            cy: H as f32 * 0.5,
        };
        cab_frame(&geom, &intr, LOCKBAR_MM).expect("frame recoverable")
    }

    /// Check a few heads come back where they were put.
    fn assert_heads(self) {
        let frame = self.frame();
        for head in [
            (0.0, 450.0, -350.0),
            (120.0, 380.0, -500.0),
            (-200.0, 600.0, -250.0),
        ] {
            let (x, y, z) = self.to_cam(head);
            let got = frame.to_cab_mm([x as f32, y as f32, z as f32]);
            let (s, c) = self.incline_deg.to_radians().sin_cos();
            let want = [
                head.0 as f32,
                (head.2 * c + head.1 * s) as f32,
                (head.1 * c - head.2 * s) as f32,
            ];
            for i in 0..3 {
                assert!(
                    (got[i] - want[i]).abs() < 2.0,
                    "head {head:?}: got {got:?}, want {want:?}"
                );
            }
        }
    }
}

/// The framing of the synthetic convention tests: from the player's side,
/// looking at the cabinet.
#[test]
fn camera_on_the_player_side() {
    Cam {
        incline_deg: 0.0,
        pos: (0.0, 760.0, -1270.0),
        yaw_deg: 0.0,
        pitch_deg: 10.0,
        roll_deg: 0.0,
    }
    .assert_heads();
}

/// The real framing: on the backbox, looking down at the player.
#[test]
fn camera_on_the_backbox() {
    Cam {
        incline_deg: 6.5,
        pos: (0.0, 750.0, 1100.0),
        yaw_deg: 180.0,
        pitch_deg: 28.0,
        roll_deg: 0.0,
    }
    .assert_heads();
}

/// Off-centre, turned and rolled: every direction still comes from the
/// geometry.
#[test]
fn camera_off_centre_and_rolled() {
    Cam {
        incline_deg: 6.5,
        pos: (180.0, 700.0, 1050.0),
        yaw_deg: 172.0,
        pitch_deg: 30.0,
        roll_deg: 4.0,
    }
    .assert_heads();
}

/// The camera's own position comes back as placed.
#[test]
fn camera_position_in_the_cab_frame() {
    let cam = Cam {
        incline_deg: 0.0,
        pos: (100.0, 750.0, 1100.0),
        yaw_deg: 180.0,
        pitch_deg: 28.0,
        roll_deg: 0.0,
    };
    let got = cam.frame().camera_mm();
    let want = [100.0, 1100.0, 750.0];
    for i in 0..3 {
        assert!((got[i] - want[i]).abs() < 2.0, "got {got:?}");
    }
}
