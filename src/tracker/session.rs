//! Per-game tracker session: spawns a backend thread that streams `Pose`s
//! into an `ArcSwap`, which the render-thread `OnPrepareFrame` callback
//! reads without blocking.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::thread;
use std::time::Duration;
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
use std::time::Instant;

use arc_swap::ArcSwap;
use tracing::{debug, error, info, warn};

#[cfg(feature = "kinect-v1")]
use super::kinect_v1::KinectV1Backend;
#[cfg(feature = "kinect-v2")]
use super::kinect_v2::KinectV2Backend;
#[cfg(feature = "webcam")]
use super::webcam::WebcamBackend;
use super::{HeadTracker, Pose, TrackingFault, WaitReason};
use crate::config::{BackendKind, Config};
use crate::filter::{MedianGate, OneEuroParams, OneEuroPose3D};

/// A gap this long between two backend poses means the player was lost:
/// the smoothing filters restart on the next pose.
const REACQUIRE_GAP_US: u64 = 400_000;

/// Result of the RGB anchor-calibration phase run at session start.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
#[derive(Debug, Clone, Copy)]
pub struct CameraCalibration {
    pub geometry: anchor::AnchorGeometry,
    pub frame_w: u32,
    pub frame_h: u32,
    /// Intrinsics `[fx, fy, cx, cy]` of the stream the anchor was detected
    /// in -- colour, or infrared on a Kinect v2 tracking in IR.
    pub calibration_intrinsics: Option<[f32; 4]>,
    pub score: f32,
}

/// Stub so the featureless build (unit tests) keeps the same session API.
#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
#[derive(Debug, Clone, Copy)]
pub struct CameraCalibration;

/// Detection cadence during calibration — the cabinet is fixed, no rush.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
const ANCHOR_INTERVAL: Duration = Duration::from_millis(300);
/// After the FIRST successful detection, keep improving for this long,
/// then freeze the best (the demo-validated best-of-warmup strategy).
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
const ANCHOR_WARMUP: Duration = Duration::from_millis(2500);
/// No detection at all after this long: give up — the plugin tracks in
/// relative mode exactly as before, just without the camera-pose note.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
const ANCHOR_TIMEOUT: Duration = Duration::from_secs(6);

/// Run the anchor model on colour frames until the warmup closes. Returns
/// the best-scoring detection's geometry, or `None` (no model, no frames,
/// nothing recognized).
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
fn run_anchor_calibration(
    backend: &mut Box<dyn HeadTracker>,
    stop: &AtomicBool,
) -> Option<CameraCalibration> {
    let mut det = match anchor::AnchorDetector::new(backend.calibration_stream()) {
        Ok(d) => d,
        Err(e) => {
            warn!("anchor: detector init failed ({e}); skipping calibration");
            return None;
        }
    };
    let started = Instant::now();
    let mut first_hit: Option<Instant> = None;
    let mut best: Option<(f32, anchor::AnchorDetection, u32, u32)> = None;
    loop {
        if stop.load(Ordering::Relaxed) {
            return None;
        }
        match first_hit {
            None if started.elapsed() > ANCHOR_TIMEOUT => break,
            Some(t) if t.elapsed() > ANCHOR_WARMUP => break,
            _ => {}
        }
        let Some((w, h, rgb)) = backend.poll_calibration_frame() else {
            thread::sleep(Duration::from_millis(10));
            continue;
        };
        // `poll_calibration_frame` hands over packed RGB whatever the sensor
        // is: this path is throttled to `ANCHOR_INTERVAL` and only runs while
        // calibrating, so the repack it costs is not worth a layout to carry.
        if let Some(d) = det.detect(&rgb, w, h, anchor::PixelLayout::Rgb888) {
            first_hit.get_or_insert_with(Instant::now);
            if best.as_ref().is_none_or(|(s, ..)| d.score > *s) {
                best = Some((d.score, d, w, h));
            }
        }
        thread::sleep(ANCHOR_INTERVAL);
    }
    let (score, d, w, h) = best?;
    info!(score, w, h, "anchor: cabinet locked from live detection");
    Some(CameraCalibration {
        geometry: d.geometry(w, h),
        frame_w: w,
        frame_h: h,
        calibration_intrinsics: backend.calibration_intrinsics(),
        score,
    })
}

#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
fn run_anchor_calibration(
    _backend: &mut Box<dyn HeadTracker>,
    _stop: &AtomicBool,
) -> Option<CameraCalibration> {
    None
}

/// Owns the tracker thread and exposes the latest pose.
///
/// `Drop` signals the thread to stop and joins it before the process tears
/// down the device.
pub struct TrackerSession {
    latest: Arc<ArcSwap<Pose>>,
    stop: Arc<AtomicBool>,
    handle: Option<thread::JoinHandle<()>>,
    /// Backend name and user-facing device label (webcam product name,
    /// Kinect model + stream), set once the tracker thread has opened its
    /// device. Empty while it is still trying.
    live: Arc<OnceLock<(&'static str, String)>>,
    /// Set once [`TrackerSession::take_went_live`] has reported `live`.
    live_reported: AtomicBool,
    /// Why the thread is still waiting for its device, when that changes.
    /// Taken, like [`TrackerSession::take_fault`], so each change is shown
    /// once.
    notice: Arc<std::sync::Mutex<Option<WaitReason>>>,
    /// Set by the recenter path; the tracker loop consumes it and resets
    /// the One-Euro filter so the fresh baseline isn't dragged from the
    /// old smoothed position.
    reset_filter: Arc<AtomicBool>,
    /// Filled by the tracker thread once the RGB anchor-calibration phase
    /// completes successfully (never, if nothing was recognized).
    calibration: Arc<std::sync::Mutex<Option<CameraCalibration>>>,
    /// Why the tracker thread gave up, when it did. A cause rather than a
    /// sentence — the plugin owns the wording, so it can be translated. Read
    /// once and pushed as a native VPX notification: a session that cannot
    /// reach its tracking stream must say so on screen, not only in a log
    /// nobody opens.
    fault: Arc<std::sync::Mutex<Option<TrackingFault>>>,
}

impl TrackerSession {
    /// Spawn the tracker thread according to the live plugin configuration.
    /// `Auto` walks the fallback chain Kinect v2 → Kinect v1 → Webcam,
    /// taking the first one that opens cleanly.
    ///
    /// Returns at once: the device is opened on the tracker thread, never on
    /// the caller's (VPX's main thread at game start, or its render thread
    /// when the plugin is switched on mid-game). A device that does not open
    /// is retried with a growing delay for as long as the session lives, so a
    /// camera that is busy, unplugged or rebooting is picked up the moment it
    /// answers instead of leaving head tracking off for the whole table. Only
    /// failures no wait can fix (a backend not compiled in, a model that does
    /// not load) end the session, through [`TrackerSession::take_fault`].
    pub fn spawn(cfg: &Config) -> Result<Self, SpawnError> {
        let device_index = cfg.device_index.max(0) as usize;
        let kind = cfg.backend;
        let opener = move || -> Result<Box<dyn HeadTracker>, SpawnError> {
            match kind {
                BackendKind::KinectV2 => open_kinect_v2(device_index),
                BackendKind::KinectV1 => open_kinect_v1(device_index),
                BackendKind::Webcam => open_webcam(device_index),
                BackendKind::Auto => open_auto(device_index),
            }
        };
        Self::spawn_opening(opener, cfg, RetryPolicy::DEVICE)
    }

    /// The machinery behind [`TrackerSession::spawn`], with the device
    /// opener and the retry pacing injected — which is what lets a test drive
    /// the whole open/retry/track/stop sequence with a fake device.
    pub(crate) fn spawn_opening<F>(
        mut opener: F,
        cfg: &Config,
        retry: RetryPolicy,
    ) -> Result<Self, SpawnError>
    where
        F: FnMut() -> Result<Box<dyn HeadTracker>, SpawnError> + Send + 'static,
    {
        let latest = Arc::new(ArcSwap::from_pointee(Pose::ZERO));
        let stop = Arc::new(AtomicBool::new(false));
        let reset_filter = Arc::new(AtomicBool::new(false));
        let calibration = Arc::new(std::sync::Mutex::new(None));
        let fault = Arc::new(std::sync::Mutex::new(None));
        let live = Arc::new(OnceLock::new());
        let notice = Arc::new(std::sync::Mutex::new(None));

        let to_params = |cfg: &Config| {
            cfg.one_euro_params().map(|a| OneEuroParams {
                min_cutoff_hz: a.min_cutoff_hz,
                beta: a.beta,
                derivative_cutoff_hz: 1.0,
            })
        };
        let mut active = cfg.smoothing;
        let initial = to_params(cfg);

        let latest_for_thread = Arc::clone(&latest);
        let stop_for_thread = Arc::clone(&stop);
        let reset_for_thread = Arc::clone(&reset_filter);
        let calibration_for_thread = Arc::clone(&calibration);
        let fault_for_thread = Arc::clone(&fault);
        let live_for_thread = Arc::clone(&live);
        let notice_for_thread = Arc::clone(&notice);
        let handle = thread::Builder::new()
            .name(format!("headtracking-{}", cfg.backend.slug()))
            .spawn(move || {
                // Phase 0 — get a device, for as long as it takes.
                let Some(mut backend) = open_with_retry(
                    &mut opener,
                    &retry,
                    &stop_for_thread,
                    &notice_for_thread,
                    &fault_for_thread,
                ) else {
                    return;
                };
                let backend_name = backend.name();
                let _ = live_for_thread.set((backend_name, backend.device_label()));
                info!(backend = backend_name, "tracker thread started");
                // Phase 1 — anchor calibration on the COLOUR stream (the
                // model wants RGB; on Kinects the tracking stream is IR).
                if backend.calibrates()
                    && let Some(calib) = run_anchor_calibration(&mut backend, &stop_for_thread)
                {
                    *calibration_for_thread.lock().expect("calibration mutex") = Some(calib);
                }
                // Phase 2 — hand the device to the tracking stream and run.
                // A backend that cannot get there stops here: half-working
                // tracking is worse than none, because it gets reported as a
                // tracking bug instead of as the busy device it is.
                if let Err(why) = backend.begin_tracking() {
                    warn!(backend = backend_name, ?why, "tracker thread stopping");
                    *fault_for_thread.lock().expect("fault mutex") = Some(why);
                    return;
                }
                let mut filter = OneEuroPose3D::new_per_axis(initial);
                // Spike gate ahead of the One-Euro filter; the window size
                // is a live setting (see MedianGate docs for the trade-off).
                let mut gate = MedianGate::new(crate::config::current().median_window_frames());
                let mut last_raw_us: Option<u64> = None;
                while !stop_for_thread.load(Ordering::Relaxed) {
                    // The in-game settings page edits the preset LIVE:
                    // follow it without waiting for the next game.
                    let live = crate::config::current();
                    if live.smoothing != active {
                        active = live.smoothing;
                        filter.set_params_per_axis(to_params(&live));
                        info!(backend = backend_name, preset = ?active, "smoothing preset changed");
                    }
                    if gate.window() != live.median_window_frames() {
                        gate.set_window(live.median_window_frames());
                        info!(
                            backend = backend_name,
                            window = gate.window(),
                            "median window changed"
                        );
                    }
                    if reset_for_thread.swap(false, Ordering::Relaxed) {
                        filter.reset();
                        gate.reset();
                    }
                    if let Some(raw) = backend.poll() {
                        // Backends publish only while they see the player: a
                        // gap means they lost them. Start the filters afresh
                        // on the comeback rather than easing in from wherever
                        // the head was last seen.
                        if last_raw_us
                            .is_some_and(|t| raw.timestamp_us.saturating_sub(t) > REACQUIRE_GAP_US)
                        {
                            filter.reset();
                            gate.reset();
                        }
                        last_raw_us = Some(raw.timestamp_us);
                        let gated = gate.push(raw.position_mm);
                        let smoothed = filter.update(gated, raw.timestamp_us);
                        latest_for_thread.store(Arc::new(Pose {
                            position_mm: smoothed,
                            ..raw
                        }));
                    } else {
                        // No new frame yet; brief sleep instead of a spin.
                        thread::sleep(Duration::from_millis(2));
                    }
                }
                backend.shutdown();
                info!(backend = backend_name, "tracker thread exited");
            })
            .map_err(SpawnError::Spawn)?;

        Ok(Self {
            latest,
            stop,
            handle: Some(handle),
            live,
            live_reported: AtomicBool::new(false),
            notice,
            reset_filter,
            calibration,
            fault,
        })
    }

    /// Snapshot of the most recent pose. Cheap (atomic load + Arc clone).
    /// Returns `Pose::ZERO` if no pose has arrived yet.
    pub fn latest_pose(&self) -> Arc<Pose> {
        self.latest.load_full()
    }

    /// The backend that opened, or `"none"` while the thread is still
    /// waiting for a device.
    pub fn backend_name(&self) -> &'static str {
        self.live.get().map_or("none", |(name, _)| name)
    }

    /// User-facing device label, once a device has opened.
    pub fn device_label(&self) -> Option<&str> {
        self.live.get().map(|(_, label)| label.as_str())
    }

    /// The device label, the first time this is called after the device
    /// opened — the moment to tell the player tracking is on.
    pub fn take_went_live(&self) -> Option<&str> {
        let label = self.device_label()?;
        (!self.live_reported.swap(true, Ordering::Relaxed)).then_some(label)
    }

    /// Why the thread is still waiting for its device, once per change.
    pub fn take_notice(&self) -> Option<WaitReason> {
        self.notice.lock().expect("notice mutex").take()
    }

    /// Ask the tracker thread to reset its smoothing filter (recenter).
    pub fn reset_filter(&self) {
        self.reset_filter.store(true, Ordering::Relaxed);
    }

    /// Camera calibration from the session-start RGB anchor phase, once
    /// the tracker thread has produced one.
    pub fn calibration(&self) -> Option<CameraCalibration> {
        *self.calibration.lock().expect("calibration mutex")
    }

    /// Take the tracker thread's fault message, if it left one. Taken rather
    /// than read, so the notification fires once.
    pub fn take_fault(&self) -> Option<TrackingFault> {
        self.fault.lock().expect("fault mutex").take()
    }
}

impl Drop for TrackerSession {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take()
            && handle.join().is_err()
        {
            error!("tracker thread panicked during shutdown");
        }
    }
}

// ============================================================ Open + retry

/// How long to wait between two attempts at opening a device.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RetryPolicy {
    /// Delay after the first failure; doubles after each further one.
    pub first: Duration,
    /// Ceiling on the delay. Low enough that a player who plugs the camera
    /// back in, or closes the program holding it, is not left waiting long.
    pub max: Duration,
}

impl RetryPolicy {
    pub(crate) const DEVICE: Self = Self {
        first: Duration::from_secs(2),
        max: Duration::from_secs(15),
    };

    /// Delay after `failures` consecutive failures (1 = the first one).
    pub(crate) fn delay(&self, failures: u32) -> Duration {
        let doublings = failures.saturating_sub(1).min(16);
        self.first.saturating_mul(1u32 << doublings).min(self.max)
    }
}

/// Sleep for `total`, waking early when `stop` is raised, so ending a game
/// never waits out a retry delay.
fn sleep_unless_stopped(total: Duration, stop: &AtomicBool) {
    const STEP: Duration = Duration::from_millis(50);
    let deadline = std::time::Instant::now() + total;
    while !stop.load(Ordering::Relaxed) {
        let now = std::time::Instant::now();
        if now >= deadline {
            break;
        }
        thread::sleep(STEP.min(deadline - now));
    }
}

/// Call `opener` until it hands back a device, the session is stopped, or it
/// fails in a way no retry can fix. Each change of reason is published once
/// through `notice`; a permanent failure becomes the session's fault.
fn open_with_retry<F>(
    opener: &mut F,
    retry: &RetryPolicy,
    stop: &AtomicBool,
    notice: &std::sync::Mutex<Option<WaitReason>>,
    fault: &std::sync::Mutex<Option<TrackingFault>>,
) -> Option<Box<dyn HeadTracker>>
where
    F: FnMut() -> Result<Box<dyn HeadTracker>, SpawnError>,
{
    let mut failures = 0u32;
    let mut last: Option<WaitReason> = None;
    while !stop.load(Ordering::Relaxed) {
        let err = match opener() {
            Ok(backend) => {
                if failures > 0 {
                    info!(
                        failures,
                        backend = backend.name(),
                        "camera answered after retrying"
                    );
                }
                return Some(backend);
            }
            Err(err) => err,
        };
        let Some(reason) = err.wait_reason() else {
            warn!(
                ?err,
                "tracker session cannot start; giving up for this table"
            );
            *fault.lock().expect("fault mutex") = Some(TrackingFault::NoCamera);
            return None;
        };
        failures += 1;
        let delay = retry.delay(failures);
        if last != Some(reason) {
            warn!(?err, ?reason, retry_in = ?delay, "camera not ready; retrying in the background");
            *notice.lock().expect("notice mutex") = Some(reason);
            last = Some(reason);
        } else {
            debug!(?err, failures, retry_in = ?delay, "camera still not ready");
        }
        sleep_unless_stopped(delay, stop);
    }
    None
}

// ============================================================ Backend openers

#[cfg(feature = "kinect-v2")]
fn open_kinect_v2(_device_index: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    // libfreenect2 only exposes `open_default()` today; multi-Kinect-v2
    // selection would need a cxx bridge change. Falling back to the first
    // device is fine for the pincab use-case.
    let b = KinectV2Backend::open().map_err(SpawnError::OpenKinectV2)?;
    Ok(Box::new(b))
}
#[cfg(not(feature = "kinect-v2"))]
fn open_kinect_v2(_: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    Err(SpawnError::BackendNotCompiled("kinect-v2"))
}

#[cfg(feature = "kinect-v1")]
fn open_kinect_v1(_device_index: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    // TODO: thread `_device_index` through KinectV1Backend::open once we
    // need to support multi-v1 setups. libfreenect itself supports it.
    let b = KinectV1Backend::open().map_err(SpawnError::OpenKinectV1)?;
    Ok(Box::new(b))
}
#[cfg(not(feature = "kinect-v1"))]
fn open_kinect_v1(_: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    Err(SpawnError::BackendNotCompiled("kinect-v1"))
}

#[cfg(feature = "webcam")]
fn open_webcam(device_index: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    let b = WebcamBackend::open(device_index).map_err(SpawnError::OpenWebcam)?;
    Ok(Box::new(b))
}
#[cfg(not(feature = "webcam"))]
fn open_webcam(_: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    Err(SpawnError::BackendNotCompiled("webcam"))
}

/// Walk the v2 → v1 → webcam fallback chain. Each failure is logged so
/// the user can tell from the VPX log why a particular backend was
/// skipped (no device, USB error, model load, …).
///
/// When all three fail, the error returned is the most telling one rather
/// than simply the last: a Kinect v2 that is plugged in but busy or silent
/// says more than the absent webcam tried after it.
fn open_auto(device_index: usize) -> Result<Box<dyn HeadTracker>, SpawnError> {
    let mut worst: Option<SpawnError> = None;
    let mut keep = |e: SpawnError| {
        if worst
            .as_ref()
            .is_none_or(|w| e.wait_reason() > w.wait_reason())
        {
            worst = Some(e);
        }
    };
    match open_kinect_v2(device_index) {
        Ok(b) => return Ok(b),
        Err(e) => {
            warn!(?e, "auto: kinect-v2 unavailable, trying next");
            keep(e);
        }
    }
    match open_kinect_v1(device_index) {
        Ok(b) => return Ok(b),
        Err(e) => {
            warn!(?e, "auto: kinect-v1 unavailable, trying next");
            keep(e);
        }
    }
    match open_webcam(device_index) {
        Ok(b) => return Ok(b),
        Err(e) => {
            warn!(?e, "auto: webcam unavailable — no backend left");
            keep(e);
        }
    }
    Err(worst.expect("three failures recorded"))
}

#[derive(Debug, thiserror::Error)]
pub enum SpawnError {
    #[error("backend not compiled into this build: {0}")]
    BackendNotCompiled(&'static str),

    #[cfg(feature = "kinect-v2")]
    #[error("Kinect v2 open failed: {0}")]
    OpenKinectV2(#[from] super::kinect_v2::Error),

    #[cfg(feature = "kinect-v1")]
    #[error("Kinect v1 open failed: {0}")]
    OpenKinectV1(#[from] super::kinect_v1::Error),

    #[cfg(feature = "webcam")]
    #[error("Webcam open failed: {0}")]
    OpenWebcam(#[from] super::webcam::Error),

    #[error("failed to spawn tracker thread: {0}")]
    Spawn(std::io::Error),

    /// A device failure scripted by a test.
    #[cfg(test)]
    #[error("fake device failure ({0:?})")]
    Fake(Option<WaitReason>),
}

impl SpawnError {
    /// Whether retrying can help, and why the session is waiting meanwhile.
    /// `None` for failures that will not change until something is
    /// reinstalled or reconfigured.
    #[must_use]
    pub fn wait_reason(&self) -> Option<WaitReason> {
        match self {
            Self::BackendNotCompiled(_) | Self::Spawn(_) => None,
            #[cfg(feature = "kinect-v2")]
            Self::OpenKinectV2(e) => e.wait_reason(),
            #[cfg(feature = "kinect-v1")]
            Self::OpenKinectV1(e) => e.wait_reason(),
            #[cfg(feature = "webcam")]
            Self::OpenWebcam(e) => e.wait_reason(),
            #[cfg(test)]
            Self::Fake(reason) => *reason,
        }
    }
}

#[cfg(test)]
mod tests {
    //! The open/retry/track/stop sequence driven with a scripted device. No
    //! hardware: what these pin down is the plugin's own sequencing — that a
    //! device which fails is retried rather than abandoned, that each table
    //! gets a fresh open and exactly one shutdown, and that ending a game is
    //! never held up by a retry delay.

    use super::*;
    use std::collections::VecDeque;
    use std::sync::Mutex;
    use std::sync::atomic::AtomicUsize;
    use std::time::Instant;

    const FAST: RetryPolicy = RetryPolicy {
        first: Duration::from_millis(5),
        max: Duration::from_millis(20),
    };

    /// A device that streams a pose per poll and counts its shutdowns.
    struct FakeTracker {
        t_us: u64,
        shutdowns: Arc<AtomicUsize>,
    }

    impl HeadTracker for FakeTracker {
        fn poll(&mut self) -> Option<Pose> {
            thread::sleep(Duration::from_millis(1));
            self.t_us += 33_000;
            Some(Pose {
                position_mm: [0.0, 0.0, 600.0],
                timestamp_us: self.t_us,
                confidence: 1.0,
            })
        }
        fn name(&self) -> &'static str {
            "fake"
        }
        fn device_label(&self) -> String {
            "Fake sensor".to_string()
        }
        fn calibrates(&self) -> bool {
            false
        }
        fn shutdown(&mut self) {
            self.shutdowns.fetch_add(1, Ordering::SeqCst);
        }
    }

    type Script = VecDeque<Option<Option<WaitReason>>>;

    /// An opener that plays `script` — `Some(reason)` fails with that
    /// reason, `None` opens — and counts its calls. Past the end it opens.
    fn scripted(
        script: Script,
        calls: Arc<AtomicUsize>,
        shutdowns: Arc<AtomicUsize>,
    ) -> impl FnMut() -> Result<Box<dyn HeadTracker>, SpawnError> + Send + 'static {
        let script = Mutex::new(script);
        move || {
            calls.fetch_add(1, Ordering::SeqCst);
            match script.lock().unwrap().pop_front() {
                Some(Some(reason)) => Err(SpawnError::Fake(reason)),
                _ => Ok(Box::new(FakeTracker {
                    t_us: 0,
                    shutdowns: Arc::clone(&shutdowns),
                })),
            }
        }
    }

    fn wait_until(what: &str, mut cond: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn retry_delay_doubles_up_to_the_ceiling() {
        let p = RetryPolicy::DEVICE;
        let secs: Vec<u64> = (1..=6).map(|n| p.delay(n).as_secs()).collect();
        assert_eq!(secs, [2, 4, 8, 15, 15, 15]);
        // No overflow however long a camera stays away.
        assert_eq!(p.delay(u32::MAX), p.max);
    }

    /// The field case: the first opens fail (the sensor is silent, then
    /// busy), the session keeps going and tracks once it answers — with one
    /// notice per change of reason, not one per attempt.
    #[test]
    fn failing_opens_are_retried_until_the_device_answers() {
        let calls = Arc::new(AtomicUsize::new(0));
        let shutdowns = Arc::new(AtomicUsize::new(0));
        let notice = Arc::new(Mutex::new(None));
        let fault = Mutex::new(None);
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut inner = scripted(
            VecDeque::from([
                Some(Some(WaitReason::NotResponding)),
                Some(Some(WaitReason::DeviceBusy)),
                Some(Some(WaitReason::DeviceBusy)),
                None,
            ]),
            Arc::clone(&calls),
            Arc::clone(&shutdowns),
        );
        // Record what the session published before each attempt.
        let (n, s) = (Arc::clone(&notice), Arc::clone(&seen));
        let mut opener = move || {
            s.lock().unwrap().push(n.lock().unwrap().take());
            inner()
        };
        let stop = AtomicBool::new(false);
        let backend = open_with_retry(&mut opener, &FAST, &stop, &notice, &fault);
        assert!(backend.is_some(), "the fourth attempt opens");
        assert_eq!(calls.load(Ordering::SeqCst), 4);
        assert_eq!(
            *seen.lock().unwrap(),
            [
                None,
                Some(WaitReason::NotResponding),
                Some(WaitReason::DeviceBusy),
                None, // still busy: nothing new to say
            ]
        );
        assert!(fault.lock().unwrap().is_none());
    }

    #[test]
    fn a_failure_no_retry_can_fix_ends_the_session() {
        let calls = Arc::new(AtomicUsize::new(0));
        let mut opener = scripted(
            VecDeque::from([Some(None)]),
            Arc::clone(&calls),
            Arc::new(AtomicUsize::new(0)),
        );
        let notice = Mutex::new(None);
        let fault = Mutex::new(None);
        let stop = AtomicBool::new(false);
        assert!(open_with_retry(&mut opener, &FAST, &stop, &notice, &fault).is_none());
        assert_eq!(calls.load(Ordering::SeqCst), 1);
        assert_eq!(*fault.lock().unwrap(), Some(TrackingFault::NoCamera));
    }

    /// Ending the game while the session waits out a long delay must not
    /// wait with it: VPX's main thread joins this thread at game end.
    #[test]
    fn ending_the_game_cuts_a_retry_delay_short() {
        let slow = RetryPolicy {
            first: Duration::from_secs(60),
            max: Duration::from_secs(60),
        };
        let calls = Arc::new(AtomicUsize::new(0));
        let session = TrackerSession::spawn_opening(
            scripted(
                VecDeque::from([Some(Some(WaitReason::NoCamera))]),
                Arc::clone(&calls),
                Arc::new(AtomicUsize::new(0)),
            ),
            &Config::default(),
            slow,
        )
        .expect("spawn");
        wait_until("the first attempt", || calls.load(Ordering::SeqCst) == 1);
        assert_eq!(session.take_notice(), Some(WaitReason::NoCamera));
        assert_eq!(session.backend_name(), "none");
        let t = Instant::now();
        drop(session);
        assert!(
            t.elapsed() < Duration::from_secs(1),
            "drop waited {:?}",
            t.elapsed()
        );
        assert_eq!(
            calls.load(Ordering::SeqCst),
            1,
            "no attempt after the game ended"
        );
    }

    /// Table after table in one VPX process: each session opens its own
    /// device, goes live, streams, and shuts it down exactly once.
    #[test]
    fn table_after_table_each_session_opens_and_shuts_down_once() {
        let calls = Arc::new(AtomicUsize::new(0));
        let shutdowns = Arc::new(AtomicUsize::new(0));
        for table in 1..=20 {
            // Every third table, the sensor needs two tries.
            let script = if table % 3 == 0 {
                VecDeque::from([
                    Some(Some(WaitReason::NotResponding)),
                    Some(Some(WaitReason::NotResponding)),
                ])
            } else {
                VecDeque::new()
            };
            let session = TrackerSession::spawn_opening(
                scripted(script, Arc::clone(&calls), Arc::clone(&shutdowns)),
                &Config::default(),
                FAST,
            )
            .expect("spawn");
            wait_until("the session to go live", || {
                session.device_label().is_some()
            });
            assert_eq!(session.take_went_live(), Some("Fake sensor"));
            assert_eq!(session.take_went_live(), None, "announced once");
            assert_eq!(session.backend_name(), "fake");
            wait_until("a pose", || session.latest_pose().timestamp_us > 0);
            drop(session);
            assert_eq!(
                shutdowns.load(Ordering::SeqCst),
                table,
                "table {table}: one shutdown per session"
            );
        }
    }
}
