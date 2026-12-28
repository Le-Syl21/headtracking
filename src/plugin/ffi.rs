//! C ABI surface exposed to VPX.
//!
//! Two symbols, named after the plugin id (`HeadTracking`) declared in
//! `plugin.cfg`. VPX resolves them via `dlsym("HeadTrackingPluginLoad")` /
//! `dlsym("HeadTrackingPluginUnload")` — see `MsgPluginManager.cpp`.

use std::ffi::c_void;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering};

use parking_lot::Mutex;
use tracing::{error, info, warn};

use std::time::{Duration, Instant};

use super::host_api::{self, AdoptError};
use super::messages::VPXPI_NAMESPACE;
use super::vpx_sys::{
    MsgPluginAPI, VPXAction_VPXACTION_Lockbar, VPXActionEvent, VPXPluginAPI, VPXViewSetupDef,
};
use crate::camera::mapping::{MappingParams, ViewMode, pose_delta_to_view_delta};
use crate::config;
use crate::tracker::session::TrackerSession;
use crate::tracker::{Pose, TrackingFault, WaitReason};

/// Lifecycle state captured at `PluginLoad` and torn down at `PluginUnload`.
struct PluginState {
    msg_api: *const MsgPluginAPI,
    vpx_api: *mut VPXPluginAPI,
    /// Per-user preference path (`VPinballX.ini` home), copied out of
    /// `GetVpxInfo` at load time (host strings are copied immediately).
    // Read only by the camera-pose code, which needs a tracker backend.
    #[cfg_attr(
        not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")),
        allow(dead_code)
    )]
    pref_path: Option<std::path::PathBuf>,
    /// Reserved for cross-thread API calls (`RunOnMainThread`, `SendMsg`).
    #[allow(dead_code)]
    endpoint_id: u32,
    msg_ids: SubscribedMsgs,
}

#[derive(Default)]
struct SubscribedMsgs {
    get_vpx_api: u32,
    on_game_start: u32,
    on_game_end: u32,
    on_prepare_frame: u32,
    on_action_changed: u32,
}

// SAFETY: pointers live for the lifetime of the host process and are only
// dereferenced on threads driven by the host (which guarantees serialization
// for non-`RunOnMainThread` API calls).
unsafe impl Send for PluginState {}

static STATE: Mutex<Option<PluginState>> = Mutex::new(None);

/// What the plugin-folder check at load did, for the first game start:
/// the note and whether it asks the player to act (an error-level note).
static RELOCATE_NOTE: Mutex<Option<(std::ffi::CString, bool)>> = Mutex::new(None);

/// Live tracker for the current game session. `Some` between `OnGameStart`
/// and `OnGameEnd`, otherwise `None`.
struct GameSession {
    tracker: TrackerSession,
    /// First valid pose seen this game, plus the matching `(viewX, viewY, viewZ)`
    /// snapshot. Subsequent frames apply the head-motion delta on top of this
    /// baseline so the table's authored POV is the neutral resting state.
    baseline: Option<Baseline>,
    /// View delta applied on the previous frame — the easing state used to
    /// settle back toward the baseline when tracking is lost.
    applied: [f32; 3],
    /// Timestamp of the newest pose sample and when it last changed —
    /// an unchanged sample for [`TRACKING_STALE`] means the tracker lost
    /// the player (backends keep publishing nothing, the ArcSwap holds).
    last_pose_ts: u64,
    last_pose_seen: Instant,
    /// Lockbar-button hold tracking for the long-press recenter.
    lockbar_held_since: Option<Instant>,
    recentered_this_hold: bool,
    /// Whether this session turned VPX's static prerendering off. Only a
    /// session that is actually tracking does, so a table played while the
    /// camera is still being waited for keeps the optimisation.
    prerender_off: bool,
    /// Set once the live anchor calibration's camera-pose notification has
    /// been pushed (the tracker thread fills the result asynchronously).
    calib_notified: bool,
    /// The cabinet frame located by the live anchor calibration — what
    /// absolute placement measures the head against. `None` until it lands,
    /// or when it came back out of square.
    cab: Option<CabFrame>,
    /// Ease state: when the view started moving to a new kind of target
    /// (tracking found again, relative to absolute) and the offset it left.
    ease: Option<(Instant, [f32; 3])>,
    /// What the previous frame did, to spot those changes.
    was_lost: bool,
    was_absolute: bool,
    /// The view position this plugin last wrote, to notice when the host
    /// writes one of its own (a POV or player-position edit in the in-game
    /// settings).
    last_written: Option<[f32; 3]>,
    /// When the host last changed the view under us. Tracking holds off
    /// until the edits have been quiet for [`HOST_EDIT_HOLD`].
    host_edit_at: Option<Instant>,
}

/// Hold the (already mapped everywhere) lockbar button this long to
/// recenter the head-tracking baseline.
const RECENTER_HOLD: Duration = Duration::from_secs(2);

/// A pose sample unchanged for this long counts as lost tracking.
const TRACKING_STALE: Duration = Duration::from_millis(400);

/// Farthest head distance from the sensor still taken as the player.
const MAX_PLAYER_DISTANCE_MM: f32 = 2000.0;

/// Per-frame decay applied to the view delta while tracking is lost —
/// ~0.94^60 ≈ 2 % after one second at 60 fps: a calm glide home.
const LOST_DECAY: f32 = 0.94;

/// How long the view takes to settle on a new kind of target: tracking found
/// again after a loss, or the switch from relative to absolute placement.
const EASE: Duration = Duration::from_millis(800);

/// How long the view must stay untouched by the host after a POV edit before
/// head tracking takes it back.
const HOST_EDIT_HOLD: Duration = Duration::from_secs(2);

/// Head positions absolute placement accepts, in the cabinet frame (mm). A
/// head outside this box is not a player at the lockbar — or the cabinet
/// was located wrong — and counts as lost.
const PLAYER_BOX_MM: [(f32, f32); 3] = [(-800.0, 800.0), (-1500.0, 300.0), (100.0, 1500.0)];

/// How long the startup notification stays on screen — it carries the
/// active camera plus the setup reminders, so give it time to be read.
const STARTUP_NOTE_MS: i32 = 15_000;

#[derive(Clone, Copy)]
struct Baseline {
    pose: Pose,
    view_xyz: [f32; 3],
}

static GAME: Mutex<Option<GameSession>> = Mutex::new(None);

/// A fault to put on screen at the next frame, when there is no
/// [`GameSession`] to hang it on — the tracker never started, or has just been
/// torn down. Without this a player whose camera is unplugged sees a table
/// that simply never responds, and nothing anywhere says why.
static PENDING_FAULT: Mutex<Option<TrackingFault>> = Mutex::new(None);

/// Whether a tracker session was started since this plugin instance was
/// loaded. VPX loads plugins with each table and sends `OnGameStart` right
/// after; but a player who switches the plugin off and back on in the middle
/// of a game gets a fresh load and no `OnGameStart`. The first frame after
/// such a load starts the session instead (see `apply_pose_to_view`).
static SESSION_STARTED: AtomicBool = AtomicBool::new(false);

/// `dlsym` target invoked by VPX after loading the cdylib.
///
/// # Safety
/// Called by the host C++ code with a valid `MsgPluginAPI` pointer that lives
/// for the duration of the plugin session. We must not panic across the FFI
/// boundary, hence the `catch_unwind` shim.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn HeadTrackingPluginLoad(session_id: u32, api: *const MsgPluginAPI) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        init_tracing_once();
        let host = os_info::get();
        info!(
            session_id,
            version = env!("CARGO_PKG_VERSION"),
            os = %host.os_type(),
            os_version = %host.version(),
            arch = host.architecture().unwrap_or("unknown"),
            "HeadTracking plugin: load"
        );

        if api.is_null() {
            error!("MsgPluginAPI pointer is null at load time; aborting init");
            return;
        }

        SESSION_STARTED.store(false, Ordering::Relaxed);
        // SAFETY: caller contract — `api` is non-null and valid for the
        // lifetime of the plugin session.
        if let Err(err) = unsafe { do_load(session_id, api) } {
            error!(?err, "HeadTracking plugin failed to initialize");
        }
    }));
}

/// `dlsym` target invoked by VPX before unloading the cdylib.
///
/// # Safety
/// Must release every `GetMsgID` and unsubscribe every `SubscribeMsg` made
/// during load — otherwise VPX's reference counts leak across reloads.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn HeadTrackingPluginUnload() {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        info!("HeadTracking plugin: unload");
        // Drop any in-flight game session before tearing down the message bus.
        GAME.lock().take();
        // SAFETY: matches the load contract.
        unsafe { do_unload() };
    }));
}

unsafe fn do_load(session_id: u32, host_ptr: *const MsgPluginAPI) -> Result<(), LoadError> {
    // Pick the API revision from the table itself (see `host_api` for why
    // that is safe). From here on `api_ptr` is always in the current layout:
    // the host's own table, or a converted copy of a legacy one.
    // SAFETY: caller guarantees `host_ptr` is the live non-null host table.
    let (revision, api_ptr) = unsafe { host_api::adopt_msg_api(host_ptr) }?;
    info!(api = revision.label(), "VPX plugin API detected");
    let names = revision.names();
    // SAFETY: valid for the plugin session (host table or leaked copy).
    let api = unsafe { &*api_ptr };

    let get_msg_id = api.GetMsgID.ok_or(LoadError::MissingFunction("GetMsgID"))?;
    let subscribe = api
        .SubscribeMsg
        .ok_or(LoadError::MissingFunction("SubscribeMsg"))?;
    let broadcast = api
        .BroadcastMsg
        .ok_or(LoadError::MissingFunction("BroadcastMsg"))?;

    // Allocate message IDs we care about.
    // SAFETY: `get_msg_id` is a valid C function pointer per the API contract,
    // and the namespace/name pointers are static null-terminated strings.
    let msg_ids = SubscribedMsgs {
        get_vpx_api: unsafe { get_msg_id(VPXPI_NAMESPACE.as_ptr(), names.vpx_get_api.as_ptr()) },
        on_game_start: unsafe {
            get_msg_id(VPXPI_NAMESPACE.as_ptr(), names.on_game_start.as_ptr())
        },
        on_game_end: unsafe { get_msg_id(VPXPI_NAMESPACE.as_ptr(), names.on_game_end.as_ptr()) },
        on_prepare_frame: unsafe {
            get_msg_id(VPXPI_NAMESPACE.as_ptr(), names.on_prepare_frame.as_ptr())
        },
        on_action_changed: unsafe {
            get_msg_id(VPXPI_NAMESPACE.as_ptr(), names.on_action_changed.as_ptr())
        },
    };

    // Resolve the VPXPluginAPI via the GetAPI broadcast — the host responds
    // synchronously by writing the API pointer into our out-parameter.
    let mut host_vpx_api: *mut c_void = ptr::null_mut();
    // SAFETY: BroadcastMsg writes the api pointer into `host_vpx_api` if a
    // host is listening on the GetAPI channel.
    unsafe {
        broadcast(
            session_id,
            msg_ids.get_vpx_api,
            (&raw mut host_vpx_api).cast::<c_void>(),
        );
    }
    let resolved = if host_vpx_api.is_null() {
        Err(LoadError::NoVpxApi(revision.label()))
    } else {
        // SAFETY: non-null host pointer returned for this revision's name.
        unsafe { host_api::adopt_vpx_api(revision, host_vpx_api) }.map_err(LoadError::from)
    };
    let vpx_api: *mut VPXPluginAPI = match resolved {
        Ok(p) => p,
        Err(err) => {
            // IDs were allocated but nothing was subscribed yet.
            if let Some(release) = api.ReleaseMsgID {
                unsafe {
                    release(msg_ids.get_vpx_api);
                    release(msg_ids.on_game_start);
                    release(msg_ids.on_game_end);
                    release(msg_ids.on_prepare_frame);
                    release(msg_ids.on_action_changed);
                }
            }
            return Err(err);
        }
    };
    info!("VPX plugin API resolved");

    // Copy the host paths now — the plugin later reads VPinballX.ini
    // (cabinet lockbar geometry) from them. VPX 10.8.1 (b2fa07b, 2026-10-03)
    // documents these as native narrow paths, not UTF-8.
    let pref_path = {
        let mut info = super::vpx_sys::VPXInfo::default();
        // SAFETY: vpx_api verified non-null; `info` is a valid out-pointer.
        if let Some(get_info) = unsafe { (*vpx_api).GetVpxInfo } {
            unsafe { get_info(&raw mut info) };
        }
        let _ = info.path; // install path: nothing reads it today
        host_native_path(info.prefPath)
    };
    info!(?pref_path, "host preference path");

    // Leave VPX's own plugins folder for the per-user one (VPX 10.9+), so a
    // VPX update does not wipe the plugin and an old copy there does not
    // hide a newer one. Shown at the first game start.
    if let (Some(dir), Some(prefs)) = (own_dir(), pref_path.as_deref()) {
        let outcome = super::relocate::relocate(&dir, prefs);
        info!(?dir, ?outcome, "plugin folder check");
        *RELOCATE_NOTE.lock() = relocate_note(&outcome);
    }

    // Wire the tracing → VPX console bridge as soon as MsgPluginAPI is
    // available. From this point on every `info!` / `warn!` / `error!`
    // emitted by the plugin appears in VPX's plugin log panel as well
    // as on stderr. SAFETY: `api` is a live `&MsgPluginAPI` for the
    // duration of the plugin session, see top-of-file contract.
    unsafe { super::logging::resolve_and_install(api, session_id, revision) };

    // Subscribe to game lifecycle + per-frame hook.
    // SAFETY: callbacks are FFI-safe (extern "C" fn with the documented
    // signature), userData is null because we route all state through globals.
    unsafe {
        subscribe(
            session_id,
            msg_ids.on_game_start,
            Some(on_game_start),
            ptr::null_mut(),
        );
        subscribe(
            session_id,
            msg_ids.on_game_end,
            Some(on_game_end),
            ptr::null_mut(),
        );
        subscribe(
            session_id,
            msg_ids.on_prepare_frame,
            Some(on_prepare_frame),
            ptr::null_mut(),
        );
        subscribe(
            session_id,
            msg_ids.on_action_changed,
            Some(on_action_changed),
            ptr::null_mut(),
        );
    }

    // Register all `[Plugin.HeadTracking]` settings. The host calls our
    // Set callbacks immediately with the value parsed from VPinballX.ini
    // (or the declared default when the key is missing), so by the time
    // OnGameStart fires the config snapshot is already populated.
    // SAFETY: api_ptr is non-null and live for the plugin session.
    // Enumerate the webcams once at load so the Camera setting can show
    // real product names instead of a bare index.
    #[cfg(feature = "webcam")]
    let webcam_names = crate::tracker::webcam::list_cameras();
    #[cfg(not(feature = "webcam"))]
    let webcam_names: Vec<String> = Vec::new();
    if !webcam_names.is_empty() {
        info!(cameras = ?webcam_names, "webcams enumerated for the settings dropdown");
    }
    unsafe { config::register_settings(&*api_ptr, session_id, &webcam_names) };
    super::menu::open(api, session_id);

    *STATE.lock() = Some(PluginState {
        msg_api: api_ptr,
        vpx_api,
        pref_path,
        endpoint_id: session_id,
        msg_ids,
    });
    Ok(())
}

unsafe fn do_unload() {
    // Tear down the logging bridge first: the host will reclaim the
    // LoggingPluginAPI struct as soon as we return from this function,
    // and any tracing event fired during the rest of the unload (we
    // emit a couple ourselves) must not dereference a freed pointer.
    super::logging::clear();

    let Some(state) = STATE.lock().take() else {
        warn!("unload called but plugin state was already empty");
        return;
    };

    // SAFETY: stored pointer was non-null at load time and the host keeps it
    // alive at least until the unload returns.
    let api = unsafe { &*state.msg_api };
    super::menu::close(api, state.endpoint_id);
    let unsubscribe = api.UnsubscribeMsg;
    let release = api.ReleaseMsgID;

    if let (Some(unsubscribe), Some(release)) = (unsubscribe, release) {
        // SAFETY: we registered each of these subscriptions in `do_load`.
        unsafe {
            unsubscribe(
                state.msg_ids.on_game_start,
                Some(on_game_start),
                ptr::null_mut(),
            );
            unsubscribe(
                state.msg_ids.on_game_end,
                Some(on_game_end),
                ptr::null_mut(),
            );
            unsubscribe(
                state.msg_ids.on_prepare_frame,
                Some(on_prepare_frame),
                ptr::null_mut(),
            );
            unsubscribe(
                state.msg_ids.on_action_changed,
                Some(on_action_changed),
                ptr::null_mut(),
            );
            release(state.msg_ids.on_game_start);
            release(state.msg_ids.on_game_end);
            release(state.msg_ids.on_prepare_frame);
            release(state.msg_ids.on_action_changed);
            release(state.msg_ids.get_vpx_api);
        }
    } else {
        error!("VPX did not expose UnsubscribeMsg/ReleaseMsgID at unload time");
    }
}

extern "C" fn on_game_start(_msg_id: u32, _context: *mut c_void, _data: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        info!("VPX event: OnGameStart");
        let cfg = config::current();
        info!(
            backend = ?cfg.backend,
            device_index = cfg.device_index,
            gain = cfg.gain,
            gain_trim = ?[cfg.gain_x, cfg.gain_y, cfg.gain_z],
            smoothing = ?cfg.smoothing,
            "spawning tracker session with current config"
        );
        start_session(&cfg);
    }));
}

/// Start the tracker session for the current game. Returns at once: the
/// device is opened, and retried until it answers, on the tracker thread.
fn start_session(cfg: &config::Config) {
    SESSION_STARTED.store(true, Ordering::Relaxed);
    match TrackerSession::spawn(cfg) {
        Ok(tracker) => {
            *GAME.lock() = Some(GameSession {
                tracker,
                baseline: None,
                applied: [0.0; 3],
                last_pose_ts: 0,
                last_pose_seen: Instant::now(),
                lockbar_held_since: None,
                recentered_this_hold: false,
                prerender_off: false,
                calib_notified: false,
                cab: None,
                ease: None,
                was_lost: true,
                was_absolute: false,
                last_written: None,
                host_edit_at: None,
            });
            info!(backend = ?cfg.backend, "tracker session started; opening the camera");
        }
        Err(err) => {
            warn!(?err, "tracker session failed to start; running passthrough");
            // Passthrough is the right behaviour, but a silent one: the
            // table plays with a fixed view and nothing tells the player
            // the camera is the reason.
            *PENDING_FAULT.lock() = Some(TrackingFault::NoCamera);
        }
    }
}

extern "C" fn on_game_end(_msg_id: u32, _context: *mut c_void, _data: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        info!("VPX event: OnGameEnd");
        // Drop joins the tracker thread and tears the device down.
        GAME.lock().take();
        // A fault raised in the last frames of a game has no one left to show
        // it to; carrying it over would surface it on the next table, about a
        // session that is already gone.
        PENDING_FAULT.lock().take();
    }));
}

extern "C" fn on_prepare_frame(_msg_id: u32, _context: *mut c_void, _data: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(apply_pose_to_view));
}

/// Observe the lockbar button (mapped on every cabinet): holding it
/// [`RECENTER_HOLD`] recenters the head-tracking baseline. The event is
/// observed, never consumed — VPX and the table keep seeing the button.
extern "C" fn on_action_changed(_msg_id: u32, _context: *mut c_void, data: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if data.is_null() {
            return;
        }
        // SAFETY: the host guarantees `data` points at a live VPXActionEvent
        // for the duration of this synchronous callback.
        let ev = unsafe { &*data.cast::<VPXActionEvent>() };
        if ev.action != VPXAction_VPXACTION_Lockbar {
            return;
        }
        let mut game_guard = GAME.lock();
        let Some(game) = game_guard.as_mut() else {
            return;
        };
        if ev.isPressed != 0 {
            if game.lockbar_held_since.is_none() {
                game.lockbar_held_since = Some(Instant::now());
                game.recentered_this_hold = false;
            }
        } else {
            game.lockbar_held_since = None;
            game.recentered_this_hold = false;
        }
    }));
}

fn apply_pose_to_view() {
    // 1. Snapshot the VPX API pointer (brief lock on STATE).
    let vpx_api_ptr = match STATE.lock().as_ref() {
        Some(s) => s.vpx_api,
        None => return,
    };
    if vpx_api_ptr.is_null() {
        return;
    }

    // 2. Hold the GAME lock for the rest. The tracker pose lookup is lock-free
    //    (ArcSwap), and OnPrepareFrame is single-threaded by VPX, so there is
    //    no contention.
    // Faults first, and before the GameSession check: the two cases that
    // matter most — no camera at all, and a tracker that died on startup —
    // are exactly the ones with no session to hang a message on.
    if let Some(fault) = PENDING_FAULT.lock().take() {
        // SAFETY: API pointer valid for the plugin session.
        let vpx = unsafe { &*vpx_api_ptr };
        if let Some(note) = fault_note(fault) {
            notify(vpx, &note, STARTUP_NOTE_MS, true);
        }
    }

    // Switched back on mid-game: no `OnGameStart` is coming for this load,
    // and a frame being prepared means a game is running.
    if !SESSION_STARTED.load(Ordering::Relaxed) {
        info!("plugin loaded during a game; starting the tracker session now");
        start_session(&config::current());
    }

    let mut game_guard = GAME.lock();
    let Some(game) = game_guard.as_mut() else {
        return;
    };

    // The tracker thread gave up. Tear the session down rather than keep a
    // dead one standing: its pose will never move again, and the static
    // prerendering we disabled for it stays off for the rest of the table.
    // The message goes through PENDING_FAULT so it lands next frame, once
    // this session is gone.
    if let Some(fault) = game.tracker.take_fault() {
        *PENDING_FAULT.lock() = Some(fault);
        let prerender_off = game.prerender_off;
        *game_guard = None;
        drop(game_guard);
        if prerender_off {
            restore_static_prerendering(vpx_api_ptr);
        }
        return;
    }

    // Still waiting for the camera: say why, once per change of reason. The
    // session keeps retrying on its own, so the note says what to do, not
    // "restart the table".
    if let Some(reason) = game.tracker.take_notice() {
        // SAFETY: API pointer valid for the plugin session.
        let vpx = unsafe { &*vpx_api_ptr };
        if let Some(note) = wait_note(reason) {
            notify(vpx, &note, STARTUP_NOTE_MS, true);
        }
    }

    // The camera answered: announce it, and only now turn the static
    // prerender off — a continuously moving camera invalidates that pass.
    if let Some(label) = game.tracker.take_went_live() {
        let backend = game.tracker.backend_name();
        info!(
            backend,
            device = label,
            "tracker session active (static prerender off)"
        );
        // SAFETY: API pointer valid for the plugin session.
        let vpx = unsafe { &*vpx_api_ptr };
        if let Some(disable) = vpx.DisableStaticPrerendering {
            // SAFETY: plain int argument per the FFI contract.
            unsafe { disable(1) };
            game.prerender_off = true;
        }
        let mut view = VPXViewSetupDef::default();
        if let Some(getter) = vpx.GetActiveViewSetup {
            // SAFETY: getter follows the FFI contract; we own `view`.
            unsafe { getter(&raw mut view) };
        }
        let geo = STATE
            .lock()
            .as_ref()
            .and_then(|s| s.pref_path.clone())
            .map(|p| crate::plugin::host_settings::read_cab_geometry(&p))
            .unwrap_or_default();
        log_view_setup(&view);
        let setup = SetupCheck::read(&view, &geo);
        if let Some(note) = startup_note(label, setup) {
            notify(vpx, &note, STARTUP_NOTE_MS, !setup.is_ok());
        }
    }

    // SAFETY: vpx_api_ptr was set non-null at load time and the host keeps
    // the API live through the plugin session.
    let vpx = unsafe { &*vpx_api_ptr };
    let Some(getter) = vpx.GetActiveViewSetup else {
        return;
    };
    let Some(setter) = vpx.SetActiveViewSetup else {
        return;
    };

    if let Some((note, needs_action)) = RELOCATE_NOTE.lock().take() {
        notify(vpx, &note, STARTUP_NOTE_MS, needs_action);
    }

    // Camera-pose notification, once the tracker thread's RGB anchor
    // calibration lands (a few seconds into the game, or never).
    if !game.calib_notified
        && let Some(calib) = game.tracker.calibration()
    {
        game.calib_notified = true;
        // Read the host's own numbers back so the notification can show what
        // the pose was computed from, not just what came out of it.
        let mut view = VPXViewSetupDef::default();
        // SAFETY: getter follows the FFI contract; we own `view`.
        unsafe { getter(&raw mut view) };
        game.cab = locate_cab(game.tracker.backend_name(), &calib);
        if let Some(note) =
            camera_pose_note(game.tracker.backend_name(), &calib, view.screenInclination)
        {
            notify(vpx, &note, STARTUP_NOTE_MS, false);
        }
    }

    // Long-press recenter: re-baseline on the CURRENT head position and
    // reset the smoothing filter so the new neutral isn't dragged from
    // the old smoothed state. One recenter per hold.
    if let Some(held) = game.lockbar_held_since
        && !game.recentered_this_hold
        && held.elapsed() >= RECENTER_HOLD
    {
        game.baseline = None;
        game.applied = [0.0; 3];
        game.tracker.reset_filter();
        game.recentered_this_hold = true;
        info!("lockbar long-press: head-tracking recentered");
        notify(vpx, c"Head tracking recentered", 2000, false);
    }

    let pose = game.tracker.latest_pose();

    // Staleness: backends only publish when they SEE the player, so an
    // unchanged sample means lost tracking (looked away, left the cab).
    if pose.timestamp_us != game.last_pose_ts {
        game.last_pose_ts = pose.timestamp_us;
        game.last_pose_seen = Instant::now();
    }
    // A head this far from the sensor is not a player at the cabinet: someone
    // walking off, or a tracker latched onto the background. Following it
    // zoomed the table out to nothing; treat it as lost instead.
    let mut lost = pose.confidence <= 0.0
        || game.last_pose_seen.elapsed() > TRACKING_STALE
        || pose.position_mm[2] > MAX_PLAYER_DISTANCE_MM;

    let mut view = VPXViewSetupDef::default();
    // SAFETY: `view` is a valid out-pointer; getter follows the FFI contract.
    unsafe { getter(&raw mut view) };

    // The host moved the view itself: someone is adjusting the POV or the
    // player position in the in-game settings. Fighting them every frame is
    // what made the view go wild, so step aside: their view becomes the
    // authored one, and tracking waits until the edits stop.
    let host_view = [view.viewX, view.viewY, view.viewZ];
    let host_edited = game
        .last_written
        .is_some_and(|w| w.iter().zip(host_view).any(|(a, b)| (a - b).abs() > 1e-3));
    if host_edited {
        if game.host_edit_at.is_none() {
            info!("view changed by the host: head tracking holds off while it is edited");
        }
        game.host_edit_at = Some(Instant::now());
        if let Some(b) = game.baseline.as_mut() {
            b.view_xyz = host_view;
        }
        game.applied = [0.0; 3];
    }
    if let Some(at) = game.host_edit_at {
        if at.elapsed() < HOST_EDIT_HOLD {
            game.last_written = Some(host_view);
            return;
        }
        game.host_edit_at = None;
        game.ease = Some((Instant::now(), game.applied));
    }

    // Read the live config every frame. The lock is uncontended (only the
    // VPX settings UI ever takes a write lock, and that's rare), so this
    // is essentially a memcpy.
    let cfg = config::current();

    // Absolute placement: the head in the cabinet frame, which is VPX's own
    // player frame. Only the Window layout has a player position to set.
    let absolute =
        if cfg.absolute_placement && ViewMode::from_i32(view.viewMode) == ViewMode::Window {
            game.cab.map(|cab| cab.to_cab_mm(pose.position_mm))
        } else {
            None
        };
    if let Some(head) = absolute
        && !in_player_box(head)
    {
        lost = true;
    }

    let Some(baseline) = game.baseline else {
        if lost {
            return; // nothing to do until the first stable pose
        }
        // First frame with a real pose: capture both anchors and skip
        // applying any delta — the table's authored POV stands.
        game.baseline = Some(Baseline {
            pose: *pose,
            view_xyz: [view.viewX, view.viewY, view.viewZ],
        });
        info!(
            x = pose.position_mm[0],
            y = pose.position_mm[1],
            z = pose.position_mm[2],
            view_mode = view.viewMode,
            "tracker baseline captured"
        );
        // A layout other than Window was already reported by the startup
        // note, which checks the whole setup once the camera answers.
        return;
    };

    // A new kind of target eases in from wherever the view is now, instead
    // of jumping there.
    if !lost && (game.was_lost || game.was_absolute != absolute.is_some()) {
        game.ease = Some((Instant::now(), game.applied));
    }
    game.was_lost = lost;
    game.was_absolute = absolute.is_some();

    if lost {
        // Glide calmly back toward the authored POV instead of freezing
        // on the last offset.
        game.applied = game.applied.map(|v| v * LOST_DECAY);
    } else {
        // Apply the user's BaselineOffset before computing the delta so
        // the offset acts as a manual recenter of the neutral pose, not
        // a post-gain bias.
        let mut adjusted_baseline_pose = baseline.pose;
        adjusted_baseline_pose.position_mm[0] += cfg.baseline_offset_x_mm;
        adjusted_baseline_pose.position_mm[1] += cfg.baseline_offset_y_mm;
        adjusted_baseline_pose.position_mm[2] += cfg.baseline_offset_z_mm;

        // The layout mode and the player→view rotation both come from the
        // HOST's view setup — nothing about the screen geometry is asked
        // of the user.
        let params = MappingParams {
            invert: [cfg.invert_x, cfg.invert_y, cfg.invert_z],
            mode: ViewMode::from_i32(view.viewMode),
            window_rot_rad: window_player_rotation(&view),
        };
        let delta = pose_delta_to_view_delta(&pose, &adjusted_baseline_pose, &params);
        // Master gain times the per-axis trim. Keeping the master as one
        // number means a config that only ever set `Gain` behaves exactly as
        // it did; the trims default to 1.0 and cost a multiply.
        let target = match absolute {
            Some(head) => {
                let placed = player_to_view(head, &view);
                std::array::from_fn(|i| placed[i] - baseline.view_xyz[i])
            }
            None => [
                delta.dx * cfg.gain * cfg.gain_x,
                delta.dy * cfg.gain * cfg.gain_y,
                delta.dz * cfg.gain * cfg.gain_z,
            ],
        };
        game.applied = match game.ease {
            Some((since, from)) if since.elapsed() < EASE => {
                let k = since.elapsed().as_secs_f32() / EASE.as_secs_f32();
                let k = k * k * (3.0 - 2.0 * k);
                std::array::from_fn(|i| from[i] + (target[i] - from[i]) * k)
            }
            _ => {
                game.ease = None;
                target
            }
        };
    }

    view.viewX = baseline.view_xyz[0] + game.applied[0];
    view.viewY = baseline.view_xyz[1] + game.applied[1];
    view.viewZ = baseline.view_xyz[2] + game.applied[2];

    // SAFETY: setter follows the FFI contract; we own `view`.
    unsafe { setter(&raw mut view) };
    game.last_written = Some([view.viewX, view.viewY, view.viewZ]);
}

/// The rotation VPX's `SetViewPosFromPlayerPosition` applies between the
/// real-world player frame and the stored `viewX/Y/Z` (playfield-plane)
/// frame: `atan2(windowTopZOfs − windowBottomZOfs, table_length) −
/// screenInclination`. The table length isn't exposed, but
/// `GetRealToVirtualScale` makes `CMTOVPU(realToVirtualScale ·
/// screenWidth_cm)` the HYPOTENUSE `√(L² + ΔZ²)`, so the slope is
/// `asin(ΔZ / hyp)`. Degenerate host data (unset screen size or scale)
/// falls back to the physical inclination alone.
fn window_player_rotation(view: &VPXViewSetupDef) -> f32 {
    if ViewMode::from_i32(view.viewMode) != ViewMode::Window {
        return 0.0;
    }
    let dz = view.windowTopZOfs - view.windowBottomZOfs;
    let hyp = crate::camera::units::mm_to_vpu(view.realToVirtualScale * view.screenWidth * 10.0);
    let slope = if hyp > 1.0 && hyp.abs() > dz.abs() {
        (dz / hyp).asin()
    } else {
        0.0
    };
    slope - view.screenInclination.to_radians()
}

/// A player position (mm, VPX player frame: origin at the bottom centre of
/// the screen) as `viewX/Y/Z`, with the host's own maths
/// (`ViewSetup::SetViewPosFromPlayerPosition`).
fn player_to_view(player_mm: [f32; 3], view: &VPXViewSetupDef) -> [f32; 3] {
    use crate::camera::units::mm_to_vpu;
    let (s, c) = window_player_rotation(view).sin_cos();
    let (y, z) = (mm_to_vpu(player_mm[1]), mm_to_vpu(player_mm[2]));
    let bottom = if view.realToVirtualScale > 0.0 {
        view.windowBottomZOfs * view.sceneScaleY / view.realToVirtualScale
    } else {
        view.windowBottomZOfs
    };
    [
        mm_to_vpu(player_mm[0]),
        y * c - z * s,
        y * s + z * c + bottom,
    ]
}

fn in_player_box(head: [f32; 3]) -> bool {
    head.iter()
        .zip(PLAYER_BOX_MM)
        .all(|(v, (lo, hi))| (lo..=hi).contains(v))
}

/// Build the one-shot startup notification: the camera the plugin tracks
/// on and the VPX settings the head-tracking experience depends on. The
/// camera-pose line arrives later, once the live anchor calibration lands.
/// Hand VPX back its static prerendering.
///
/// We disable it when a session starts, because a continuously moving camera
/// invalidates the pass. A session that has died moves nothing, so leaving it
/// off would cost the rest of the table its optimisation for no benefit.
fn restore_static_prerendering(vpx_ptr: *mut VPXPluginAPI) {
    if vpx_ptr.is_null() {
        return;
    }
    // SAFETY: API pointer valid for the plugin session.
    if let Some(disable) = unsafe { (*vpx_ptr).DisableStaticPrerendering } {
        // SAFETY: plain int argument per the FFI contract.
        unsafe { disable(0) };
    }
}

/// Shows `note` on the playfield for `ms` milliseconds, unless the
/// `Notifications` setting hides this kind of message.
fn notify(vpx: &VPXPluginAPI, note: &std::ffi::CStr, ms: i32, is_error: bool) {
    if !config::current().notifications.shows(is_error) {
        return;
    }
    if let Some(push) = vpx.PushNotification {
        // SAFETY: NUL-terminated string kept alive across the call; the API
        // is live for the plugin session.
        unsafe { push(note.as_ptr(), ms) };
    }
}

/// The player-facing wording for what the plugin-folder check did, and
/// whether the player has to act.
fn relocate_note(outcome: &super::relocate::Outcome) -> Option<(std::ffi::CString, bool)> {
    use super::relocate::Outcome;
    let (text, needs_action) = match outcome {
        Outcome::Nothing => return None,
        Outcome::Moved { to } => (
            format!(
                "Head tracking moved to your plugin folder {} so VPX updates keep it. Active from the next VPX start.",
                to.display()
            ),
            false,
        ),
        Outcome::OldCopyDisabled { kept } => (
            format!(
                "An old Head tracking copy in VPX's plugins folder was hiding the one in {}. It is disabled: restart VPX to use the new one.",
                kept.display()
            ),
            true,
        ),
        Outcome::NeedsManualMove { from, to, why } => (
            format!(
                "Head tracking: move {} to {} so VPX updates keep it ({why}).",
                from.display(),
                to.display()
            ),
            true,
        ),
    };
    std::ffi::CString::new(text).ok().map(|c| (c, needs_action))
}

/// The player-facing wording for a [`TrackingFault`].
///
/// Every sentence a player reads is built in this module, not in the backend
/// that detected the problem — a backend returns a cause, and the cause is
/// worded here. That is the seam a translation catalogue plugs into later:
/// one `match` per language rather than prose scattered across the trackers.
fn fault_note(fault: TrackingFault) -> Option<std::ffi::CString> {
    let text = match fault {
        TrackingFault::NoCamera => {
            "Head tracking off: no camera was found. Check that the Kinect or webcam is \
             plugged in and powered, that nothing else is using it, and that its driver \
             is installed — then restart the table."
        }
        TrackingFault::IrStreamBusy => {
            "Head tracking off: the Kinect's infrared stream cannot be opened because its \
             camera stream is already in use. Close whatever else is holding the Kinect \
             (the head-tracking demo, a capture tool) and restart the table."
        }
    };
    std::ffi::CString::new(text).ok()
}

/// What a player reads while the session waits for its camera. Each one
/// says the wait ends by itself, because it does.
fn wait_note(reason: WaitReason) -> Option<std::ffi::CString> {
    let text = match reason {
        WaitReason::NoCamera => {
            "Head tracking is waiting for a camera: none answered yet. Check that the \
             Kinect or webcam is plugged in and powered and that its driver is installed. \
             Tracking starts by itself as soon as it answers."
        }
        WaitReason::DeviceBusy => {
            "Head tracking is waiting: another program is using the camera (the \
             head-tracking demo, a capture tool, another VPX). Close it and tracking \
             starts by itself."
        }
        WaitReason::NotResponding => {
            "Head tracking is waiting: the Kinect v2 is not responding. Unplug the \
             Kinect's power adapter for 10 seconds and plug it back in; tracking starts \
             by itself, no reboot needed."
        }
    };
    std::ffi::CString::new(text).ok()
}

/// The view the table starts from, in the log only. A window set too high
/// (a wrong glass height, oversized outer walls) hides the back of the
/// playfield in the Window layout, and nothing else in the log tells that
/// apart from a tracking problem.
fn log_view_setup(view: &VPXViewSetupDef) {
    let cm = |vpu: f32| crate::camera::units::vpu_to_mm(vpu) / 10.0;
    info!(
        layout = ?ViewMode::from_i32(view.viewMode),
        rotation_deg = view.viewportRotation,
        window_top_cm = cm(view.windowTopZOfs),
        window_bottom_cm = cm(view.windowBottomZOfs),
        view_x_cm = cm(view.viewX),
        view_y_cm = cm(view.viewY),
        view_z_cm = cm(view.viewZ),
        view_h_ofs = view.viewHOfs,
        view_v_ofs = view.viewVOfs,
        scale_x = view.sceneScaleX,
        scale_y = view.sceneScaleY,
        scale_z = view.sceneScaleZ,
        screen_inclination_deg = view.screenInclination,
        "table view setup"
    );
}

/// The VPX settings head tracking depends on, as found when the camera
/// answered. Each `false` is one thing for the player to fix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SetupCheck {
    /// The table plays in the Window POV layout (the only one with true
    /// in-table parallax: Camera/Legacy slide the whole render instead).
    window_layout: bool,
    /// The Window layout is not turned away from the player.
    rotation_ok: bool,
    /// `LockbarWidth` was measured, not left at VPX's default.
    lockbar_width: bool,
    /// `ScreenInclination` was entered.
    screen_inclination: bool,
}

/// Whether the Window layout's rotation is certainly not the 0 it should be.
///
/// VPX used to report the table's own setting. Since vpinball 23ea0be81
/// (10.9.0 RC1) it reports the rotation applied to the output, where a setting
/// of 0 reads 0 on a portrait display and 270 on a landscape one. The plugin
/// API has no build number to tell the two apart, so 270 is left alone: it is
/// either a wrong setting on an older VPX or a right one on a newer VPX.
fn is_turned_away(rotation_deg: f32) -> bool {
    let turn = rotation_deg.rem_euclid(360.0);
    (45.0..225.0).contains(&turn)
}

impl SetupCheck {
    fn read(view: &VPXViewSetupDef, geo: &crate::plugin::host_settings::CabGeometry) -> Self {
        let window_layout = ViewMode::from_i32(view.viewMode) == ViewMode::Window;
        Self {
            window_layout,
            // Rotation only means something once the layout is Window; one
            // line at a time keeps the note short.
            rotation_ok: !window_layout || !is_turned_away(view.viewportRotation),
            lockbar_width: geo.lockbar_width_set,
            screen_inclination: geo.screen_inclination_set,
        }
    }

    fn is_ok(self) -> bool {
        self.window_layout && self.rotation_ok && self.lockbar_width && self.screen_inclination
    }
}

/// The note shown once the camera answers: just the camera when the setup is
/// right, plus one line per setting still to fix otherwise.
fn startup_note(device: &str, setup: SetupCheck) -> Option<std::ffi::CString> {
    let mut text = format!("Head tracking: {device} active");
    if !setup.window_layout {
        text.push_str("\nSet this table's POV layout to 'Window' for true in-table parallax");
    }
    if !setup.rotation_ok {
        text.push_str("\nSet the 'Window' POV rotation to 0");
    }
    if !setup.lockbar_width {
        text.push_str("\nEnter your lockbar width (Cabinet settings)");
    }
    if !setup.screen_inclination {
        text.push_str("\nEnter your screen inclination (Cabinet settings)");
    }
    std::ffi::CString::new(text).ok()
}

/// What the cabinet is located from: the intrinsics of the stream the anchor
/// was found in, and the lockbar width VPX has for this cabinet.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
fn calib_inputs(
    backend: &str,
    calib: &crate::tracker::session::CameraCalibration,
) -> Option<(anchor::CameraIntrinsics, f32)> {
    let cfg = config::current();
    let pref_path = STATE.lock().as_ref()?.pref_path.clone();
    let lockbar_mm = pref_path
        .as_deref()
        .map(crate::plugin::host_settings::read_cab_geometry)
        .unwrap_or_default()
        .lockbar_width_mm;
    // Real factory intrinsics when the device provides them (Kinect v2);
    // demo-validated nominals otherwise (±0-3 % against tape measures).
    let [fx, fy, cx, cy] = calib.calibration_intrinsics.unwrap_or_else(|| {
        let fx = if backend.starts_with("kinect-v1") {
            525.0
        } else if cfg.webcam_focal_px > 0.0 {
            cfg.webcam_focal_px
        } else {
            calib.frame_w as f32 * crate::tracker::pipeline::WEBCAM_FX_PER_WIDTH
        };
        [
            fx,
            fx,
            calib.frame_w as f32 * 0.5,
            calib.frame_h as f32 * 0.5,
        ]
    });
    let intr = anchor::CameraIntrinsics { fx, fy, cx, cy };
    let lockbar = if lockbar_mm > 0.0 {
        lockbar_mm
    } else {
        crate::calibration::LOCKBAR_WIDTH_MM
    };
    Some((intr, lockbar))
}

/// The cabinet frame absolute placement measures the head against. Refused
/// when the outline rebuilds out of square: the frame would be as wrong as
/// the camera-pose note says the figures are.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
fn locate_cab(
    backend: &str,
    calib: &crate::tracker::session::CameraCalibration,
) -> Option<CabFrame> {
    let (intr, lockbar) = calib_inputs(backend, calib)?;
    let pose = anchor::camera_pose(&calib.geometry, &intr, lockbar)?;
    if (pose.rect_angle_deg - 90.0).abs() > 3.0 {
        warn!(
            rect_angle = pose.rect_angle_deg,
            "cabinet out of square: absolute placement stays off"
        );
        return None;
    }
    let cab = anchor::cab_frame(&calib.geometry, &intr, lockbar)?;
    let cam = cab.camera_mm();
    info!(
        camera_x_mm = cam[0],
        camera_y_mm = cam[1],
        camera_z_mm = cam[2],
        "cabinet located: absolute placement available"
    );
    Some(cab)
}

#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
fn locate_cab(
    _backend: &str,
    _calib: &crate::tracker::session::CameraCalibration,
) -> Option<CabFrame> {
    None
}

#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
type CabFrame = anchor::CabFrame;

/// Featureless builds (unit tests) never locate a cabinet.
#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
#[derive(Debug, Clone, Copy)]
struct CabFrame;

#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
impl CabFrame {
    fn to_cab_mm(self, p: [f32; 3]) -> [f32; 3] {
        p
    }
}

/// Camera pose derived from the LIVE anchor calibration + the host's
/// lockbar width, formatted for the VPX notification.
#[cfg(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam"))]
fn camera_pose_note(
    backend: &str,
    calib: &crate::tracker::session::CameraCalibration,
    screen_incl_deg: f32,
) -> Option<std::ffi::CString> {
    let (intr, lockbar) = calib_inputs(backend, calib)?;
    let fx = intr.fx;
    let pose = anchor::camera_pose(&calib.geometry, &intr, lockbar)?;
    // The log gets every field with its own name, so a support thread can
    // read the pose without the reader having to know the struct.
    let fields = pose
        .report()
        .into_iter()
        .map(|f| format!("{}={}", f.label, f.value))
        .collect::<Vec<_>>()
        .join(" ");
    info!(
        %fields,
        lockbar_mm = lockbar,
        screen_incl_deg,
        fx,
        score = calib.score,
        "live anchor calibration: camera pose"
    );
    // Same sentence the demo prints under its table — one wording, one place
    // to be wrong. A webcam's focal is a nominal guess, so its distances are
    // marked approximate.
    let approx = if backend.starts_with("webcam") {
        "approx. "
    } else {
        ""
    };
    let mut text = format!(
        "Head tracking: {approx}{}\nFrom VPX: lockbar {:.1} cm, playfield incline {:.1}\u{b0}",
        pose.describe(),
        lockbar / 10.0,
        screen_incl_deg,
    );
    // Out of square means the rails and the lockbar did not come back
    // perpendicular, which only two things can cause: a focal length that does
    // not belong to the frame the outline was found in, or an outline that
    // does not follow the real cabinet. Explicitly NOT the lockbar width —
    // that scales the distances and cannot bend the shape. Worth interrupting
    // for, because nothing else in the game will ever say so.
    if (pose.rect_angle_deg - 90.0).abs() > 3.0 {
        // A Kinect reports its own focal, so on those there is only one
        // suspect left. A webcam's is a nominal guess and stays one.
        let suspects = if calib.calibration_intrinsics.is_some() {
            "the outline it found does not follow the real rails"
        } else {
            "either the outline it found does not follow the real rails, or \
             this camera's focal length is not the assumed one"
        };
        text.push_str(&format!(
            "\nThe cabinet rebuilds at {:.0}\u{b0} instead of 90\u{b0}, so these figures are \
             off: {suspects}. Recalibrating, or sharing a capture from the demo, is what \
             fixes it — the lockbar width is not the cause.",
            pose.rect_angle_deg,
        ));
    } else if config::current().absolute_placement {
        text.push_str("\nAbsolute placement on: the view now follows where your head really is.");
    }
    std::ffi::CString::new(text).ok()
}

#[cfg(not(any(feature = "kinect-v1", feature = "kinect-v2", feature = "webcam")))]
fn camera_pose_note(
    _backend: &str,
    _calib: &crate::tracker::session::CameraCalibration,
    _screen_incl_deg: f32,
) -> Option<std::ffi::CString> {
    None
}

fn init_tracing_once() {
    use std::sync::OnceLock;
    static GUARD: OnceLock<()> = OnceLock::new();
    GUARD.get_or_init(|| {
        use tracing_subscriber::layer::SubscriberExt;
        use tracing_subscriber::util::SubscriberInitExt;

        // Two layers stacked on the registry:
        //   * `fmt` to stderr — kept for headless dev (`headtracking-demo`)
        //     and as a fallback when VPX's LoggingPluginAPI isn't reachable
        //     (no host listener, plugin loaded outside VPX, etc.)
        //   * `VpxLogLayer` — forwards every event into VPX's console
        //     once `super::logging::resolve_and_install` has run.
        // Order doesn't matter: each layer decides independently whether
        // to emit. The env filter applies globally.
        let filter = tracing_subscriber::EnvFilter::try_from_env("HEADTRACKING_LOG")
            .unwrap_or_else(|_| {
                tracing_subscriber::EnvFilter::new(super::logging::DEFAULT_LOG_FILTER)
            });
        let fmt_layer = tracing_subscriber::fmt::layer().with_target(false);
        let _ = tracing_subscriber::registry()
            .with(filter)
            .with(fmt_layer)
            .with(super::logging::VpxLogLayer)
            .try_init();
    });
}

/// Decode a VPX path (`VPXInfo::path` / `prefPath`, `VPXTableInfo::path`).
///
/// The host owns the pointer only until the next API call. On Windows the
/// bytes are the process ANSI code page (UTF-8 when the process code page
/// is 65001). Everywhere else they are already a filesystem path.
fn host_native_path(p: *const std::ffi::c_char) -> Option<std::path::PathBuf> {
    if p.is_null() {
        return None;
    }
    // SAFETY: host guarantees a NUL-terminated string for this call.
    let bytes = unsafe { std::ffi::CStr::from_ptr(p) }.to_bytes();
    if bytes.is_empty() {
        return None;
    }
    #[cfg(windows)]
    {
        use std::os::windows::ffi::OsStringExt;
        let wide = acp_to_wide(bytes).unwrap_or_else(|| {
            String::from_utf8_lossy(bytes)
                .encode_utf16()
                .collect::<Vec<_>>()
        });
        return Some(std::path::PathBuf::from(std::ffi::OsString::from_wide(
            &wide,
        )));
    }
    #[cfg(not(windows))]
    {
        use std::os::unix::ffi::OsStrExt;
        Some(std::path::PathBuf::from(std::ffi::OsStr::from_bytes(bytes)))
    }
}

/// Process ANSI code page → UTF-16. `dwFlags` stays 0: `MB_ERR_INVALID_CHARS`
/// is illegal for the legacy ANSI pages and makes the call fail.
#[cfg(windows)]
fn acp_to_wide(bytes: &[u8]) -> Option<Vec<u16>> {
    unsafe extern "system" {
        fn MultiByteToWideChar(
            code_page: u32,
            flags: u32,
            mb: *const u8,
            mb_len: i32,
            wide: *mut u16,
            wide_len: i32,
        ) -> i32;
    }
    const CP_ACP: u32 = 0;
    unsafe {
        let n = MultiByteToWideChar(
            CP_ACP,
            0,
            bytes.as_ptr(),
            bytes.len() as i32,
            ptr::null_mut(),
            0,
        );
        if n <= 0 {
            return None;
        }
        let mut wide = vec![0u16; n as usize];
        let n2 = MultiByteToWideChar(
            CP_ACP,
            0,
            bytes.as_ptr(),
            bytes.len() as i32,
            wide.as_mut_ptr(),
            n,
        );
        if n2 <= 0 {
            return None;
        }
        wide.truncate(n2 as usize);
        Some(wide)
    }
}

#[derive(Debug, thiserror::Error)]
enum LoadError {
    #[error("MsgPluginAPI is missing required function: {0}")]
    MissingFunction(&'static str),
    #[error("host did not expose VPXPluginAPI (no responder for VPX/GetAPI, {0})")]
    NoVpxApi(&'static str),
    #[error("unsupported VPX plugin API: {0}")]
    Api(#[from] AdoptError),
}

/// The folder of the loaded plugin library.
fn own_dir() -> Option<std::path::PathBuf> {
    own_library_path()?.parent().map(std::path::Path::to_owned)
}

#[cfg(unix)]
fn own_library_path() -> Option<std::path::PathBuf> {
    use std::os::unix::ffi::OsStrExt;
    #[repr(C)]
    struct DlInfo {
        dli_fname: *const std::ffi::c_char,
        dli_fbase: *mut std::ffi::c_void,
        dli_sname: *const std::ffi::c_char,
        dli_saddr: *mut std::ffi::c_void,
    }
    unsafe extern "C" {
        fn dladdr(addr: *const std::ffi::c_void, info: *mut DlInfo) -> i32;
    }
    let mut info = DlInfo {
        dli_fname: std::ptr::null(),
        dli_fbase: std::ptr::null_mut(),
        dli_sname: std::ptr::null(),
        dli_saddr: std::ptr::null_mut(),
    };
    // SAFETY: any address inside this library is valid for dladdr; `info`
    // is a valid out-pointer.
    let ok = unsafe { dladdr(own_dir as *const std::ffi::c_void, &raw mut info) };
    if ok == 0 || info.dli_fname.is_null() {
        return None;
    }
    // SAFETY: dladdr returned a NUL-terminated path owned by the loader.
    let bytes = unsafe { std::ffi::CStr::from_ptr(info.dli_fname) }.to_bytes();
    Some(std::path::PathBuf::from(std::ffi::OsStr::from_bytes(bytes)))
}

#[cfg(windows)]
fn own_library_path() -> Option<std::path::PathBuf> {
    use std::os::windows::ffi::OsStringExt;
    unsafe extern "system" {
        fn GetModuleHandleExW(flags: u32, name: *const u16, module: *mut isize) -> i32;
        fn GetModuleFileNameW(module: isize, name: *mut u16, size: u32) -> u32;
    }
    const FROM_ADDRESS: u32 = 0x4;
    const UNCHANGED_REFCOUNT: u32 = 0x2;
    let mut module = 0isize;
    // SAFETY: FROM_ADDRESS takes any address inside the module; the
    // refcount is left alone so nothing needs freeing.
    let ok = unsafe {
        GetModuleHandleExW(
            FROM_ADDRESS | UNCHANGED_REFCOUNT,
            own_dir as *const u16,
            &raw mut module,
        )
    };
    if ok == 0 {
        return None;
    }
    let mut buf = vec![0u16; 32768];
    // SAFETY: `buf` holds `buf.len()` u16s.
    let n = unsafe { GetModuleFileNameW(module, buf.as_mut_ptr(), buf.len() as u32) } as usize;
    if n == 0 || n >= buf.len() {
        return None;
    }
    Some(std::path::PathBuf::from(std::ffi::OsString::from_wide(
        &buf[..n],
    )))
}

#[cfg(test)]
mod tests {
    use super::{
        SetupCheck, TrackingFault, VPXViewSetupDef, WaitReason, fault_note, host_native_path,
        in_player_box, player_to_view, startup_note, wait_note,
    };
    use crate::camera::units::{mm_to_vpu, vpu_to_mm};
    use crate::plugin::host_settings::CabGeometry;

    fn window_view(incline_deg: f32) -> VPXViewSetupDef {
        VPXViewSetupDef {
            viewMode: 2,
            screenInclination: incline_deg,
            windowBottomZOfs: 100.0,
            windowTopZOfs: 100.0,
            sceneScaleY: 1.2,
            realToVirtualScale: 1.5,
            screenWidth: 100.0,
            ..Default::default()
        }
    }

    /// A flat screen leaves the player position as it is, raised by the
    /// window's bottom height, as VPX does.
    #[test]
    fn player_position_on_a_flat_screen() {
        let v = player_to_view([50.0, -300.0, 600.0], &window_view(0.0));
        assert!((v[0] - mm_to_vpu(50.0)).abs() < 1e-3);
        assert!((v[1] - mm_to_vpu(-300.0)).abs() < 1e-3);
        assert!((v[2] - (mm_to_vpu(600.0) + 100.0 * 1.2 / 1.5)).abs() < 1e-3);
    }

    /// Undoing it with VPX's `GetPlayerPositionFromViewPos` gives the player
    /// position back on a tilted screen.
    #[test]
    fn player_position_round_trips_through_vpx_inverse() {
        let view = window_view(6.5);
        let p = [-40.0, -250.0, 650.0];
        let v = player_to_view(p, &view);
        // VPX: rotate by −(slope − inclination); the slope is 0 here.
        let a = 6.5f32.to_radians();
        let (s, c) = a.sin_cos();
        let z = v[2] - 100.0 * 1.2 / 1.5;
        let back = [v[0], v[1] * c - z * s, v[1] * s + z * c].map(vpu_to_mm);
        for i in 0..3 {
            assert!((back[i] - p[i]).abs() < 0.05, "{back:?} vs {p:?}");
        }
    }

    #[test]
    fn player_box_rejects_the_far_wall() {
        assert!(in_player_box([0.0, -300.0, 600.0]));
        assert!(!in_player_box([0.0, -2500.0, 600.0]));
        assert!(!in_player_box([0.0, -300.0, 2000.0]));
    }

    #[test]
    fn host_native_path_keeps_an_ascii_pref_path() {
        let raw = c"C:\\Users\\player\\AppData\\Roaming\\VPinballX\\10.8\\";
        let path = host_native_path(raw.as_ptr()).expect("path");
        assert_eq!(
            path,
            std::path::PathBuf::from(r"C:\Users\player\AppData\Roaming\VPinballX\10.8\")
        );
    }

    /// Every cause must have wording a player can act on. `fault_note`
    /// matches exhaustively, so a new variant cannot compile without one —
    /// but it can compile with an empty or useless one, and a blank
    /// notification reads as "nothing happened" rather than "tracking is off".
    #[test]
    fn every_tracking_fault_has_something_to_say() {
        // The list a new `TrackingFault` has to join; the assertions below are
        // what stop it shipping without wording a player can act on.
        for fault in [TrackingFault::IrStreamBusy, TrackingFault::NoCamera] {
            let note = fault_note(fault).unwrap_or_else(|| panic!("no wording for {fault:?}"));
            let text = note.to_str().expect("utf-8");
            assert!(text.len() > 40, "{fault:?}: {text:?}");
            assert!(
                text.starts_with("Head tracking off"),
                "a fault note has to open by saying tracking stopped: {text:?}"
            );
        }
    }

    /// Every wait reason has wording, and none of it asks for a reboot or a
    /// table restart: the session recovers by itself.
    #[test]
    fn every_wait_reason_has_a_self_healing_note() {
        for reason in [
            WaitReason::NoCamera,
            WaitReason::DeviceBusy,
            WaitReason::NotResponding,
        ] {
            let note = wait_note(reason).unwrap_or_else(|| panic!("no wording for {reason:?}"));
            let text = note.to_str().expect("utf-8");
            assert!(text.contains("by itself"), "{reason:?}: {text}");
            assert!(!text.contains("restart the table"), "{reason:?}: {text}");
            assert!(
                !text.to_lowercase().contains("reboot your"),
                "{reason:?}: {text}"
            );
        }
    }

    fn measured_cab() -> CabGeometry {
        CabGeometry {
            lockbar_width_set: true,
            screen_inclination_set: true,
            ..CabGeometry::default()
        }
    }

    #[test]
    fn a_ready_setup_only_names_the_camera() {
        let setup = SetupCheck::read(&window_view(13.0), &measured_cab());
        assert!(setup.is_ok());
        let note = startup_note("Kinect v2", setup).unwrap();
        assert_eq!(note.to_str().unwrap(), "Head tracking: Kinect v2 active");
    }

    #[test]
    fn the_note_lists_only_what_is_missing() {
        let view = VPXViewSetupDef {
            viewMode: 1,
            viewportRotation: 270.0,
            ..window_view(13.0)
        };
        let geo = CabGeometry {
            lockbar_width_set: true,
            ..CabGeometry::default()
        };
        let setup = SetupCheck::read(&view, &geo);
        assert!(!setup.is_ok());
        let note = startup_note("Kinect v2", setup).unwrap();
        let note = note.to_str().unwrap();
        assert!(note.contains("'Window'"));
        // Rotation is not asked about until the layout is Window.
        assert!(!note.contains("rotation"));
        assert!(!note.contains("lockbar"));
        assert!(note.contains("screen inclination"));
    }

    #[test]
    fn a_rotated_window_layout_is_reported() {
        let rotation_ok = |deg: f32| {
            let view = VPXViewSetupDef {
                viewportRotation: deg,
                ..window_view(13.0)
            };
            SetupCheck::read(&view, &measured_cab()).rotation_ok
        };
        assert!(!rotation_ok(90.0));
        assert!(!rotation_ok(180.0));
        assert!(rotation_ok(0.0));
        assert!(rotation_ok(360.0));
        // A setting of 0 on a landscape display, as VPX 10.9.0 RC1 reports it.
        assert!(rotation_ok(270.0));
        assert!(rotation_ok(-90.0));
    }
}
