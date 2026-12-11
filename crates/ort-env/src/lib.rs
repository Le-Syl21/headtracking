//! The process-wide ONNX Runtime environment.
//!
//! Since ort 2.0.0-rc.14 every `Session::builder` takes an `Environment`, and
//! ort allows exactly one per process: once built, a second `ort::init().build()`
//! fails even after the first one is dropped. `blazepose` and `anchor` both build
//! sessions, from the plugin, the demo and the examples, so they share this one.
//!
//! It is built on first use and never dropped. That is deliberate: a static is
//! not destroyed at process exit or DLL unload, so ONNX Runtime is never torn
//! down underneath a VPX that is still unloading plugins.

use std::sync::Mutex;

pub use ort::environment::Environment;

static ENV: Mutex<Option<Environment>> = Mutex::new(None);

/// The shared environment, built on the first call.
pub fn shared() -> ort::Result<Environment> {
    let mut slot = ENV.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some(env) = slot.as_ref() {
        return Ok(env.clone());
    }
    let env = ort::init().with_name("headtracking").build()?;
    *slot = Some(env.clone());
    Ok(env)
}

#[cfg(test)]
mod tests {
    #[test]
    fn every_call_returns_the_same_environment() {
        let a = super::shared().expect("first build");
        let b = super::shared().expect("second call reuses it");
        drop(a);
        let _c = super::shared().expect("still there after a clone is dropped");
        drop(b);
    }
}
