//! VPX plugin integration: FFI entry points, message bus glue, lifecycle state.

pub mod ffi;
pub mod host_api;
pub mod host_settings;
pub mod logging;
pub mod menu;
pub mod messages;
pub mod relocate;
pub mod vpx_sys;
pub mod vpx_sys_v0;
