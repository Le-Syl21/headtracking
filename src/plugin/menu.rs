//! "Help and links" page in the in-game menu of VPX (F12 > Plugins).
//!
//! VPX 10.9 lets a plugin add pages to that menu (`PagedUIPlugin.h`). Our
//! settings stay on their own page; this one holds the addresses. A host
//! without this API does not answer the message, and there is no page.

#![allow(non_snake_case)]

use std::ffi::{CStr, c_char, c_int, c_uint, c_void};
use std::ptr;

use super::vpx_sys::MsgPluginAPI;

const API_VERSION: c_int = 1;
const ITEM_MARKDOWN: c_int = 2;

const ID: &CStr = c"help";
const NAME: &CStr = c"Help and links";
const TEXT: &CStr = c"## Set it up\n\
  * Hardware: [le-syl21.github.io/headtracking/hardware.html](https://le-syl21.github.io/headtracking/hardware.html)\n\
  * Questions and answers: [le-syl21.github.io/headtracking/faq.html](https://le-syl21.github.io/headtracking/faq.html)\n\
\n\
## A question, a problem\n\
  * Discord: [discord.gg/yE8zJytwGf](https://discord.gg/yE8zJytwGf)\n\
  * GitHub: [github.com/Le-Syl21/headtracking](https://github.com/Le-Syl21/headtracking)\n\
\n\
## Help us\n\
Captures of your cabinet make the tracking better for everybody: [how to contribute](https://le-syl21.github.io/headtracking/contribute.html).\n";

/// `PagedUIItemDef`, up to its last member that every kind of item has.
#[repr(C)]
struct ItemDef {
    kind: c_int,
    id: *const c_char,
    label: *const c_char,
    tooltip: *const c_char,
}

#[repr(C)]
struct PageInfo {
    id: *const c_char,
    title: *const c_char,
    info: *const c_char,
}

#[repr(C)]
struct SheetDef {
    version: c_int,
    id: *const c_char,
    name: *const c_char,
    description: *const c_char,
    context: *mut c_void,
    GetPageCount: unsafe extern "C" fn(*mut c_void) -> c_uint,
    GetPageInfo: unsafe extern "C" fn(*mut c_void, c_uint, *mut PageInfo),
    GetItemCount: unsafe extern "C" fn(*mut c_void, *const c_char) -> c_uint,
    GetItems: unsafe extern "C" fn(*mut c_void, *const c_char, *mut ItemDef),
    /// BeginEdit, CommitEdit, EndEdit, IsDirty: for pages with values to save
    edit: [*const c_void; 4],
    isRoot: c_int,
}

#[repr(C)]
struct PagedUIPluginAPI {
    version: c_int,
    RegisterSheet: unsafe extern "C" fn(u32, *const SheetDef),
    UnregisterSheet: unsafe extern "C" fn(u32, *const c_char),
}

unsafe extern "C" fn page_count(_: *mut c_void) -> c_uint {
    1
}

unsafe extern "C" fn page_info(_: *mut c_void, _: c_uint, info: *mut PageInfo) {
    // SAFETY: the host gives a structure to fill.
    unsafe {
        info.write(PageInfo {
            id: ID.as_ptr(),
            title: NAME.as_ptr(),
            info: ptr::null(),
        });
    }
}

/// A single item: its size then does not matter, should it change in a next
/// version of the host.
unsafe extern "C" fn item_count(_: *mut c_void, _: *const c_char) -> c_uint {
    1
}

unsafe extern "C" fn items(_: *mut c_void, _: *const c_char, item: *mut ItemDef) {
    // SAFETY: the host gives a zeroed structure, longer than ours.
    unsafe {
        item.write(ItemDef {
            kind: ITEM_MARKDOWN,
            id: c"links".as_ptr(),
            label: TEXT.as_ptr(),
            tooltip: ptr::null(),
        });
    }
}

/// The table of functions of the menu, if the host has it.
fn menu(api: &MsgPluginAPI, endpoint_id: u32) -> Option<&'static PagedUIPluginAPI> {
    let (get_id, broadcast, release) = (api.GetMsgID?, api.BroadcastMsg?, api.ReleaseMsgID?);
    let mut found: *const PagedUIPluginAPI = ptr::null();
    // SAFETY: valid host functions; the answer to this message is a pointer
    // to a table that lives as long as the host.
    unsafe {
        let id = get_id(c"PagedUI".as_ptr(), c"GetAPI:1".as_ptr());
        broadcast(endpoint_id, id, (&raw mut found).cast());
        release(id);
        found.as_ref().filter(|ui| ui.version == API_VERSION)
    }
}

/// Add the page. Call from the API thread, at load.
pub fn open(api: &MsgPluginAPI, endpoint_id: u32) {
    let Some(ui) = menu(api, endpoint_id) else {
        return;
    };
    let sheet = SheetDef {
        version: API_VERSION,
        id: ID.as_ptr(),
        name: NAME.as_ptr(),
        description: c"Hardware, questions, Discord".as_ptr(),
        context: ptr::null_mut(),
        GetPageCount: page_count,
        GetPageInfo: page_info,
        GetItemCount: item_count,
        GetItems: items,
        edit: [ptr::null(); 4],
        isRoot: 0,
    };
    // SAFETY: the host copies the definition; the functions are static.
    unsafe { (ui.RegisterSheet)(endpoint_id, &raw const sheet) };
}

/// Remove the page. Call from the API thread, at unload.
pub fn close(api: &MsgPluginAPI, endpoint_id: u32) {
    if let Some(ui) = menu(api, endpoint_id) {
        // SAFETY: a page the host does not know is ignored.
        unsafe { (ui.UnregisterSheet)(endpoint_id, ID.as_ptr()) };
    }
}

#[cfg(all(test, target_pointer_width = "64"))]
mod tests {
    use super::*;
    use std::mem::offset_of;

    /// Offsets given by a C++ compiler for `PagedUIPlugin.h` (VPX, 2026-12-28).
    #[test]
    fn layout() {
        assert_eq!(
            [offset_of!(ItemDef, id), offset_of!(ItemDef, label)],
            [8, 16]
        );
        assert_eq!(size_of::<PageInfo>(), 24);
        assert_eq!(
            [
                size_of::<SheetDef>(),
                offset_of!(SheetDef, context),
                offset_of!(SheetDef, GetPageCount),
                offset_of!(SheetDef, GetItems),
                offset_of!(SheetDef, edit),
                offset_of!(SheetDef, isRoot),
            ],
            [112, 32, 40, 64, 72, 104]
        );
        assert_eq!(offset_of!(PagedUIPluginAPI, UnregisterSheet), 16);
    }
}
