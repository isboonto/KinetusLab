//! Windows taskbar: each program window gets its own taskbar button with its own icon.
//!
//! KinetusLab's windows (KinetusLab, Analysis, Model Editor, Scopes) are one process, so Windows
//! would group them under one button with one icon. [`tag`] gives a window its own
//! AppUserModelID (its own taskbar group) and its program's large icon, from the icon resources
//! that `build.rs` embeds in the executable (`assets/*.ico`, ids in [`ICON_MUJOCO_LAB`] …).
//! Called every frame from the window's viewport; after the first success it only checks that
//! the window still exists. Elsewhere than Windows it does nothing.
//!
//! It also colours each window's title bar (Windows 11; older Windows ignores it), so the windows
//! are told apart at a glance and KinetusLab's (closing it quits the program) is not mistaken for
//! Analysis (user note 2026-12-13): see [`caption_colours`].

pub const ICON_MUJOCO_LAB: u16 = 1;
pub const ICON_ANALYSIS: u16 = 2;
pub const ICON_MODEL_EDITOR: u16 = 3;
pub const ICON_SCOPES: u16 = 4;
/// in julia_editor.exe
pub const ICON_JULIA_LAB: u16 = 1;

/// The title-bar colours (background, text) of the window whose title starts with `title`: the main
/// KinetusLab window strong blue with white text, the others light tints of their program-row icons.
pub fn caption_colours(title: &str) -> Option<([u8; 3], [u8; 3])> {
    const DARK: [u8; 3] = [0x1a, 0x1a, 0x1a];
    Some(match title {
        "KinetusLab — " => ([0x1f, 0x5f, 0xc4], [0xff, 0xff, 0xff]),
        "Analysis — " => ([0xd2, 0xee, 0xe9], DARK),
        "Model Editor — " => ([0xfc, 0xe3, 0xc8], DARK),
        "Scopes — " => ([0xdc, 0xef, 0xd8], DARK),
        "Julia Editor — " => ([0xe7, 0xdc, 0xf7], DARK),
        "3-D view — " => ([0xdc, 0xe7, 0xf7], DARK),
        _ => return None,
    })
}

/// Tag the top-level window of this process whose title starts with `title`: its own taskbar
/// group `app_id` (None: the program's own) and the large icon `icon` from the resources.
pub fn tag(title: &str, app_id: Option<&str>, icon: u16) {
    #[cfg(windows)]
    win::tag(title, app_id, icon);
    #[cfg(not(windows))]
    let _ = (title, app_id, icon);
}

#[cfg(windows)]
mod win {
    use std::collections::HashMap;
    use std::ffi::c_void;
    use std::sync::Mutex;

    type Hwnd = isize;

    #[repr(C)]
    struct Guid(u32, u16, u16, [u8; 8]);
    #[repr(C)]
    struct PropertyKey {
        fmtid: Guid,
        pid: u32,
    }
    /// PROPVARIANT holding a VT_LPWSTR (24 bytes on 64-bit Windows)
    #[repr(C)]
    struct PropVariant {
        vt: u16,
        r: [u16; 3],
        ptr: *const u16,
        pad: usize,
    }
    #[repr(C)]
    struct PropertyStoreVtbl {
        query_interface: usize,
        add_ref: usize,
        release: unsafe extern "system" fn(*mut c_void) -> u32,
        get_count: usize,
        get_at: usize,
        get_value: usize,
        set_value: unsafe extern "system" fn(*mut c_void, *const PropertyKey, *const PropVariant) -> i32,
        commit: unsafe extern "system" fn(*mut c_void) -> i32,
    }

    const IID_IPROPERTYSTORE: Guid = Guid(0x886d8eeb, 0x8cf2, 0x4446, [0x8d, 0x02, 0xcd, 0xba, 0x1d, 0xbd, 0xcf, 0x99]);
    const PKEY_APPUSERMODEL_ID: PropertyKey =
        PropertyKey { fmtid: Guid(0x9f4c2855, 0x9f79, 0x4b39, [0xa8, 0xd0, 0xe1, 0xd4, 0x2d, 0xe1, 0xd5, 0xf3]), pid: 5 };
    const VT_LPWSTR: u16 = 31;
    const WM_SETICON: u32 = 0x0080;
    const ICON_BIG: usize = 1;
    const IMAGE_ICON: u32 = 1;

    #[link(name = "user32")]
    unsafe extern "system" {
        fn EnumWindows(cb: unsafe extern "system" fn(Hwnd, isize) -> i32, lparam: isize) -> i32;
        fn GetWindowThreadProcessId(hwnd: Hwnd, pid: *mut u32) -> u32;
        fn GetWindowTextW(hwnd: Hwnd, buf: *mut u16, n: i32) -> i32;
        fn IsWindow(hwnd: Hwnd) -> i32;
        fn SendMessageW(hwnd: Hwnd, msg: u32, w: usize, l: isize) -> isize;
        fn LoadImageW(inst: isize, name: *const u16, typ: u32, cx: i32, cy: i32, flags: u32) -> isize;
        fn GetSystemMetrics(i: i32) -> i32;
    }
    #[link(name = "dwmapi")]
    unsafe extern "system" {
        fn DwmSetWindowAttribute(hwnd: Hwnd, attr: u32, value: *const c_void, size: u32) -> i32;
    }
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetModuleHandleW(name: *const u16) -> isize;
        fn GetCurrentProcessId() -> u32;
    }
    #[link(name = "shell32")]
    unsafe extern "system" {
        fn SHGetPropertyStoreForWindow(hwnd: Hwnd, riid: *const Guid, ppv: *mut *mut c_void) -> i32;
    }

    /// the window tagged per title
    static TAGGED: Mutex<Option<HashMap<String, Hwnd>>> = Mutex::new(None);

    fn title_of(hwnd: Hwnd) -> String {
        let mut buf = [0u16; 256];
        let n = unsafe { GetWindowTextW(hwnd, buf.as_mut_ptr(), buf.len() as i32) };
        String::from_utf16_lossy(&buf[..n.max(0) as usize])
    }

    fn find(title: &str) -> Option<Hwnd> {
        struct Search {
            pid: u32,
            title: String,
            found: Option<Hwnd>,
        }
        unsafe extern "system" fn each(hwnd: Hwnd, l: isize) -> i32 {
            let s = unsafe { &mut *(l as *mut Search) };
            let mut pid = 0;
            unsafe { GetWindowThreadProcessId(hwnd, &mut pid) };
            if pid == s.pid && title_of(hwnd).starts_with(&s.title) {
                s.found = Some(hwnd);
                return 0;
            }
            1
        }
        let mut s = Search { pid: unsafe { GetCurrentProcessId() }, title: title.to_string(), found: None };
        unsafe { EnumWindows(each, &mut s as *mut Search as isize) };
        s.found
    }

    pub fn tag(title: &str, app_id: Option<&str>, icon: u16) {
        let mut guard = TAGGED.lock().unwrap_or_else(|e| e.into_inner());
        let map = guard.get_or_insert_with(HashMap::new);
        if let Some(&h) = map.get(title) {
            if unsafe { IsWindow(h) } != 0 && title_of(h).starts_with(title) {
                return;
            }
        }
        let Some(hwnd) = find(title) else { return };
        map.insert(title.to_string(), hwnd);
        unsafe {
            if let Some(id) = app_id {
                let mut store: *mut c_void = std::ptr::null_mut();
                if SHGetPropertyStoreForWindow(hwnd, &IID_IPROPERTYSTORE, &mut store) >= 0 && !store.is_null() {
                    let vtbl = &**(store as *const *const PropertyStoreVtbl);
                    let wide: Vec<u16> = id.encode_utf16().chain(Some(0)).collect();
                    let v = PropVariant { vt: VT_LPWSTR, r: [0; 3], ptr: wide.as_ptr(), pad: 0 };
                    (vtbl.set_value)(store, &PKEY_APPUSERMODEL_ID, &v);
                    (vtbl.commit)(store);
                    (vtbl.release)(store);
                }
            }
            // the title bar's colours (DWMWA_BORDER_COLOR 34, CAPTION_COLOR 35, TEXT_COLOR 36; COLORREF 0x00BBGGRR)
            if let Some((bg, fg)) = super::caption_colours(title) {
                let cr = |c: [u8; 3]| c[0] as u32 | (c[1] as u32) << 8 | (c[2] as u32) << 16;
                for (attr, c) in [(34u32, bg), (35, bg), (36, fg)] {
                    let v = cr(c);
                    DwmSetWindowAttribute(hwnd, attr, &v as *const u32 as *const c_void, 4);
                }
            }
            // the large icon (taskbar, Alt+Tab) at the system's size; egui sets only the small one
            let inst = GetModuleHandleW(std::ptr::null());
            let (cx, cy) = (GetSystemMetrics(11), GetSystemMetrics(12)); // SM_CXICON, SM_CYICON
            let h = LoadImageW(inst, icon as usize as *const u16, IMAGE_ICON, cx, cy, 0);
            if h != 0 {
                SendMessageW(hwnd, WM_SETICON, ICON_BIG, h);
            }
        }
    }
}
