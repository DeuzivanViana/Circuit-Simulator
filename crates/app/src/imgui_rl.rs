//! Dear ImGui backend for raylib: feeds raylib input into an [`imgui::Context`] and
//! renders ImGui draw data through rlgl (same approach as rlImGui), so the UI shares
//! raylib's GL context and batches.

use std::path::Path;

use imgui::internal::RawWrapper;
use imgui::{BackendFlags, ConfigFlags, Context, DrawCmd, DrawCmdParams, FontConfig, FontGlyphRanges, FontId, FontSource, Key, MouseButton, MouseCursor, StyleColor, TextureId};
use raylib::ffi;
use raylib::ffi::KeyboardKey as K;

use crate::gfx::cstr;
use crate::theme;

/// Latin, Latin-1, Latin Extended-A/B, Greek (Ω, µ), punctuation, arrows, maths,
/// technical symbols, geometric shapes and dingbats (✓ ⚠).
static GLYPHS: [u32; 19] = [0x0020, 0x024F, 0x0370, 0x03FF, 0x2000, 0x206F, 0x20A0, 0x20CF, 0x2100, 0x214F, 0x2190, 0x21FF, 0x2200, 0x22FF, 0x25A0, 0x25FF, 0x2600, 0x27BF, 0];

/// Font handles; the first font added (Inter Medium 15 px) is ImGui's default.
pub struct UiFonts {
    pub bold: FontId,
    pub mono: FontId,
    pub big: FontId,
}

pub struct ImguiRl {
    pub ctx: Context,
    pub fonts: UiFonts,
    font_tex: ffi::Texture2D,
    keys_down: Vec<bool>,
    last_cursor: Option<MouseCursor>,
}

struct RaylibClipboard;

impl imgui::ClipboardBackend for RaylibClipboard {
    fn get(&mut self) -> Option<String> {
        unsafe {
            let p = ffi::GetClipboardText();
            if p.is_null() {
                None
            } else {
                Some(std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned())
            }
        }
    }
    fn set(&mut self, value: &str) {
        let c = cstr(value);
        unsafe { ffi::SetClipboardText(c.as_ptr()) }
    }
}

/// raylib key → ImGui key.
const KEYMAP: &[(K, Key)] = &[
    (K::KEY_TAB, Key::Tab),
    (K::KEY_LEFT, Key::LeftArrow),
    (K::KEY_RIGHT, Key::RightArrow),
    (K::KEY_UP, Key::UpArrow),
    (K::KEY_DOWN, Key::DownArrow),
    (K::KEY_PAGE_UP, Key::PageUp),
    (K::KEY_PAGE_DOWN, Key::PageDown),
    (K::KEY_HOME, Key::Home),
    (K::KEY_END, Key::End),
    (K::KEY_INSERT, Key::Insert),
    (K::KEY_DELETE, Key::Delete),
    (K::KEY_BACKSPACE, Key::Backspace),
    (K::KEY_SPACE, Key::Space),
    (K::KEY_ENTER, Key::Enter),
    (K::KEY_KP_ENTER, Key::KeypadEnter),
    (K::KEY_ESCAPE, Key::Escape),
    (K::KEY_LEFT_CONTROL, Key::LeftCtrl),
    (K::KEY_RIGHT_CONTROL, Key::RightCtrl),
    (K::KEY_LEFT_SHIFT, Key::LeftShift),
    (K::KEY_RIGHT_SHIFT, Key::RightShift),
    (K::KEY_LEFT_ALT, Key::LeftAlt),
    (K::KEY_RIGHT_ALT, Key::RightAlt),
    (K::KEY_LEFT_SUPER, Key::LeftSuper),
    (K::KEY_RIGHT_SUPER, Key::RightSuper),
    (K::KEY_A, Key::A),
    (K::KEY_C, Key::C),
    (K::KEY_V, Key::V),
    (K::KEY_X, Key::X),
    (K::KEY_Y, Key::Y),
    (K::KEY_Z, Key::Z),
    (K::KEY_F1, Key::F1),
    (K::KEY_F2, Key::F2),
    (K::KEY_F5, Key::F5),
    (K::KEY_PERIOD, Key::Period),
    (K::KEY_MINUS, Key::Minus),
];

fn rgba_f(c: ffi::Color, alpha: f32) -> [f32; 4] {
    [f32::from(c.r) / 255.0, f32::from(c.g) / 255.0, f32::from(c.b) / 255.0, f32::from(c.a) / 255.0 * alpha]
}

impl ImguiRl {
    /// Create the context, load the UI fonts from `assets/fonts` and upload the atlas.
    /// Must be called after the raylib window exists.
    pub fn new(assets: &Path, ini: Option<std::path::PathBuf>) -> Self {
        let mut ctx = Context::create();
        ctx.set_ini_filename(ini);
        ctx.set_clipboard_backend(RaylibClipboard);
        {
            let io = ctx.io_mut();
            io.config_flags |= ConfigFlags::DOCKING_ENABLE | ConfigFlags::NAV_ENABLE_KEYBOARD;
            io.backend_flags |= BackendFlags::HAS_MOUSE_CURSORS;
            io.config_windows_move_from_title_bar_only = true;
        }
        let read = |name: &str| std::fs::read(assets.join("fonts").join(name)).ok();
        let cfg = |size: f32| FontConfig { glyph_ranges: FontGlyphRanges::from_slice(&GLYPHS), oversample_h: 2, oversample_v: 2, size_pixels: size, ..FontConfig::default() };
        let add = |ctx: &mut Context, data: &Option<Vec<u8>>, size: f32| match data {
            Some(d) => ctx.fonts().add_font(&[FontSource::TtfData { data: d, size_pixels: size, config: Some(cfg(size)) }]),
            None => ctx.fonts().add_font(&[FontSource::DefaultFontData { config: None }]),
        };
        let medium = read("Inter-Medium.otf");
        let semi = read("Inter-SemiBold.otf");
        let mono = read("JetBrainsMono-Regular.ttf");
        add(&mut ctx, &medium, 15.0);
        let fonts = UiFonts { bold: add(&mut ctx, &semi, 15.0), mono: add(&mut ctx, &mono, 14.0), big: add(&mut ctx, &semi, 20.0) };
        let font_tex = unsafe {
            let atlas = ctx.fonts();
            let tex = atlas.build_rgba32_texture();
            let img = ffi::Image {
                data: tex.data.as_ptr() as *mut _,
                width: tex.width as i32,
                height: tex.height as i32,
                mipmaps: 1,
                format: ffi::PixelFormat::PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 as i32,
            };
            let t = ffi::LoadTextureFromImage(img);
            ffi::SetTextureFilter(t, ffi::TextureFilter::TEXTURE_FILTER_BILINEAR as i32);
            t
        };
        ctx.fonts().tex_id = TextureId::new(font_tex.id as usize);
        apply_theme(&mut ctx);
        Self { ctx, fonts, font_tex, keys_down: vec![false; KEYMAP.len()], last_cursor: Some(MouseCursor::Arrow) }
    }

    /// Feed this frame's input. `mouse_hidden`: the 3D camera owns the mouse (cursor
    /// disabled), so ImGui must not see it.
    pub fn prepare_frame(&mut self, mouse_hidden: bool) {
        let io = self.ctx.io_mut();
        unsafe {
            io.display_size = [ffi::GetScreenWidth() as f32, ffi::GetScreenHeight() as f32];
            let dpi = ffi::GetWindowScaleDPI();
            io.display_framebuffer_scale = [dpi.x.max(1.0), dpi.y.max(1.0)];
            io.delta_time = ffi::GetFrameTime().max(1e-4);

            if mouse_hidden {
                io.add_mouse_pos_event([-f32::MAX, -f32::MAX]);
            } else {
                let m = ffi::GetMousePosition();
                io.add_mouse_pos_event([m.x, m.y]);
            }
            for (rl, im) in [(0, MouseButton::Left), (1, MouseButton::Right), (2, MouseButton::Middle)] {
                if ffi::IsMouseButtonPressed(rl) {
                    io.add_mouse_button_event(im, true);
                } else if ffi::IsMouseButtonReleased(rl) {
                    io.add_mouse_button_event(im, false);
                }
            }
            let w = ffi::GetMouseWheelMoveV();
            if !mouse_hidden && (w.x != 0.0 || w.y != 0.0) {
                io.add_mouse_wheel_event([w.x, w.y]);
            }

            let down = |k: K| ffi::IsKeyDown(k as i32);
            io.add_key_event(Key::ModCtrl, down(K::KEY_LEFT_CONTROL) || down(K::KEY_RIGHT_CONTROL));
            io.add_key_event(Key::ModShift, down(K::KEY_LEFT_SHIFT) || down(K::KEY_RIGHT_SHIFT));
            io.add_key_event(Key::ModAlt, down(K::KEY_LEFT_ALT) || down(K::KEY_RIGHT_ALT));
            io.add_key_event(Key::ModSuper, down(K::KEY_LEFT_SUPER) || down(K::KEY_RIGHT_SUPER));
            for (i, (rl, im)) in KEYMAP.iter().enumerate() {
                let d = down(*rl);
                if d != self.keys_down[i] {
                    self.keys_down[i] = d;
                    io.add_key_event(*im, d);
                }
            }
            loop {
                let c = ffi::GetCharPressed();
                if c == 0 {
                    break;
                }
                if let Some(ch) = char::from_u32(c as u32) {
                    io.add_input_character(ch);
                }
            }
        }
    }

    /// Apply the cursor shape ImGui asks for (only while it owns the mouse).
    pub fn update_cursor(&mut self, owns_mouse: bool) {
        let want = if owns_mouse { self.ctx.mouse_cursor() } else { Some(MouseCursor::Arrow) };
        if want == self.last_cursor {
            return;
        }
        self.last_cursor = want;
        use ffi::MouseCursor as C;
        let c = match want {
            None => {
                unsafe { ffi::HideCursor() };
                return;
            }
            Some(MouseCursor::TextInput) => C::MOUSE_CURSOR_IBEAM,
            Some(MouseCursor::ResizeAll) => C::MOUSE_CURSOR_RESIZE_ALL,
            Some(MouseCursor::ResizeNS) => C::MOUSE_CURSOR_RESIZE_NS,
            Some(MouseCursor::ResizeEW) => C::MOUSE_CURSOR_RESIZE_EW,
            Some(MouseCursor::ResizeNESW) => C::MOUSE_CURSOR_RESIZE_NESW,
            Some(MouseCursor::ResizeNWSE) => C::MOUSE_CURSOR_RESIZE_NWSE,
            Some(MouseCursor::Hand) => C::MOUSE_CURSOR_POINTING_HAND,
            Some(MouseCursor::NotAllowed) => C::MOUSE_CURSOR_NOT_ALLOWED,
            _ => C::MOUSE_CURSOR_DEFAULT,
        };
        unsafe {
            if ffi::IsCursorHidden() && !ffi::IsCursorOnScreen() {
                return;
            }
            ffi::ShowCursor();
            ffi::SetMouseCursor(c as i32);
        }
    }

    /// Render the finished frame. Call inside BeginDrawing, after the 3D pass.
    pub fn render(&mut self) {
        let draw_data = self.ctx.render();
        unsafe {
            ffi::rlDrawRenderBatchActive();
            ffi::rlDisableBackfaceCulling();
            ffi::rlDisableDepthTest();
            let off = draw_data.display_pos;
            for list in draw_data.draw_lists() {
                let vtx = list.vtx_buffer();
                let idx = list.idx_buffer();
                for cmd in list.commands() {
                    match cmd {
                        DrawCmd::Elements { count, cmd_params: DrawCmdParams { clip_rect, texture_id, vtx_offset, idx_offset } } => {
                            let x = (clip_rect[0] - off[0]).floor();
                            let y = (clip_rect[1] - off[1]).floor();
                            let w = (clip_rect[2] - clip_rect[0]).ceil();
                            let h = (clip_rect[3] - clip_rect[1]).ceil();
                            if w <= 0.0 || h <= 0.0 {
                                continue;
                            }
                            ffi::BeginScissorMode(x as i32, y as i32, w as i32, h as i32);
                            let tex = texture_id.id() as u32;
                            ffi::rlBegin(ffi::RL_TRIANGLES as i32);
                            ffi::rlSetTexture(tex);
                            let mut i = 0;
                            while i + 3 <= count {
                                if ffi::rlCheckRenderBatchLimit(3) {
                                    ffi::rlBegin(ffi::RL_TRIANGLES as i32);
                                    ffi::rlSetTexture(tex);
                                }
                                for k in 0..3 {
                                    let v = &vtx[vtx_offset + idx[idx_offset + i + k] as usize];
                                    ffi::rlColor4ub(v.col[0], v.col[1], v.col[2], v.col[3]);
                                    ffi::rlTexCoord2f(v.uv[0], v.uv[1]);
                                    ffi::rlVertex2f(v.pos[0], v.pos[1]);
                                }
                                i += 3;
                            }
                            ffi::rlEnd();
                            ffi::rlDrawRenderBatchActive();
                            ffi::EndScissorMode();
                        }
                        DrawCmd::ResetRenderState => {}
                        DrawCmd::RawCallback { callback, raw_cmd } => callback(list.raw(), raw_cmd),
                    }
                }
            }
            ffi::rlSetTexture(0);
            ffi::rlDisableScissorTest();
            ffi::rlEnableBackfaceCulling();
        }
    }
}

impl Drop for ImguiRl {
    fn drop(&mut self) {
        unsafe { ffi::UnloadTexture(self.font_tex) }
    }
}

/// Black-derived monochrome with the single teal accent.
fn apply_theme(ctx: &mut Context) {
    let s = ctx.style_mut();
    s.window_padding = [10.0, 10.0];
    s.frame_padding = [8.0, 5.0];
    s.item_spacing = [8.0, 6.0];
    s.item_inner_spacing = [6.0, 4.0];
    s.cell_padding = [6.0, 3.0];
    s.indent_spacing = 14.0;
    s.scrollbar_size = 11.0;
    s.grab_min_size = 9.0;
    s.window_rounding = 6.0;
    s.child_rounding = 5.0;
    s.frame_rounding = 4.0;
    s.popup_rounding = 5.0;
    s.scrollbar_rounding = 6.0;
    s.grab_rounding = 3.0;
    s.tab_rounding = 4.0;
    s.window_border_size = 1.0;
    s.frame_border_size = 0.0;
    s.popup_border_size = 1.0;
    s.tab_border_size = 0.0;
    s.window_title_align = [0.0, 0.5];

    use theme::*;
    let c = |col: ffi::Color| rgba_f(col, 1.0);
    let a = |col: ffi::Color, alpha: f32| rgba_f(col, alpha);
    let set = |s: &mut imgui::Style, k: StyleColor, v: [f32; 4]| s.colors[k as usize] = v;
    set(s, StyleColor::Text, c(TEXT));
    set(s, StyleColor::TextDisabled, c(TEXT_FAINT));
    set(s, StyleColor::WindowBg, a(BG1, 0.97));
    set(s, StyleColor::ChildBg, [0.0, 0.0, 0.0, 0.0]);
    set(s, StyleColor::PopupBg, a(BG2, 0.98));
    set(s, StyleColor::Border, c(LINE));
    set(s, StyleColor::BorderShadow, [0.0; 4]);
    set(s, StyleColor::FrameBg, c(BG2));
    set(s, StyleColor::FrameBgHovered, c(BG3));
    set(s, StyleColor::FrameBgActive, c(BG4));
    set(s, StyleColor::TitleBg, c(BG0));
    set(s, StyleColor::TitleBgActive, c(BG0));
    set(s, StyleColor::TitleBgCollapsed, c(BG0));
    set(s, StyleColor::MenuBarBg, c(BG0));
    set(s, StyleColor::ScrollbarBg, [0.0; 4]);
    set(s, StyleColor::ScrollbarGrab, c(BG3));
    set(s, StyleColor::ScrollbarGrabHovered, c(BG4));
    set(s, StyleColor::ScrollbarGrabActive, c(ACCENT_DIM));
    set(s, StyleColor::CheckMark, c(ACCENT));
    set(s, StyleColor::SliderGrab, c(ACCENT_DIM));
    set(s, StyleColor::SliderGrabActive, c(ACCENT));
    set(s, StyleColor::Button, c(BG3));
    set(s, StyleColor::ButtonHovered, c(BG4));
    set(s, StyleColor::ButtonActive, c(ACCENT_DIM));
    set(s, StyleColor::Header, c(BG3));
    set(s, StyleColor::HeaderHovered, c(BG4));
    set(s, StyleColor::HeaderActive, c(ACCENT_BG));
    set(s, StyleColor::Separator, c(LINE));
    set(s, StyleColor::SeparatorHovered, c(ACCENT_DIM));
    set(s, StyleColor::SeparatorActive, c(ACCENT));
    set(s, StyleColor::ResizeGrip, [0.0; 4]);
    set(s, StyleColor::ResizeGripHovered, c(ACCENT_DIM));
    set(s, StyleColor::ResizeGripActive, c(ACCENT));
    set(s, StyleColor::Tab, c(BG0));
    set(s, StyleColor::TabHovered, c(BG3));
    set(s, StyleColor::TabActive, c(BG2));
    set(s, StyleColor::TabUnfocused, c(BG0));
    set(s, StyleColor::TabUnfocusedActive, c(BG1));
    set(s, StyleColor::DockingPreview, a(ACCENT, 0.45));
    set(s, StyleColor::DockingEmptyBg, [0.0; 4]);
    set(s, StyleColor::PlotLines, c(ACCENT));
    set(s, StyleColor::PlotLinesHovered, c(TEXT));
    set(s, StyleColor::PlotHistogram, c(ACCENT_DIM));
    set(s, StyleColor::PlotHistogramHovered, c(ACCENT));
    set(s, StyleColor::TableHeaderBg, c(BG2));
    set(s, StyleColor::TableBorderStrong, c(LINE));
    set(s, StyleColor::TableBorderLight, a(LINE, 0.6));
    set(s, StyleColor::TableRowBg, [0.0; 4]);
    set(s, StyleColor::TableRowBgAlt, [1.0, 1.0, 1.0, 0.025]);
    set(s, StyleColor::TextSelectedBg, a(ACCENT, 0.3));
    set(s, StyleColor::DragDropTarget, c(ACCENT));
    set(s, StyleColor::NavHighlight, c(ACCENT));
    set(s, StyleColor::NavWindowingHighlight, c(ACCENT));
    set(s, StyleColor::ModalWindowDimBg, [0.0, 0.0, 0.0, 0.55]);
}
