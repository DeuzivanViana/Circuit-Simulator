//! 3D renderer: turns the project (boards, parts, traces, wires) into PBR draw calls
//! with a shadow map, label textures, live OLED textures and LED glow.

use std::collections::HashMap;
use std::path::Path;
use std::rc::Rc;

use cs_library::{Axis, Footprint, Library, Material, PadShape, ParamsExt, Shape, Tag};
use cs_project::{footprint_of, Id, PadRef, Part, Project, Snapshot};

use crate::camera::FlyCam;
use crate::gfx::*;
use crate::mesh;
use crate::shaders;
use crate::theme;

#[derive(Clone, Copy, PartialEq)]
pub enum MeshKind {
    Cube,
    Cyl,
    Dome,
    Quad,
    QuadRt,
    Desk,
    Board(Id),
}

#[derive(Clone, Copy)]
pub enum TexRef {
    None,
    Albedo(ffi::Texture2D),
    Unlit(ffi::Texture2D),
    Mask(ffi::Texture2D),
}

#[derive(Clone, Copy)]
pub struct Pbr {
    pub albedo: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    pub emissive: [f32; 3],
    pub tex: TexRef,
    pub uv: [f32; 2],
}

impl Pbr {
    pub fn solid(c: [u8; 3], metallic: f32, roughness: f32) -> Self {
        Self { albedo: [f32::from(c[0]) / 255.0, f32::from(c[1]) / 255.0, f32::from(c[2]) / 255.0, 1.0], metallic, roughness, emissive: [0.0; 3], tex: TexRef::None, uv: [1.0, 1.0] }
    }
    fn alpha(mut self, a: f32) -> Self {
        self.albedo[3] = a;
        self
    }
    fn glow(mut self, e: [f32; 3]) -> Self {
        self.emissive = e;
        self
    }
}

fn srgb_lin(c: u8) -> f32 {
    (f32::from(c) / 255.0).powf(2.2)
}

pub fn material_pbr(m: &Material) -> Pbr {
    match m {
        Material::Plastic(c) => Pbr::solid(*c, 0.0, 0.5),
        Material::Epoxy => Pbr::solid([24, 24, 26], 0.0, 0.62),
        Material::Ceramic(c) => Pbr::solid(*c, 0.0, 0.38),
        Material::Metal { color, roughness } => Pbr::solid(*color, 1.0, *roughness),
        Material::Tin => Pbr::solid([205, 206, 210], 1.0, 0.26),
        Material::Copper => Pbr::solid([214, 128, 86], 1.0, 0.3),
        Material::Gold => Pbr::solid([235, 186, 90], 1.0, 0.22),
        Material::Lens(c) => Pbr::solid(*c, 0.0, 0.08).alpha(0.72),
        Material::Bands { base, .. } => Pbr::solid(*base, 0.0, 0.45),
        Material::Screen => Pbr::solid([8, 9, 12], 0.0, 0.06),
        Material::Pcb(c) => Pbr::solid(*c, 0.0, 0.42),
        Material::Rubber(c) => Pbr::solid(*c, 0.0, 0.9),
    }
}

struct Item {
    mesh: MeshKind,
    model: Mat4,
    pbr: Pbr,
    cast: bool,
}

/// Interaction feedback to draw this frame.
#[derive(Default)]
pub struct Highlights {
    pub selected_parts: Vec<Id>,
    pub selected_board: Option<Id>,
    pub selected_wire: Option<usize>,
    pub selected_trace: Option<usize>,
    pub hover_part: Option<Id>,
    pub hover_pad: Option<PadRef>,
    pub net_pads: Vec<PadRef>,
    pub show_voltage: bool,
    pub ghost: Option<(Part, bool)>,
    pub rubber: Option<([f32; 3], [f32; 3])>,
    pub probes: Vec<PadRef>,
}

struct Locs {
    albedo: i32,
    metallic: i32,
    roughness: i32,
    emissive: i32,
    tex_mode: i32,
    uv: i32,
    view: i32,
    sun_dir: i32,
    sun_col: i32,
    sky: i32,
    ground: i32,
    fill_dir: i32,
    fill_col: i32,
    light_vp: i32,
    shadow_map: i32,
    shadows_on: i32,
    shadow_texel: i32,
    fog_col: i32,
    fog_den: i32,
}

pub struct Scene {
    shader: ffi::Shader,
    locs: Locs,
    material: ffi::Material,
    depth_material: ffi::Material,
    cube: ffi::Mesh,
    cyl: ffi::Mesh,
    dome: ffi::Mesh,
    quad: ffi::Mesh,
    quad_rt: ffi::Mesh,
    desk: ffi::Mesh,
    boards: HashMap<Id, ([f32; 3], ffi::Mesh)>,
    desk_tex: ffi::Texture2D,
    glow_tex: ffi::Texture2D,
    label_font: ffi::Font,
    labels: HashMap<String, ffi::RenderTexture2D>,
    oleds: HashMap<Id, (ffi::Texture2D, u64, usize, usize)>,
    fp_cache: HashMap<Id, (String, Rc<Footprint>)>,
    shadow_fbo: u32,
    shadow_tex: u32,
    shadow_size: i32,
    pub shadows: bool,
    items: Vec<Item>,
    transparent: Vec<Item>,
    glows: Vec<([f32; 3], f32, [u8; 3])>,
    lines: Vec<([f32; 3], [f32; 3], Color)>,
}

fn sun_world() -> [f32; 3] {
    norm3([-0.42, 0.55, -1.0])
}

impl Scene {
    pub fn new(assets: &Path) -> Self {
        unsafe {
            let vs = cstr(shaders::PBR_VS);
            let fs = cstr(shaders::PBR_FS);
            let shader = ffi::LoadShaderFromMemory(vs.as_ptr(), fs.as_ptr());
            let loc = |n: &str| {
                let c = cstr(n);
                ffi::GetShaderLocation(shader, c.as_ptr())
            };
            let locs = Locs {
                albedo: loc("albedoColor"),
                metallic: loc("metallic"),
                roughness: loc("roughness"),
                emissive: loc("emissive"),
                tex_mode: loc("texMode"),
                uv: loc("uvScale"),
                view: loc("viewPos"),
                sun_dir: loc("sunDir"),
                sun_col: loc("sunColor"),
                sky: loc("skyColor"),
                ground: loc("groundColor"),
                fill_dir: loc("fillDir"),
                fill_col: loc("fillColor"),
                light_vp: loc("lightVP"),
                shadow_map: loc("shadowMap"),
                shadows_on: loc("shadowsOn"),
                shadow_texel: loc("shadowTexel"),
                fog_col: loc("fogColor"),
                fog_den: loc("fogDensity"),
            };
            // raylib fills these automatically when drawing meshes.
            *shader.locs.add(ffi::ShaderLocationIndex::SHADER_LOC_MATRIX_MODEL as usize) = loc("matModel");
            *shader.locs.add(ffi::ShaderLocationIndex::SHADER_LOC_MATRIX_NORMAL as usize) = loc("matNormal");
            let mut material = ffi::LoadMaterialDefault();
            material.shader = shader;
            let dvs = cstr(shaders::DEPTH_VS);
            let dfs = cstr(shaders::DEPTH_FS);
            let mut depth_material = ffi::LoadMaterialDefault();
            depth_material.shader = ffi::LoadShaderFromMemory(dvs.as_ptr(), dfs.as_ptr());

            // Procedural desk mat texture: 100 mm tile with 10 mm grid and fine noise.
            let n = 512;
            let img = ffi::GenImagePerlinNoise(n, n, 0, 0, 6.0);
            let mut img = img;
            ffi::ImageColorContrast(&mut img, -85.0);
            ffi::ImageColorBrightness(&mut img, -112);
            for i in 0..=10 {
                let p = (i as f32 / 10.0 * n as f32) as i32;
                let c = if i % 5 == 0 { rgba(48, 54, 60, 255) } else { rgba(30, 34, 38, 255) };
                ffi::ImageDrawRectangle(&mut img, p.min(n - 1), 0, 1, n, c);
                ffi::ImageDrawRectangle(&mut img, 0, p.min(n - 1), n, 1, c);
            }
            let desk_tex = ffi::LoadTextureFromImage(img);
            ffi::UnloadImage(img);
            ffi::GenTextureMipmaps(&desk_tex as *const _ as *mut _);
            ffi::SetTextureFilter(desk_tex, ffi::TextureFilter::TEXTURE_FILTER_TRILINEAR as i32);
            ffi::SetTextureWrap(desk_tex, ffi::TextureWrap::TEXTURE_WRAP_REPEAT as i32);

            let g = ffi::GenImageGradientRadial(128, 128, 0.0, rgba(255, 255, 255, 255), rgba(0, 0, 0, 0));
            let glow_tex = ffi::LoadTextureFromImage(g);
            ffi::UnloadImage(g);
            ffi::SetTextureFilter(glow_tex, ffi::TextureFilter::TEXTURE_FILTER_BILINEAR as i32);

            let fpath = cstr(&assets.join("fonts/Inter-SemiBold.otf").to_string_lossy());
            let mut label_font = ffi::LoadFontEx(fpath.as_ptr(), 64, std::ptr::null_mut(), 0);
            if label_font.texture.id == 0 {
                label_font = ffi::GetFontDefault();
            }
            ffi::GenTextureMipmaps(&mut label_font.texture);
            ffi::SetTextureFilter(label_font.texture, ffi::TextureFilter::TEXTURE_FILTER_TRILINEAR as i32);

            let shadow_size = 4096;
            let shadow_fbo = ffi::rlLoadFramebuffer();
            let shadow_tex = ffi::rlLoadTextureDepth(shadow_size, shadow_size, false);
            ffi::rlFramebufferAttach(shadow_fbo, shadow_tex, ffi::rlFramebufferAttachType::RL_ATTACHMENT_DEPTH as i32, ffi::rlFramebufferAttachTextureType::RL_ATTACHMENT_TEXTURE2D as i32, 0);
            let shadows = ffi::rlFramebufferComplete(shadow_fbo);

            let desk = mesh::cube();
            // Desk uses the cube mesh with UVs scaled in the shader.
            Self {
                shader,
                locs,
                material,
                depth_material,
                cube: mesh::cube(),
                cyl: mesh::cylinder(36),
                dome: mesh::dome(32, 10),
                quad: mesh::quad(false),
                quad_rt: mesh::quad(true),
                desk,
                boards: HashMap::new(),
                desk_tex,
                glow_tex,
                label_font,
                labels: HashMap::new(),
                oleds: HashMap::new(),
                fp_cache: HashMap::new(),
                shadow_fbo,
                shadow_tex,
                shadow_size,
                shadows,
                items: Vec::new(),
                transparent: Vec::new(),
                glows: Vec::new(),
                lines: Vec::new(),
            }
        }
    }

    /// Footprint of a part, cached until its parameters change.
    pub fn footprint(&mut self, lib: &Library, part: &Part) -> Option<Rc<Footprint>> {
        let key = format!("{}|{:?}", part.def, part.params);
        if let Some((k, fp)) = self.fp_cache.get(&part.id) {
            if *k == key {
                return Some(fp.clone());
            }
        }
        let fp = Rc::new(footprint_of(lib, part)?);
        self.fp_cache.insert(part.id, (key, fp.clone()));
        Some(fp)
    }

    fn label(&mut self, text: &str) -> ffi::Texture2D {
        if let Some(rt) = self.labels.get(text) {
            return rt.texture;
        }
        unsafe {
            let c = cstr(text);
            let size = 56.0;
            let m = ffi::MeasureTextEx(self.label_font, c.as_ptr(), size, 1.0);
            let w = (m.x + 12.0).ceil() as i32;
            let h = (size * 1.2) as i32;
            let rt = ffi::LoadRenderTexture(w.max(4), h);
            ffi::BeginTextureMode(rt);
            ffi::ClearBackground(rgba(255, 255, 255, 0));
            ffi::DrawTextEx(self.label_font, c.as_ptr(), v2(6.0, (h as f32 - size) * 0.5), size, 1.0, rgba(255, 255, 255, 255));
            ffi::EndTextureMode();
            let mut tex = rt.texture;
            ffi::GenTextureMipmaps(&mut tex);
            ffi::SetTextureFilter(tex, ffi::TextureFilter::TEXTURE_FILTER_TRILINEAR as i32);
            let mut rt = rt;
            rt.texture = tex;
            self.labels.insert(text.to_string(), rt);
            tex
        }
    }

    fn oled_texture(&mut self, part: Id, frame: &cs_project::DisplayFrame) -> ffi::Texture2D {
        let entry = self.oleds.get(&part).copied();
        let tex = match entry {
            Some((t, _, w, h)) if w == frame.width && h == frame.height => t,
            _ => unsafe {
                if let Some((t, ..)) = entry {
                    ffi::UnloadTexture(t);
                }
                let img = ffi::GenImageColor(frame.width.max(1) as i32, frame.height.max(1) as i32, rgba(0, 0, 0, 255));
                let t = ffi::LoadTextureFromImage(img);
                ffi::UnloadImage(img);
                ffi::SetTextureFilter(t, ffi::TextureFilter::TEXTURE_FILTER_POINT as i32);
                self.oleds.insert(part, (t, u64::MAX, frame.width, frame.height));
                t
            },
        };
        let (_, ver, _, _) = self.oleds[&part];
        let key = frame.version ^ (u64::from(frame.lit) << 63) ^ (u64::from(frame.contrast) << 40);
        if ver != key && frame.width > 0 {
            let mut px = vec![0u8; frame.width * frame.height * 4];
            let k = 0.35 + 0.65 * f32::from(frame.contrast) / 255.0;
            for (i, p) in frame.pixels.iter().enumerate() {
                let y = i / frame.width;
                let c = if y < frame.split_row { frame.color_top } else { frame.color };
                let on = *p != 0 && frame.lit;
                let o = i * 4;
                if on {
                    px[o] = (f32::from(c[0]) * k) as u8;
                    px[o + 1] = (f32::from(c[1]) * k) as u8;
                    px[o + 2] = (f32::from(c[2]) * k) as u8;
                } else {
                    px[o..o + 3].copy_from_slice(&[3, 3, 4]);
                }
                px[o + 3] = 255;
            }
            unsafe { ffi::UpdateTexture(tex, px.as_ptr() as *const _) };
            self.oleds.get_mut(&part).unwrap().1 = key;
        }
        tex
    }

    fn board_mesh(&mut self, id: Id, size: [f32; 2], r: f32) -> MeshKind {
        let key = [size[0], size[1], r];
        let stale = self.boards.get(&id).map_or(true, |(k, _)| *k != key);
        if stale {
            if let Some((_, m)) = self.boards.remove(&id) {
                unsafe { ffi::UnloadMesh(m) };
            }
            self.boards.insert(id, (key, mesh::rounded_slab(size[0], size[1], r)));
        }
        MeshKind::Board(id)
    }

    fn push(&mut self, mesh: MeshKind, model: Mat4, pbr: Pbr) {
        let transparent = pbr.albedo[3] < 0.999 || matches!(pbr.tex, TexRef::Mask(_));
        let item = Item { mesh, model, pbr, cast: !transparent };
        if transparent {
            self.transparent.push(item);
        } else {
            self.items.push(item);
        }
    }

    /// Cylinder between two world points.
    fn push_segment(&mut self, a: [f32; 3], b: [f32; 3], d: f32, pbr: Pbr) {
        let dir = sub3(b, a);
        let l = len3(dir);
        if l < 1e-4 {
            return;
        }
        let z = scale3(dir, 1.0 / l);
        let helper = if z[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
        let x = norm3(cross3(helper, z));
        let y = cross3(z, x);
        let m = Mat4::basis(scale3(x, d), scale3(y, d), scale3(z, l), scale3(add3(a, b), 0.5));
        self.push(MeshKind::Cyl, m, pbr);
    }

    fn primitive(&mut self, frame: &Mat4, p: &cs_library::Primitive, pbr: Pbr) {
        let axis_rot = match p.axis {
            Axis::Z => Mat4::IDENTITY,
            Axis::X => Mat4::rot_y(std::f32::consts::FRAC_PI_2),
            Axis::Y => Mat4::rot_x(-std::f32::consts::FRAC_PI_2),
        };
        let t = frame.mul(&Mat4::translate(p.center));
        match p.shape {
            Shape::Box => self.push(MeshKind::Cube, t.mul(&Mat4::scale(p.size)), pbr),
            Shape::Cylinder => {
                self.push(MeshKind::Cyl, t.mul(&axis_rot).mul(&Mat4::scale([p.size[0], p.size[1], p.size[2]])), pbr);
                if let Material::Bands { bands, .. } = &p.material {
                    for (pos, c) in bands {
                        let off = (pos - 0.5) * p.size[2];
                        let m = t.mul(&axis_rot).mul(&Mat4::translate([0.0, 0.0, off])).mul(&Mat4::scale([p.size[0] * 1.025, p.size[1] * 1.025, p.size[2] * 0.075]));
                        self.push(MeshKind::Cyl, m, Pbr::solid(*c, 0.0, 0.42));
                    }
                }
            }
            Shape::Dome => self.push(MeshKind::Dome, t.mul(&Mat4::scale([p.size[0], p.size[1], p.size[2] * 2.0])), pbr),
        }
        if let (Some(text), Shape::Box) = (&p.label, p.shape) {
            if !text.is_empty() {
                let tex = self.label(text);
                let aspect = tex.width as f32 / tex.height as f32;
                let hmax = (p.size[1] * 0.42).min(3.2);
                let h = hmax.min(p.size[0] * 0.86 / aspect);
                let ink = if matches!(p.material, Material::Epoxy) || pbr.albedo[0] + pbr.albedo[1] + pbr.albedo[2] < 0.9 { [205, 205, 200] } else { [25, 25, 28] };
                let m = frame.mul(&Mat4::translate([p.center[0], p.center[1], p.center[2] + p.size[2] * 0.5 + 0.015])).mul(&Mat4::scale([h * aspect, h, 1.0]));
                let mut lp = Pbr::solid(ink, 0.0, 0.6);
                lp.tex = TexRef::Mask(tex);
                self.push(MeshKind::QuadRt, m, lp);
            }
        }
    }

    fn knob_angle(part: &Part) -> f32 {
        let p = &part.params;
        let t = if p.contains_key("position") {
            (p.f("position") / 100.0) as f32
        } else if p.contains_key("voltage") && part.def == "bench_supply" {
            (p.f("voltage") / 30.0) as f32
        } else {
            0.5
        };
        -(t - 0.5) * 300f32.to_radians()
    }

    /// Queue a part's body (and its board pads) for drawing.
    #[allow(clippy::too_many_arguments)]
    fn draw_part(&mut self, project: &Project, lib: &Library, part: &Part, snap: &Snapshot, hl: &Highlights, ghost: Option<bool>) {
        let Some(fp) = self.footprint(lib, part) else { return };
        let (o, r) = project.part_frame(part);
        let frame = Mat4::translate(o).mul(&Mat4::rot_z(r.to_radians()));
        let state = snap.parts.get(&part.id);
        let selected = hl.selected_parts.contains(&part.id);
        let hovered = hl.hover_part == Some(part.id);
        let accent = [46.0 / 255.0 * 0.16, 214.0 / 255.0 * 0.16, 194.0 / 255.0 * 0.16];
        let tint = |mut pbr: Pbr| -> Pbr {
            if let Some(ok) = ghost {
                pbr.albedo = if ok { [0.18, 0.84, 0.76, 0.45] } else { [0.93, 0.33, 0.36, 0.45] };
                pbr.tex = TexRef::None;
            } else if selected {
                pbr.emissive = add3(pbr.emissive, accent);
            } else if hovered {
                pbr.emissive = add3(pbr.emissive, scale3(accent, 0.35));
            }
            pbr
        };
        // Pivots for animated sub-assemblies.
        let find_axis = |tag: Tag| fp.body.iter().find(|p| p.tag == tag && p.shape == Shape::Cylinder).map(|p| (p.center, p.axis));
        let knob = find_axis(Tag::Knob);
        let rotor = find_axis(Tag::Rotor);
        let angle = state.map_or(0.0, |s| s.angle);
        let actuated = state.is_some_and(|s| s.actuated);
        // Fast rotors read as a translucent disc, like a real spinning propeller.
        let rpm = state
            .and_then(|s| s.readouts.iter().find(|(k, _)| k == "Speed"))
            .and_then(|(_, v)| v.trim_end_matches(" rpm").trim().parse::<f32>().ok())
            .unwrap_or(0.0)
            .abs();
        let blur = rotor.is_some() && rpm > 900.0;
        for (i, p) in fp.body.iter().enumerate() {
            if blur && p.tag == Tag::Rotor && p.shape == Shape::Box {
                let f = frame.mul(&pivot(rotor, angle));
                let base = material_pbr(&p.material);
                let fade = (1.0 - (rpm - 900.0) / 3000.0).clamp(0.12, 1.0);
                self.primitive(&f, p, tint(base.alpha(0.6 * fade)));
                let d = p.size[0].max(p.size[1]);
                let disc = cs_library::Primitive { shape: Shape::Cylinder, center: p.center, size: [d, d, 0.25], axis: Axis::Z, material: p.material.clone(), tag: Tag::None, label: None };
                self.primitive(&frame, &disc, tint(base.alpha(0.16)));
                continue;
            }
            let extra = match p.tag {
                Tag::Actuator if actuated && part.def == "push_button" => Mat4::translate([0.0, 0.0, -0.6]),
                Tag::Knob => pivot(knob, Self::knob_angle(part)),
                Tag::Rotor => pivot(rotor, angle),
                Tag::Horn => {
                    let shaft = fp.body[..i].iter().rev().find(|q| q.shape == Shape::Cylinder && q.axis == Axis::Z).map(|q| q.center).unwrap_or(p.center);
                    pivot(Some((shaft, Axis::Z)), angle)
                }
                _ => Mat4::IDENTITY,
            };
            let f = frame.mul(&extra);
            let mut pbr = material_pbr(&p.material);
            if let (Material::Lens(c), Some(s)) = (&p.material, state) {
                let g = s.glow.clamp(0.0, 3.0);
                if g > 0.002 {
                    let lc = if s.glow_color == [0, 0, 0] { *c } else { s.glow_color };
                    pbr.emissive = [srgb_lin(lc[0]) * g * 5.0, srgb_lin(lc[1]) * g * 5.0, srgb_lin(lc[2]) * g * 5.0];
                    let top = f.point([p.center[0], p.center[1], p.center[2] + p.size[2] * 0.5]);
                    if ghost.is_none() {
                        self.glows.push((top, g, lc));
                    }
                }
            }
            if p.material == Material::Screen {
                self.primitive(&f, p, tint(pbr));
                if let Some(frame_px) = snap.displays.get(&part.id) {
                    if frame_px.lit && ghost.is_none() {
                        let tex = self.oled_texture(part.id, frame_px);
                        let m = f.mul(&Mat4::translate([p.center[0], p.center[1], p.center[2] + p.size[2] * 0.5 + 0.01]))// The glass is mounted with SEG0 / COM0 in the corner opposite the header,
                        // which is why firmware sends segment remap + COM reverse (0xA1 0xC8).
                        .mul(&Mat4::rot_z(std::f32::consts::PI))
                        .mul(&Mat4::scale([p.size[0], p.size[1], 1.0]));
                        let mut sp = Pbr::solid([255, 255, 255], 0.0, 0.1);
                        sp.tex = TexRef::Unlit(tex);
                        self.push(MeshKind::Quad, m, sp);
                    }
                }
                continue;
            }
            self.primitive(&f, p, tint(pbr));
        }
        // Copper pads on boards.
        if part.placement.board.is_some() {
            let vmax = snap.voltages.iter().cloned().fold(1.0, f64::max);
            for pad in &fp.pads {
                let pr = PadRef::new(part.id, pad.name.clone());
                let mut pbr = material_pbr(&Material::Tin);
                if hl.show_voltage {
                    if let Some(v) = snap.pad_voltage(&pr) {
                        let c = voltage_color(v / vmax);
                        pbr = Pbr::solid(c, 0.3, 0.4).glow([srgb_lin(c[0]) * 0.25, srgb_lin(c[1]) * 0.25, srgb_lin(c[2]) * 0.25]);
                    }
                }
                if hl.hover_pad.as_ref() == Some(&pr) {
                    pbr = Pbr::solid([46, 214, 194], 0.2, 0.3).glow([0.08, 0.5, 0.45]);
                } else if hl.net_pads.contains(&pr) {
                    pbr = pbr.glow([0.03, 0.22, 0.2]);
                }
                if hl.probes.contains(&pr) {
                    pbr = Pbr::solid([240, 178, 64], 0.2, 0.3).glow([0.5, 0.3, 0.05]);
                }
                let pbr = tint(pbr);
                match pad.drill {
                    Some(drill) => {
                        let m = frame.mul(&Mat4::translate([pad.pos[0], pad.pos[1], 0.03]));
                        if pad.shape == PadShape::Round {
                            self.push(MeshKind::Cyl, m.mul(&Mat4::scale([pad.size[0], pad.size[1], 0.06])), pbr);
                        } else {
                            self.push(MeshKind::Cube, m.mul(&Mat4::scale([pad.size[0], pad.size[1], 0.06])), pbr);
                        }
                        if ghost.is_none() {
                            self.push(MeshKind::Cyl, m.mul(&Mat4::scale([drill, drill, 0.07])), Pbr::solid([12, 12, 12], 0.0, 0.9));
                        }
                    }
                    None => {
                        let m = frame.mul(&Mat4::translate([pad.pos[0], pad.pos[1], 0.025])).mul(&Mat4::scale([pad.size[0], pad.size[1], 0.05]));
                        self.push(MeshKind::Cube, m, pbr);
                    }
                }
            }
            // Silkscreen reference designator.
            if ghost.is_none() {
                if let Some(b) = part.placement.board.and_then(|b| project.board(b)) {
                    let tex = self.label(&part.refdes);
                    let aspect = tex.width as f32 / tex.height as f32;
                    let h = 1.1;
                    let local = [part.placement.pos[0], part.placement.pos[1] + fp.courtyard[1].max(fp.courtyard[0].min(4.0)) * 0.5 + 0.9, 0.012];
                    let bf = Mat4::translate(b.to_world(local)).mul(&Mat4::rot_z(b.rotation_deg.to_radians()));
                    let ink = if b.mask == cs_project::SolderMask::White { [20, 20, 20] } else { [235, 235, 230] };
                    let mut lp = Pbr::solid(ink, 0.0, 0.7);
                    lp.tex = TexRef::Mask(tex);
                    self.push(MeshKind::QuadRt, bf.mul(&Mat4::scale([h * aspect, h, 1.0])), lp);
                }
            }
        }
        if selected && ghost.is_none() {
            let (w, d) = (fp.courtyard[0] * 0.5 + 0.6, fp.courtyard[1] * 0.5 + 0.6);
            let z = 0.08;
            let c = [frame.point([-w, -d, z]), frame.point([w, -d, z]), frame.point([w, d, z]), frame.point([-w, d, z])];
            for k in 0..4 {
                self.lines.push((c[k], c[(k + 1) % 4], theme::ACCENT));
            }
        }
    }

    fn draw_board(&mut self, b: &cs_project::Board, selected: bool) {
        let frame = Mat4::translate(b.position).mul(&Mat4::rot_z(b.rotation_deg.to_radians()));
        let mesh = self.board_mesh(b.id, b.size, b.corner_radius);
        let mask = b.mask.rgb();
        let t = b.thickness;
        self.push(mesh, frame.mul(&Mat4::translate([0.0, 0.0, t * 0.5])).mul(&Mat4::scale([1.0, 1.0, t * 0.96])), Pbr::solid([176, 158, 104], 0.0, 0.7));
        let mut mp = Pbr::solid(mask, 0.0, if b.mask == cs_project::SolderMask::Black { 0.55 } else { 0.36 });
        if selected {
            mp.emissive = [0.03, 0.16, 0.15];
        }
        self.push(mesh, frame.mul(&Mat4::translate([0.0, 0.0, t - 0.02])).mul(&Mat4::scale([0.999, 0.999, 0.04])), mp);
        self.push(mesh, frame.mul(&Mat4::translate([0.0, 0.0, 0.02])).mul(&Mat4::scale([0.999, 0.999, 0.04])), Pbr::solid(mask, 0.0, 0.5));
        for h in &b.holes {
            let m = frame.mul(&Mat4::translate([h[0], h[1], t * 0.5])).mul(&Mat4::scale([h[2] + 1.2, h[2] + 1.2, t + 0.04]));
            self.push(MeshKind::Cyl, m, material_pbr(&Material::Tin));
            let m = frame.mul(&Mat4::translate([h[0], h[1], t * 0.5])).mul(&Mat4::scale([h[2], h[2], t + 0.06]));
            self.push(MeshKind::Cyl, m, Pbr::solid([6, 6, 6], 0.0, 1.0));
        }
    }

    /// Build the draw list for the frame and render it.
    pub fn render(&mut self, cam: &FlyCam, project: &Project, lib: &Library, snap: &Snapshot, hl: &Highlights) {
        self.items.clear();
        self.transparent.clear();
        self.glows.clear();
        self.lines.clear();
        // Desk.
        let mut desk = Pbr::solid([255, 255, 255], 0.0, 0.85);
        desk.tex = TexRef::Albedo(self.desk_tex);
        desk.uv = [30.0, 30.0];
        self.items.push(Item { mesh: MeshKind::Desk, model: Mat4::translate([0.0, 0.0, -2.5]).mul(&Mat4::scale([3000.0, 3000.0, 5.0])), pbr: desk, cast: false });

        for b in &project.boards {
            self.draw_board(b, hl.selected_board == Some(b.id));
        }
        // Copper traces (under the solder mask: lighter mask colour).
        for (ti, t) in project.traces.iter().enumerate() {
            let Some(b) = project.board(t.board) else { continue };
            let (Some(a), Some(c)) = (project.pad_world(lib, &t.a), project.pad_world(lib, &t.b)) else { continue };
            let mut pts = vec![b.to_local(a)];
            pts.extend(t.points.iter().map(|p| [p[0], p[1], 0.0]));
            pts.push(b.to_local(c));
            let m = b.mask.rgb();
            let col = [(f32::from(m[0]) * 1.45 + 18.0).min(255.0) as u8, (f32::from(m[1]) * 1.45 + 14.0).min(255.0) as u8, (f32::from(m[2]) * 1.3 + 4.0).min(255.0) as u8];
            let mut pbr = Pbr::solid(col, 0.25, 0.35);
            if hl.selected_trace == Some(ti) {
                pbr = Pbr::solid([46, 214, 194], 0.2, 0.3).glow([0.05, 0.35, 0.3]);
            } else if hl.net_pads.contains(&t.a) {
                pbr = pbr.glow([0.02, 0.14, 0.13]);
            }
            let bf = Mat4::translate(b.position).mul(&Mat4::rot_z(b.rotation_deg.to_radians()));
            for w in pts.windows(2) {
                let (p0, p1) = ([w[0][0], w[0][1]], [w[1][0], w[1][1]]);
                let d = [p1[0] - p0[0], p1[1] - p0[1]];
                let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
                if l < 1e-3 {
                    continue;
                }
                let ang = d[1].atan2(d[0]);
                let mid = [(p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5, b.thickness + 0.01];
                let m = bf.mul(&Mat4::translate(mid)).mul(&Mat4::rot_z(ang)).mul(&Mat4::scale([l + t.width, t.width, 0.035]));
                self.push(MeshKind::Cube, m, pbr);
            }
        }
        for part in &project.parts {
            self.draw_part(project, lib, part, snap, hl, None);
        }
        if let Some((g, ok)) = &hl.ghost {
            let mut tmp = project.clone();
            tmp.parts.push(g.clone());
            self.draw_part(&tmp, lib, g, snap, hl, Some(*ok));
        }
        // Jumper wires.
        for (wi, w) in project.wires.iter().enumerate() {
            let (Some(a), Some(b)) = (project.pad_world(lib, &w.a), project.pad_world(lib, &w.b)) else { continue };
            let mut pbr = Pbr::solid(w.color, 0.0, 0.42);
            if hl.selected_wire == Some(wi) {
                pbr = pbr.glow([0.05, 0.35, 0.3]);
            }
            self.wire(a, b, pbr, true);
        }
        if let Some((a, b)) = hl.rubber {
            self.wire(a, b, Pbr::solid([46, 214, 194], 0.0, 0.3).glow([0.05, 0.4, 0.35]).alpha(0.8), false);
        }
        self.flush(cam);
    }

    fn wire(&mut self, a: [f32; 3], b: [f32; 3], pbr: Pbr, housings: bool) {
        let pts = wire_points(a, b);
        for w in pts.windows(2) {
            self.push_segment(w[0], w[1], 1.5, pbr);
        }
        if housings {
            for e in [a, b] {
                self.push_segment(add3(e, [0.0, 0.0, 1.0]), add3(e, [0.0, 0.0, 9.0]), 2.4, Pbr::solid([22, 22, 24], 0.0, 0.6));
            }
        }
    }

    fn mesh(&self, k: MeshKind) -> ffi::Mesh {
        match k {
            MeshKind::Cube => self.cube,
            MeshKind::Cyl => self.cyl,
            MeshKind::Dome => self.dome,
            MeshKind::Quad => self.quad,
            MeshKind::QuadRt => self.quad_rt,
            MeshKind::Desk => self.desk,
            MeshKind::Board(id) => self.boards.get(&id).map(|b| b.1).unwrap_or(self.cube),
        }
    }

    fn set_f(&self, loc: i32, v: f32) {
        unsafe { ffi::SetShaderValue(self.shader, loc, &v as *const f32 as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_FLOAT as i32) }
    }
    fn set_v2(&self, loc: i32, v: [f32; 2]) {
        unsafe { ffi::SetShaderValue(self.shader, loc, v.as_ptr() as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_VEC2 as i32) }
    }
    fn set_v3(&self, loc: i32, v: [f32; 3]) {
        unsafe { ffi::SetShaderValue(self.shader, loc, v.as_ptr() as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_VEC3 as i32) }
    }
    fn set_v4(&self, loc: i32, v: [f32; 4]) {
        unsafe { ffi::SetShaderValue(self.shader, loc, v.as_ptr() as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_VEC4 as i32) }
    }
    fn set_i(&self, loc: i32, v: i32) {
        unsafe { ffi::SetShaderValue(self.shader, loc, &v as *const i32 as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_INT as i32) }
    }

    fn scene_bounds(&self) -> ([f32; 3], f32) {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for it in &self.items {
            if !it.cast {
                continue;
            }
            let p = it.model.point([0.0; 3]);
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        if lo[0] > hi[0] {
            return ([0.0; 3], 100.0);
        }
        let c = scale3(add3(lo, hi), 0.5);
        (c, (len3(sub3(hi, lo)) * 0.5 + 20.0).clamp(60.0, 1500.0))
    }

    fn flush(&mut self, cam: &FlyCam) {
        let c = Mat4::z_to_y_up();
        let sun = sun_world();
        unsafe {
            // ---- Shadow pass --------------------------------------------------------
            let mut light_vp = ffi::MatrixIdentity();
            if self.shadows {
                let (center, radius) = self.scene_bounds();
                let lpos = sub3(center, scale3(sun, radius * 3.0));
                let lcam = ffi::Camera3D { position: to_rl(lpos), target: to_rl(center), up: v3(0.0, 0.0, -1.0), fovy: radius * 2.2, projection: ffi::CameraProjection::CAMERA_ORTHOGRAPHIC as i32 };
                let rt = ffi::RenderTexture2D {
                    id: self.shadow_fbo,
                    texture: ffi::Texture2D { id: 0, width: self.shadow_size, height: self.shadow_size, mipmaps: 1, format: 0 },
                    depth: ffi::Texture2D { id: self.shadow_tex, width: self.shadow_size, height: self.shadow_size, mipmaps: 1, format: 19 },
                };
                ffi::BeginTextureMode(rt);
                ffi::ClearBackground(rgba(255, 255, 255, 255));
                ffi::rlSetClipPlanes(1.0, f64::from(radius) * 7.0);
                ffi::BeginMode3D(lcam);
                let view = ffi::rlGetMatrixModelview();
                let proj = ffi::rlGetMatrixProjection();
                light_vp = ffi::MatrixMultiply(view, proj);
                for it in &self.items {
                    if it.cast {
                        ffi::DrawMesh(self.mesh(it.mesh), self.depth_material, c.mul(&it.model).to_ffi());
                    }
                }
                ffi::EndMode3D();
                ffi::EndTextureMode();
            }

            // ---- Main pass ----------------------------------------------------------
            let camera = cam.camera();
            ffi::rlSetClipPlanes(0.8, 30000.0);
            ffi::BeginMode3D(camera);
            cam.apply_viewport(0.8, 30000.0);
            let l = &self.locs;
            self.set_v3(l.view, [camera.position.x, camera.position.y, camera.position.z]);
            let sd = to_rl(sun);
            self.set_v3(l.sun_dir, [sd.x, sd.y, sd.z]);
            self.set_v3(l.sun_col, [3.4, 3.25, 3.05]);
            let fd = to_rl(norm3([0.7, -0.4, -0.35]));
            self.set_v3(l.fill_dir, [fd.x, fd.y, fd.z]);
            self.set_v3(l.fill_col, [0.32, 0.42, 0.48]);
            self.set_v3(l.sky, [0.20, 0.22, 0.25]);
            self.set_v3(l.ground, [0.05, 0.05, 0.055]);
            self.set_v3(l.fog_col, theme::SKY);
            self.set_f(l.fog_den, 1.0 / 3500.0);
            self.set_i(l.shadows_on, i32::from(self.shadows));
            self.set_f(l.shadow_texel, 1.0 / self.shadow_size as f32);
            ffi::SetShaderValueMatrix(self.shader, l.light_vp, light_vp);
            ffi::rlEnableShader(self.shader.id);
            let slot = 10;
            ffi::rlActiveTextureSlot(slot);
            ffi::rlEnableTexture(self.shadow_tex);
            ffi::rlSetUniform(l.shadow_map, &slot as *const i32 as *const _, ffi::ShaderUniformDataType::SHADER_UNIFORM_INT as i32, 1);
            ffi::rlActiveTextureSlot(0);

            let items = std::mem::take(&mut self.items);
            for it in &items {
                self.draw_item(it, &c);
            }
            self.items = items;
            // Transparent: far to near.
            let eye = cam.pos;
            let mut tr = std::mem::take(&mut self.transparent);
            tr.sort_by(|a, b| {
                let da = len3(sub3(a.model.point([0.0; 3]), eye));
                let db = len3(sub3(b.model.point([0.0; 3]), eye));
                db.total_cmp(&da)
            });
            for it in &tr {
                self.draw_item(it, &c);
            }
            self.transparent = tr;

            for (a, b, col) in &self.lines {
                ffi::DrawLine3D(to_rl(*a), to_rl(*b), *col);
            }
            // LED glow halos.
            ffi::BeginBlendMode(ffi::BlendMode::BLEND_ADDITIVE as i32);
            ffi::rlDisableDepthMask();
            for (p, g, col) in &self.glows {
                let s = 3.0 + 9.0 * g.sqrt().min(1.6);
                let a = (60.0 + 140.0 * g.min(1.0)) as u8;
                ffi::DrawBillboard(camera, self.glow_tex, to_rl(*p), s, rgba(col[0], col[1], col[2], a));
            }
            ffi::rlEnableDepthMask();
            ffi::EndBlendMode();
            ffi::EndMode3D();
            ffi::rlViewport(0, 0, ffi::GetRenderWidth(), ffi::GetRenderHeight());
        }
    }

    fn draw_item(&self, it: &Item, c: &Mat4) {
        let l = &self.locs;
        let p = &it.pbr;
        self.set_v4(l.albedo, p.albedo);
        self.set_f(l.metallic, p.metallic);
        self.set_f(l.roughness, p.roughness);
        self.set_v3(l.emissive, p.emissive);
        self.set_v2(l.uv, p.uv);
        let mat = self.material;
        let (mode, tex) = match p.tex {
            TexRef::None => (0, None),
            TexRef::Albedo(t) => (1, Some(t)),
            TexRef::Unlit(t) => (2, Some(t)),
            TexRef::Mask(t) => (3, Some(t)),
        };
        self.set_i(l.tex_mode, mode);
        unsafe {
            let map = &mut *mat.maps.add(ffi::MaterialMapIndex::MATERIAL_MAP_ALBEDO as usize);
            let saved = map.texture;
            if let Some(t) = tex {
                map.texture = t;
            }
            map.color = rgba(255, 255, 255, 255);
            ffi::DrawMesh(self.mesh(it.mesh), mat, c.mul(&it.model).to_ffi());
            map.texture = saved;
        }
    }
}

/// Sample points of a jumper wire drawn as a cubic Bézier that arches above the bench.
pub fn wire_points(a: [f32; 3], b: [f32; 3]) -> Vec<[f32; 3]> {
    let d = len3(sub3(a, b));
    let lift = (d * 0.32).clamp(10.0, 70.0);
    let (p0, p1, p2, p3) = (a, add3(a, [0.0, 0.0, lift]), add3(b, [0.0, 0.0, lift]), b);
    let n = 22;
    (0..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            let u = 1.0 - t;
            add3(add3(scale3(p0, u * u * u), scale3(p1, 3.0 * u * u * t)), add3(scale3(p2, 3.0 * u * t * t), scale3(p3, t * t * t)))
        })
        .collect()
}

fn pivot(axis: Option<([f32; 3], Axis)>, angle: f32) -> Mat4 {
    let Some((c, a)) = axis else { return Mat4::IDENTITY };
    let dir = match a {
        Axis::X => [1.0, 0.0, 0.0],
        Axis::Y => [0.0, 1.0, 0.0],
        Axis::Z => [0.0, 0.0, 1.0],
    };
    Mat4::translate(c).mul(&Mat4::rot_axis(dir, angle)).mul(&Mat4::translate(scale3(c, -1.0)))
}

/// Blue (0 V) → teal → amber → red (max) colour scale for voltage display.
pub fn voltage_color(t: f64) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0) as f32;
    let stops: [[f32; 3]; 4] = [[40.0, 80.0, 200.0], [46.0, 214.0, 194.0], [240.0, 178.0, 64.0], [238.0, 70.0, 70.0]];
    let x = t * 3.0;
    let i = (x.floor() as usize).min(2);
    let f = x - i as f32;
    let a = stops[i];
    let b = stops[i + 1];
    [(a[0] + (b[0] - a[0]) * f) as u8, (a[1] + (b[1] - a[1]) * f) as u8, (a[2] + (b[2] - a[2]) * f) as u8]
}
