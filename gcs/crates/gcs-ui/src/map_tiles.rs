//! Real Web Mercator Slippy Map Tile Engine + Offline Area Downloader

use eframe::egui;
use std::collections::{HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MapStyle {
    DarkTactical,
    Satellite,
    OpenStreetMap,
}

impl MapStyle {
    pub fn label(self) -> &'static str {
        match self {
            Self::DarkTactical => "Dark",
            Self::Satellite => "Satellite",
            Self::OpenStreetMap => "Street",
        }
    }

    pub fn slug(self) -> &'static str {
        match self {
            Self::DarkTactical => "dark_osm",
            Self::Satellite => "sat",
            Self::OpenStreetMap => "osm",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::DarkTactical => Self::Satellite,
            Self::Satellite => Self::OpenStreetMap,
            Self::OpenStreetMap => Self::DarkTactical,
        }
    }

    pub fn tile_url(self, z: u8, x: u32, y: u32) -> String {
        match self {
            Self::DarkTactical | Self::OpenStreetMap => {
                format!("https://tile.openstreetmap.org/{z}/{x}/{y}.png")
            }
            Self::Satellite => format!(
                "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
            ),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TileKey {
    pub style: MapStyle,
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

pub fn lat_lon_to_tile_frac(lat_deg: f64, lon_deg: f64, zoom: u8) -> (f64, f64) {
    let n = (1u64 << zoom) as f64;
    let lat_clamped = lat_deg.clamp(-85.05112878, 85.05112878);
    let lat_rad = lat_clamped.to_radians();
    let x = ((lon_deg + 180.0) / 360.0) * n;
    let y = (1.0 - (lat_rad.tan() + 1.0 / lat_rad.cos()).ln() / std::f64::consts::PI) * 0.5 * n;
    (x.clamp(0.0, n - 1e-6), y.clamp(0.0, n - 1e-6))
}

pub fn meters_per_pixel(lat_deg: f64, zoom: u8) -> f64 {
    let earth_circ = 40_075_016.686_f64;
    let lat_rad = lat_deg.clamp(-85.0, 85.0).to_radians();
    (earth_circ * lat_rad.cos()) / (256.0 * (1u64 << zoom) as f64)
}

pub fn enumerate_area_tiles(
    center_lat: f64,
    center_lon: f64,
    radius_m: f64,
    min_zoom: u8,
    max_zoom: u8,
    style: MapStyle,
) -> Vec<TileKey> {
    let mut keys = Vec::new();
    let lat_delta = radius_m / 111_320.0;
    let cos_lat = center_lat.to_radians().cos().abs().max(0.15);
    let lon_delta = radius_m / (111_320.0 * cos_lat);

    let z_start = min_zoom.min(12);
    for z in z_start..=max_zoom {
        let n_max = (1u32 << z).saturating_sub(1);
        let (x0, y0) = lat_lon_to_tile_frac(center_lat + lat_delta, center_lon - lon_delta, z);
        let (x1, y1) = lat_lon_to_tile_frac(center_lat - lat_delta, center_lon + lon_delta, z);
        let min_x = (x0.floor() as u32).min(n_max);
        let max_x = (x1.floor() as u32).min(n_max);
        let min_y = (y0.floor() as u32).min(n_max);
        let max_y = (y1.floor() as u32).min(n_max);
        for tx in min_x..=max_x {
            for ty in min_y..=max_y {
                keys.push(TileKey {
                    style,
                    z,
                    x: tx,
                    y: ty,
                });
            }
        }
    }
    keys
}

pub fn tile_cache_path(cache_dir: &Path, key: TileKey) -> PathBuf {
    cache_dir
        .join(key.style.slug())
        .join(key.z.to_string())
        .join(key.x.to_string())
        .join(format!("{}.img", key.y))
}

struct DecodedTile {
    key: TileKey,
    width: usize,
    height: usize,
    rgba: Vec<u8>,
}

pub struct BulkDownloadJob {
    pub total: Arc<AtomicUsize>,
    pub completed: Arc<AtomicUsize>,
    pub downloaded: Arc<AtomicUsize>,
    pub cancel: Arc<AtomicBool>,
    pub finished: Arc<AtomicBool>,
}

pub struct MapTileManager {
    cache_dir: PathBuf,
    textures: HashMap<TileKey, egui::TextureHandle>,
    pending: HashSet<TileKey>,
    failed_cooldown: HashMap<TileKey, std::time::Instant>,
    req_tx: mpsc::Sender<TileKey>,
    res_rx: mpsc::Receiver<(TileKey, Option<DecodedTile>)>,
    pub bulk_job: Option<BulkDownloadJob>,
}

impl MapTileManager {
    pub fn new(cache_dir: impl Into<PathBuf>) -> Self {
        let cache_dir = resolve_cache_dir(cache_dir.into());
        let _ = fs::create_dir_all(&cache_dir);
        let (req_tx, req_rx) = mpsc::channel::<TileKey>();
        let (res_tx, res_rx) = mpsc::channel::<(TileKey, Option<DecodedTile>)>();
        let shared_rx = Arc::new(std::sync::Mutex::new(req_rx));

        for worker_id in 0..4 {
            let rx = Arc::clone(&shared_rx);
            let tx = res_tx.clone();
            let worker_cache = cache_dir.clone();
            std::thread::Builder::new()
                .name(format!("isdc-map-tile-worker-{worker_id}"))
                .spawn(move || loop {
                    let key = {
                        let Ok(guard) = rx.lock() else { break };
                        let Ok(k) = guard.recv() else { break };
                        k
                    };
                    let tile = fetch_or_load_tile(&worker_cache, key, true);
                    let _ = tx.send((key, tile));
                })
                .ok();
        }

        Self {
            cache_dir,
            textures: HashMap::new(),
            pending: HashSet::new(),
            failed_cooldown: HashMap::new(),
            req_tx,
            res_rx,
            bulk_job: None,
        }
    }

    pub fn cache_dir(&self) -> &Path {
        &self.cache_dir
    }

    pub fn poll_ready(&mut self, ctx: &egui::Context) {
        let mut any_loaded = false;
        while let Ok((key, maybe_tile)) = self.res_rx.try_recv() {
            self.pending.remove(&key);
            if let Some(tile) = maybe_tile {
                self.failed_cooldown.remove(&key);
                let img =
                    egui::ColorImage::from_rgba_unmultiplied([tile.width, tile.height], &tile.rgba);
                let tex_name = format!(
                    "map_{}_{}_{}_{}",
                    tile.key.style.slug(),
                    tile.key.z,
                    tile.key.x,
                    tile.key.y
                );
                let handle = ctx.load_texture(tex_name, img, egui::TextureOptions::LINEAR);
                self.textures.insert(tile.key, handle);
                any_loaded = true;
            }
        }
        if any_loaded {
            ctx.request_repaint();
        }
        if let Some(ref job) = self.bulk_job {
            if job.finished.load(Ordering::Relaxed) {
                // Keep job around for status display until user starts a new one or dismisses
            }
        }
    }

    /// Fallback: if exact `key` is still downloading or uncached, sample matching sub-UV
    /// from cached ancestors (`Z-1..Z-6`) or alternate cached styles.
    pub fn find_ancestor_uv(
        &mut self,
        ctx: &egui::Context,
        key: TileKey,
    ) -> Option<(egui::TextureId, egui::Rect)> {
        let styles = [
            key.style,
            MapStyle::DarkTactical,
            MapStyle::OpenStreetMap,
            MapStyle::Satellite,
        ];
        for style_try in styles {
            for dz in 0..=6u8 {
                if dz == 0 && style_try == key.style {
                    continue;
                }
                if key.z < dz {
                    break;
                }
                let pz = key.z - dz;
                let px = key.x >> dz;
                let py = key.y >> dz;
                let pkey = TileKey {
                    style: style_try,
                    z: pz,
                    x: px,
                    y: py,
                };
                if !self.textures.contains_key(&pkey) {
                    let path = tile_cache_path(&self.cache_dir, pkey);
                    if path.exists() {
                        if let Some(tile) = decode_file_tile(&path, pkey) {
                            let img = egui::ColorImage::from_rgba_unmultiplied(
                                [tile.width, tile.height],
                                &tile.rgba,
                            );
                            let tex_name = format!(
                                "map_{}_{}_{}_{}",
                                pkey.style.slug(),
                                pkey.z,
                                pkey.x,
                                pkey.y
                            );
                            let handle =
                                ctx.load_texture(tex_name, img, egui::TextureOptions::LINEAR);
                            self.textures.insert(pkey, handle);
                        }
                    }
                }
                if let Some(tex) = self.textures.get(&pkey) {
                    let scale = 1u32 << dz;
                    let sub_x = (key.x & (scale - 1)) as f32 / scale as f32;
                    let sub_y = (key.y & (scale - 1)) as f32 / scale as f32;
                    let step = 1.0 / scale as f32;
                    let uv = egui::Rect::from_min_max(
                        egui::pos2(sub_x, sub_y),
                        egui::pos2(sub_x + step, sub_y + step),
                    );
                    return Some((tex.id(), uv));
                }
            }
        }
        None
    }

    pub fn get_or_request(
        &mut self,
        ctx: &egui::Context,
        key: TileKey,
        offline_only: bool,
    ) -> Option<&egui::TextureHandle> {
        if self.textures.contains_key(&key) {
            return self.textures.get(&key);
        }

        // Fast synchronous check for already-cached disk tiles
        let path = tile_cache_path(&self.cache_dir, key);
        if path.exists() {
            if let Some(tile) = decode_file_tile(&path, key) {
                let img =
                    egui::ColorImage::from_rgba_unmultiplied([tile.width, tile.height], &tile.rgba);
                let tex_name = format!("map_{}_{}_{}_{}", key.style.slug(), key.z, key.x, key.y);
                let handle = ctx.load_texture(tex_name, img, egui::TextureOptions::LINEAR);
                self.textures.insert(key, handle);
                return self.textures.get(&key);
            }
        }

        if offline_only || self.pending.contains(&key) {
            return None;
        }
        if let Some(last) = self.failed_cooldown.get(&key) {
            if last.elapsed().as_secs() < 15 {
                return None;
            }
        }
        self.pending.insert(key);
        self.failed_cooldown.insert(key, std::time::Instant::now());
        let _ = self.req_tx.send(key);
        None
    }

    pub fn start_area_download(
        &mut self,
        center_lat: f64,
        center_lon: f64,
        radius_m: f64,
        min_zoom: u8,
        max_zoom: u8,
        style: MapStyle,
    ) {
        if let Some(ref job) = self.bulk_job {
            job.cancel.store(true, Ordering::Relaxed);
        }
        let keys =
            enumerate_area_tiles(center_lat, center_lon, radius_m, min_zoom, max_zoom, style);
        let total = Arc::new(AtomicUsize::new(keys.len()));
        let completed = Arc::new(AtomicUsize::new(0));
        let downloaded = Arc::new(AtomicUsize::new(0));
        let cancel = Arc::new(AtomicBool::new(false));
        let finished = Arc::new(AtomicBool::new(false));

        let job_total = Arc::clone(&total);
        let job_completed = Arc::clone(&completed);
        let job_downloaded = Arc::clone(&downloaded);
        let job_cancel = Arc::clone(&cancel);
        let job_finished = Arc::clone(&finished);
        let cache_dir = self.cache_dir.clone();

        std::thread::Builder::new()
            .name("isdc-map-bulk-dl".into())
            .spawn(move || {
                for key in keys {
                    if job_cancel.load(Ordering::Relaxed) {
                        break;
                    }
                    let path = tile_cache_path(&cache_dir, key);
                    if !path.exists() {
                        if download_tile_to_disk(&cache_dir, key) {
                            job_downloaded.fetch_add(1, Ordering::Relaxed);
                        }
                        std::thread::sleep(std::time::Duration::from_millis(35));
                    }
                    job_completed.fetch_add(1, Ordering::Relaxed);
                }
                let _ = job_total.load(Ordering::Relaxed);
                job_finished.store(true, Ordering::Relaxed);
            })
            .ok();

        self.bulk_job = Some(BulkDownloadJob {
            total,
            completed,
            downloaded,
            cancel,
            finished,
        });
    }

    pub fn cancel_area_download(&mut self) {
        if let Some(ref job) = self.bulk_job {
            job.cancel.store(true, Ordering::Relaxed);
        }
    }
}

fn resolve_cache_dir(preferred: PathBuf) -> PathBuf {
    let has_tiles =
        |p: &Path| p.join("sat").exists() || p.join("dark_osm").exists() || p.join("osm").exists();
    if has_tiles(&preferred) {
        return preferred;
    }
    if let Ok(exe) = std::env::current_exe() {
        for anc in exe.ancestors().skip(1).take(4) {
            for cand in [
                anc.join("isdc_map_cache"),
                anc.join("map_cache"),
                anc.join("gcs").join("map_cache"),
            ] {
                if has_tiles(&cand) {
                    return cand;
                }
            }
        }
    }
    preferred
}

/// Detect uniform light-grey `"Map data not yet available"` placeholder tiles returned by tile servers.
pub fn is_uniform_light_placeholder(rgba: &[u8]) -> bool {
    if rgba.len() < 64 {
        return true;
    }
    let mut min_rgb = [255u8; 3];
    let mut max_rgb = [0u8; 3];
    let mut luma_sum = 0u64;
    let mut count = 0u64;
    for px in rgba.chunks_exact(4).step_by(17) {
        for c in 0..3 {
            min_rgb[c] = min_rgb[c].min(px[c]);
            max_rgb[c] = max_rgb[c].max(px[c]);
        }
        luma_sum += (px[0] as u64 + px[1] as u64 + px[2] as u64) / 3;
        count += 1;
    }
    if count == 0 {
        return true;
    }
    let avg_luma = luma_sum / count;
    let ch_spread = (max_rgb[0] - min_rgb[0])
        .max(max_rgb[1] - min_rgb[1])
        .max(max_rgb[2] - min_rgb[2]);
    let tint_delta =
        max_rgb[0].max(max_rgb[1]).max(max_rgb[2]) - min_rgb[0].min(min_rgb[1]).min(min_rgb[2]);
    avg_luma >= 170 && ch_spread <= 14 && tint_delta <= 14
}

fn decode_file_tile(path: &Path, key: TileKey) -> Option<DecodedTile> {
    let bytes = fs::read(path).ok()?;
    let img = image::load_from_memory(&bytes).ok()?.to_rgba8();
    let (w, h) = img.dimensions();
    let mut rgba = img.into_raw();
    if is_uniform_light_placeholder(&rgba) {
        return None;
    }
    if key.style == MapStyle::DarkTactical {
        // Convert bright street tiles into crisp GTA-6 dark-slate tactical tiles
        for px in rgba.chunks_exact_mut(4) {
            let luma = 0.299 * px[0] as f32 + 0.587 * px[1] as f32 + 0.114 * px[2] as f32;
            let inv = (255.0 - luma).clamp(0.0, 255.0);
            px[0] = (14.0 + inv * 0.42).min(255.0) as u8;
            px[1] = (18.0 + inv * 0.52).min(255.0) as u8;
            px[2] = (26.0 + inv * 0.68).min(255.0) as u8;
        }
    }
    Some(DecodedTile {
        key,
        width: w as usize,
        height: h as usize,
        rgba,
    })
}

fn download_tile_to_disk(cache_dir: &Path, key: TileKey) -> bool {
    let path = tile_cache_path(cache_dir, key);
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("tmp");
    let url = key.style.tile_url(key.z, key.x, key.y);
    let mut cmd = Command::new("curl.exe");
    cmd.args(["-fsSL", "--max-time", "8", "-A", "ISDC-GCS/2027", "-o"])
        .arg(&tmp)
        .arg(&url);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    let status = cmd.status();
    if let Ok(st) = status {
        if st.success() && tmp.exists() {
            if let Ok(bytes) = fs::read(&tmp) {
                if bytes.len() > 100 {
                    if let Ok(img) = image::load_from_memory(&bytes) {
                        let rgba = img.to_rgba8();
                        if !is_uniform_light_placeholder(rgba.as_raw()) {
                            let _ = fs::rename(&tmp, &path);
                            return true;
                        }
                    }
                }
            }
        }
    }
    let _ = fs::remove_file(&tmp);
    false
}

fn fetch_or_load_tile(cache_dir: &Path, key: TileKey, allow_network: bool) -> Option<DecodedTile> {
    let path = tile_cache_path(cache_dir, key);
    if path.exists() {
        if let Some(t) = decode_file_tile(&path, key) {
            return Some(t);
        }
    }
    if allow_network && download_tile_to_disk(cache_dir, key) {
        return decode_file_tile(&path, key);
    }
    None
}

/// Renders real slippy map tiles centered on `(center_lat, center_lon)` inside `rect` (clipped cleanly).
pub fn draw_slippy_map(
    ctx: &egui::Context,
    painter: &egui::Painter,
    rect: egui::Rect,
    tiles: &mut MapTileManager,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    style: MapStyle,
    offline_only: bool,
) {
    draw_slippy_map_ex(
        ctx,
        painter,
        rect,
        tiles,
        center_lat,
        center_lon,
        zoom,
        style,
        offline_only,
        0.0,
        1.0,
    );
}

/// Renders real slippy map tiles with smooth rotation (`rotation_rad` for Nose-Lock) and `scale_mul` (speed-adaptive zoom).
pub fn draw_slippy_map_ex(
    ctx: &egui::Context,
    painter: &egui::Painter,
    rect: egui::Rect,
    tiles: &mut MapTileManager,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    style: MapStyle,
    offline_only: bool,
    rotation_rad: f32,
    scale_mul: f32,
) {
    let mp = painter.with_clip_rect(rect);
    mp.rect_filled(rect, 0.0, egui::Color32::from_rgb(15, 19, 27));

    let (cx_frac, cy_frac) = lat_lon_to_tile_frac(center_lat, center_lon, zoom);
    let center_tx = cx_frac.floor() as i64;
    let center_ty = cy_frac.floor() as i64;
    let tile_px = 256.0 * scale_mul.clamp(0.45, 1.8);
    let sub_x = (cx_frac - cx_frac.floor()) as f32 * tile_px;
    let sub_y = (cy_frac - cy_frac.floor()) as f32 * tile_px;

    let half_diag = (rect.width().hypot(rect.height()) * 0.5 / tile_px).ceil() as i64 + 1;
    let n_tiles = 1i64 << zoom;
    let (sin_r, cos_r) = rotation_rad.sin_cos();
    let c = rect.center();

    let mut any_drawn = false;
    for dy in -half_diag..=half_diag {
        for dx in -half_diag..=half_diag {
            let ty = center_ty + dy;
            if ty < 0 || ty >= n_tiles {
                continue;
            }
            let tx = (center_tx + dx).rem_euclid(n_tiles);
            let lx0 = (dx as f32 * tile_px) - sub_x;
            let ly0 = (dy as f32 * tile_px) - sub_y;
            let lx1 = lx0 + tile_px;
            let ly1 = ly0 + tile_px;

            let unrotated_rect = egui::Rect::from_min_max(
                egui::pos2(c.x + lx0, c.y + ly0),
                egui::pos2(c.x + lx1, c.y + ly1),
            );
            if rotation_rad.abs() < 1e-4 && !unrotated_rect.intersects(rect) {
                continue;
            }

            let key = TileKey {
                style,
                z: zoom,
                x: tx as u32,
                y: ty as u32,
            };
            let fetched = if let Some(tex) = tiles.get_or_request(ctx, key, offline_only) {
                Some((
                    tex.id(),
                    egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                ))
            } else {
                tiles.find_ancestor_uv(ctx, key)
            };

            if let Some((tex_id, uv_rect)) = fetched {
                if rotation_rad.abs() < 1e-4 {
                    mp.image(tex_id, unrotated_rect, uv_rect, egui::Color32::WHITE);
                    any_drawn = true;
                } else {
                    let rot_pt = |lx: f32, ly: f32| -> egui::Pos2 {
                        egui::pos2(c.x + lx * cos_r - ly * sin_r, c.y + lx * sin_r + ly * cos_r)
                    };
                    let mut mesh = egui::Mesh::with_texture(tex_id);
                    mesh.add_triangle(0, 1, 2);
                    mesh.add_triangle(0, 2, 3);
                    // 0.5px overlap + subtle UV inset eliminates 1px hairline seams between rotated tiles
                    let ox0 = lx0 - 0.5;
                    let oy0 = ly0 - 0.5;
                    let ox1 = lx1 + 0.5;
                    let oy1 = ly1 + 0.5;
                    let u0 = uv_rect.min.x + 0.001 * uv_rect.width();
                    let v0 = uv_rect.min.y + 0.001 * uv_rect.height();
                    let u1 = uv_rect.max.x - 0.001 * uv_rect.width();
                    let v1 = uv_rect.max.y - 0.001 * uv_rect.height();
                    mesh.vertices.push(egui::epaint::Vertex {
                        pos: rot_pt(ox0, oy0),
                        uv: egui::pos2(u0, v0),
                        color: egui::Color32::WHITE,
                    });
                    mesh.vertices.push(egui::epaint::Vertex {
                        pos: rot_pt(ox1, oy0),
                        uv: egui::pos2(u1, v0),
                        color: egui::Color32::WHITE,
                    });
                    mesh.vertices.push(egui::epaint::Vertex {
                        pos: rot_pt(ox1, oy1),
                        uv: egui::pos2(u1, v1),
                        color: egui::Color32::WHITE,
                    });
                    mesh.vertices.push(egui::epaint::Vertex {
                        pos: rot_pt(ox0, oy1),
                        uv: egui::pos2(u0, v1),
                        color: egui::Color32::WHITE,
                    });
                    mp.add(egui::Shape::mesh(mesh));
                    any_drawn = true;
                }
            }
        }
    }

    if !any_drawn {
        // Subtle tactical grid fallback while tiles stream or when uncached offline
        let step = 32.0_f32;
        let mut x = rect.left();
        while x < rect.right() {
            mp.line_segment(
                [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(56, 189, 248, 22),
                ),
            );
            x += step;
        }
        let mut y = rect.top();
        while y < rect.bottom() {
            mp.line_segment(
                [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(56, 189, 248, 22),
                ),
            );
            y += step;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mercator_projection_and_area_enumeration() {
        let (tx, ty) = lat_lon_to_tile_frac(12.8231, 77.5102, 17);
        assert!(tx > 93000.0 && tx < 94000.0);
        assert!(ty > 60000.0 && ty < 62000.0);

        let tiles = enumerate_area_tiles(12.8231, 77.5102, 500.0, 15, 17, MapStyle::DarkTactical);
        assert!(!tiles.is_empty());
        assert!(tiles.len() < 120);

        let p = tile_cache_path(Path::new("./isdc_map_cache"), tiles[0]);
        assert!(p.to_string_lossy().contains("dark_osm"));

        let blank_grey = vec![204u8; 64 * 64 * 4];
        assert!(is_uniform_light_placeholder(&blank_grey));

        let mut varied = vec![0u8; 64 * 64 * 4];
        for (i, c) in varied.chunks_exact_mut(4).enumerate() {
            c[0] = (i % 255) as u8;
            c[1] = 100;
            c[2] = 50;
            c[3] = 255;
        }
        assert!(!is_uniform_light_placeholder(&varied));
    }
}
