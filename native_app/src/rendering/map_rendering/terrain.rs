use std::time::{Duration, Instant};

use engine::heightmap::{GroundOverlayDisc, GroundOverlayImage, HeightmapRender};
use engine::{FrameContext, GfxContext};
use geom::{Camera, Vec2, AABB};
use simulation::map::{RenderMap, SubscriberChunkID};

const CSIZE: u32 = simulation::map::Heightmap::SIZE;
const CRESO: usize = simulation::map::Heightmap::RESOLUTION;
const GROUND_OVERLAY_UPLOAD_INTERVAL: Duration = Duration::from_millis(250);

/// A square of the visible LOD0 mesh. The source heightmap is bilinear,
/// but only the four grid nodes are sampled by the terrain vertex shader.
pub(crate) struct GroundCell {
    ll: Vec2,
    heights: [f32; 4],
    pub indices: [engine::IndexType; 6],
}

impl GroundCell {
    pub const SIZE: f32 = CSIZE as f32 / HeightmapRender::<CSIZE, CRESO>::LOD0_RESOLUTION as f32;

    pub fn indices_at(p: Vec2) -> [engine::IndexType; 6] {
        let grid = (p / Self::SIZE).floor();
        // LOD0 resolution is a multiple of the four-cell parity cycle.
        engine::heightmap::cell_indices(grid.x as u32, grid.y as u32)
    }

    /// Adjacent triangles and 1 m subcells can share the same four samples.
    pub fn at<'a>(
        cache: &'a mut Option<Self>,
        p: Vec2,
        sample: &dyn Fn(Vec2) -> Option<f32>,
    ) -> Option<&'a Self> {
        let ll = (p / Self::SIZE).floor() * Self::SIZE;
        if cache.as_ref().is_some_and(|cell| cell.ll == ll) {
            return cache.as_ref();
        }
        let [a, b, c, d] = AABB::new_ll_size(ll, Vec2::splat(Self::SIZE))
            .points()
            .map(sample);
        *cache = Some(Self {
            ll,
            heights: [a?, b?, c?, d?],
            indices: Self::indices_at(ll),
        });
        cache.as_ref()
    }

    pub fn height(&self, p: Vec2) -> f32 {
        let [ll, lr, ur, ul] = self.heights;
        let uv = (p - self.ll) / Self::SIZE;
        let (x, y) = (uv.x, uv.y);
        if self.indices[2] == 3 {
            if x + y <= 1. {
                ll + (lr - ll) * x + (ul - ll) * y
            } else {
                ur + (ul - ur) * (1. - x) + (lr - ur) * (1. - y)
            }
        } else if x >= y {
            lr + (ll - lr) * (1. - x) + (ur - lr) * y
        } else {
            ul + (ur - ul) * x + (ll - ul) * (1. - y)
        }
    }
}

struct GroundOverlayUpload {
    revision: u64,
    size: [u32; 2],
    at: Instant,
}

impl GroundOverlayUpload {
    fn submit(
        last: &mut Option<Self>,
        image: GroundOverlayImage<'_>,
        mode_changed: bool,
        upload: impl FnOnce(GroundOverlayImage<'_>) -> bool,
    ) -> bool {
        let already_uploaded = last
            .as_ref()
            .is_some_and(|last| last.revision == image.revision && last.size == image.size);
        if already_uploaded {
            return upload(image);
        }

        let now = Instant::now();
        if !mode_changed
            && last
                .as_ref()
                .is_some_and(|last| now.duration_since(last.at) < GROUND_OVERLAY_UPLOAD_INTERVAL)
        {
            return false;
        }
        let pending = Self {
            revision: image.revision,
            size: image.size,
            at: now,
        };
        if !upload(image) {
            return false;
        }
        *last = Some(pending);
        true
    }
}

pub struct TerrainRender {
    heightmap: HeightmapRender<CSIZE, CRESO>,
    last_overlay_upload: Option<GroundOverlayUpload>,
}

impl TerrainRender {
    pub fn new(gfx: &mut GfxContext, map: &RenderMap) -> Self {
        let (w, h) = map.environment().size();

        let terrain = HeightmapRender::new(gfx, w as u32, h as u32);

        Self {
            heightmap: terrain,
            last_overlay_upload: None,
        }
    }

    pub(super) fn set_ground_overlay(
        &mut self,
        gfx: &mut GfxContext,
        image: Option<GroundOverlayImage<'_>>,
        mode_changed: bool,
    ) -> bool {
        let Some(image) = image else {
            self.last_overlay_upload = None;
            self.heightmap.clear_ground_overlay(gfx);
            return true;
        };
        GroundOverlayUpload::submit(
            &mut self.last_overlay_upload,
            image,
            mode_changed,
            |image| self.heightmap.set_ground_overlay(gfx, image),
        )
    }

    pub(super) fn set_overlay_preview(
        &mut self,
        gfx: &mut GfxContext,
        preview: Option<GroundOverlayDisc>,
    ) {
        self.heightmap.set_overlay_preview(gfx, preview);
    }

    pub fn draw(&mut self, cam: &Camera, fctx: &mut FrameContext<'_>) {
        self.heightmap.draw_heightmap(cam, fctx);
    }

    pub(super) fn upload_bucket(
        &mut self,
        gfx: &mut GfxContext,
        map: &RenderMap,
        bucket: SubscriberChunkID,
    ) {
        for id in bucket.convert() {
            if let Some(chunk) = map.environment().get_chunk(id) {
                self.heightmap
                    .update_chunk(gfx, (id.0 as u32, id.1 as u32), chunk);
            }
        }
    }

    pub(super) fn invalidate_normals(&mut self, gfx: &GfxContext) {
        self.heightmap.invalidate_height_normals(gfx);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::Vec2;

    fn overlay_image(revision: u64) -> GroundOverlayImage<'static> {
        GroundOverlayImage {
            origin: Vec2::ZERO,
            extent: geom::vec2(1.0, 1.0),
            size: [1, 1],
            rgba: &[0; 4],
            revision,
        }
    }

    #[test]
    fn ground_overlay_rejection_keeps_upload_history() {
        let mut last = None;
        assert!(!GroundOverlayUpload::submit(
            &mut last,
            overlay_image(1),
            false,
            |_| false
        ));
        assert!(last.is_none());
        assert!(GroundOverlayUpload::submit(
            &mut last,
            overlay_image(2),
            false,
            |_| true
        ));

        let accepted_at = last.as_ref().unwrap().at;
        assert!(!GroundOverlayUpload::submit(
            &mut last,
            overlay_image(3),
            true,
            |_| false
        ));
        let accepted = last.unwrap();
        assert_eq!(accepted.revision, 2);
        assert_eq!(accepted.at, accepted_at);
    }
}
