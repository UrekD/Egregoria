use std::collections::{BTreeMap, VecDeque};
use std::ptr::addr_of;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

use common::timestep::MAX_WARP;

use crate::rendering::immediate::{ImmediateDraw, ImmediateSound};
use crate::rendering::infill_visuals::InfillRenderer;
use crate::rendering::world_snapshot::{
    HudSnapshot, LatestViews, MapPrepInput, SelectionView, SnapshotSource, ViewRequest,
    WorldUpdate, WorldView,
};
use common::history::History;
use common::saveload::{self, SlotId};
use engine::frame_profile::CpuPhase;
use engine::{
    framework::PreparedGui, Context, FrameContext, InputContext, MeshBuilder, Tesselator,
};
use geom::{vec2, vec3, Camera, LinearColor, AABB};
use simulation::economy::Government;
use simulation::map::{RenderMap, SubscriberChunkID, UpdateType};
use simulation::Simulation;

use crate::audio::{AudioInputs, GameAudio};
use crate::automation::Automation;
use crate::debug_gui::debug_window::DebugObjs;
use crate::debug_gui::{render_oldgui, VehicleHover};
use crate::gui;
use crate::gui::follow::FollowEntity;
use crate::gui::keybinds::KeybindState;
use crate::gui::overlays::land_tiles;
use crate::gui::terraforming::TerraformingResource;
use crate::gui::toolbox::building;
use crate::gui::windows::settings::{manage_settings, Settings};
use crate::gui::UiTextures;
use crate::gui::{render_newgui, GuiState, TimeAlways, Tool};
use crate::inputmap::{Bindings, InputAction, InputMap, WorldInput};
#[cfg(feature = "multiplayer")]
use crate::network::NetworkState;
use crate::rendering::{InstancedRender, MapRenderOptions, MapRenderer, MapStaging, OrbitCamera, ZoningStamp};
use crate::session::save_coordinator::{SaveCoordinator, SavePermit};
use crate::session::{
    self, CityProgress, Departure, DeparturePhase, DiscoveredSlots, FailedSnapshots, PreparedWorld,
    SaveFailure, SaveInFlight, SaveKind, SaveRequest, SaveResult, SessionScreen, SessionState,
    SlotCompatibility, WorldJobError, WorldJobKind, WorldJobOutcome, WorldReplacement,
};
use crate::sim_thread::{
    self, BatchId, Boundary, ReplyKind, Request, SimThread, SubmitError, SubmitErrorWithRequest,
};
use crate::uiworld::{ReceivedCommands, SaveLoadState, UiWorld};
use prototypes::GameTime;
use simulation::utils::scheduler::{KernelStats, SeqSchedule};
use simulation::world_command::{WorldCommand, WorldCommands};

pub const VERSION: &str = common::saveload::GAME_VERSION;

/// State is the main struct that contains all the state of the game and game UI.
pub struct State {
    pub sim: Arc<RwLock<Simulation>>,
    pub uiw: UiWorld,
    pub game_schedule: SeqSchedule,
    driver: Option<SimThread>,
    last_batch: Option<BatchId>,
    applied_batch: Option<BatchId>,
    rendered_batch: Option<BatchId>,
    batch_in_flight: bool,
    staged: Option<Request>,
    sent_warp: u32,
    sampled_step: Option<(u64, u64, Option<Instant>)>,
    frame_profile_panel: crate::frame_profile::Panel,
    fence: Fence,
    install: Option<Install>,
    release_sent: bool,
    capture: Option<PendingCapture>,
    retiring_save: Option<(u64, SaveInFlight)>,
    deleted_save: Option<u64>,
    save_notice_until: Option<Instant>,
    departure_target: Option<DepartureTarget>,
    lot_brush_dirty: bool,
    lot_brush_save: Option<Receiver<()>>,

    delete: Option<PendingDelete>,
    camera_bounds: AABB,
    deferred_input: VecDeque<WorldInputSample>,
    pending_hand: Option<WorldInputSample>,
    bulldozer_view: Option<DragView>,
    close_requested: bool,
    #[cfg(feature = "multiplayer")]
    network: Option<NetworkTransition>,
    #[cfg(feature = "multiplayer")]
    network_disconnecting: bool,

    instanced_renderer: InstancedRender,
    map_renderer: Option<MapRenderer>,
    local_snapshot: SnapshotSource,
    last_live_ui: Option<Instant>,
    pending_map: Option<MapPrepInput>,
    staged_map: Option<StagedMap>,
    views: LatestViews,
    prepared: Option<PreparedFrame>,
    infill: Option<InfillRenderer>,
    report_frame_times: bool,
    immediate_renderer: MeshBuilder<true>,
    automation: Option<Automation>,
    startup: Option<Receiver<Result<StartupWorld, String>>>,
    dormant_script_state: Option<(u64, BTreeMap<String, u64>)>,

    all_audio: GameAudio,
}

struct StagedMap {
    input: MapPrepInput,
    staging: MapStaging,
    view: Arc<WorldView>,
    replacement: Option<MapRenderer>,
}

struct PreparedFrame {
    map: Arc<RenderMap>,
    view: Arc<WorldView>,
}

struct CapturedFrame {
    gui: Option<PreparedGui>,
    ground: Option<gui::overlays::GroundPrep>,
    audio: Option<AudioInputs>,
    world_draw: bool,
    overlay: Option<(gui::overlays::OverlayMode, u64, u64)>,
}

#[derive(Default)]
enum Fence {
    #[default]
    Open,
    Pending(BatchId),
    Paused(Boundary),
    Resuming(BatchId),
}

enum Install {
    Startup(StartupWorld),
    Job(PreparedWorld, WorldJobKind),
    Replacement(WorldReplacement),
    #[cfg(feature = "multiplayer")]
    Network(Simulation, crate::network::Client),
    #[cfg(feature = "multiplayer")]
    RestoreNetworkSource,
}

#[cfg(feature = "multiplayer")]
enum NetworkTransition {
    Starting(Receiver<Result<NetworkReady, String>>),
    Connecting(crate::network::Client),
    Hosting(crate::network::Server),
}

#[cfg(feature = "multiplayer")]
enum NetworkReady {
    Client(crate::network::Client),
    Server(crate::network::Server),
}

enum DepartureTarget {
    Pending(Receiver<std::io::Result<SaveRequest>>),
    Ready(SaveRequest),
}

struct PendingDelete {
    slot: SlotId,
    generation: u64,
    result: Receiver<std::io::Result<()>>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SaveDisposition {
    Current,
    Deleted,
    Retired { deleted: bool },
}

const DEFERRED_INPUT_LIMIT: usize = 8;

enum HandStep {
    Dropped,
    Pending,
    Click(
        geom::Ray3,
        crate::inputmap::SurfaceHits,
        gui::selectable::HandTarget,
    ),
}

struct WorldInputSample {
    generation: u64,
    input: WorldInput,
    pointer: engine::PointerFrame,
    ray: Option<geom::Ray3>,
    hand_pick: Option<gui::selectable::HandPick>,
    /// The click's winner, kept until the button is released.
    hand_result: Option<(
        geom::Ray3,
        crate::inputmap::SurfaceHits,
        gui::selectable::HandTarget,
    )>,
    overlay: gui::overlays::OverlayMode,
    press_events: Vec<egui::Event>,
    tool: Tool,
    company: Option<prototypes::GoodsCompanyID>,
    district: Option<gui::district::DeferredStroke>,
    drag_view: Option<DragView>,
}

#[derive(Clone, Copy, PartialEq)]
struct DragView {
    eye: geom::Vec3,
    inverse_projection: [geom::Vec4; 4],
    viewport: (f32, f32),
}

impl DragView {
    fn new(camera: &Camera) -> Self {
        let geom::Matrix4 { x, y, z, w } = camera.inv_proj_cache;
        Self {
            eye: camera.eye(),
            inverse_projection: [x, y, z, w],
            viewport: (camera.viewport_w, camera.viewport_h),
        }
    }
}

impl WorldInputSample {
    fn is_hand_click(&self) -> bool {
        self.tool == Tool::Hand && self.input.just_pressed(InputAction::Select)
    }

    /// Page a pending hand click from its press. The winner waits for the
    /// release, and a map edit elsewhere never discards it: the target is
    /// validated against the live map when the click is dispatched.
    fn advance_hand_click(
        &mut self,
        sim: &Simulation,
        picker: &gui::selectable::VehiclePicker,
        released: bool,
    ) -> HandStep {
        let Some(pick) = self.hand_pick.as_mut() else {
            return HandStep::Dropped;
        };
        if !pick.matches(sim) {
            return HandStep::Dropped;
        }
        if self.hand_result.is_none() {
            let mut meter = gui::overlays::cache::reference_frame_meter();
            if let std::task::Poll::Ready(result) = pick.resume(picker, &mut meter) {
                self.hand_result = Some(result);
            }
        }
        match self.hand_result.take() {
            Some((ray, surfaces, target)) if released => HandStep::Click(ray, surfaces, target),
            result => {
                self.hand_result = result;
                HandStep::Pending
            }
        }
    }

    /// This frame as the UI systems see it while a click is still pending:
    /// no press edge and no pick, so only the click's own dispatch selects.
    fn ongoing(&self) -> Self {
        Self {
            generation: self.generation,
            input: self.input.without_press(),
            pointer: self.pointer.clone(),
            ray: self.ray,
            hand_pick: None,
            hand_result: None,
            overlay: self.overlay,
            press_events: Vec::new(),
            tool: self.tool,
            company: self.company,
            district: None,
            drag_view: self.drag_view,
        }
    }

    fn same_tool(&self, current: &Self) -> bool {
        self.generation == current.generation
            && self.tool == current.tool
            && self.company == current.company
    }

    fn hand_release(&self, pointer: &engine::PointerFrame) -> bool {
        self.input
            .select_mouse_button()
            .is_none_or(|button| pointer.released_buttons.contains(&button))
    }

    fn drag_uses_changed_view(&self, current: Option<DragView>) -> bool {
        self.drag_view.is_some_and(|view| current != Some(view))
    }

    fn has_edge(&self) -> bool {
        self.input.has_edge()
            || self.pointer.interrupted
            || !self.pointer.released_buttons.is_empty()
    }
}

struct PendingCapture {
    request: BatchId,
    permit: SavePermit,
    coordinator: SaveCoordinator,
    slot: SlotId,
    name: String,
    camera: common::saveload::SlotCamera,
    sender: mpsc::Sender<SaveResult>,
}

impl engine::framework::State for State {
    fn new(ctx: &mut Context) -> Self {
        profiling::scope!("game_loop::init");
        goryak::set_blur_texture(ctx.yakui.blur_bg_texture);

        let camera = OrbitCamera::load((ctx.gfx.size.0, ctx.gfx.size.1));

        log::info!("loaded egui_render");

        let automation = Automation::take_startup();
        let game_schedule = SeqSchedule::default();
        let mut uiworld = UiWorld::init();
        let mut startup = None;
        let sim = if automation.is_some() {
            crate::init::configure_script_settings(&uiworld);
            let sim = Simulation::new_with_options(scenarios::builtin::smoke::OPTIONS);
            uiworld.write::<SessionState>().active_slot = Some(SlotId::legacy());
            uiworld.write::<SessionState>().city_name = "World (legacy)".into();
            uiworld.write::<SaveLoadState>().saved_progress = Some(CityProgress::capture(&sim));
            sim
        } else {
            *uiworld.write::<SessionScreen>() = SessionScreen::MainMenu;
            uiworld.write::<SessionState>().starting_up = true;
            let (sender, result) = mpsc::channel();
            startup = Some(result);
            std::thread::spawn(move || {
                let _ = sender.send(startup_world());
            });
            Simulation::new(false)
        };

        uiworld.write::<SaveLoadState>().threaded = true;
        let mut bindings = uiworld.write::<Bindings>();
        bindings.fill_missing_defaults();
        uiworld.write::<InputMap>().build_input_tree(&mut bindings);
        drop(bindings);

        uiworld.insert(UiTextures::new(&mut ctx.gfx, &mut ctx.yakui));
        uiworld
            .write::<gui::selectable::VehiclePicker>()
            .load_models(&mut ctx.gfx);

        uiworld.insert(camera.camera);
        uiworld.insert(camera);

        log::info!("version is {}", VERSION);

        {
            let s = uiworld.read::<Settings>();
            manage_settings(ctx, &s);
        }

        defer!(log::info!("finished init of game loop"));
        building::do_icons(ctx, &uiworld);

        sim.map().dispatch_all();
        uiworld.write::<gui::ToastState>().track_garbage(&sim);
        let world = Arc::new(RwLock::new(sim));
        if simulation::map_dynamic::transit::tram_enabled() {
            uiworld.insert(gui::road_options::TramPreviewWorker::new(&world));
        }
        let driver = Some(SimThread::from_world(
            world.clone(),
            Simulation::schedule(),
            0,
        ));
        let me = Self {
            uiw: uiworld,
            game_schedule,
            instanced_renderer: InstancedRender::new(&mut ctx.gfx),
            map_renderer: None,
            local_snapshot: SnapshotSource::default(),
            last_live_ui: None,
            pending_map: None,
            staged_map: None,
            views: LatestViews::default(),
            prepared: None,
            infill: None,
            report_frame_times: std::env::var_os("EGREGORIA_FRAME_TIMINGS").is_some(),
            all_audio: GameAudio::new(&mut ctx.audio),
            sim: world,
            driver,
            last_batch: None,
            applied_batch: None,
            rendered_batch: None,
            batch_in_flight: false,
            staged: None,
            sent_warp: 0,
            sampled_step: None,
            frame_profile_panel: Default::default(),
            fence: Fence::Open,
            install: None,
            release_sent: false,
            capture: None,
            retiring_save: None,
            deleted_save: None,
            save_notice_until: None,
            departure_target: None,
            lot_brush_dirty: false,
            lot_brush_save: None,
            delete: None,
            camera_bounds: AABB::zero(),
            deferred_input: VecDeque::new(),
            pending_hand: None,
            bulldozer_view: None,
            close_requested: false,
            #[cfg(feature = "multiplayer")]
            network: None,
            #[cfg(feature = "multiplayer")]
            network_disconnecting: false,
            immediate_renderer: MeshBuilder::new(ctx.gfx.tess_material),
            automation,
            startup,
            dormant_script_state: None,
        };
        me
    }

    fn frame(&mut self, ctx: &mut Context) {
        if ctx.gfx.frame_profile.is_some() {
            self.frame_profile_panel.export_requested(&ctx.gfx, &self.uiw);
        }
        self.uiw.write::<TimeAlways>().0 += ctx.delta;
        {
            let mut timings = self.uiw.write::<Timings>();
            timings.engine_render_time.add_value(ctx.times.render_time);
            timings.gui_time.add_value(ctx.times.gui_time);
            timings.total_cpu_time.add_value(ctx.times.total_cpu_time);
            timings.all.add_value(ctx.delta);
        }

        self.uiw.write::<SessionState>().interaction_blocked = false;
        self.invalidate_placements();
        self.pump_simulation(ctx.gfx.frame_profile.is_some());
        if !self.step_session(ctx) {
            return;
        }
        manage_settings(ctx, &self.uiw.read::<Settings>());
        let driver_view = self.driver.as_ref().map(SimThread::view);
        if let Some(view) = &driver_view {
            view.set_redraw_waker(|| {
                let window = ctx.gfx.window.as_ref().map(Arc::downgrade);
                move || {
                    if let Some(window) = &window {
                        if let Some(window) = window.upgrade() {
                            window.request_redraw();
                        }
                    }
                }
            });
            if ctx.gfx.frame_profile.is_some() {
                view.enable_wait_profile();
            }
        }

        let surface_ready = ctx.acquire_surface();
        let scripted = self.automation.is_some();
        let view_input = !scripted && self.prepare_input(ctx, false);
        self.update_warp();
        let at_max = driver_view.is_some() && self.sent_warp == MAX_WARP;
        // Fixed speeds freeze the same way MAX does when the worker is busy:
        // sample on the worker instead of reserving a read that never lands.
        let fast_forward =
            at_max || (driver_view.is_some() && matches!(self.sent_warp, 8 | 20 | 50));
        let live_widgets = self.needs_live_presentation();
        let mut frame_only = false;
        let mut reserve_read = true;
        if surface_ready && at_max && !live_widgets {
            if let Some(automation) = &mut self.automation {
                frame_only = automation
                    .advance_frame_wait(ctx, &self.uiw)
                    .unwrap_or_else(|error| crate::automation::fail(&error));
            } else if !self.needs_live_input_at_max(ctx) {
                // Audio and hover still get a periodic live sample. A missed
                // opportunistic sample leaves ordinary MAX redraws independent.
                let age = self.last_live_ui.map(|at| at.elapsed());
                frame_only = age.is_some_and(|age| age < Duration::from_millis(250));
                reserve_read = age.is_none_or(|age| age >= Duration::from_secs(1));
            }
        } else if surface_ready
            && fast_forward
            && !live_widgets
            && self.automation.is_none()
            && !self.needs_live_input_at_max(ctx)
        {
            // Fixed speeds share MAX's periodic-sample policy: worker sampling
            // keeps the view fresh while the worker is mid-step.
            let age = self.last_live_ui.map(|at| at.elapsed());
            frame_only = age.is_some_and(|age| age < Duration::from_millis(250));
            reserve_read = age.is_none_or(|age| age >= Duration::from_secs(1));
        }
        if let Some(view) = &driver_view {
            let request = (surface_ready && fast_forward && (frame_only || !reserve_read))
                .then(|| self.view_request());
            if let Some(update) = view.poll_render(request) {
                self.accept_render_update(update);
            }
        }
        let prep_start = ctx.gfx.profile_timer();
        let mut acquired = false;
        let mut captured = None;
        if surface_ready && !frame_only {
            let lease_start = ctx.gfx.profile_timer();
            if let Some(view) = &driver_view {
                let lease = view.try_read_for_frame(reserve_read);
                ctx.gfx.profile_elapsed(CpuPhase::SimLease, lease_start);
                if let Some(sim) = lease {
                    let hold = ctx.gfx.profile_timer();
                    acquired = true;
                    if !scripted {
                        self.last_live_ui = Some(Instant::now());
                    }
                    captured = self.capture_frame(ctx, &sim, Some(view), view_input);
                    drop(sim);
                    if let (Some(profile), Some(hold)) = (&mut ctx.gfx.frame_profile, hold) {
                        profile.record_sim_read_lease(hold.elapsed());
                    }
                }
            } else {
                let world = self.sim.clone();
                if let Ok(sim) = world.try_read() {
                    ctx.gfx.profile_elapsed(CpuPhase::SimLease, lease_start);
                    acquired = true;
                    self.sampled_step = Some((
                        self.uiw.read::<SessionState>().generation,
                        sim.get_tick(),
                        ctx.gfx.profile_timer(),
                    ));
                    captured = self.capture_frame(ctx, &sim, None, view_input);
                };
            }
        }
        if let Some(view) = &driver_view {
            let (hits, misses) = view.fire_truck_lookups();
            ctx.gfx.perf.set_fire_truck_lookups(hits, misses);
        }
        if driver_view.is_some() && !acquired {
            if let Some(profile) = &mut ctx.gfx.frame_profile {
                profile.record_sim_read_lease(Duration::ZERO);
            }
        }
        ctx.gfx.profile_elapsed(CpuPhase::WorldPrep, prep_start);

        if let Some(profile) = &mut ctx.gfx.frame_profile {
            let generation = self.uiw.read::<SessionState>().generation;
            if let Some((_, step, Some(at))) = self.sampled_step.filter(|s| s.0 == generation) {
                profile.record_sim(at, generation, step, self.uiw.read::<Settings>().time_warp);
                if let Some(view) = &driver_view {
                    profile.record_sim_work(view.work_totals());
                }
            }
        }

        if !acquired {
            gui::overlays::clear_info_view();
            self.uiw.write::<SaveLoadState>().authoring_blocked = true;
            if driver_view
                .as_ref()
                .is_some_and(|view| view.replacement_pending())
            {
                self.cancel_hand_click();
            } else if view_input {
                if session::world_interaction(&self.uiw) {
                    let sample = self.sample_world_input(ctx);
                    self.invalidate_hand_click(&sample);
                    defer_world_input(&self.uiw, &mut self.deferred_input, sample);
                } else {
                    self.cancel_hand_click();
                }
                self.manage_io(ctx, None);
            }
            self.uiw.camera_mut().update(ctx);
            if frame_only && scripted {
                *self.uiw.write::<Camera>() = self.uiw.read::<OrbitCamera>().camera;
            }
        }
        if surface_ready {
            let owned_fallback = frame_only
                || !reserve_read
                || (!at_max && !acquired && !scripted && self.prepared.is_some());
            let map_start = ctx.gfx.profile_timer();
            self.prepare_map(ctx);
            ctx.gfx.profile_elapsed(CpuPhase::MapMesh, map_start);
            if let Some(frame) = captured {
                self.present_captured(ctx, frame);
            } else if can_present_owned(owned_fallback, live_widgets) {
                self.present_captured(
                    ctx,
                    CapturedFrame {
                        gui: None,
                        ground: None,
                        audio: None,
                        world_draw: false,
                        overlay: None,
                    },
                );
            }
        }
    }

    fn resized(&mut self, ctx: &mut Context, size: (u32, u32, f64)) {
        self.uiw
            .write::<OrbitCamera>()
            .resize(ctx, size.0 as f32, size.1 as f32);
    }

    fn exit(&mut self) -> bool {
        self.close_requested = true;
        false
    }
}

pub(crate) fn stage_frame_commands(uiw: &UiWorld) -> Result<Option<Request>, WorldCommands> {
    gui::bulldozer::finish_auto_bulldoze(uiw);
    let commands = std::mem::take(&mut *uiw.commands());
    let guard = uiw.write::<gui::overlays::cache::FrameGuard>().0.take();
    if commands.is_empty() {
        return Ok(None);
    }
    let fits = if guard.is_some() {
        sim_thread::fits(&commands)
    } else {
        sim_thread::can_submit_batch(&commands)
    };
    if !fits {
        return Err(commands);
    }
    Ok(Some(match guard {
        Some((index, action)) => Request::GuardedBatch {
            commands,
            index,
            action,
        },
        None => Request::Batch(commands),
    }))
}

fn dispatch_hand_click(
    sim: &Simulation,
    uiw: &UiWorld,
    input: WorldInput,
    pointer: engine::PointerFrame,
    ray: geom::Ray3,
    surfaces: crate::inputmap::SurfaceHits,
    target: gui::selectable::HandTarget,
) {
    {
        let mut mapped = uiw.write::<InputMap>();
        mapped.set_world_input(input);
        mapped.set_hand_projection(ray, surfaces);
    }
    pointer.publish();
    uiw.write::<gui::selectable::VehiclePicker>().hand_hit = Some(target);
    gui::run_ui_systems(sim, uiw);
    uiw.write::<gui::selectable::VehiclePicker>().hand_hit = None;
}

fn can_present_owned(available: bool, live_widgets: bool) -> bool {
    // Yakui receives events against the last tree. Rebuilding a reduced tree
    // here would drop latched clicks and focus from live widgets.
    available && !live_widgets
}

/// Reissue retained tool overlays without dispatching input or advancing previews.
pub(crate) fn blocked_frame_zoning_reuse(uiw: &UiWorld, world_draw: bool) {
    if uiw.zoning_display_reuse(world_draw) {
        MapRenderer::reuse_zoning_overlay();
    }
    if world_draw && !uiw.can_author() {
        gui::district::reuse_overlay(uiw);
    }
}

fn defer_world_input(
    uiw: &UiWorld,
    deferred: &mut VecDeque<WorldInputSample>,
    mut sample: WorldInputSample,
) {
    if sample.tool == Tool::District {
        if sample.pointer.blocked || sample.pointer.interrupted {
            return;
        }
        let input = uiw.read::<InputMap>();
        let mut gui = uiw.write::<GuiState>();
        let tool = &mut gui.windows.districts.tool;
        // Pair raw edges even when the simulation is unavailable. A release
        // completes one queue entry, so capture cannot strand half a stroke.
        if let Some(pending) = deferred
            .back_mut()
            .filter(|previous| previous.same_tool(&sample))
            .and_then(|previous| previous.district.as_mut())
            .filter(|stroke| !stroke.complete())
        {
            if pending.released(&input, &sample.pointer) {
                if let Some(ray) = sample.ray {
                    pending.finish(ray);
                } else {
                    deferred.pop_back();
                }
            }
            return;
        }
        let Some(ray) = sample.ray else { return };
        sample.district = tool.defer(&input, &sample.pointer, ray);
        if sample.district.is_none() {
            return;
        }
    } else if !sample.has_edge() {
        return;
    }
    if deferred.len() < DEFERRED_INPUT_LIMIT {
        deferred.push_back(sample);
    } else {
        session::notify(
            uiw,
            "Simulation busy. Wait for the pending edits before placing more.",
        );
    }
}

fn dispatch_tool_input(uiw: &UiWorld, sim: &Simulation, sample: WorldInputSample) {
    if let Some(stroke) = sample.district.filter(|stroke| stroke.complete()) {
        stroke.submit(sim, uiw);
        return;
    }
    let tool = *uiw.read::<Tool>();
    let mut input = uiw.write::<InputMap>();
    input.set_world_input(sample.input);
    let ray = if tool == Tool::Hand { None } else { sample.ray };
    input.set_world_ray(ray, &sim.map(), tool.is_roadbuild());
    drop(input);
    sample.pointer.publish();
    if tool == Tool::Bulldozer {
        uiw.write::<gui::bulldozer::BulldozerState>()
            .record_press_order(&sample.press_events);
    }
    gui::run_ui_systems(sim, uiw);
}

fn prepare_world_input(
    uiw: &UiWorld,
    deferred_input: &mut VecDeque<WorldInputSample>,
    raw: &InputContext,
    view_input: bool,
    keyboard: bool,
    mouse: bool,
    keybind_mode: bool,
) {
    let mut input = uiw.write::<InputMap>();
    if view_input {
        input.prepare_frame(raw, keyboard, mouse);
        if keybind_mode {
            input.suppress_shortcuts();
        }
    }
    if *uiw.read::<Tool>() != Tool::District {
        return;
    }

    // Observe the current input before simulation access or deferred replay can
    // skip this frame. Pending samples from an interrupted drag are stale too.
    let owns_world_input = view_input && !keybind_mode && session::world_interaction(uiw);
    let pointer = engine::pointer_frame();
    let mut gui = uiw.write::<GuiState>();
    let tool = &mut gui.windows.districts.tool;
    let interrupted = tool.observe_input(&input, &pointer, owns_world_input);
    deferred_input.retain(|sample| {
        sample
            .district
            .as_ref()
            .is_none_or(|stroke| stroke.complete() || (!interrupted && stroke.allowed(&input)))
    });
}

impl State {
    fn view_request(&self) -> ViewRequest {
        ViewRequest {
            camera: (session::playing(&self.uiw) && !self.uiw.read::<GuiState>().hidden)
                .then(|| self.uiw.camera().camera),
        }
    }

    fn needs_live_presentation(&self) -> bool {
        *self.uiw.read::<gui::overlays::OverlayMode>() != gui::overlays::OverlayMode::Off
            || self.uiw.read::<DebugObjs>().has_unselected_overlay()
            || self.uiw.read::<VehicleHover>().has_hit()
            || gui::needs_live_world(&self.uiw)
    }

    fn needs_live_input_at_max(&self, ctx: &Context) -> bool {
        let pointer = ctx.input.pointer_frame(ctx.egui.last_mouse_captured);
        !self.deferred_input.is_empty()
            || self.pending_hand.is_some()
            || pointer.interrupted
            || pointer.held_buttons.contains(&engine::MouseButton::Left)
            || pointer
                .released_buttons
                .contains(&engine::MouseButton::Left)
            || !self.uiw.read::<InputMap>().just_act.is_empty()
            || land_tiles::shortcut_pending(&self.uiw)
            || self.uiw.read::<FollowEntity>().0.is_some()
            || gui::chat::pending(&self.uiw)
    }

    fn accept_render_update(&mut self, update: WorldUpdate) {
        if let Some(input) = update.map {
            if let Some(pending) = &mut self.pending_map {
                pending.merge(input);
            } else {
                self.pending_map = Some(input);
            }
        }
        self.views.publish(update.view);
    }

    fn capture_frame(
        &mut self,
        ctx: &mut Context,
        sim: &Simulation,
        driver_view: Option<&sim_thread::WorldView>,
        mut view_input: bool,
    ) -> Option<CapturedFrame> {
        let generation = self.uiw.read::<SessionState>().generation;
        let replaced = driver_view.is_some_and(sim_thread::WorldView::take_replaced);
        if replaced {
            crate::inputmap::reset_deck_picker_cache();
            gui::overlays::reset_world_cache();
            gui::selectable::VehiclePicker::reset(&self.uiw, generation);
            *self.uiw.write::<VehicleHover>() = VehicleHover::default();
            self.deferred_input.clear();
            self.pending_hand = None;
            *self.uiw.write::<gui::InspectedEntity>() = Default::default();
            *self.uiw.write::<gui::InspectedBuilding>() = Default::default();
            *self.uiw.write::<gui::InspectedRoad>() = Default::default();
            self.uiw.write::<FollowEntity>().0 = None;
            self.uiw.write::<ImmediateDraw>().clear_persistent();
            self.all_audio.reset_world();
        }
        let epoch = if let Some(view) = driver_view {
            view.capture_map(sim, generation)
        } else {
            self.local_snapshot.capture_map(sim, generation, false)
        };
        let world_draw = self.prepared.as_ref().is_some_and(|frame| {
            frame.view.stamp.generation == generation && frame.view.stamp.map_epoch == epoch
        });
        let scripted = self.automation.is_some();
        if scripted {
            if !self.step_automation(ctx, sim, world_draw) {
                return None;
            }
            view_input = self.prepare_input(ctx, true);
        }
        self.update_warp();
        let can_author = world_draw && self.can_collect_commands();
        self.uiw.write::<SaveLoadState>().authoring_blocked = !can_author;
        self.uiw.write::<gui::inspect::VehicleRouteFrame>().clear();
        let commands_observed = self.update_world(ctx, sim, scripted, view_input, world_draw);
        let overlay = gui::overlays::current_overlay(
            *self.uiw.read::<gui::overlays::OverlayMode>(),
            &self.uiw,
        );
        let mut overlay_work = gui::overlays::cache::reference_frame_meter();
        gui::overlays::capture_info_view(&self.uiw, sim, generation, epoch, &mut overlay_work);

        let paused = self.uiw.read::<Settings>().time_warp == 0
            || session::modal(&self.uiw)
            || self.uiw.read::<SaveLoadState>().is_replaying();
        let boundary = Boundary {
            generation,
            completed_step: driver_view
                .map_or_else(|| sim.get_tick(), |view| view.completed_step()),
            last_batch: self.applied_batch,
            tick: sim.get_tick(),
        };
        let request = self.view_request();
        let update = if let Some(view) = driver_view {
            view.capture_render(sim, boundary, request, paused, scripted)
        } else {
            self.local_snapshot
                .capture_view(sim, boundary, request, paused, true);
            self.local_snapshot.take()
        };
        if let Some(update) = update {
            self.accept_render_update(update);
        }

        self.immediate_renderer.clear();
        let ground = world_draw.then(|| {
            let ground =
                gui::overlays::prepare_ground(&self.uiw, sim, generation, &mut overlay_work);
            if !self.uiw.read::<SessionState>().interaction_blocked {
                gui::overlays::draw_frame(sim, &self.uiw, &mut overlay_work);
                gui::inspect::draw_vehicle_route(sim, &self.uiw);
            }
            let mut tess = self.immediate_renderer.mk_tess();
            self.uiw.camera().cull_tess(&mut tess);
            Self::prepare_debug_draw(&self.uiw, sim, &mut tess);
            ground
        });
        let audio = (self.startup.is_none()
            && !self.uiw.read::<SessionState>().interaction_blocked)
            .then(|| self.all_audio.capture(sim, &self.uiw));
        gui::observe_hud(&self.uiw, sim);
        let hover = self.update_vehicle_hover(ctx, sim, generation);
        let gui = (hover || self.driver.is_none() || gui::needs_live_world(&self.uiw)).then(|| {
            let view = self.views.latest().unwrap().clone();
            let width = Self::yakui_width(ctx);
            ctx.prepare_gui(
                self,
                |state, ui, gfx| {
                    state.render_world_gui(ui, sim);
                    state.draw_profile_panel(ui, gfx);
                },
                |state| state.render_world_yakui(Some(sim), Some(&view.hud), world_draw, width),
            )
        });
        gui::chat::submit_pending(&self.uiw, *sim.read::<GameTime>());
        if commands_observed {
            *self.uiw.write::<ReceivedCommands>() = ReceivedCommands::default();
        }
        Some(CapturedFrame {
            gui,
            ground,
            audio,
            world_draw,
            overlay: world_draw.then_some((overlay, generation, epoch)),
        })
    }

    fn update_vehicle_hover(&self, ctx: &Context, sim: &Simulation, generation: u64) -> bool {
        let screen = ctx.input.mouse.screen;
        let mut hover = self.uiw.write::<VehicleHover>();
        if matches!(*self.uiw.read::<Tool>(), Tool::Hand | Tool::RoadEditor)
            && session::world_interaction(&self.uiw)
            && !self.uiw.read::<GuiState>().hidden
            && self.uiw.can_author()
            && !ctx.egui.last_mouse_captured
            && !goryak::pointer_over_ui(screen.x, screen.y)
        {
            let picker = self.uiw.read::<gui::selectable::VehiclePicker>();
            let ray = picker.displayed_ray(screen, generation);
            hover.update_displayed(&picker, sim, ray, generation, Instant::now());
            hover.has_hit()
        } else {
            self.uiw
                .read::<gui::selectable::VehiclePicker>()
                .cancel_hover();
            *hover = VehicleHover::default();
            false
        }
    }

    fn yakui_width(ctx: &Context) -> f32 {
        ctx.yakui.yakui.layout_dom().unscaled_viewport().size().x / ctx.yakui.zoom_factor
    }

    fn draw_profile_panel(&mut self, ui: &egui::Context, gfx: &engine::GfxContext) {
        if self.automation.is_none() && gfx.frame_profile.is_some() {
            self.frame_profile_panel.draw(ui, gfx);
        }
    }

    fn reset_render_source(&mut self) {
        gui::overlays::clear_info_view();
        *self.uiw.write::<gui::chat::GUIChatState>() = Default::default();
        self.local_snapshot = SnapshotSource::default();
        self.pending_map = None;
        self.staged_map = None;
        self.views.clear();
        self.prepared = None;
        self.infill = None;
        self.map_renderer = None;
        self.last_live_ui = None;
        self.sampled_step = None;
    }

    fn prepare_map(&mut self, ctx: &mut Context) {
        if self.staged_map.is_none() {
            let ready = self
                .pending_map
                .as_ref()
                .zip(self.views.latest())
                .is_some_and(|(input, view)| {
                    input.generation == view.stamp.generation
                        && input.target_epoch == view.stamp.map_epoch
                });
            if ready {
                let input = self.pending_map.take().unwrap();
                let view = self.views.latest().unwrap().clone();
                let terrain_buckets = input
                    .affected_chunks
                    .values()
                    .filter(|kind| kind.contains(UpdateType::Terrain))
                    .count();
                let full_refresh = input.full_refresh
                    || terrain_buckets > 8
                    || self.prepared.as_ref().is_none_or(|frame| {
                        frame.view.stamp.generation != input.generation
                            || frame.view.stamp.map_epoch != input.base_epoch
                    });
                let mut input = input;
                input.full_refresh = full_refresh;
                if full_refresh {
                    input.affected_chunks = input
                        .source
                        .environment()
                        .chunks()
                        .map(|(chunk, _)| (chunk.convert_up(), UpdateType::all()))
                        .collect();
                    for &object in input.source.spatial_map().objects() {
                        let chunk = SubscriberChunkID::new(input.source.canonical_position(object));
                        input.affected_chunks.insert(chunk, UpdateType::all());
                    }
                }
                let previous = self.prepared.as_ref().filter(|_| !full_refresh);
                self.staged_map = Some(StagedMap {
                    staging: MapStaging::new(
                        std::mem::take(&mut input.affected_chunks),
                        previous.map(|frame| frame.map.clone()),
                    )
                    .track_infill(self.infill.is_some()),
                    replacement: full_refresh
                        .then(|| MapRenderer::new(&mut ctx.gfx, &input.source)),
                    input,
                    view,
                });
            }
        }
        // Removing a prop is no change of the map: the view carries the set, the renderer
        // rebuilds the prop cells it changes.
        if let Some(view) = self.views.latest().cloned() {
            let replacement = self
                .staged_map
                .as_mut()
                .and_then(|staged| staged.replacement.as_mut());
            for renderer in replacement.into_iter().chain(self.map_renderer.as_mut()) {
                renderer
                    .meshb
                    .set_removed(&view.removed_props, &mut ctx.gfx);
            }
        }
        if let Some(staged) = &mut self.staged_map {
            let renderer = staged
                .replacement
                .as_mut()
                .or(self.map_renderer.as_mut())
                .unwrap();
            if renderer.stage(
                &staged.input.source,
                &mut staged.staging,
                &mut staged.input.affected_chunks,
                &mut ctx.gfx,
                staged.input.full_refresh,
            ) {
                let staged = self.staged_map.take().unwrap();
                if let Some(replacement) = staged.replacement {
                    self.map_renderer = Some(replacement);
                }
                let renderer = self.map_renderer.as_mut().unwrap();
                if gui::overlays::invalidate_ground_epoch() {
                    renderer.set_ground_overlay(&mut ctx.gfx, None, true);
                }
                renderer.set_water_overview(None);
                renderer.promote(
                    &staged.input.source,
                    &staged.input.affected_chunks,
                    &staged.staging,
                    ctx,
                    staged.input.full_refresh,
                );
                if self.report_frame_times {
                    eprintln!(
                        "map_ms {} {} {:.3}",
                        staged.input.generation,
                        staged.input.target_epoch,
                        staged.input.captured_at.elapsed().as_secs_f64() * 1000.0
                    );
                }
                if let Some(infill) = &mut self.infill {
                    infill.promote(
                        &staged.input.affected_chunks,
                        staged.staging.infill_regions(),
                        renderer.meshb.chunk_props().cloned(),
                    );
                }
                self.prepared = Some(PreparedFrame {
                    map: staged.input.source,
                    view: staged.view,
                });
            }
        }
        if let Some((frame, view)) = self.prepared.as_mut().zip(self.views.latest()) {
            if frame.view.stamp.generation == view.stamp.generation
                && frame.view.stamp.map_epoch == view.stamp.map_epoch
            {
                frame.view = view.clone();
            }
        }
        if *self.uiw.read::<Tool>() == Tool::Bulldozer {
            if let Some(renderer) = &self.map_renderer {
                self.uiw
                    .write::<gui::bulldozer::BulldozerState>()
                    .set_drawn_props(renderer.meshb.chunk_props());
            }
        }
    }

    fn present_captured(&mut self, ctx: &mut Context, mut frame: CapturedFrame) {
        if self
            .driver
            .as_ref()
            .is_some_and(|driver| driver.view().replacement_pending())
        {
            self.cancel_hand_click();
            gui::overlays::clear_info_view();
            self.uiw.write::<ImmediateDraw>().clear_persistent();
            return;
        }
        let mode = gui::overlays::current_overlay(
            *self.uiw.read::<gui::overlays::OverlayMode>(),
            &self.uiw,
        );
        let overlay_current = self.prepared.as_ref().is_some_and(|prepared| {
            let stamp = prepared.view.stamp;
            frame.overlay == Some((mode, stamp.generation, stamp.map_epoch))
        });
        if !overlay_current {
            frame.ground = None;
            frame.world_draw = false;
            gui::overlays::clear_info_view();
        }
        let renderers = self.prepared.as_ref().zip(self.map_renderer.as_mut());
        if let Some((prepared, renderer)) = renderers {
            if let Some(ground) = frame.ground {
                ground.apply(renderer, &mut ctx.gfx);
            } else {
                renderer.set_overlay_preview(&mut ctx.gfx, None);
                renderer.set_water_overview(None);
                renderer.set_ground_overlay(&mut ctx.gfx, None, true);
                gui::overlays::invalidate_ground_epoch();
            }
            ctx.gfx.set_time(prepared.view.hud.time.timestamp as f32);
            if self.startup.is_none() && !self.uiw.read::<SessionState>().interaction_blocked {
                self.all_audio
                    .update(frame.audio, &prepared.map, &self.uiw, &mut ctx.audio);
            }
        }
        for (sound, kind) in self.uiw.write::<ImmediateSound>().orders.drain(..) {
            ctx.audio.play(sound, kind);
        }
        if !frame.world_draw {
            self.uiw.write::<ImmediateDraw>().orders.clear();
            self.immediate_renderer.clear();
            MapRenderer::discard_zoning_preview();
        }
        self.manage_gfx_params(ctx);
        let gui = frame.gui.unwrap_or_else(|| {
            let view = self.prepared.as_ref().map(|frame| frame.view.clone());
            let current = view
                .as_deref()
                .filter(|view| view.stamp.generation == self.uiw.read::<SessionState>().generation);
            let hud = current.map(|view| &view.hud);
            let badges_interactive = current
                .zip(self.views.latest())
                .is_some_and(|(drawn, latest)| drawn.stamp.map_epoch == latest.stamp.map_epoch);
            let width = Self::yakui_width(ctx);
            ctx.prepare_gui(self, Self::draw_profile_panel, |state| {
                state.render_world_yakui(None, hud, badges_interactive, width)
            })
        });
        self.invalidate_placements();
        if self.driver.is_some() {
            self.seal_frame_commands();
            self.update_warp();
        } else {
            // Network sessions hand the sealed queue to sim_update directly.
            gui::bulldozer::finish_auto_bulldoze(&self.uiw);
        }
        ctx.present_prepared(gui, |ctx| self.draw_prepared(ctx, frame.world_draw));
    }

    fn prepare_input(&mut self, ctx: &mut Context, scripted: bool) -> bool {
        self.uiw
            .write::<InputMap>()
            .observe_pointer_release(ctx, scripted);
        ctx.keybind_mode = self.uiw.read::<KeybindState>().enabled.is_some();
        self.uiw.write::<KeybindState>().update(
            &mut self.uiw.write::<Bindings>(),
            &mut self.uiw.write::<InputMap>(),
            &ctx.input,
        );
        let view_input = session::view_input(&self.uiw) && !session::modal(&self.uiw);
        let land_tiles_enabled = !ctx.keybind_mode && session::world_interaction(&self.uiw);
        let land_tiles_pressed = self.uiw.write::<InputMap>().land_tiles_pressed(
            &ctx.input,
            land_tiles_enabled && !ctx.egui.last_kb_captured,
            land_tiles_enabled && !ctx.egui.last_mouse_captured,
        );
        land_tiles::latch_shortcut(&self.uiw, land_tiles_enabled, land_tiles_pressed);
        let replaying = self.uiw.read::<SaveLoadState>().is_replaying();
        prepare_world_input(
            &self.uiw,
            &mut self.deferred_input,
            &ctx.input,
            view_input,
            !ctx.egui.last_kb_captured || replaying,
            !ctx.egui.last_mouse_captured,
            ctx.keybind_mode,
        );
        if view_input {
            if !ctx.keybind_mode && !replaying {
                GuiState::apply_time_shortcut(&self.uiw);
                let history_step = {
                    let mut input = self.uiw.write::<InputMap>();
                    let undo = input.just_act.remove(&InputAction::UndoConstruction);
                    let redo = input.just_act.remove(&InputAction::RedoConstruction);
                    if undo {
                        Some(false)
                    } else if redo {
                        Some(true)
                    } else {
                        None
                    }
                };
                if history_step.is_some_and(|redo| gui::queue_construction_step(&self.uiw, redo)) {
                    self.deferred_input.clear();
                    self.pending_hand = None;
                    self.bulldozer_view = None;
                }
                let switches_tool = {
                    let input = self.uiw.read::<InputMap>();
                    input.just_act.contains(&InputAction::Cancel)
                        || input.just_act.contains(&InputAction::Bulldozer)
                };
                if switches_tool {
                    self.deferred_input.clear();
                    self.pending_hand = None;
                    self.bulldozer_view = None;
                    gui::tool_shortcuts(&self.uiw);
                    let mut input = self.uiw.write::<InputMap>();
                    input.just_act.remove(&InputAction::Cancel);
                    input.just_act.remove(&InputAction::Bulldozer);
                }
            }
            self.uiw.write::<GuiState>().hidden ^= self
                .uiw
                .read::<InputMap>()
                .just_act
                .contains(&InputAction::HideInterface);
            gui::chat::open_from_input(&self.uiw);
        }

        view_input
    }

    fn update_world(
        &mut self,
        ctx: &mut Context,
        sim: &Simulation,
        scripted: bool,
        view_input: bool,
        world_draw: bool,
    ) -> bool {
        profiling::scope!("game_loop::update_world");
        gui::road_options::begin_tram_route_frame();
        let mut commands_observed = false;
        let rejections = std::mem::take(&mut self.uiw.write::<ReceivedCommands>().rejections);
        for (sequence, rejected) in rejections {
            self.uiw
                .write::<crate::gui::ToastState>()
                .observe_applied(sim, sequence, &rejected);
        }
        self.camera_bounds = sim.map().environment().bounds();
        let interaction = view_input && session::world_interaction(&self.uiw);
        if !interaction {
            self.cancel_hand_click();
        }
        if interaction && world_draw && land_tiles::shortcut(&self.uiw, sim) {
            self.deferred_input.clear();
            self.pending_hand = None;
            self.bulldozer_view = None;
        }
        if interaction {
            let mut sample = self.sample_world_input(ctx);
            self.invalidate_hand_click(&sample);
            if !self.uiw.can_author() {
                defer_world_input(&self.uiw, &mut self.deferred_input, sample);
                blocked_frame_zoning_reuse(&self.uiw, world_draw);
            } else {
                let deferred = self.deferred_input.pop_front();
                if self
                    .bulldozer_view
                    .is_some_and(|view| sample.drag_view != Some(view))
                    || deferred
                        .as_ref()
                        .is_some_and(|deferred| deferred.drag_uses_changed_view(sample.drag_view))
                {
                    self.interrupt_bulldozer(&mut sample);
                    self.apply_world_input(sim, sample);
                } else if let Some(deferred) = deferred.filter(|deferred| {
                    deferred.same_tool(&sample)
                        && (!deferred.is_hand_click() || deferred.overlay == sample.overlay)
                }) {
                    let mut deferred = deferred;
                    deferred
                        .pointer
                        .released_buttons
                        .extend(sample.pointer.released_buttons.iter().copied());
                    let input = sample.input.clone();
                    let pointer = sample.pointer.clone();
                    self.apply_world_input(sim, deferred);
                    self.uiw.write::<InputMap>().set_world_input(input);
                    pointer.publish();
                    defer_world_input(&self.uiw, &mut self.deferred_input, sample);
                } else {
                    self.apply_world_input(sim, sample);
                }
                commands_observed = true;
            }
        }

        if !scripted && view_input {
            self.manage_io(ctx, Some(sim));
        }
        // Give player commands priority, including an undo issued this frame.
        if !scripted && world_draw && interaction && self.uiw.can_author() {
            gui::bulldozer::auto_bulldoze_sweep(sim, &self.uiw);
        }
        if !scripted && interaction {
            FollowEntity::update_camera(&self.uiw, sim);
        }
        self.uiw.camera_mut().update(ctx);
        if scripted {
            *self.uiw.write::<Camera>() = self.uiw.read::<OrbitCamera>().camera;
        }
        commands_observed
    }

    fn can_collect_commands(&self) -> bool {
        self.driver.is_none()
            || (!self.batch_in_flight
                && self.install.is_none()
                && matches!(self.fence, Fence::Open)
                && self.staged.is_none()
                && self.uiw.commands().is_empty())
    }

    fn invalidate_placements(&mut self) {
        let tool = *self.uiw.read::<Tool>();
        let company = self.placement_company(tool);
        self.deferred_input
            .retain(|sample| sample.tool == tool && sample.company == company);
        if tool != Tool::Bulldozer {
            self.bulldozer_view = None;
        }
    }

    fn placement_company(&self, tool: Tool) -> Option<prototypes::GoodsCompanyID> {
        if tool != Tool::SpecialBuilding {
            return None;
        }
        self.uiw
            .read::<gui::specialbuilding::SpecialBuildingResource>()
            .opt
            .as_ref()
            .and_then(|kind| kind.company)
    }

    fn interrupt_bulldozer(&mut self, current: &mut WorldInputSample) {
        current.pointer.interrupted = true;
        self.deferred_input
            .retain(|sample| sample.drag_view.is_none());
        self.bulldozer_view = None;
        self.uiw.write::<InputMap>().require_fresh_pointer_press();
    }

    fn sample_world_input(&self, ctx: &mut Context) -> WorldInputSample {
        let mut pointer = engine::pointer_frame();
        let camera = self.uiw.camera().camera;
        let tool = *self.uiw.read::<Tool>();
        let generation = self.uiw.read::<SessionState>().generation;
        let input = self.uiw.read::<InputMap>();
        if tool == Tool::District && gui::district::pointer_blocked(&input, &pointer) {
            pointer.blocked = true;
        }
        let picker = self.uiw.read::<gui::selectable::VehiclePicker>();
        let overlay = gui::overlays::current_overlay(
            *self.uiw.read::<gui::overlays::OverlayMode>(),
            &self.uiw,
        );
        let ray = if pointer.blocked || ctx.egui.last_mouse_captured {
            None
        } else if tool == Tool::Hand {
            picker.displayed_ray(ctx.input.mouse.screen, generation)
        } else {
            camera.unproj_ray(ctx.input.mouse.screen)
        };
        let hand_pick = if tool == Tool::Hand && input.just_act.contains(&InputAction::Select) {
            ray.and_then(|ray| picker.hand_pick(ray, generation))
        } else {
            None
        };
        let press_events = if tool == Tool::Bulldozer {
            ctx.egui
                .platform
                .egui_input()
                .events
                .iter()
                .filter(|event| matches!(event, egui::Event::PointerButton { .. }))
                .take(16)
                .cloned()
                .collect()
        } else {
            Vec::new()
        };
        WorldInputSample {
            generation,
            input: input.world_input(),
            pointer,
            ray,
            hand_pick,
            hand_result: None,
            overlay,
            press_events,
            tool,
            company: self.placement_company(tool),
            district: None,
            drag_view: (tool == Tool::Bulldozer && self.uiw.read::<Settings>().bulldozer_drag)
                .then(|| DragView::new(&camera)),
        }
    }

    fn cancel_hand_click(&mut self) {
        self.pending_hand = None;
        self.deferred_input.retain(|sample| !sample.is_hand_click());
    }

    fn invalidate_hand_click(&mut self, current: &WorldInputSample) {
        if current.tool != Tool::Hand
            || current.pointer.blocked
            || current.pointer.interrupted
            || current.is_hand_click()
            || self
                .pending_hand
                .as_ref()
                .is_some_and(|pending| pending.overlay != current.overlay)
        {
            self.cancel_hand_click();
        }
    }

    fn apply_world_input(&mut self, sim: &Simulation, sample: WorldInputSample) {
        let click = sample.is_hand_click();
        let released = if click {
            sample.hand_release(&sample.pointer)
        } else {
            self.pending_hand.as_mut().is_some_and(|pending| {
                if pending.hand_release(&sample.pointer) {
                    if let Some(button) = pending.input.select_mouse_button() {
                        pending.pointer.released_buttons.insert(button);
                    }
                }
                pending.hand_release(&pending.pointer)
            })
        };
        if !click && self.pending_hand.is_none() {
            self.dispatch_world_input(sim, sample);
            return;
        }
        // The pick pages from the press on, and the UI keeps running while the
        // button is held: the selection aura, shortcuts and hover stay live.
        let ongoing = if click {
            let ongoing = sample.ongoing();
            self.pending_hand = Some(sample);
            ongoing
        } else {
            sample
        };
        let mut pending = self.pending_hand.take().unwrap();
        let step = pending.advance_hand_click(
            sim,
            &self.uiw.read::<gui::selectable::VehiclePicker>(),
            released,
        );
        match step {
            HandStep::Click(ray, surfaces, target) => dispatch_hand_click(
                sim,
                &self.uiw,
                pending.input,
                pending.pointer,
                ray,
                surfaces,
                target,
            ),
            HandStep::Pending => {
                self.pending_hand = Some(pending);
                self.dispatch_world_input(sim, ongoing);
            }
            HandStep::Dropped => self.dispatch_world_input(sim, ongoing),
        }
    }

    fn dispatch_world_input(&mut self, sim: &Simulation, sample: WorldInputSample) {
        self.bulldozer_view = if sample.input.select_held() && !sample.pointer.interrupted {
            sample.drag_view
        } else {
            None
        };
        dispatch_tool_input(&self.uiw, sim, sample);
    }

    fn draw_prepared(&mut self, ctx: &mut FrameContext<'_>, world_draw: bool) {
        profiling::scope!("game_loop::render");
        let Some((map_renderer, prepared)) = self.map_renderer.as_mut().zip(self.prepared.as_ref())
        else {
            return;
        };
        let start = Instant::now();
        let camera = self.uiw.camera().camera;
        let view = &prepared.view;

        if self.automation.is_some()
            && view.stamp.generation == self.uiw.read::<SessionState>().generation
        {
            map_renderer.meshb.set_map_version(view.hud.time.tick.0);
            self.rendered_batch = view.applied_batch;
        }
        let tool = *self.uiw.read::<Tool>();
        // A blocked frame queued a reuse before the HUD ran; a toolbar click
        // can close zoning after that. Drop the stale request so the departed
        // tool does not draw the retained frame for one extra frame.
        MapRenderer::discard_stale_zoning_request(&self.uiw);
        map_renderer.render(
            &prepared.map,
            view.hud.time.seconds,
            &camera,
            MapRenderOptions {
                show_arrows: tool.show_arrows(),
                show_lots: tool.show_lots(),
                zoning_stamp: Some(ZoningStamp {
                    generation: view.stamp.generation,
                    map_epoch: view.stamp.map_epoch,
                }),
            },
            &mut self.uiw.write::<ImmediateDraw>(),
            ctx,
        );

        InfillRenderer::set_enabled(
            &mut self.infill,
            self.uiw.read::<Settings>().infill_enabled,
            || map_renderer.meshb.chunk_props().cloned(),
        );
        if world_draw {
            if let Some(infill) = &mut self.infill {
                infill.draw(&prepared.map, view.stamp, camera.pos.xy(), ctx);
            }
        }

        map_renderer
            .meshb
            .draw_transit_stops(&view.transit_stops, view.transit_revision, ctx);

        let instances_start = ctx.gfx.profile_timer();
        let selection = SelectionView {
            selected: self.uiw.read::<gui::InspectedEntity>().e,
            followed: self.uiw.read::<FollowEntity>().0,
        };
        let mut picker = self.uiw.write::<gui::selectable::VehiclePicker>();
        let displayed = picker.record_displayed(
            view.stamp,
            camera,
            prepared.map.clone(),
            Some(map_renderer.meshb.rendered_sites()),
        );
        self.instanced_renderer.render(
            view,
            self.views.previous_for(view),
            selection,
            displayed,
            ctx,
        );
        drop(picker);
        ctx.gfx
            .profile_elapsed(CpuPhase::Instances, instances_start);
        {
            profiling::scope!("immediate_draw");
            let mut tess = self.immediate_renderer.mk_tess();
            self.uiw.camera().cull_tess(&mut tess);
            {
                let mut immediate = self.uiw.write::<ImmediateDraw>();
                immediate.apply(&mut tess, ctx, world_draw);
                immediate.orders.clear();
            }
            if let Some(mut mesh) = self.immediate_renderer.build(ctx.gfx) {
                mesh.skip_depth = true;
                ctx.draw(mesh);
            }
        }

        self.uiw
            .write::<Timings>()
            .render
            .add_value(start.elapsed().as_secs_f32());
    }

    fn render_world_gui(&mut self, ui: &egui::Context, sim: &Simulation) {
        if session::playing(&self.uiw)
            && !self.uiw.read::<SessionState>().interaction_blocked
            && !session::modal(&self.uiw)
            && self.uiw.can_author()
        {
            render_oldgui(ui, &self.uiw, sim);
        }
    }

    fn render_world_yakui(
        &mut self,
        sim: Option<&Simulation>,
        hud: Option<&HudSnapshot>,
        badges_interactive: bool,
        yakui_width: f32,
    ) {
        if !self.uiw.read::<SessionState>().interaction_blocked {
            if !session::playing(&self.uiw) {
                session::render_session(&self.uiw, sim);
            } else if session::modal(&self.uiw) {
                session::render_modal(&self.uiw, sim);
            } else if let Some(hud) = hud {
                render_newgui(&self.uiw, sim, hud, badges_interactive, yakui_width);
            }
            yakui::widgets::List::row().show(|| session::render_status(&self.uiw));
        }
        goryak::render_tooltip();
    }

    fn step_session(&mut self, ctx: &mut Context) -> bool {
        self.delete_slot();
        self.poll_save();
        self.poll_lot_brush_save();

        #[cfg(feature = "multiplayer")]
        if self.close_requested {
            self.cancel_network_for_close();
        }

        if self.install.is_none() && std::mem::take(&mut self.close_requested) {
            if self.automation.is_some() {
                crate::automation::fail("window closed before the script finished");
            }
            if !self.uiw.read::<SaveLoadState>().exit_requested
                && self.uiw.read::<SessionState>().departure.is_none()
            {
                self.request_departure(Departure::Exit);
            }
        }
        if self.uiw.read::<SaveLoadState>().exit_requested {
            if self.driver.is_some() && self.staged.is_none() {
                self.seal_frame_commands();
            }
            self.submit_frame_commands();
            self.release_worker(false);
            if self.driver.as_ref().is_none_or(SimThread::is_finished) {
                if let Some(mut driver) = self.driver.take() {
                    let _ = driver.take_owner();
                }
                if ready_to_exit(&self.uiw)
                    && self.retiring_save.is_none()
                    && self.delete.is_none()
                    && self.lot_brush_save.is_none()
                    && self.uiw.camera_mut().poll_save_on_exit(Instant::now())
                {
                    ctx.request_exit();
                }
            }
            self.uiw.write::<SessionState>().interaction_blocked = true;
            return false;
        }

        if self.install.is_some() {
            self.poll_install(ctx);
            return true;
        }
        if self.poll_startup() {
            return true;
        }

        let replacement = self.uiw.write::<SaveLoadState>().pending.take();
        if let Some(replacement) = replacement {
            match replacement.validate_native_size(engine::native_chunk_cap()) {
                Ok(()) => self.install = Some(Install::Replacement(replacement)),
                Err(error) => session::notify(&self.uiw, error),
            }
            return true;
        }

        self.uiw.write::<SessionState>().poll_slot_scan();
        if self.automation.is_none() {
            self.route_close_input(ctx);
        }
        if std::mem::take(&mut self.uiw.write::<SessionState>().replay_requested) {
            self.request_departure(Departure::ReplayDebug);
        }
        self.drive_worker();
        #[cfg(feature = "multiplayer")]
        self.poll_network();
        if !self.poll_world_job() || self.uiw.read::<SessionState>().interaction_blocked {
            return true;
        }

        self.start_save();
        #[cfg(feature = "multiplayer")]
        if self.driver.is_none()
            && session::playing(&self.uiw)
            && !self.network_disconnecting
            && crate::network::sim_update(self)
        {
            self.network_disconnecting = true;
        }
        true
    }

    fn step_automation(&mut self, ctx: &mut Context, sim: &Simulation, map_ready: bool) -> bool {
        if self.startup.is_some()
            || self.install.is_some()
            || session::world_job_active(&self.uiw)
            || self.batch_in_flight
            || self.staged.is_some()
            || !self.uiw.commands().is_empty()
            || self.uiw.read::<SaveLoadState>().saving()
        {
            return true;
        }
        self.check_dormant_script_state(sim);
        let Some(driver) = self.driver.as_mut() else {
            return true;
        };
        let Some(automation) = self.automation.as_mut() else {
            return true;
        };
        match automation.step(
            ctx,
            &self.uiw,
            sim,
            driver,
            self.map_renderer
                .as_ref()
                .and_then(|renderer| renderer.meshb.rebuilt_version())
                .filter(|_| map_ready),
            self.rendered_batch,
        ) {
            Ok(true) => {}
            Ok(false) => {
                self.assert_dormant_script_state(sim);
                self.automation = None;
                if ctx.wants_exit() {
                    self.uiw.write::<SaveLoadState>().exit_requested = true;
                    ctx.defer_exit();
                }
                return false;
            }
            Err(error) => crate::automation::fail(&error),
        }
        self.route_close_input(ctx);
        let open_save_as = self
            .uiw
            .write::<GuiState>()
            .windows
            .window_states()
            .find(|(name, _)| *name == "Save As")
            .is_some_and(|(_, open)| std::mem::take(open));
        if open_save_as {
            session::open_save_as(&self.uiw);
        }
        true
    }

    fn request_departure(&self, destination: Departure) {
        if session::playing(&self.uiw) {
            if self.driver.is_some() {
                self.uiw.write::<SaveLoadState>().departure_intent = Some(destination);
            } else if let Ok(sim) = self.sim.try_read() {
                session::request_departure(&self.uiw, &sim, destination);
            }
        } else if matches!(destination, Departure::Exit) {
            session::finish_departure(&self.uiw, destination);
        }
    }

    fn pump_simulation(&mut self, frame_profiling: bool) {
        gui::traffic_repair::submit_comparison_capture(&self.uiw, self.driver.as_mut());
        let Some(driver) = self.driver.as_mut() else {
            let mut timings = self.uiw.write::<Timings>();
            timings.per_game_system = self.game_schedule.times();
            timings.simulation_workers = self.game_schedule.workers().get();
            timings.kernel_stats = self.game_schedule.kernel_stats().collect();
            return;
        };
        driver.pump_inline();
        while let Some(reply) = driver.poll_reply() {
            match reply.kind {
                ReplyKind::Applied(batch) => {
                    if let Some(automation) = &mut self.automation {
                        automation.applied(&batch);
                    }
                    self.batch_in_flight = false;
                    self.last_batch = Some(batch.id);
                    self.applied_batch = Some(batch.id);
                    land_tiles::receive_worker_batch(&self.uiw, &batch);
                    gui::traffic_repair::receive_worker_batch(&self.uiw, &batch);
                    self.uiw.write::<ReceivedCommands>().receive(&batch);
                    for (index, result) in batch.water_edits {
                        if let WorldCommand::EditWater(edit) = &batch.commands.as_ref()[index] {
                            self.uiw
                                .write::<TerraformingResource>()
                                .water
                                .receive_outcome(edit, &result);
                        }
                    }
                }
                ReplyKind::Paused(boundary) => {
                    if matches!(self.fence, Fence::Pending(id) if id == reply.id) {
                        self.fence = Fence::Paused(boundary);
                    }
                }
                ReplyKind::Resumed if matches!(self.fence, Fence::Resuming(id) if id == reply.id) =>
                {
                    self.fence = Fence::Open;
                }
                ReplyKind::Captured(result) => {
                    if self
                        .capture
                        .as_ref()
                        .is_some_and(|capture| capture.request == reply.id)
                    {
                        let capture = self.capture.take().unwrap();
                        publish_capture(capture, result);
                    } else {
                        gui::traffic_repair::receive_comparison_capture(
                            &self.uiw, reply.id, result.map(|(capture, _)| capture),
                        );
                    }
                }
                ReplyKind::Rejected(error) => {
                    gui::traffic_repair::reject_worker_batch(&self.uiw, reply.id, error);
                    gui::traffic_repair::receive_comparison_capture(&self.uiw, reply.id, Err(error.into()));
                    if Some(reply.id) == self.last_batch {
                        self.batch_in_flight = false;
                        self.last_batch = self.applied_batch;
                        if self.automation.is_some() {
                            crate::automation::fail(error);
                        }
                    }
                    if let Some(automation) = &mut self.automation {
                        if let Err(error) = automation.worker_reply(crate::sim_thread::Reply {
                            id: reply.id,
                            kind: ReplyKind::Rejected(error),
                        }) {
                            crate::automation::fail(&error);
                        }
                    }
                    if matches!(self.fence, Fence::Pending(id) | Fence::Resuming(id) if id == reply.id)
                    {
                        self.fence = Fence::Open;
                    }
                    session::notify(&self.uiw, error);
                }
                ReplyKind::Interrupted(_) if Some(reply.id) == self.last_batch => {
                    self.batch_in_flight = false;
                    self.last_batch = self.applied_batch;
                }
                _ => {
                    if let Some(automation) = &mut self.automation {
                        if let Err(error) = automation.worker_reply(reply) {
                            crate::automation::fail(&error);
                        }
                    }
                }
            }
        }
        if let Some(status) = driver.status() {
            let at = frame_profiling.then(Instant::now);
            let mut io = self.uiw.write::<SaveLoadState>();
            io.achieved_warp = status.achieved_warp;
            if let Some(replay) = &mut io.replay_ui {
                if let Some(progress) = status.replay_progress {
                    replay.progress = progress;
                } else {
                    drop(io);
                    session::end_replay(&self.uiw);
                }
            }
            let mut timings = self.uiw.write::<Timings>();
            timings.per_game_system = status.schedule_samples.to_vec();
            timings.simulation_workers = status.simulation_workers;
            timings.kernel_stats = status.kernel_stats;
            let step = (status.boundary.generation, status.boundary.completed_step);
            let previous = self.sampled_step.replace((step.0, step.1, at));
            if previous.map(|(generation, step, _)| (generation, step)) != Some(step) {
                timings
                    .world_update
                    .add_value(status.last_tick_duration.as_secs_f32());
            }
        }
        if driver.is_finished() && !self.release_sent {
            self.capture = None;
            self.uiw.write::<SessionState>().interaction_blocked = true;
            let mut io = self.uiw.write::<SaveLoadState>();
            io.departure_intent = None;
            io.exit_requested = true;
            log::error!("Simulation worker stopped unexpectedly");
        }
    }

    fn seal_frame_commands(&mut self) {
        if self.staged.is_some() {
            return;
        }
        match stage_frame_commands(&self.uiw) {
            Ok(request) => self.staged = request,
            Err(commands) => {
                gui::specialbuilding::reject_local_batch(&self.uiw, &commands);
                land_tiles::reject_local_batch(&self.uiw, &commands);
                gui::traffic_repair::reject_local_batch(&self.uiw, &commands);
                for command in commands.iter() {
                    if let WorldCommand::EditWater(edit) = command {
                        self.uiw
                            .write::<TerraformingResource>()
                            .water
                            .receive_outcome(edit, &Err(simulation::map::WaterEditError::Limit));
                    }
                }
                session::notify(&self.uiw, "This edit exceeds the simulation's batch limit.");
            }
        }
    }

    fn submit_frame_commands(&mut self) {
        if self.batch_in_flight {
            return;
        }
        let Some(driver) = &mut self.driver else {
            return;
        };
        let Some(request) = self.staged.take() else {
            return;
        };
        let commands = match &request {
            Request::Batch(commands) | Request::GuardedBatch { commands, .. } => commands,
            _ => unreachable!("only world command batches are staged"),
        };
        let land_purchase = land_tiles::queued_in(&self.uiw, commands);
        let traffic_edit = gui::traffic_repair::worker_batch_queued(&self.uiw, commands);
        match driver.submit(request) {
            Ok(id) => {
                if land_purchase {
                    land_tiles::bind_worker_batch(&self.uiw, id);
                }
                if traffic_edit {
                    gui::traffic_repair::bind_worker_batch(&self.uiw, id);
                }
                self.last_batch = Some(id);
                self.batch_in_flight = true;
            }
            Err(SubmitErrorWithRequest(SubmitError::Full, request)) => {
                self.staged = Some(request);
            }
            Err(SubmitErrorWithRequest(SubmitError::Oversized, _)) => {
                unreachable!("a sealed frame already passed admission")
            }
            Err(SubmitErrorWithRequest(_, request)) => {
                // The worker will not answer this batch: clear the waiting repair.
                if let Request::Batch(commands) | Request::GuardedBatch { commands, .. } = &request
                {
                    gui::traffic_repair::reject_unsent_batch(&self.uiw, commands);
                }
            }
        }
    }

    fn drive_worker(&mut self) {
        if self.driver.is_some() {
            self.seal_frame_commands();
        }
        self.submit_frame_commands();
        let Some(driver) = &mut self.driver else {
            return;
        };
        let pause = !session::playing(&self.uiw) || session::modal(&self.uiw);
        if pause
            && matches!(self.fence, Fence::Open)
            && self.staged.is_none()
            && self.uiw.commands().is_empty()
        {
            if let Ok(id) = driver.submit(Request::PauseFence {
                through_batch: self.last_batch,
            }) {
                self.fence = Fence::Pending(id);
            }
        } else if !pause && matches!(self.fence, Fence::Paused(_)) {
            if let Ok(id) = driver.submit(Request::Resume) {
                self.fence = Fence::Resuming(id);
            }
        }
        if let Fence::Paused(_) = self.fence {
            // The fence has drained the accepted tail and stopped timed steps.
            let destination = self.uiw.write::<SaveLoadState>().departure_intent.take();
            if let Some(destination) = destination {
                let view = driver.view();
                if let Some(sim) = view.try_read() {
                    session::decide_departure(&self.uiw, CityProgress::capture(&sim), destination);
                } else {
                    self.uiw.write::<SaveLoadState>().departure_intent = Some(destination);
                };
            }
        }
        {
            let mut io = self.uiw.write::<SaveLoadState>();
            if let Some(replay) = &mut io.replay_ui {
                if let Some(action) = replay.control {
                    if driver.submit(Request::ReplayControl(action)).is_ok() {
                        replay.control = None;
                    }
                }
            }
        }
        self.update_warp();
    }

    fn update_warp(&mut self) {
        let Some(driver) = &mut self.driver else {
            return;
        };
        if self.staged.is_some() {
            return;
        }
        let warp = if !session::playing(&self.uiw)
            || session::modal(&self.uiw)
            || self.uiw.read::<SaveLoadState>().is_replaying()
        {
            0
        } else {
            self.uiw.read::<Settings>().time_warp
        };
        if warp != self.sent_warp && driver.submit(Request::SetWarp(warp)).is_ok() {
            self.sent_warp = warp;
        }
    }

    #[cfg(feature = "multiplayer")]
    fn cancel_network_for_close(&mut self) {
        // Once the remote world is installed, close that world normally. Until
        // then, the local world owns the close decision even if bootstrap won
        // the race and the old worker is already releasing its owner.
        let ready = matches!(self.install, Some(Install::Network(..)));
        let waiting = self.network.take().is_some();
        let mut io = self.uiw.write::<SaveLoadState>();
        let queued = io.network_target.take().is_some();
        if ready || waiting || queued {
            io.network_busy = false;
            io.network_cancel = false;
            if self.release_sent {
                self.install = Some(Install::RestoreNetworkSource);
            } else if ready {
                self.install = None;
            }
        }
    }

    #[cfg(feature = "multiplayer")]
    fn poll_network(&mut self) {
        use crate::gui::windows::network::NetworkConnectionInfo;
        use crate::network::{self, Bootstrap, NetworkTarget};
        use common::saveload::Encoder;

        let (cancel, target) = {
            let mut io = self.uiw.write::<SaveLoadState>();
            (std::mem::take(&mut io.network_cancel), io.network_target)
        };
        if cancel && !self.release_sent {
            if self.driver.is_some() {
                self.network = None;
                let mut io = self.uiw.write::<SaveLoadState>();
                io.network_busy = false;
                io.network_target = None;
                return;
            }
            self.network_disconnecting = true;
        }

        if self.network_disconnecting {
            let generation = self.uiw.read::<SessionState>().generation + 1;
            if self.uiw.read::<SaveLoadState>().save_result.is_some()
                || self.delete.is_some()
                || !self.uiw.read::<SaveCoordinator>().try_swap(generation)
            {
                return;
            }
            *self.uiw.write::<NetworkState>() = NetworkState::default();
            self.uiw.write::<SessionState>().generation = generation;
            land_tiles::reset(&self.uiw, generation);
            gui::traffic_repair::network_reset(&self.uiw, generation);
            let mut io = self.uiw.write::<SaveLoadState>();
            io.threaded = true;
            io.save_result = None;
            io.achieved_warp = None;
            let _ = std::mem::take(&mut *self.uiw.commands());
            *self.uiw.write::<ReceivedCommands>() = Default::default();
            self.driver = Some(SimThread::from_world(
                self.sim.clone(),
                std::mem::take(&mut self.game_schedule),
                generation,
            ));
            self.last_batch = None;
            self.applied_batch = None;
            self.rendered_batch = None;
            self.batch_in_flight = false;
            self.release_sent = false;
            self.sent_warp = 0;
            self.fence = Fence::Open;
            self.network_disconnecting = false;
            drop(io);
            session::notify(
                &self.uiw,
                "Disconnected. Pending multiplayer input was discarded.",
            );
            return;
        }

        if let (Some(target), Fence::Paused(boundary)) = (target, &self.fence) {
            let tick = boundary.tick;
            self.uiw.write::<SaveLoadState>().network_target = None;
            let (sender, receiver) = mpsc::channel();
            let mut info = (*self.uiw.read::<NetworkConnectionInfo>()).clone();
            std::thread::spawn(move || {
                common::saveload::JSONPretty::save_silent(&info, "netinfo");
                let network = match target {
                    NetworkTarget::Host => {
                        network::start_server(&mut info, tick).map(NetworkReady::Server)
                    }
                    NetworkTarget::Connect => {
                        network::start_client(&mut info).map(NetworkReady::Client)
                    }
                };
                let _ = sender.send(network.ok_or(info.error));
            });
            self.network = Some(NetworkTransition::Starting(receiver));
        }

        let Some(transition) = self.network.take() else {
            return;
        };
        let fail = |uiw: &UiWorld, message: String| {
            uiw.write::<NetworkConnectionInfo>().error = message;
            uiw.write::<SaveLoadState>().network_busy = false;
        };
        self.network = match transition {
            NetworkTransition::Starting(receiver) => match receiver.try_recv() {
                Ok(Ok(NetworkReady::Server(server))) => Some(NetworkTransition::Hosting(server)),
                Ok(Ok(NetworkReady::Client(client))) => Some(NetworkTransition::Connecting(client)),
                Ok(Err(message)) => {
                    fail(&self.uiw, message);
                    None
                }
                Err(TryRecvError::Empty) => Some(NetworkTransition::Starting(receiver)),
                Err(TryRecvError::Disconnected) => {
                    fail(&self.uiw, "Network startup stopped unexpectedly.".into());
                    None
                }
            },
            NetworkTransition::Connecting(mut client) => match network::poll_bootstrap(&mut client)
            {
                Bootstrap::Waiting => Some(NetworkTransition::Connecting(client)),
                Bootstrap::Ready(sim) => {
                    self.install = Some(Install::Network(sim, client));
                    None
                }
                Bootstrap::Failed(message) => {
                    fail(&self.uiw, message);
                    None
                }
            },
            NetworkTransition::Hosting(server) => {
                self.release_worker(true);
                let generation = self.uiw.read::<SessionState>().generation + 1;
                if self
                    .driver
                    .as_ref()
                    .is_some_and(|driver| !driver.is_finished())
                    || self.uiw.read::<SaveLoadState>().save_result.is_some()
                    || self.delete.is_some()
                    || !self.uiw.read::<SaveCoordinator>().try_swap(generation)
                {
                    Some(NetworkTransition::Hosting(server))
                } else if let Some(Ok(owner)) = self.driver.as_mut().and_then(SimThread::take_owner)
                {
                    debug_assert_eq!(owner.boundary.generation + 1, generation);
                    self.driver = None;
                    self.sim = owner.world;
                    self.game_schedule = owner.schedule;
                    self.game_schedule
                        .set_workers(std::num::NonZeroUsize::MIN)
                        .expect("switching to serial simulation needs no pool");
                    self.uiw.write::<SessionState>().generation = generation;
                    gui::traffic_repair::network_reset(&self.uiw, generation);
                    let mut io = self.uiw.write::<SaveLoadState>();
                    io.threaded = false;
                    io.network_busy = false;
                    io.save_result = None;
                    io.achieved_warp = None;
                    *self.uiw.write::<NetworkState>() = NetworkState::Server(server);
                    self.release_sent = false;
                    self.fence = Fence::Open;
                    None
                } else {
                    fail(
                        &self.uiw,
                        "The simulation worker failed during host transfer.".into(),
                    );
                    None
                }
            }
        };
    }

    fn release_worker(&mut self, transfer: bool) {
        if self.release_sent || self.staged.is_some() || !self.uiw.commands().is_empty() {
            return;
        }
        if let Some(driver) = &mut self.driver {
            if driver.is_finished()
                || driver
                    .submit(if transfer {
                        Request::ReleaseOwner
                    } else {
                        Request::Stop
                    })
                    .is_ok()
            {
                self.release_sent = true;
            }
        }
    }

    fn route_close_input(&self, ctx: &Context) {
        route_close_input(
            &self.uiw,
            &ctx.input,
            ctx.egui.last_kb_captured,
            ctx.egui.last_mouse_captured,
        );
    }

    /// All scripts using session screens verify that the dormant city is immutable.
    fn check_dormant_script_state(&mut self, sim: &Simulation) {
        if self.automation.is_none() {
            return;
        }
        let dormant = !session::playing(&self.uiw) || session::modal(&self.uiw);
        if dormant && self.dormant_script_state.is_none() {
            self.dormant_script_state = Some((sim.get_tick(), sim.hashes()));
        } else if !dormant {
            self.assert_dormant_script_state(sim);
        }
    }

    fn assert_dormant_script_state(&mut self, sim: &Simulation) {
        if let Some((tick, hashes)) = self.dormant_script_state.take() {
            if sim.get_tick() != tick || sim.hashes() != hashes {
                crate::automation::fail("session menu changed the dormant city's tick or hashes");
            }
            log::info!("Verified dormant city tick {tick} and hashes");
        }
    }

    /// Returns true while startup owns the dormant world.
    fn poll_startup(&mut self) -> bool {
        let Some(startup) = &self.startup else {
            return false;
        };
        let result = match startup.try_recv() {
            Ok(result) => result,
            Err(TryRecvError::Empty) => return true,
            Err(TryRecvError::Disconnected) => {
                Err("The startup worker stopped unexpectedly.".into())
            }
        };
        self.startup = None;
        self.install = startup_install(&self.uiw, result);
        true
    }

    fn install_startup(&mut self, ctx: &mut Context, startup: StartupWorld, generation: u64) {
        let StartupWorld {
            world,
            slots,
            failed_snapshots,
            loaded_entry,
            message,
        } = startup;
        self.replace_world(ctx, world.replacement, generation);
        session::set_screen(&self.uiw, SessionScreen::MainMenu);
        let mut state = self.uiw.write::<SessionState>();
        state.starting_up = false;
        state.refresh_slots = false;
        state.city_name = world.name;
        if let Some(entry) = loaded_entry {
            state.remember_loaded_snapshot(entry);
        }
        state.failed_snapshots = failed_snapshots;
        state.update_slot_catalog(slots);
        let mut io = self.uiw.write::<SaveLoadState>();
        io.autosave_index = (0..3)
            .min_by_key(|&index| {
                let id = SlotId::autosave(index);
                state.slots.iter().find_map(|(entry, _)| {
                    (entry.id == id).then(|| {
                        entry
                            .meta
                            .as_ref()
                            .map_or(entry.modified_unix, |meta| meta.saved_at_unix)
                    })
                })
            })
            .unwrap_or_default();
        io.startup_message = message;
    }

    /// Returns false while a world job owns the session transition.
    fn poll_world_job(&mut self) -> bool {
        if self.uiw.read::<SessionState>().departure.is_some() {
            return true;
        }
        let Some((job, result)) = take_world_job_result(&self.uiw, &engine::pointer_frame()) else {
            return !session::world_job_active(&self.uiw);
        };
        let mut io = self.uiw.write::<SaveLoadState>();
        match result {
            Ok(WorldJobOutcome::Replace(world)) if crate::network::is_singleplayer(&self.uiw) => {
                match world.replacement.validate_native_size(engine::native_chunk_cap()) {
                    Ok(()) => self.install = Some(Install::Job(world, job.kind)),
                    Err(error) if matches!(job.kind, WorldJobKind::Replay) => {
                        drop(io);
                        session::notify(&self.uiw, format!("Could not load replay. {error}"));
                    }
                    Err(error) => io.world_error = Some(error),
                }
            }
            Ok(WorldJobOutcome::ResumeDormant) if crate::network::is_singleplayer(&self.uiw) => {
                drop(io);
                if let WorldJobKind::Snapshot(entry) = job.kind {
                    if let Some(view) = self.driver.as_ref().map(SimThread::view) {
                        if let Some(sim) = view.try_read() {
                            session::restore_dormant_camera(&self.uiw, &sim, &entry);
                        }
                    } else if let Ok(sim) = self.sim.try_read() {
                        session::restore_dormant_camera(&self.uiw, &sim, &entry);
                    }
                }
                session::set_screen(&self.uiw, SessionScreen::Playing);
            }
            Ok(_) => {
                io.world_error = Some("New Game and Load are unavailable in multiplayer.".into())
            }
            Err(WorldJobError::SnapshotChanged) => {
                self.uiw.write::<SessionState>().refresh_slots = true;
                io.world_error = Some("The save changed. Choose it again after scanning.".into());
            }
            Err(WorldJobError::Failed(error)) => match job.kind {
                WorldJobKind::Snapshot(entry) => {
                    self.uiw.write::<SessionState>().mark_unreadable(&entry);
                    io.world_error = Some(error);
                }
                WorldJobKind::Replay => {
                    drop(io);
                    session::notify(&self.uiw, format!("Could not load replay. {error}"));
                }
                WorldJobKind::NewGame => io.world_error = Some(error),
            },
        }
        false
    }

    fn poll_install(&mut self, ctx: &mut Context) {
        self.uiw.write::<SessionState>().interaction_blocked = true;
        #[cfg(feature = "multiplayer")]
        if matches!(self.install, Some(Install::RestoreNetworkSource)) {
            match self
                .driver
                .as_mut()
                .and_then(SimThread::restore_paused_owner)
            {
                Some(Ok((driver, boundary))) => {
                    self.driver = Some(driver);
                    self.reset_render_source();
                    self.fence = Fence::Paused(boundary);
                    self.sent_warp = 0;
                    self.release_sent = false;
                    self.install = None;
                }
                Some(Err(())) => {
                    self.install = None;
                    self.uiw.write::<SaveLoadState>().exit_requested = true;
                }
                None => {}
            }
            return;
        }
        self.submit_frame_commands();
        self.release_worker(true);
        if self
            .driver
            .as_ref()
            .is_some_and(|driver| !driver.is_finished())
        {
            return;
        }
        let generation = self.uiw.read::<SessionState>().generation + 1;
        if !self.uiw.read::<SaveCoordinator>().try_swap(generation) {
            return;
        }
        if let Some(mut driver) = self.driver.take() {
            if !matches!(driver.take_owner(), Some(Ok(_))) {
                self.install = None;
                self.uiw.write::<SaveLoadState>().exit_requested = true;
                return;
            }
        }
        match self.install.take().unwrap() {
            Install::Startup(startup) => self.install_startup(ctx, startup, generation),
            Install::Replacement(replacement) => self.replace_world(ctx, replacement, generation),
            #[cfg(feature = "multiplayer")]
            Install::Network(sim, client) => {
                *self.uiw.write::<NetworkState>() = NetworkState::Client(client);
                self.replace_world(ctx, WorldReplacement::Network(sim), generation);
            }
            #[cfg(feature = "multiplayer")]
            Install::RestoreNetworkSource => unreachable!("source restore polled before install"),
            Install::Job(world, kind) => {
                self.replace_world(ctx, world.replacement, generation);
                self.uiw.write::<SessionState>().city_name = world.name;
                match kind {
                    WorldJobKind::Snapshot(entry) => self
                        .uiw
                        .write::<SessionState>()
                        .remember_loaded_snapshot(entry),
                    WorldJobKind::NewGame => {
                        // The new driver starts at zero warp.
                        let treasury = self.sim.try_read().unwrap().read::<Government>().money;
                        session::notify(
                            &self.uiw,
                            format!("Opening balance after starter infrastructure is {treasury}."),
                        );
                    }
                    WorldJobKind::Replay => {}
                }
            }
        }
    }

    fn replace_world(&mut self, ctx: &mut Context, replacement: WorldReplacement, generation: u64) {
        if self.dormant_script_state.is_some() {
            let world = self.sim.clone();
            let old = world
                .try_read()
                .expect("the old world was released before replacement");
            self.assert_dormant_script_state(&old);
        }
        // Move the old receiver out before the UI is reset. Publication that
        // won the generation gate can still have a result in flight.
        let old_generation = self.uiw.read::<SessionState>().generation;
        let save_notice = {
            let mut io = self.uiw.write::<SaveLoadState>();
            if let Some(save) = io.save_result.take() {
                debug_assert!(self.retiring_save.is_none());
                self.retiring_save = Some((old_generation, save));
            }
            io.notice
                .take_if(|(until, _)| Some(*until) == self.save_notice_until)
        };
        if let Some(capture) = self.capture.take() {
            let _ = capture
                .sender
                .send(Err(SaveFailure::Retry("The save was cancelled.".into())));
        }
        if let Some(profile) = &mut ctx.gfx.frame_profile {
            profile.reset();
            self.frame_profile_panel = Default::default();
        }
        let sim = session::install_world(&self.uiw, replacement, generation);
        self.uiw.write::<gui::ToastState>().track_garbage(&sim);
        sim.map().dispatch_all();
        self.all_audio.reset_world();
        self.reset_render_source();
        self.immediate_renderer.clear();
        crate::inputmap::reset_deck_picker_cache();
        ctx.gfx.update_simplelit_bg();
        let schedule = Simulation::schedule();
        self.sim = Arc::new(RwLock::new(sim));
        if simulation::map_dynamic::transit::tram_enabled() {
            self.uiw
                .insert(gui::road_options::TramPreviewWorker::new(&self.sim));
        }
        let threaded = crate::network::is_singleplayer(&self.uiw);
        let mut io = self.uiw.write::<SaveLoadState>();
        // Keep a notice posted since `install_world` reset this state rather
        // than clobbering it with the (often absent) pre-replacement notice.
        io.notice = io.notice.take().or(save_notice);
        io.threaded = threaded;
        if threaded {
            let replay = io.replay.take();
            self.driver = Some(SimThread::from_world_with_replay(
                self.sim.clone(),
                schedule,
                generation,
                replay,
            ));
            if let Some(progress) = self
                .driver
                .as_ref()
                .and_then(SimThread::status)
                .and_then(|status| status.replay_progress)
            {
                io.replay_ui = Some(crate::uiworld::ReplayUi {
                    progress,
                    speed: 1,
                    control: Some(sim_thread::ReplayControl::Speed(1)),
                });
            }
        } else {
            self.game_schedule = schedule;
        }
        self.release_sent = false;
        self.fence = Fence::Open;
        self.sent_warp = 0;
        self.last_batch = None;
        self.applied_batch = None;
        self.rendered_batch = None;
        self.batch_in_flight = false;
        self.staged = None;
        self.departure_target = None;
        self.deferred_input.clear();
        self.pending_hand = None;
        self.bulldozer_view = None;
    }

    fn start_save(&mut self) {
        session::poll_named_save(&self.uiw);
        if !session::can_save(&self.uiw) || self.retiring_save.is_some() || self.delete.is_some() {
            return;
        }
        Self::dispatch_save(
            &self.uiw,
            saveload::save_dir(),
            &self.sim,
            self.driver.as_mut(),
            &self.fence,
            &mut self.capture,
            &mut self.departure_target,
        );
    }

    /// Dispatch a request after the frame has ruled out deletion and retirement.
    /// Both simulation drivers share selection, permits and completion handling.
    fn dispatch_save(
        uiw: &UiWorld,
        root: &std::path::Path,
        sim: &Arc<RwLock<Simulation>>,
        driver: Option<&mut SimThread>,
        fence: &Fence,
        capture: &mut Option<PendingCapture>,
        departure_target: &mut Option<DepartureTarget>,
    ) {
        let departure_save = uiw
            .read::<SessionState>()
            .departure
            .as_ref()
            .is_some_and(|departure| departure.phase == DeparturePhase::SaveRequested);
        let autosave_allowed = session::world_interaction(uiw);
        let mut io = uiw.write::<SaveLoadState>();
        if io.save_result.is_some()
            || io.named_save.is_some()
            || !(departure_save
                || io.pending_save.is_some()
                || (autosave_allowed && io.please_save))
        {
            return;
        }
        let request = if departure_save {
            let request = match departure_target.as_ref() {
                None => {
                    let plan = session::departure_save_plan(uiw);
                    let (sender, receiver) = mpsc::channel();
                    *departure_target = Some(DepartureTarget::Pending(receiver));
                    std::thread::spawn(move || {
                        let _ = sender.send(plan(saveload::save_dir()));
                    });
                    return;
                }
                Some(DepartureTarget::Pending(receiver)) => match receiver.try_recv() {
                    Ok(result) => result,
                    Err(TryRecvError::Empty) => return,
                    Err(TryRecvError::Disconnected) => Err(std::io::Error::other(
                        "The save request stopped unexpectedly.",
                    )),
                },
                Some(DepartureTarget::Ready(request)) => Ok(request.clone()),
            };
            match request {
                Ok(request) => {
                    *departure_target = Some(DepartureTarget::Ready(request.clone()));
                    request
                }
                Err(error) => {
                    *departure_target = None;
                    drop(io);
                    uiw.write::<SessionState>()
                        .departure
                        .as_mut()
                        .unwrap()
                        .phase = DeparturePhase::SaveFailed;
                    session::notify(uiw, format!("Could not choose a save slot. {error}"));
                    return;
                }
            }
        } else if let Some(request) = &io.pending_save {
            request.clone()
        } else {
            let state = uiw.read::<SessionState>();
            let blocked = session::autosave_blocklist(&state);
            let slot = match session::autosave_target(&state, io.autosave_index, &blocked, root) {
                Ok(slot) => slot,
                Err(error) => {
                    let message = match error {
                        session::AutosaveError::Exhausted => {
                            io.autosave_index = (io.autosave_index + 1) % 3;
                            "No free autosave slot".to_owned()
                        }
                        session::AutosaveError::Inspection(error) => error.to_string(),
                    };
                    io.please_save = false;
                    drop(io);
                    drop(state);
                    uiw.write::<SessionState>().refresh_slots = true;
                    session::notify(uiw, format!("Could not choose an autosave slot. {message}"));
                    return;
                }
            };
            SaveRequest {
                expected: state
                    .slots
                    .iter()
                    .find(|(entry, _)| entry.id == slot)
                    .map(|(entry, _)| session::SnapshotIdentity::Listed(Arc::new(entry.clone()))),
                slot,
                name: format!(
                    "{} (autosave)",
                    state.city_name.trim_end_matches(" (autosave)")
                ),
                kind: SaveKind::Autosave,
            }
        };

        let mut session = uiw.write::<SessionState>();
        let coordinator = uiw.read::<SaveCoordinator>().clone();
        let Some(mut permit) = coordinator.request(session.generation, &request.slot) else {
            return;
        };
        permit.expected = request.expected.clone();
        let (sender, result) = mpsc::channel();
        let id = permit.id;
        let revision = session::snapshot_revision();
        let camera = uiw.camera().slot_camera();
        let slot = request.slot.clone();
        let name = request.name.clone();
        if let Some(driver) = driver {
            let boundary = if departure_save {
                let Fence::Paused(boundary) = *fence else {
                    return;
                };
                Some(boundary)
            } else {
                None
            };
            let Ok(request) = driver.submit(Request::Capture {
                boundary,
                revision,
                permit: Some(permit.clone()),
            }) else {
                return;
            };
            *capture = Some(PendingCapture {
                request,
                permit,
                coordinator,
                slot,
                name,
                camera,
                sender,
            });
        } else {
            let sim = sim.clone();
            let root = root.to_path_buf();
            std::thread::spawn(move || {
                let captured = (|| {
                    let sim = sim
                        .read()
                        .map_err(|_| "The simulation world failed.".to_owned())?;
                    if permit.cancelled() {
                        return Err("The save was cancelled.".into());
                    }
                    sim.capture_slot(revision)
                        .map(|snapshot| (snapshot, CityProgress::capture(&sim)))
                        .map_err(|error| error.to_string())
                })();
                let saved = encode_and_publish_slot(
                    &root,
                    &coordinator,
                    &permit,
                    &slot,
                    name,
                    camera,
                    captured,
                );
                // Completion can trigger the next request immediately.
                drop(permit);
                let _ = sender.send(saved);
            });
        }
        match request.kind {
            SaveKind::Departure => {
                *departure_target = None;
                session.departure.as_mut().unwrap().phase = DeparturePhase::Saving(id);
            }
            SaveKind::Autosave => {
                io.please_save = false;
                let selected = (0..3).find(|&n| request.slot == SlotId::autosave(n));
                io.autosave_index = (selected.unwrap_or(io.autosave_index) + 1) % 3;
            }
            _ => {
                io.pending_save = None;
                io.please_save = false;
            }
        }
        io.save_result = Some(SaveInFlight {
            id,
            request,
            revision,
            result,
        });
    }

    fn waiting_for_delete(&self, generation: u64, save: &SaveInFlight) -> bool {
        self.delete.as_ref().is_some_and(|delete| {
            delete.generation == generation && delete.slot == save.request.slot
        })
    }

    fn poll_save(&mut self) {
        if let Some((generation, save)) = &self.retiring_save {
            if !self.waiting_for_delete(*generation, save) {
                if let Some(result) = try_save_result(save) {
                    let (_, save) = self.retiring_save.take().unwrap();
                    let deleted = self.deleted_save.take() == Some(save.id);
                    self.report_save(save, result, SaveDisposition::Retired { deleted });
                }
            }
        }
        let generation = self.uiw.read::<SessionState>().generation;
        let completion = {
            let mut io = self.uiw.write::<SaveLoadState>();
            if io
                .save_result
                .as_ref()
                .is_some_and(|save| self.waiting_for_delete(generation, save))
            {
                return;
            }
            take_save_result(&mut io.save_result)
        };
        if let Some((save, result)) = completion {
            let disposition = if self.deleted_save.take() == Some(save.id) {
                SaveDisposition::Deleted
            } else {
                SaveDisposition::Current
            };
            self.report_save(save, result, disposition);
            self.lot_brush_dirty = true;
        }
    }

    fn report_save(
        &mut self,
        save: SaveInFlight,
        result: SaveResult,
        disposition: SaveDisposition,
    ) {
        if apply_save_result(&self.uiw, save, result, disposition) {
            self.save_notice_until = self
                .uiw
                .read::<SaveLoadState>()
                .notice
                .as_ref()
                .map(|(until, _)| *until);
        }
    }

    fn poll_lot_brush_save(&mut self) {
        if let Some(save) = &self.lot_brush_save {
            if matches!(save.try_recv(), Err(TryRecvError::Empty)) {
                return;
            }
            self.lot_brush_save = None;
        }
        if std::mem::take(&mut self.lot_brush_dirty) {
            self.lot_brush_save = Some(self.uiw.save_lot_brush_async());
        }
    }

    fn delete_slot(&mut self) {
        if let Some(delete) = &self.delete {
            let result = match delete.result.try_recv() {
                Ok(result) => result,
                Err(TryRecvError::Empty) => return,
                Err(TryRecvError::Disconnected) => {
                    Err(std::io::Error::other("Save deletion stopped unexpectedly"))
                }
            };
            if let Err(error) = result {
                session::notify(
                    &self.uiw,
                    format!("Could not delete {}. {error}", delete.slot),
                );
            } else if let Some(id) = apply_delete_success(
                &self.uiw,
                delete.generation,
                &delete.slot,
                self.retiring_save.as_ref(),
            ) {
                self.deleted_save = Some(id);
            }
            self.uiw.write::<SessionState>().refresh_slots = true;
            self.delete = None;
        }
        if let Some(slot) = self.uiw.write::<SaveLoadState>().delete_slot.take() {
            let (sender, receiver) = mpsc::channel();
            let coordinator = self.uiw.read::<SaveCoordinator>().clone();
            let target = slot.clone();
            let generation = self.uiw.read::<SessionState>().generation;
            self.delete = Some(PendingDelete {
                slot,
                generation,
                result: receiver,
            });
            std::thread::spawn(move || {
                let _ = sender.send(coordinator.delete(generation, saveload::save_dir(), &target));
            });
        }
    }

    fn manage_gfx_params(&mut self, ctx: &mut Context) {
        let t = std::f32::consts::TAU
            * (ctx.gfx.render_params.value().time - 8.0 * GameTime::HOUR as f32)
            / GameTime::DAY as f32;

        let sun = vec3(t.cos(), t.sin() * 0.5, t.sin() + 0.5).normalize();

        let counters = ctx.gfx.perf.as_static();
        if self.report_frame_times {
            eprintln!(
                "perf_counters drawcalls {} triangles {} depth_drawcalls {} shadow_drawcalls {} shadow_triangles {} fire_truck_hits {} fire_truck_misses {}",
                counters.total_drawcalls,
                counters.total_triangles,
                counters.depth_drawcalls,
                counters.shadows_drawcalls,
                counters.shadows_triangles,
                counters.fire_truck_hits,
                counters.fire_truck_misses,
            );
        }
        self.uiw.insert(counters);

        let params = ctx.gfx.render_params.value_mut();
        params.time_always = self.uiw.time_always();
        params.sun_col = 4.0
            * sun.z.max(0.0).sqrt().sqrt()
            * LinearColor::new(1.0, 0.95 + sun.z * 0.05, 0.95 + sun.z * 0.05, 1.0);
        let camera = self.uiw.read::<OrbitCamera>();
        params.sun = sun;
        params.viewport = vec2(ctx.gfx.size.0 as f32, ctx.gfx.size.1 as f32);
        params.sun_shadow_proj = camera
            .camera
            .build_sun_shadowmap_matrix(
                sun,
                params.shadow_mapping_resolution as f32,
                &ctx.gfx.frustrum,
            )
            .try_into()
            .unwrap();
        params.unproj_pos = self
            .uiw
            .read::<InputMap>()
            .unprojected
            .unwrap_or_default()
            .xy();
        params.terraforming_mode_radius = matches!(*self.uiw.read::<Tool>(), Tool::Terraforming)
            .then(|| self.uiw.read::<TerraformingResource>().radius)
            .unwrap_or_default();
        drop(camera);
        let c = simulation::colors();
        params.sand_col = c.sand_col.into();
        params.sea_col = c.sea_col.into();
    }

    fn manage_io(&mut self, ctx: &mut Context, sim: Option<&Simulation>) {
        let map = sim.map(Simulation::map);
        self.uiw.camera_mut().camera_movement(
            ctx,
            ctx.delta,
            &self.uiw.read::<InputMap>(),
            &self.uiw.read::<Settings>(),
            self.camera_bounds,
            |p| match &map {
                Some(map) => map.environment().height(p),
                None => self.prepared.as_ref()?.map.environment().height(p),
            },
        );
        *self.uiw.write::<Camera>() = self.uiw.read::<OrbitCamera>().camera;
    }

    fn prepare_debug_draw(uiw: &UiWorld, sim: &Simulation, tess: &mut Tesselator<'_>) {
        if session::world_interaction(uiw) {
            profiling::scope!("debug_objs");
            let objs = uiw.read::<DebugObjs>();
            for (val, _, obj) in &objs.0 {
                if *val {
                    obj(tess, sim, uiw);
                }
            }
        }

        let mut immediate = uiw.write::<ImmediateDraw>();
        let map = sim.map();
        let mut col = LinearColor::WHITE;
        col.a = 0.2;
        unsafe {
            for v in &*addr_of!(geom::DEBUG_POS) {
                immediate.circle(*v, 1.0).color(LinearColor::RED);
            }
            for v in &*addr_of!(geom::DEBUG_OBBS) {
                immediate
                    .obb(
                        *v,
                        map.environment().height(v.center()).unwrap_or(0.0) + 8.0,
                    )
                    .color(col);
            }
            for v in &*addr_of!(geom::DEBUG_SPLINES) {
                immediate
                    .polyline(
                        v.smart_points(1.0, 0.0, 1.0)
                            .map(|x| x.z(10.0))
                            .collect::<Vec<_>>(),
                        5.0,
                        false,
                    )
                    .color(col);
            }
            geom::DEBUG_OBBS.clear();
            geom::DEBUG_SPLINES.clear();
            geom::DEBUG_POS.clear();
        }
    }
}

fn try_save_result(save: &SaveInFlight) -> Option<SaveResult> {
    match save.result.try_recv() {
        Ok(result) => Some(result),
        Err(TryRecvError::Empty) => None,
        Err(TryRecvError::Disconnected) => Some(Err(SaveFailure::Retry(
            "The save worker stopped unexpectedly.".into(),
        ))),
    }
}

fn take_save_result(in_flight: &mut Option<SaveInFlight>) -> Option<(SaveInFlight, SaveResult)> {
    let result = try_save_result(in_flight.as_ref()?)?;
    Some((in_flight.take().unwrap(), result))
}

fn apply_delete_success(
    uiw: &UiWorld,
    generation: u64,
    slot: &SlotId,
    retiring: Option<&(u64, SaveInFlight)>,
) -> Option<u64> {
    let retired = retiring
        .filter(|(old_generation, save)| {
            *old_generation == generation && save.request.slot == *slot
        })
        .map(|(_, save)| save.id);
    let mut session = uiw.write::<SessionState>();
    if session.generation != generation {
        return retired;
    }
    let mut io = uiw.write::<SaveLoadState>();
    if session.snapshot_slot() == Some(slot) {
        session.set_snapshot_slot(Some(slot.clone()));
        io.saved_progress = None;
    }
    io.save_result
        .as_ref()
        .filter(|save| save.request.slot == *slot)
        .map(|save| save.id)
        .or(retired)
}

fn publication_notice(phase: simulation::SavePhase) -> String {
    use saveload::AtomicWriteError::{PostCommitDurability, PreCommit};
    use simulation::SavePhase;
    let mut message = String::from("City saved.");
    let (replay, meta) = match phase {
        SavePhase::Complete => return message,
        SavePhase::SnapshotNotDurable { replay, meta } => {
            message.push_str(" Snapshot durability uncertain (directory sync failed).");
            (replay, meta)
        }
        SavePhase::SidecarsFailed { replay, meta } => (replay, meta),
        SavePhase::SidecarsNotDurable { replay, meta } => {
            let files = match (replay, meta) {
                (true, true) => "replay and metadata",
                (true, false) => "replay",
                _ => "metadata",
            };
            return format!("{message} {files} durability uncertain.");
        }
    };
    for (name, error) in [("replay", replay), ("metadata", meta)] {
        match error {
            Some(PreCommit(_)) => message.push_str(&format!(" Could not save {name}.")),
            Some(PostCommitDurability(_)) => {
                message.push_str(&format!(" {name} durability uncertain."))
            }
            None => {}
        }
    }
    message
}

fn apply_save_result(
    uiw: &UiWorld,
    save: SaveInFlight,
    result: SaveResult,
    disposition: SaveDisposition,
) -> bool {
    let mut session = uiw.write::<SessionState>();
    let mut io = uiw.write::<SaveLoadState>();
    // Refresh even on failure if the snapshot changed before a durability error.
    session.refresh_slots = true;
    let current_generation = !matches!(disposition, SaveDisposition::Retired { .. });
    let deleted = matches!(
        disposition,
        SaveDisposition::Deleted | SaveDisposition::Retired { deleted: true }
    );
    let departure = session.departure.as_ref().and_then(|departure| {
        (current_generation && departure.phase == DeparturePhase::Saving(save.id))
            .then_some(departure.destination)
    });
    let mut destination = None;
    let mut pending_phase = DeparturePhase::SaveFailed;
    let notice = match result {
        Ok(_) if deleted => departure.map(|_| "The save was deleted.".into()),
        Ok((progress, phase)) => {
            if disposition == SaveDisposition::Current {
                if matches!(save.request.kind, SaveKind::SaveAs | SaveKind::Departure) {
                    session.set_snapshot_slot(Some(save.request.slot.clone()));
                    session.city_name = save.request.name;
                }
                if matches!(save.request.kind, SaveKind::Autosave) {
                    let rotating = (0..3).any(|n| save.request.slot == SlotId::autosave(n));
                    if !rotating {
                        session.autosave_recovery = Some(save.request.slot.clone());
                        session.autosave_revision = Some(save.revision);
                    }
                } else {
                    io.saved_progress = Some(progress);
                    session.remember_published_snapshot(save.revision);
                }
            }
            if matches!(phase, simulation::SavePhase::Complete) {
                destination = departure;
                matches!(save.request.kind, SaveKind::Manual | SaveKind::SaveAs)
                    .then(|| "City saved.".into())
            } else {
                log::warn!(
                    "Snapshot {} published with issues: {phase:?}",
                    save.request.slot
                );
                let warning = publication_notice(phase);
                if departure.is_some() {
                    pending_phase = DeparturePhase::SaveWarning(warning);
                    None
                } else {
                    Some(warning)
                }
            }
        }
        Err(failure) => {
            let error = match failure {
                SaveFailure::Blocked(message) => {
                    if disposition == SaveDisposition::Current
                        && matches!(save.request.kind, SaveKind::Autosave)
                    {
                        if let Some(session::SnapshotIdentity::Listed(entry)) =
                            &save.request.expected
                        {
                            session.refuse_autosave(entry);
                        }
                    }
                    message
                }
                SaveFailure::Retry(message) => message,
            };
            log::error!("Could not save {}: {error}", save.request.slot);
            Some(format!("Could not save {}. {error}", save.request.slot))
        }
    };
    if departure.is_some() && destination.is_none() {
        session.departure.as_mut().unwrap().phase = pending_phase;
    }
    drop(io);
    drop(session);

    if current_generation {
        uiw.write::<GuiState>().last_save = Instant::now();
    }
    let notified = notice.is_some();
    if let Some(notice) = notice {
        session::notify(uiw, notice);
    }
    if let Some(destination) = destination {
        session::finish_departure(uiw, destination);
    }
    notified
}

fn publish_capture(
    capture: PendingCapture,
    captured: Result<(simulation::SlotCapture, CityProgress), String>,
) {
    std::thread::spawn(move || {
        let saved = encode_and_publish_slot(
            saveload::save_dir(),
            &capture.coordinator,
            &capture.permit,
            &capture.slot,
            capture.name,
            capture.camera,
            captured,
        );
        drop(capture.permit);
        let _ = capture.sender.send(saved);
    });
}

fn encode_and_publish_slot(
    root: &std::path::Path,
    coordinator: &SaveCoordinator,
    permit: &SavePermit,
    slot: &SlotId,
    name: String,
    camera: common::saveload::SlotCamera,
    captured: Result<(simulation::SlotCapture, CityProgress), String>,
) -> SaveResult {
    let (capture, progress) = captured.map_err(SaveFailure::Retry)?;
    if permit.cancelled() {
        return Err(SaveFailure::Retry("The save was cancelled.".into()));
    }
    let snapshot = capture.encode()?;
    snapshot
        .with_display_name(name)
        .with_camera(camera)
        .publish_with_gate(root, slot, || {
            coordinator.begin_slot_publish(permit, root, slot)
        })
        .ok_or_else(|| SaveFailure::Retry("The save was cancelled or the slot changed.".into()))?
        .map(|phase| (progress, phase))
        .map_err(SaveFailure::from)
}

fn take_world_job_result(
    uiw: &UiWorld,
    pointer: &engine::PointerFrame,
) -> Option<(session::WorldJob, Result<WorldJobOutcome, WorldJobError>)> {
    let job_id = uiw.read::<SessionState>().world_job_id;
    let mut io = uiw.write::<SaveLoadState>();
    let job = io.world_job.as_ref()?;
    if job.id != job_id {
        io.world_job = None;
        return None;
    }
    // Yakui registers a click on the primary release and the loading
    // dialog reads it during render, after this update.
    if !job.presented
        || matches!(job.kind, WorldJobKind::NewGame)
            && (pointer.held_buttons.contains(&engine::MouseButton::Left)
                || pointer
                    .released_buttons
                    .contains(&engine::MouseButton::Left))
    {
        return None;
    }
    let result = match job.result.try_recv() {
        Ok(result) => result,
        Err(TryRecvError::Empty) => return None,
        Err(TryRecvError::Disconnected) => Err(WorldJobError::Failed(
            "The city worker stopped unexpectedly.".into(),
        )),
    };
    let job = io.world_job.take().unwrap();
    Some((job, result))
}

fn route_close_input(
    uiw: &UiWorld,
    input: &InputContext,
    keyboard_captured: bool,
    mouse_captured: bool,
) {
    let keyboard = !keyboard_captured || session::world_job_active(uiw);
    let pressed = uiw
        .write::<InputMap>()
        .close_pressed(input, keyboard, !mouse_captured);
    if pressed && uiw.read::<KeybindState>().enabled.is_none() {
        session::close_modal(uiw);
    }
}

fn ready_to_exit(uiw: &UiWorld) -> bool {
    let io = uiw.read::<SaveLoadState>();
    io.exit_requested && io.save_result.is_none()
}

#[cfg(all(test, target_os = "linux"))]
#[test]
fn scale_t0_render_read_with_writer_pending() {
    use std::sync::TryLockError;
    use std::thread;
    use std::time::Duration;

    scenarios::ensure_repo_root_cwd();
    crate::init::init();
    let sim = Simulation::new(false);
    let expected_tick = sim.get_tick();
    let sim = Arc::new(RwLock::new(sim));
    let (guard_held, guard_ready) = mpsc::channel();
    let (prepare, prepare_frame) = mpsc::channel();
    let (frame_prepared, frame) = mpsc::channel();
    let reader = thread::spawn({
        let sim = Arc::clone(&sim);
        move || {
            let guard = sim.read().unwrap();
            guard_held.send(()).unwrap();
            prepare_frame.recv().unwrap();
            let time = *guard.read::<GameTime>();
            drop(guard);
            frame_prepared.send(time.tick.0).unwrap();
        }
    });
    let timeout = Duration::from_secs(5);
    guard_ready.recv_timeout(timeout).unwrap();

    let writer = thread::spawn({
        let sim = Arc::clone(&sim);
        move || drop(sim.write().unwrap())
    });
    // On Linux, a queued writer prevents further readers while the first reader holds the lock.
    let deadline = Instant::now() + timeout;
    loop {
        match sim.try_read() {
            Err(TryLockError::WouldBlock) => break,
            Err(error) => panic!("could not probe the simulation lock: {error}"),
            Ok(_) => {}
        }
        assert!(Instant::now() < deadline, "the writer did not queue");
        thread::sleep(Duration::from_millis(1));
    }

    prepare.send(()).unwrap();
    assert_eq!(
        frame
            .recv_timeout(timeout)
            .expect("render read blocked behind the writer"),
        expected_tick,
    );
    reader.join().unwrap();
    writer.join().unwrap();
}

#[cfg(test)]
mod p4_fix_esc_tests {
    use super::*;
    use crate::inputmap::{InputCombination, UnitInput};
    use engine::input::Key;

    fn playing_ui() -> UiWorld {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        UiWorld::with_defaults()
    }

    #[test]
    fn p12_native_wet_hand_click_resumes_and_dispatches_the_presented_winner() {
        use crate::gui::selectable::{pick_road, DisplayedVehicle, VehiclePicker};
        use crate::inputmap::SurfaceHits;
        use crate::rendering::world_snapshot::{ActorKind, ViewStamp};
        use geom::{vec2, vec3, Polygon, Ray3, Transform, Vec3};
        use simulation::info_views::{Work, WorkKind, WorkMeter};
        use simulation::map::{LanePatternBuilder, Map, MapProject};
        use simulation::transportation::{spawn_driving_vehicle, VehicleKind};
        use std::task::Poll;

        let mut uiw = playing_ui();
        *uiw.write::<Tool>() = Tool::Hand;
        let mut sim = Simulation::new_authored_flat(2, 41).unwrap();
        let dry = sim.map().environment().height(vec2(180.0, 100.0)).unwrap();
        let basin = Polygon::centered_rect(vec2(616.0, 100.0), 752.0, 128.0);
        sim.fill_lake(&basin, (dry * 10.0).floor() as i16 - 1, 4.0)
            .unwrap();
        let road = {
            let mut map = sim.write::<Map>();
            let point = |x| MapProject::ground(vec3(x, 100.0, dry));
            map.make_connection(
                point(100.0),
                point(220.0),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap()
            .1
        };
        let deck = sim.map().roads()[road].interfaced_points().middle().z;
        let car_pose = Transform::new_dir(vec3(150.0, 100.0, deck), Vec3::X);
        let id = spawn_driving_vehicle(&mut sim, VehicleKind::Car, car_pose).unwrap();
        let ray = Ray3::new(
            vec3(2.0, 100.0, deck + 0.178),
            vec3(1.0, 0.0, -0.001).normalize(),
        );
        let oracle = SurfaceHits::cast(sim.map().environment(), ray);
        assert!(
            oracle.water.is_some(),
            "ray must cross real water before terrain"
        );
        assert_eq!(pick_road(&sim.map(), ray, oracle.nearest()), Some(road));

        let map = Arc::new(sim.map().render_snapshot());
        let stamp = ViewStamp {
            generation: 1,
            view_seq: 1,
            completed_step: 0,
            sample_time: Instant::now(),
            map_epoch: 1,
        };
        let camera = Camera::new(ray.from, 800.0, 600.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        let mut picker = uiw.write::<VehiclePicker>();
        picker
            .record_displayed(stamp, camera, map.clone(), None)
            .push(DisplayedVehicle {
                part: id.into(),
                entity: id.into(),
                kind: ActorKind::Car,
                transform: car_pose,
            });
        assert_eq!(picker.pick_displayed_oracle(ray).unwrap().entity, id.into());
        let vehicle_click = picker.hand_pick(ray, stamp.generation).unwrap();
        // Present another actor pose before the saved click has consumed any page.
        picker.record_displayed(stamp, camera, map, None);
        let road_click = picker.hand_pick(ray, stamp.generation).unwrap();
        drop(picker);

        let mut input = InputMap::default();
        input.just_act.insert(InputAction::Select);
        let input = input.world_input();
        for (mut click, vehicle, selected_road) in [
            (vehicle_click, Some(id.into()), None),
            (road_click, None, Some(road)),
        ] {
            let previous = uiw.read::<gui::InspectedEntity>().e;
            let mut raw = 0;
            let mut memberships = 0;
            let mut dispatched = false;
            for _ in 0..1024 {
                let mut meter = WorkMeter::new(Work::uniform(1));
                assert!(click.matches(&sim));
                let hit = click.resume(&uiw.read::<VehiclePicker>(), &mut meter);
                raw += meter.work().count(WorkKind::RawCell);
                memberships += meter.work().count(WorkKind::Membership);
                match hit {
                    Poll::Pending => assert_eq!(uiw.read::<gui::InspectedEntity>().e, previous),
                    Poll::Ready((ray, hits, target)) => {
                        assert_eq!(hits.water, oracle.water);
                        assert_eq!(hits.ground, oracle.ground);
                        dispatch_hand_click(
                            &sim,
                            &uiw,
                            input.clone(),
                            Default::default(),
                            ray,
                            hits,
                            target,
                        );
                        assert_eq!(uiw.read::<gui::InspectedEntity>().e, vehicle);
                        assert_eq!(uiw.read::<gui::InspectedRoad>().0, selected_road);
                        assert!(raw > 20);
                        assert!(memberships > 0);
                        dispatched = true;
                        break;
                    }
                }
            }
            assert!(dispatched, "one-page click never reached dispatch");
        }
    }

    #[test]
    fn p12_f1_hand_click_pages_while_held_and_survives_unrelated_building_changes() {
        use crate::gui::selectable::{HandTarget, VehiclePicker};
        use crate::rendering::world_snapshot::ViewStamp;
        use geom::{vec2, vec3, Ray3, Vec2, OBB};
        use prototypes::BuildingGen;
        use simulation::map::{BuildingKind, Map};

        let mut uiw = playing_ui();
        *uiw.write::<Tool>() = Tool::Hand;
        let sim = Simulation::new_authored_flat(2, 41).unwrap();
        let build = |center: Vec2| {
            sim.write::<Map>()
                .build_special_building(
                    &OBB::new(center, Vec2::X, 20.0, 20.0),
                    BuildingKind::House,
                    BuildingGen::House,
                    None,
                    None,
                )
                .unwrap()
        };
        let house = build(vec2(300.0, 300.0));
        let top = sim.map().buildings()[house].height + 40.0;
        let ray = Ray3::new(vec3(300.0, 300.0, top), vec3(0.0, 0.0, -1.0));
        let stamp = ViewStamp {
            generation: 1,
            view_seq: 1,
            completed_step: 0,
            sample_time: Instant::now(),
            map_epoch: 1,
        };
        let camera = Camera::new(ray.from, 800.0, 600.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        let mut picker = uiw.write::<VehiclePicker>();
        picker.record_displayed(stamp, camera, Arc::new(sim.map().render_snapshot()), None);
        let pick = picker.hand_pick(ray, stamp.generation).unwrap();
        drop(picker);

        let mut input = InputMap::default();
        input.just_act.insert(InputAction::Select);
        input.act.insert(InputAction::Select);
        let mut sample = WorldInputSample {
            generation: 1,
            input: input.world_input(),
            pointer: Default::default(),
            ray: Some(ray),
            hand_pick: Some(pick),
            hand_result: None,
            overlay: gui::overlays::OverlayMode::Off,
            press_events: Vec::new(),
            tool: Tool::Hand,
            company: None,
            district: None,
            drag_view: None,
        };
        // The UI systems see the held button, not a second press.
        let ongoing = sample.ongoing();
        assert!(sample.is_hand_click() && !ongoing.is_hand_click());
        assert!(ongoing.input.select_held() && ongoing.hand_pick.is_none());

        let step = |sample: &mut WorldInputSample, released| {
            let picker = uiw.read::<VehiclePicker>();
            sample.advance_hand_click(&sim, &picker, released)
        };
        // The pick pages from the press, and holding never dispatches it.
        for _ in 0..64 {
            assert!(matches!(step(&mut sample, false), HandStep::Pending));
            if sample.hand_result.is_some() {
                break;
            }
        }
        assert!(
            sample.hand_result.is_some(),
            "the pick never resolved while held"
        );
        assert_eq!(uiw.read::<gui::InspectedBuilding>().e, None);

        // Growth elsewhere in the city does not drop the click.
        build(vec2(1500.0, 1500.0));
        assert!(sample.hand_pick.as_mut().unwrap().matches(&sim));
        assert!(matches!(step(&mut sample, false), HandStep::Pending));
        let HandStep::Click(ray, surfaces, target) = step(&mut sample, true) else {
            panic!("the release did not commit the click");
        };
        assert!(matches!(target, HandTarget::Building(id) if id == house));
        dispatch_hand_click(
            &sim,
            &uiw,
            sample.input,
            Default::default(),
            ray,
            surfaces,
            target,
        );
        assert_eq!(uiw.read::<gui::InspectedBuilding>().e, Some(house));
    }

    #[test]
    fn district_panel_capture_only_cancels_unreleased_deferred_strokes() {
        use engine::MouseButton;
        use simulation::map::districts::DistrictID;
        let uiw = playing_ui();
        *uiw.write::<SessionScreen>() = SessionScreen::Playing;
        *uiw.write::<Tool>() = Tool::District;
        uiw.write::<InputMap>()
            .build_input_tree(&mut Bindings::default());
        let mut sim = Simulation::new_authored_flat(1, 0).unwrap();
        for name in ["Hill", "East"] {
            WorldCommand::DistrictCreate {
                name: name.into(),
                color: 2,
            }
            .apply(&mut sim);
        }
        let id = DistrictID(0);
        uiw.write::<GuiState>().windows.districts.tool.select(id);
        uiw.write::<SaveLoadState>().authoring_blocked = true;
        let mut deferred = VecDeque::new();
        let mut raw = InputContext::default();
        let mut frame = |held: Option<bool>, captured, x| {
            if let Some(held) = held {
                raw.observe_mouse_button(MouseButton::Left, held);
                if held {
                    raw.mouse.pressed.insert(MouseButton::Left);
                } else {
                    raw.mouse.pressed.remove(&MouseButton::Left);
                }
            }
            let pointer = raw.pointer_frame(captured);
            pointer.clone().publish();
            prepare_world_input(&uiw, &mut deferred, &raw, true, true, !captured, false);
            let sample = WorldInputSample {
                generation: 0,
                input: uiw.read::<InputMap>().world_input(),
                pointer,
                ray: Some(geom::Ray3 {
                    from: vec3(x, 48., 100.),
                    dir: -geom::Vec3::Z,
                }),
                hand_pick: None,
                hand_result: None,
                overlay: gui::overlays::OverlayMode::Off,
                press_events: Vec::new(),
                tool: Tool::District,
                company: None,
                district: None,
                drag_view: None,
            };
            defer_world_input(&uiw, &mut deferred, sample);
            raw.end_frame();
            deferred.len()
        };
        // A release over the world survives capture on the next frame.
        frame(Some(true), false, 48.);
        let released = frame(Some(false), false, 112.);
        assert!(released > 0);
        assert_eq!(
            frame(None, true, 144.),
            released,
            "capture discarded a completed stroke"
        );
        uiw.write::<GuiState>().windows.districts.tool.unpaint();
        frame(Some(true), false, 80.);
        frame(Some(false), false, 80.);
        frame(None, true, 144.);
        uiw.write::<GuiState>()
            .windows
            .districts
            .tool
            .select(DistrictID(1));
        // Capture immediately before release cancels only this last drag.
        frame(Some(true), false, 176.);
        frame(None, true, 208.);
        frame(Some(false), false, 240.);
        assert!(uiw.commands().is_empty());
        uiw.write::<SaveLoadState>().authoring_blocked = false;
        for sample in deferred {
            dispatch_tool_input(&uiw, &sim, sample);
        }
        let commands = uiw.commands();
        let [WorldCommand::DistrictPaint { area, district }, WorldCommand::DistrictPaint {
            area: erase,
            district: None,
        }] = commands.as_ref()
        else {
            panic!("expected exactly the completed paint and erase strokes");
        };
        assert_eq!(erase.center(), vec2(80., 48.));
        assert_eq!(erase.axis()[1].mag(), 32.);
        assert_eq!(*district, Some(id));
        assert_eq!(area.center(), vec2(80., 48.));
        assert_eq!(area.axis()[1].mag(), 96.);
    }

    #[test]
    fn p10_7a_capture_during_paused_authoring_cancels_the_drag() {
        use engine::MouseButton;
        use simulation::map::districts::{District, DistrictID, DistrictState, Districts};

        let uiw = playing_ui();
        *uiw.write::<SessionScreen>() = SessionScreen::Playing;
        *uiw.write::<Tool>() = Tool::District;
        uiw.write::<InputMap>()
            .build_input_tree(&mut Bindings::default());
        let sim = Simulation::new_authored_flat(1, 0).unwrap();
        let id = DistrictID(0);
        sim.write::<Districts>().defs.insert(
            id,
            District {
                name: "Riverside".into(),
                color: 2,
                policy: Default::default(),
                state: DistrictState::Active,
            },
        );
        uiw.write::<GuiState>().windows.districts.tool.select(id);
        let districts = sim.read::<Districts>();
        let mut deferred = VecDeque::new();
        let mut frame = |raw: &InputContext, captured: bool, x: f32| {
            let pointer = raw.pointer_frame(captured);
            pointer.clone().publish();
            prepare_world_input(&uiw, &mut deferred, raw, true, true, !captured, false);
            let mut input = uiw.write::<InputMap>();
            input.unprojected = Some(vec2(x, 48.0).z0());
            let sample = WorldInputSample {
                generation: 0,
                input: input.world_input(),
                pointer,
                ray: None,
                hand_pick: None,
                hand_result: None,
                overlay: gui::overlays::OverlayMode::Off,
                press_events: Vec::new(),
                tool: Tool::District,
                company: None,
                district: None,
                drag_view: None,
            };
            drop(input);
            if uiw.can_author() {
                gui::district::update_brush(
                    &sim,
                    &uiw,
                    &districts,
                    &mut uiw.write::<GuiState>().windows.districts.tool,
                );
            }
            sample
        };

        let mut raw = InputContext::default();
        raw.observe_mouse_button(MouseButton::Left, true);
        raw.mouse.pressed.insert(MouseButton::Left);
        assert!(frame(&raw, false, 48.0).has_edge());
        assert!(uiw.commands().is_empty());
        raw.end_frame();

        uiw.write::<SaveLoadState>().authoring_blocked = true;
        let captured = frame(&raw, true, 80.0);
        assert!(captured.pointer.blocked && !captured.has_edge());
        raw.end_frame();

        uiw.write::<SaveLoadState>().authoring_blocked = false;
        raw.observe_mouse_button(MouseButton::Left, false);
        assert!(frame(&raw, false, 112.0).has_edge());
        assert!(
            uiw.commands().is_empty(),
            "committed a drag after UI capture"
        );

        raw.end_frame();
        raw.observe_mouse_button(MouseButton::Left, true);
        raw.mouse.pressed.insert(MouseButton::Left);
        assert!(frame(&raw, false, 48.0).has_edge());
        assert!(uiw.commands().is_empty());
        raw.end_frame();
        raw.observe_mouse_button(MouseButton::Left, false);
        assert!(frame(&raw, false, 112.0).has_edge());
        assert!(matches!(
            uiw.commands().as_ref(),
            [WorldCommand::DistrictPaint { district: Some(target), .. }] if *target == id
        ));
    }

    #[test]
    fn client_max_missed_lease_preserves_confirm_button_release() {
        use yakui::event::Event;
        use yakui::input::MouseButton;
        use yakui::{Rect, Vec2, Yakui};

        let mut yak = Yakui::new();
        let viewport = Vec2::new(400.0, 200.0);
        yak.set_surface_size(viewport);
        yak.set_unscaled_viewport(Rect::from_pos_size(Vec2::ZERO, viewport));
        let render = |yak: &mut Yakui, live: bool| {
            yak.start();
            let button = live.then(|| goryak::button_primary("Confirm Purchase").show());
            yak.finish();
            button
        };
        let button = render(&mut yak, true).unwrap();
        let bounds = yak.layout_dom().get(button.id).unwrap().rect;
        yak.handle_event(Event::CursorMoved(Some(bounds.pos() + bounds.size() * 0.5)));
        render(&mut yak, true);
        yak.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: true,
        });
        yak.handle_event(Event::MouseButtonChanged {
            button: MouseButton::One,
            down: false,
        });

        let uiw = playing_ui();
        *uiw.write::<SessionScreen>() = SessionScreen::Playing;
        land_tiles::toggle(&uiw);
        let sim = Simulation::new_with_options(scenarios::builtin::smoke::OPTIONS);
        let driver = SimThread::start(sim, Simulation::schedule(), 1, None);
        let view = driver.view();
        let writer = view.world.write().unwrap();
        let acquired = view.try_read_for_frame(true).is_some();
        assert!(!acquired);
        if can_present_owned(!acquired, gui::needs_live_world(&uiw)) {
            render(&mut yak, false);
        }
        drop(writer);
        let _reader = view
            .try_read_for_frame(true)
            .expect("writer released the world");
        assert!(render(&mut yak, true).unwrap().clicked);
        assert!(!render(&mut yak, true).unwrap().clicked);
    }

    #[test]
    fn scale_t1_fix_deferred_placement_is_bound_to_the_selected_company() {
        let sample = |company| WorldInputSample {
            generation: 4,
            input: InputMap::default().world_input(),
            pointer: Default::default(),
            ray: None,
            hand_pick: None,
            hand_result: None,
            overlay: gui::overlays::OverlayMode::Off,
            press_events: Vec::new(),
            tool: Tool::SpecialBuilding,
            company,
            district: None,
            drag_view: None,
        };

        let school = Some(prototypes::GoodsCompanyID::new("school"));
        let bakery = Some(prototypes::GoodsCompanyID::new("bakery"));
        let old = sample(school);
        assert!(old.same_tool(&sample(school)));
        assert!(!old.same_tool(&sample(bakery)));
        assert!(!old.same_tool(&sample(None)));
    }

    #[test]
    fn scale_t1_fix_deferred_bulldozer_drag_requires_the_sampled_view() {
        let mut camera = Camera::new(geom::Vec3::ZERO, 1280.0, 720.0);
        let sample = WorldInputSample {
            generation: 3,
            input: InputMap::default().world_input(),
            pointer: Default::default(),
            ray: None,
            hand_pick: None,
            hand_result: None,
            overlay: gui::overlays::OverlayMode::Off,
            press_events: Vec::new(),
            tool: Tool::Bulldozer,
            company: None,
            district: None,
            drag_view: Some(DragView::new(&camera)),
        };
        assert!(!sample.drag_uses_changed_view(Some(DragView::new(&camera))));
        camera.pos.x += 100.0;
        assert!(sample.drag_uses_changed_view(Some(DragView::new(&camera))));
        assert!(sample.drag_uses_changed_view(None));
    }

    #[test]
    fn p4_fix_esc_rebound_close_and_held_press_across_pause() {
        let uiw = playing_ui();
        let key = Key::c("Q");
        let mut binding = InputCombination::default();
        binding.push_unique(UnitInput::Key(key.clone()));
        let mut bindings = Bindings::default();
        bindings.0.get_mut(&InputAction::Close).unwrap().0 = vec![binding];
        uiw.write::<InputMap>().build_input_tree(&mut bindings);

        let mut input = InputContext::default();
        input.keyboard.pressed.insert(key.clone());
        route_close_input(&uiw, &input, true, false);
        assert!(!uiw.read::<SessionState>().paused);
        route_close_input(&uiw, &input, false, false);
        assert!(!uiw.read::<SessionState>().paused);
        input.keyboard.pressed.clear();
        route_close_input(&uiw, &input, false, false);
        input.keyboard.pressed.insert(Key::Escape);
        route_close_input(&uiw, &input, false, false);
        assert!(!uiw.read::<SessionState>().paused);
        input.keyboard.pressed.clear();
        input.keyboard.pressed.insert(key.clone());
        route_close_input(&uiw, &input, false, false);
        assert!(uiw.read::<SessionState>().paused);
        route_close_input(&uiw, &input, false, false);
        assert!(uiw.read::<SessionState>().paused);
        input.keyboard.pressed.clear();
        route_close_input(&uiw, &input, false, false);
        input.keyboard.pressed.insert(key);
        route_close_input(&uiw, &input, false, false);
        assert!(!uiw.read::<SessionState>().paused);
    }

    fn save_ack_fixture() -> (UiWorld, SaveInFlight, CityProgress) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let progress = CityProgress::capture(&Simulation::new(false));
        let uiw = playing_ui();
        let (_, result) = mpsc::channel();
        let slot = SlotId::new("test-save").unwrap();
        uiw.write::<SessionState>()
            .set_snapshot_slot(Some(slot.clone()));
        let save = SaveInFlight {
            id: 7,
            revision: session::snapshot_revision(),
            request: SaveRequest {
                expected: None,
                slot,
                name: "Saved city".into(),
                kind: SaveKind::Manual,
            },
            result,
        };
        (uiw, save, progress)
    }

    fn save_world(city: Simulation, slot: SlotId) -> (UiWorld, Arc<RwLock<Simulation>>) {
        let mut uiw = playing_ui();
        let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        assert!(uiw.read::<SaveCoordinator>().try_swap(1));
        let sim = session::install_world(&uiw, WorldReplacement::NewGame(city, slot), 1);
        uiw.write::<SessionState>().interaction_blocked = false;
        (uiw, Arc::new(RwLock::new(sim)))
    }

    fn dispatch_and_finish(
        uiw: &UiWorld,
        root: &std::path::Path,
        city: &Arc<RwLock<Simulation>>,
        exit: bool,
    ) -> bool {
        let mut target = if exit {
            uiw.write::<SessionState>().departure = Some(session::PendingDeparture {
                destination: Departure::Exit,
                phase: DeparturePhase::SaveRequested,
            });
            Some(DepartureTarget::Ready(
                session::departure_save_plan(uiw)(root).unwrap(),
            ))
        } else {
            None
        };
        State::dispatch_save(uiw, root, city, None, &Fence::Open, &mut None, &mut target);
        let save = uiw
            .write::<SaveLoadState>()
            .save_result
            .take()
            .expect("save dispatched");
        let result = save.result.recv_timeout(Duration::from_secs(60)).unwrap();
        let ok = result.is_ok();
        apply_save_result(uiw, save, result, SaveDisposition::Current);
        ok
    }

    #[test]
    fn fix_first_save_and_exit_keeps_unloadable_city_open() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let slot = SlotId::new("first").unwrap();
        let root = std::env::temp_dir().join(format!("first-{}", session::random_seed()));
        std::fs::create_dir(&root).unwrap();
        let (uiw, city) = save_world(Simulation::new(false), slot);
        let saved = dispatch_and_finish(&uiw, &root, &city, true);
        let io = uiw.read::<SaveLoadState>();
        assert!(!io.exit_requested && !saved && io.saved_progress.is_none());
        assert!(
            uiw.read::<SessionState>().departure.as_ref().unwrap().phase
                == DeparturePhase::SaveFailed
        );
        assert!(std::fs::read_dir(&root).unwrap().next().is_none());
        std::fs::remove_dir(root).unwrap();
    }

    fn saveable_city() -> Simulation {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        Simulation::new_with_options(simulation::SimulationOptions {
            terrain_size: 1,
            save_replay: true,
            ..simulation::SimulationOptions::LEGACY
        })
    }

    #[test]
    fn fix_manual_and_exit_preserve_an_intervening_city() {
        for exit in [false, true] {
            let root = std::env::temp_dir().join(format!("manual-{}", session::random_seed()));
            let slot = SlotId::new("same").unwrap();
            let (first_ui, first) = save_world(saveable_city(), slot.clone());
            let (second_ui, second) = save_world(saveable_city(), slot.clone());
            session::request_save(&first_ui, None);
            assert!(dispatch_and_finish(&first_ui, &root, &first, false));
            // An immediate repeat must use the published revision without a scan.
            session::request_save(&first_ui, None);
            assert!(dispatch_and_finish(&first_ui, &root, &first, false));
            let p = saveload::slot_paths(&root, &slot).unwrap();
            std::fs::write(&p.bc, b"legacy").unwrap();
            let files =
                || [&p.zip, &p.replay, &p.meta, &p.bc].map(|path| std::fs::read(path).unwrap());
            let before = files();
            second_ui
                .write::<SessionState>()
                .update_slot_catalog(session::discover_slots(&root));
            if !exit {
                session::request_save(&second_ui, None);
            }
            let saved = dispatch_and_finish(&second_ui, &root, &second, exit);
            assert!(before == files(), "the other city changed (exit={exit})");
            assert!(!saved && !second_ui.read::<SaveLoadState>().exit_requested);
            assert!(second_ui.read::<SaveLoadState>().saved_progress.is_none());
            std::fs::remove_dir_all(root).unwrap();
        }
    }

    #[test]
    fn manual_requests_keep_the_loaded_published_or_confirmed_identity() {
        let root = std::env::temp_dir().join(format!("identity-{}", session::random_seed()));
        let slot = SlotId::new("same").unwrap();
        let other = saveable_city();
        other
            .save_to_slot(&root, &slot, session::snapshot_revision())
            .unwrap();
        let listed = || session::discover_slots(&root).unwrap().pop().unwrap().0;
        let loaded = listed();
        let (uiw, city) = save_world(
            Simulation::load_listed_snapshot(&root, &loaded).unwrap(),
            slot.clone(),
        );
        uiw.write::<SessionState>()
            .remember_loaded_snapshot(loaded.clone());
        session::request_save(&uiw, None);
        assert!(dispatch_and_finish(&uiw, &root, &city, false));
        let confirmed = listed();
        other
            .save_to_slot(&root, &slot, session::snapshot_revision())
            .unwrap();
        let p = saveload::slot_paths(&root, &slot).unwrap();
        let files = || [&p.zip, &p.replay, &p.meta].map(|path| std::fs::read(path).unwrap());
        let before = files();
        uiw.write::<SessionState>()
            .update_slot_catalog(session::discover_slots(&root));
        session::request_save(&uiw, None);
        assert!(!dispatch_and_finish(&uiw, &root, &city, false));
        uiw.write::<SessionState>().remember_loaded_snapshot(loaded);
        session::request_save(&uiw, None);
        assert!(!dispatch_and_finish(&uiw, &root, &city, false));
        session::request_overwrite(&uiw, confirmed, "Same".into());
        assert!(!dispatch_and_finish(&uiw, &root, &city, false));
        assert!(before == files());
        session::request_overwrite(&uiw, listed(), "Same".into());
        assert!(dispatch_and_finish(&uiw, &root, &city, false));
        assert!(before != files());
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn fix_exit_waits_for_publication_warning_acknowledgement() {
        use saveload::faults::{during, Operation};
        for fault in [Operation::Sync, Operation::Rename] {
            let (uiw, mut save, _) = save_ack_fixture();
            save.request.kind = SaveKind::Departure;
            uiw.write::<SessionState>().departure = Some(session::PendingDeparture {
                destination: Departure::Exit,
                phase: DeparturePhase::Saving(save.id),
            });
            let root = std::env::temp_dir().join(format!("warning-{}", session::random_seed()));
            let p = saveload::slot_paths(&root, &save.request.slot).unwrap();
            let path = if fault == Operation::Sync {
                &p.zip
            } else {
                &p.replay
            };
            let city = saveable_city();
            let phase = during(&[(fault, path)], || {
                city.save_to_slot(&root, &save.request.slot, save.revision)
            })
            .unwrap();
            assert!(!matches!(phase, simulation::SavePhase::Complete));
            let progress = CityProgress::capture(&city);
            apply_save_result(&uiw, save, Ok((progress, phase)), SaveDisposition::Current);
            assert!(uiw.read::<SaveLoadState>().saved_progress == Some(progress));
            assert!(!uiw.read::<SaveLoadState>().exit_requested);
            let expected = if fault == Operation::Sync {
                "Snapshot durability uncertain"
            } else {
                "Could not save replay"
            };
            assert!(matches!(
                &uiw.read::<SessionState>().departure.as_ref().unwrap().phase,
                DeparturePhase::SaveWarning(text) if text.contains(expected)
            ));
            assert!(!ready_to_exit(&uiw));
            session::acknowledge_save_warning(&uiw);
            assert!(ready_to_exit(&uiw));
            assert!(p.zip.exists());
            std::fs::remove_dir_all(root).unwrap();
        }
    }

    #[test]
    fn fix_exhausted_autosave_turn_advances_but_scan_error_does_not() {
        use crate::gui::windows::settings::AutoSaveEvery;
        use std::fs;
        let (uiw, city) = save_world(saveable_city(), SlotId::new("city").unwrap());
        uiw.write::<Settings>().auto_save_every = AutoSaveEvery::OneMinute;
        let root = std::env::temp_dir().join(format!("exhausted-{}", session::random_seed()));
        fs::create_dir(&root).unwrap();
        let slot = |n| SlotId::autosave(n);
        let blocked_path = |n| {
            let suffix = [".zip", "_replay.json", ".meta.json", ".json", ".BC"][n as usize % 5];
            root.join(format!("{}{suffix}", slot(n)))
        };
        for n in 0..=u8::MAX {
            if n == 1 || n == 2 {
                city.read()
                    .unwrap()
                    .save_to_slot(&root, &slot(n), session::snapshot_revision())
                    .unwrap();
            } else {
                fs::write(blocked_path(n), [n]).unwrap();
            }
        }
        let interval = || {
            uiw.write::<GuiState>().last_save = Instant::now() - Duration::from_secs(61);
            gui::auto_save(&uiw);
            assert!(uiw.read::<SaveLoadState>().please_save);
        };
        for error in [true, false] {
            uiw.write::<SessionState>().update_slot_catalog(if error {
                Err(std::io::Error::other("scan failed"))
            } else {
                session::discover_slots(&root)
            });
            interval();
            State::dispatch_save(&uiw, &root, &city, None, &Fence::Open, &mut None, &mut None);
            let io = uiw.read::<SaveLoadState>();
            assert!(io.save_result.is_none() && !io.please_save);
            assert_eq!(io.autosave_index, if error { 0 } else { 1 });
        }
        let first = saveload::slot_paths(&root, &slot(1)).unwrap().zip;
        let before = fs::read(&first).unwrap();
        interval();
        assert!(dispatch_and_finish(&uiw, &root, &city, false));
        assert!(before != fs::read(first).unwrap());
        for n in (0..=u8::MAX).filter(|n| ![1, 2].contains(n)) {
            assert_eq!(fs::read(blocked_path(n)).unwrap(), [n]);
        }
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn fix_transient_autosave_failure_allows_retry_of_same_revision() {
        let (uiw, mut save, _) = save_ack_fixture();
        let root = std::env::temp_dir().join(format!("retry-{}", session::random_seed()));
        let slot = SlotId::autosave(0);
        let city = saveable_city();
        city.save_to_slot(&root, &slot, save.revision).unwrap();
        save.request.kind = SaveKind::Autosave;
        save.request.slot = slot.clone();
        uiw.write::<SessionState>()
            .update_slot_catalog(session::discover_slots(&root));
        apply_save_result(
            &uiw,
            save,
            Err(SaveFailure::Retry("capture failed".into())),
            SaveDisposition::Current,
        );
        let mut state = uiw.write::<SessionState>();
        state.update_slot_catalog(session::discover_slots(&root));
        assert!(!session::autosave_blocklist(&state).contains(&slot));
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn autosave_retries_transient_io_and_excludes_only_the_refused_snapshot() {
        use saveload::faults::{during, Operation};
        let (uiw, city) = save_world(saveable_city(), SlotId::new("retry").unwrap());
        let root = std::env::temp_dir().join(format!("retry-io-{}", session::random_seed()));
        let slot = SlotId::autosave(0);
        let write_city = || {
            city.read()
                .unwrap()
                .save_to_slot(&root, &slot, session::snapshot_revision())
                .unwrap()
        };
        write_city();
        let p = saveload::slot_paths(&root, &slot).unwrap();
        let refresh = || {
            uiw.write::<SessionState>()
                .update_slot_catalog(session::discover_slots(&root))
        };
        let attempt = || {
            let (_, mut save, _) = save_ack_fixture();
            save.request.kind = SaveKind::Autosave;
            save.request.slot = slot.clone();
            let entry = uiw.read::<SessionState>().slots[0].0.clone();
            save.request.expected = Some(session::SnapshotIdentity::Listed(Arc::new(entry)));
            let coordinator = uiw.read::<SaveCoordinator>().clone();
            let mut permit = coordinator.request(1, &slot).unwrap();
            permit.expected = save.request.expected.clone();
            let sim = city.read().unwrap();
            let result = encode_and_publish_slot(
                &root,
                &coordinator,
                &permit,
                &slot,
                "retry".into(),
                uiw.camera().slot_camera(),
                Ok((
                    sim.capture_slot(save.revision).unwrap(),
                    CityProgress::capture(&sim),
                )),
            );
            (save, result)
        };
        let before = std::fs::read(&p.zip).unwrap();
        for (op, path) in [(Operation::Read, &p.replay), (Operation::Rename, &p.zip)] {
            // The catalog reads the replay too. Arm the fault only for publication.
            refresh();
            let (save, result) = during(&[(op, path)], attempt);
            assert!(matches!(result, Err(SaveFailure::Retry(_))));
            apply_save_result(&uiw, save, result, SaveDisposition::Current);
            refresh();
            assert!(!session::autosave_blocklist(&uiw.read::<SessionState>()).contains(&slot));
            assert!(before == std::fs::read(&p.zip).unwrap());
        }
        uiw.write::<SaveLoadState>().please_save = true;
        assert!(dispatch_and_finish(&uiw, &root, &city, false));
        assert!(before != std::fs::read(&p.zip).unwrap());

        let broken = Simulation::new(false)
            .encode_slot(session::snapshot_revision())
            .unwrap()
            .into_snapshot_bytes();
        std::fs::write(&p.zip, broken).unwrap();
        refresh();
        let (save, result) = attempt();
        assert!(matches!(result, Err(SaveFailure::Blocked(_))));
        let attempted = session::discover_slots(&root).unwrap();
        std::fs::remove_file(&p.zip).unwrap();
        std::fs::remove_file(&p.meta).unwrap();
        std::fs::remove_file(&p.replay).unwrap();
        write_city();
        refresh();
        apply_save_result(&uiw, save, result, SaveDisposition::Current);
        assert!(!session::autosave_blocklist(&uiw.read::<SessionState>()).contains(&slot));
        uiw.write::<SessionState>()
            .update_slot_catalog(Ok(attempted));
        assert!(session::autosave_blocklist(&uiw.read::<SessionState>()).contains(&slot));
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn p01_timed_autosave_protects_originals_through_refresh_and_world_changes() {
        use crate::gui::windows::settings::AutoSaveEvery;
        use std::fs;
        let mut uiw = playing_ui();
        let camera = Camera::new(vec3(4000.0, 4000.0, 25.0), 1280.0, 720.0);
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        uiw.write::<Settings>().auto_save_every = AutoSaveEvery::OneMinute;
        let root = std::env::temp_dir().join(format!("timed-{}", session::random_seed()));
        fs::create_dir(&root).unwrap();
        let paths = |n| saveload::slot_paths(&root, &SlotId::autosave(n)).unwrap();
        let members = |n| {
            let p = paths(n);
            [p.zip, p.bc, p.replay, p.meta].map(|path| fs::read(path).unwrap())
        };
        let legacy = include_bytes!("../../simulation/src/tests/fixtures/v0151-recorded-slot.zip");
        for n in 0..3 {
            let p = paths(n);
            match n {
                0 => fs::write(p.zip, legacy).unwrap(),
                1 => fs::write(p.zip, b"broken ZIP").unwrap(),
                _ => fs::write(
                    p.zip,
                    saveload::CompressedBincode::compress(&[5, b'0', b'.', b'0', b'.', b'0']),
                )
                .unwrap(),
            }
            fs::write(p.bc, [b'b', n]).unwrap();
            fs::write(p.replay, [b'r', n]).unwrap();
            fs::write(p.meta, [b'm', n]).unwrap();
        }
        let originals = [0, 1, 2].map(members);
        let refresh = || {
            uiw.write::<SessionState>()
                .update_slot_catalog(session::discover_slots(&root));
            uiw.write::<SessionState>().refresh_slots = false;
        };
        let install = |replacement, generation| {
            assert!(uiw.read::<SaveCoordinator>().try_swap(generation));
            let sim = session::install_world(&uiw, replacement, generation);
            uiw.write::<SessionState>().interaction_blocked = false;
            assert!(uiw.read::<SessionState>().autosave_recovery.is_none());
            refresh();
            Arc::new(RwLock::new(sim))
        };
        let start = |sim: &Arc<RwLock<Simulation>>| {
            assert!(session::can_save(&uiw) && session::world_interaction(&uiw));
            uiw.write::<GuiState>().last_save = Instant::now() - Duration::from_secs(61);
            gui::auto_save(&uiw);
            assert!(uiw.read::<SaveLoadState>().please_save);
            State::dispatch_save(&uiw, &root, sim, None, &Fence::Open, &mut None, &mut None);
            let mut io = uiw.write::<SaveLoadState>();
            assert!(!io.please_save);
            io.save_result.take().expect("timer did not start a save")
        };
        let finish = |save: SaveInFlight, expected: u8, success: bool| {
            assert_eq!(save.request.slot, SlotId::autosave(expected));
            let result = save.result.recv_timeout(Duration::from_secs(60)).unwrap();
            assert_eq!(result.is_ok(), success, "{:?}", result.as_ref().err());
            apply_save_result(&uiw, save, result, SaveDisposition::Current);
            assert!(uiw.read::<SessionState>().refresh_slots);
            refresh();
            assert_eq!([0, 1, 2].map(members), originals);
        };
        let fresh = || {
            Simulation::new_with_options(simulation::SimulationOptions {
                terrain_size: 1,
                save_replay: false,
                ..simulation::SimulationOptions::LEGACY
            })
        };
        let world = install(
            WorldReplacement::NewGame(fresh(), SlotId::new("fresh").unwrap()),
            1,
        );
        assert_eq!(
            session::autosave_blocklist(&uiw.read::<SessionState>()).len(),
            3
        );
        finish(start(&world), 3, true);
        let first = fs::read(paths(3).zip).unwrap();
        world
            .write()
            .unwrap()
            .tick(&mut Simulation::schedule(), &[]);
        finish(start(&world), 3, true);
        assert_ne!(fs::read(paths(3).zip).unwrap(), first);
        let recovered = Simulation::load_from_slot(&root, &SlotId::autosave(3)).unwrap();
        assert_eq!(recovered.hashes(), world.read().unwrap().hashes());

        // Stop the real worker at capture. Replace the selected destination
        // with another current city and refresh the catalog before releasing it.
        let lock = world.write().unwrap();
        let pending = start(&world);
        fresh()
            .save_to_slot(&root, &SlotId::autosave(3), session::snapshot_revision())
            .unwrap();
        let external = fs::read(paths(3).zip).unwrap();
        let external_meta = fs::read(paths(3).meta).unwrap();
        refresh();
        drop(lock);
        finish(pending, 3, false);
        finish(start(&world), 4, true);
        assert_eq!(fs::read(paths(3).zip).unwrap(), external);
        assert_eq!(fs::read(paths(3).meta).unwrap(), external_meta);
        let prior = fs::read(paths(4).zip).unwrap();

        assert!(matches!(
            Simulation::load_from_slot(&root, &SlotId::autosave(0)),
            Err(simulation::SaveLoadError::Incompatible { .. })
        ));
        let other = SlotId::new("other").unwrap();
        fresh()
            .save_to_slot(&root, &other, session::snapshot_revision())
            .unwrap();
        let city = Simulation::load_from_slot(&root, &other).unwrap();
        let imported = install(WorldReplacement::Snapshot(city, other), 2);
        finish(start(&imported), 5, true);
        finish(start(&imported), 5, true);
        let recovery = Simulation::load_from_slot(&root, &SlotId::autosave(5)).unwrap();
        assert_eq!(recovery.hashes(), imported.read().unwrap().hashes());
        assert_eq!(fs::read(paths(4).zip).unwrap(), prior);

        // Start another ordinary world with the rotation free. Keep all
        // originals aside and verify a full turn plus one replacement.
        let archive = root.with_extension("archive");
        fs::rename(&root, &archive).unwrap();
        fs::create_dir(&root).unwrap();
        let ordinary = install(
            WorldReplacement::NewGame(fresh(), SlotId::new("ordinary").unwrap()),
            3,
        );
        uiw.write::<SaveLoadState>().autosave_index = 0;
        for obstruction in [paths(0).bc, paths(0).zip] {
            fs::create_dir(&obstruction).unwrap();
            refresh();
            uiw.write::<SaveLoadState>().autosave_index = 0;
            let save = start(&ordinary);
            assert_eq!(save.request.slot, SlotId::autosave(1));
            let result = save.result.recv_timeout(Duration::from_secs(60)).unwrap();
            assert!(matches!(result, Ok((_, simulation::SavePhase::Complete))));
            apply_save_result(&uiw, save, result, SaveDisposition::Current);
            assert!(obstruction.is_dir());
            let saved = Simulation::load_from_slot(&root, &SlotId::autosave(1)).unwrap();
            assert_eq!(saved.hashes(), ordinary.read().unwrap().hashes());
            fs::remove_dir_all(&root).unwrap();
            fs::create_dir(&root).unwrap();
        }
        refresh();
        uiw.write::<SaveLoadState>().autosave_index = 0;
        for n in [0, 1, 2, 0] {
            ordinary
                .write()
                .unwrap()
                .tick(&mut Simulation::schedule(), &[]);
            let save = start(&ordinary);
            assert_eq!(save.request.slot, SlotId::autosave(n));
            let result = save.result.recv_timeout(Duration::from_secs(60)).unwrap();
            assert!(matches!(result, Ok((_, simulation::SavePhase::Complete))));
            apply_save_result(&uiw, save, result, SaveDisposition::Current);
            refresh();
            let city = Simulation::load_from_slot(&root, &SlotId::autosave(n)).unwrap();
            assert_eq!(city.hashes(), ordinary.read().unwrap().hashes());
        }
        assert_eq!(uiw.read::<SessionState>().slots.len(), 3);
        fs::remove_dir_all(&root).unwrap();
        fs::remove_dir_all(&archive).unwrap();
    }

    #[test]
    fn p01_refused_recovery_does_not_starve_the_next_interval() {
        let (uiw, mut save, _) = save_ack_fixture();
        let root = std::env::temp_dir().join(format!("p01-retry-{}", session::random_seed()));
        let slot = SlotId::autosave(3);
        let city = Simulation::new_with_options(simulation::SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        city.save_to_slot(&root, &slot, save.revision).unwrap();
        let paths = saveload::slot_paths(&root, &slot).unwrap();
        std::fs::create_dir(&paths.replay).unwrap();
        let before = std::fs::read(&paths.zip).unwrap();
        save.request.kind = SaveKind::Autosave;
        save.request.slot = slot.clone();
        let mut state = uiw.write::<SessionState>();
        state.update_slot_catalog(session::discover_slots(&root));
        state.autosave_recovery = Some(slot.clone());
        state.autosave_revision = Some(save.revision);
        drop(state);
        let result = city
            .save_to_slot(&root, &slot, session::snapshot_revision())
            .map(|phase| (CityProgress::capture(&city), phase))
            .map_err(SaveFailure::from);
        assert!(result.is_err());
        apply_save_result(&uiw, save, result, SaveDisposition::Current);
        let mut state = uiw.write::<SessionState>();
        state.update_slot_catalog(session::discover_slots(&root));
        let mut blocked = session::autosave_blocklist(&state);
        blocked.extend((0..3).map(SlotId::autosave));
        let target = session::autosave_target(&state, 0, &blocked, &root).unwrap();
        assert_eq!(target, SlotId::autosave(4));
        assert_eq!(std::fs::read(&paths.zip).unwrap(), before);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn p01_ordinary_completion_remembers_extended_recovery() {
        let (uiw, mut save, progress) = save_ack_fixture();
        save.request.kind = SaveKind::Autosave;
        save.request.slot = SlotId::autosave(3);
        apply_save_result(
            &uiw,
            save,
            Ok((progress, simulation::SavePhase::Complete)),
            SaveDisposition::Current,
        );
        assert_eq!(
            uiw.read::<SessionState>().autosave_recovery,
            Some(SlotId::autosave(3))
        );
    }

    #[test]
    fn p02_mixed_sidecar_notice_distinguishes_visible_replay() {
        use common::saveload::AtomicWriteError::*;
        let (uiw, save, progress) = save_ack_fixture();
        let phase = simulation::SavePhase::SidecarsFailed {
            replay: Some(PostCommitDurability(std::io::Error::other("sync"))),
            meta: Some(PreCommit(std::io::Error::other("rename"))),
        };
        apply_save_result(&uiw, save, Ok((progress, phase)), SaveDisposition::Current);
        let io = uiw.read::<SaveLoadState>();
        let text = &io.notice.as_ref().unwrap().1;
        assert!(
            text.contains("Could not save metadata.")
                && text.contains("replay durability uncertain"),
            "{text}"
        );
    }

    #[test]
    fn save_as_sets_the_active_slot_after_commit() {
        let (uiw, mut save, progress) = save_ack_fixture();
        save.request.kind = SaveKind::SaveAs;
        let slot = SlotId::new("second").unwrap();
        save.request.slot = slot.clone();
        apply_save_result(
            &uiw,
            save,
            Ok((progress, simulation::SavePhase::Complete)),
            SaveDisposition::Current,
        );
        assert_eq!(uiw.read::<SessionState>().snapshot_slot(), Some(&slot));
    }

    #[test]
    fn detached_save_delete_wins_in_either_reply_order() {
        for delete_first in [true, false] {
            let (uiw, save, progress) = save_ack_fixture();
            let slot = save.request.slot.clone();
            let generation = uiw.read::<SessionState>().generation;
            let mut deleted = None;
            uiw.write::<SaveLoadState>().saved_progress = Some(progress);
            uiw.write::<SaveLoadState>().save_result = Some(save);
            if delete_first {
                deleted = apply_delete_success(&uiw, generation, &slot, None);
            }
            let save = uiw.write::<SaveLoadState>().save_result.take().unwrap();
            let disposition = if deleted == Some(save.id) {
                SaveDisposition::Deleted
            } else {
                SaveDisposition::Current
            };
            apply_save_result(
                &uiw,
                save,
                Ok((progress, simulation::SavePhase::Complete)),
                disposition,
            );
            if !delete_first {
                apply_delete_success(&uiw, generation, &slot, None);
            } else {
                assert!(uiw.read::<SaveLoadState>().notice.is_none());
            }
            assert!(uiw.read::<SaveLoadState>().saved_progress.is_none());
        }
    }

    #[test]
    fn detached_save_old_generation_delete_cannot_clear_new_city_progress() {
        let (uiw, save, progress) = save_ack_fixture();
        uiw.write::<SessionState>().generation = 1;
        uiw.write::<SaveLoadState>().saved_progress = Some(progress);
        assert_eq!(
            apply_delete_success(&uiw, 0, &save.request.slot, None),
            None
        );
        assert_eq!(uiw.read::<SaveLoadState>().saved_progress, Some(progress));
    }

    #[test]
    fn detached_save_success_after_delete_and_replacement_has_no_toast() {
        let (uiw, save, progress) = save_ack_fixture();
        uiw.write::<SessionState>().generation = 1;
        let retired = (0, save);
        let deleted = apply_delete_success(&uiw, 0, &retired.1.request.slot, Some(&retired));
        assert_eq!(deleted, Some(retired.1.id));
        apply_save_result(
            &uiw,
            retired.1,
            Ok((progress, simulation::SavePhase::Complete)),
            SaveDisposition::Retired {
                deleted: deleted.is_some(),
            },
        );
        assert!(uiw.read::<SaveLoadState>().notice.is_none());
        assert!(uiw.read::<SaveLoadState>().saved_progress.is_none());
    }

    #[test]
    fn detached_save_retiring_generation_reports_late_manual_results() {
        let (uiw, mut save, _) = save_ack_fixture();
        let coordinator = SaveCoordinator::default();
        let permit = coordinator.request(0, &save.request.slot).unwrap();
        let (sender, receiver) = mpsc::channel();
        save.result = receiver;
        uiw.write::<SaveLoadState>().save_result = Some(save);
        assert!(coordinator.try_swap(1)); // Replacement wins while encoding.
        assert!(coordinator.publish(&permit, || ()).is_none());
        let mut retiring = uiw.write::<SaveLoadState>().save_result.take();
        uiw.write::<SessionState>().generation = 1;
        assert!(take_save_result(&mut retiring).is_none());
        sender
            .send(Err(SaveFailure::Retry("The save was cancelled.".into())))
            .unwrap();
        let (save, result) = take_save_result(&mut retiring).unwrap();
        apply_save_result(
            &uiw,
            save,
            result,
            SaveDisposition::Retired { deleted: false },
        );
        assert!(uiw
            .read::<SaveLoadState>()
            .notice
            .as_ref()
            .unwrap()
            .1
            .contains("cancelled"));

        let (uiw, mut save, progress) = save_ack_fixture();
        let coordinator = SaveCoordinator::default();
        let permit = coordinator.request(0, &save.request.slot).unwrap();
        let (sender, receiver) = mpsc::channel();
        save.result = receiver;
        uiw.write::<SaveLoadState>().save_result = Some(save);
        assert!(coordinator.publish(&permit, || ()).is_some()); // Publication wins.
        assert!(coordinator.try_swap(1));
        let mut retiring = uiw.write::<SaveLoadState>().save_result.take();
        let new_slot = SlotId::new("new-city").unwrap();
        uiw.write::<SessionState>().generation = 1;
        uiw.write::<SessionState>()
            .set_snapshot_slot(Some(new_slot.clone()));
        let mut new_city = Simulation::new(false);
        new_city.tick(&mut Simulation::schedule(), std::iter::empty());
        let new_progress = CityProgress::capture(&new_city);
        assert_ne!(progress, new_progress);
        uiw.write::<SaveLoadState>().saved_progress = Some(new_progress);
        sender
            .send(Ok((
                progress,
                simulation::SavePhase::SidecarsFailed {
                    replay: Some(common::saveload::AtomicWriteError::PreCommit(
                        std::io::Error::other("fixture"),
                    )),
                    meta: None,
                },
            )))
            .unwrap();
        let (save, result) = take_save_result(&mut retiring).unwrap();
        apply_save_result(
            &uiw,
            save,
            result,
            SaveDisposition::Retired { deleted: false },
        );
        assert_eq!(
            uiw.read::<SaveLoadState>().saved_progress,
            Some(new_progress)
        );
        assert_eq!(uiw.read::<SessionState>().snapshot_slot(), Some(&new_slot));
        assert_eq!(
            uiw.read::<SaveLoadState>().notice.as_ref().unwrap().1,
            "City saved. Could not save replay."
        );
    }

    #[test]
    fn p4_fix_esc_quit_waits_for_in_flight_autosave() {
        let uiw = playing_ui();
        let (sender, result) = mpsc::channel();
        session::finish_departure(&uiw, Departure::Exit);
        uiw.write::<SaveLoadState>().save_result = Some(SaveInFlight {
            id: 1,
            revision: session::snapshot_revision(),
            request: SaveRequest {
                expected: None,
                slot: SlotId::autosave(0),
                name: "City".into(),
                kind: SaveKind::Autosave,
            },
            result,
        });
        assert!(!ready_to_exit(&uiw));
        sender
            .send(Err(SaveFailure::Retry("test save result".into())))
            .unwrap();
        uiw.write::<SaveLoadState>()
            .save_result
            .take()
            .unwrap()
            .result
            .try_recv()
            .unwrap()
            .unwrap_err();
        assert!(ready_to_exit(&uiw));
    }

    #[test]
    fn p4_fix_final_cancel_click_gets_the_frame_before_a_ready_generation() {
        let uiw = playing_ui();
        let (sender, result) = mpsc::channel();
        uiw.write::<SaveLoadState>().world_job = Some(session::WorldJob {
            id: 0,
            kind: WorldJobKind::NewGame,
            presented: true,
            result,
        });
        sender
            .send(Ok(WorldJobOutcome::Replace(PreparedWorld {
                replacement: WorldReplacement::NewGame(Simulation::new(false), SlotId::legacy()),
                name: "Ready city".into(),
            })))
            .unwrap();
        let mut input = InputContext::default();
        input.observe_mouse_button(engine::MouseButton::Left, true);
        input.observe_mouse_button(engine::MouseButton::Left, false);
        assert!(take_world_job_result(&uiw, &input.pointer_frame(false)).is_none());
        assert!(session::cancel_generation(&uiw));
        input.end_frame();
        assert!(take_world_job_result(&uiw, &input.pointer_frame(false)).is_none());
    }
}

struct StartupWorld {
    world: PreparedWorld,
    slots: std::io::Result<DiscoveredSlots>,
    failed_snapshots: FailedSnapshots,
    loaded_entry: Option<common::saveload::SlotEntry>,
    message: Option<String>,
}

fn startup_install(uiw: &UiWorld, result: Result<StartupWorld, String>) -> Option<Install> {
    match result {
        Ok(startup) => Some(Install::Startup(startup)),
        Err(error) => {
            log::error!("{error}");
            // Leave the dormant placeholder unassigned. New Game and Load
            // can still install a city without claiming the refused slot.
            let mut state = uiw.write::<SessionState>();
            state.starting_up = false;
            state.refresh_slots = true;
            drop(state);
            uiw.write::<SaveLoadState>().startup_message = Some(error);
            None
        }
    }
}

#[cfg(test)]
#[test]
fn p01_refused_startup_keeps_the_menu_available_for_another_city() {
    crate::init::ensure_test_env();
    let uiw = UiWorld::with_defaults();
    *uiw.write::<SessionScreen>() = SessionScreen::MainMenu;
    uiw.write::<SessionState>().starting_up = true;
    let message = simulation::SaveLoadError::Incompatible {
        version: "0.15.1".into(),
    }
    .to_string();
    assert!(startup_install(&uiw, Err(message.clone())).is_none());
    let state = uiw.read::<SessionState>();
    assert!(!state.starting_up && state.refresh_slots);
    assert!(state.snapshot_slot().is_none());
    assert!(matches!(
        *uiw.read::<SessionScreen>(),
        SessionScreen::MainMenu
    ));
    assert_eq!(
        uiw.read::<SaveLoadState>().startup_message.as_deref(),
        Some(message.as_str())
    );
}

fn startup_world() -> Result<StartupWorld, String> {
    let root = saveload::save_dir();
    let mut slots = session::discover_slots(root);
    let mut failed_snapshots = FailedSnapshots::default();
    let mut message = None;
    for attempt in 0..2 {
        let Ok(candidates) = &slots else { break };
        let mut listing_changed = false;
        for (entry, status) in candidates {
            if *status != SlotCompatibility::Compatible {
                continue;
            }
            match Simulation::load_listed_snapshot(root, entry) {
                Ok(sim) => {
                    if let Err(error) = session::validate_native_world(&sim, engine::native_chunk_cap()) {
                        log::warn!("Could not load {} at startup: {error}", entry.id);
                        message.get_or_insert(error);
                        continue;
                    }
                    let world = PreparedWorld {
                        replacement: WorldReplacement::from_slot(sim, entry),
                        name: session::display_name(entry).to_owned(),
                    };
                    let loaded_entry = Some(entry.clone());
                    return Ok(StartupWorld {
                        world,
                        slots,
                        failed_snapshots,
                        loaded_entry,
                        message,
                    });
                }
                Err(simulation::SaveLoadError::SnapshotChanged) if attempt == 0 => {
                    listing_changed = true;
                    break;
                }
                Err(simulation::SaveLoadError::SnapshotChanged) => continue,
                Err(error) => {
                    log::warn!("Could not load {} at startup: {error}", entry.id);
                    message.get_or_insert_with(|| error.to_string());
                    failed_snapshots.record(entry);
                }
            }
        }
        if !listing_changed {
            break;
        }
        slots = session::discover_slots(root);
    }

    let (mut sim, recovery) = Simulation::load_or_new("world")?;
    if let Err(error) = session::validate_native_world(&sim, engine::native_chunk_cap()) {
        message.get_or_insert(error);
        sim = Simulation::new(true);
    }
    if recovery.is_some() {
        slots = session::discover_slots(root);
    }
    Ok(StartupWorld {
        world: PreparedWorld {
            replacement: WorldReplacement::NewGame(sim, SlotId::legacy()),
            name: "World (legacy)".into(),
        },
        slots,
        failed_snapshots,
        loaded_entry: None,
        message: recovery.or(message),
    })
}

#[derive(Clone, Default)]
pub struct Timings {
    pub all: History,
    pub world_update: History,
    pub render: History,
    pub engine_render_time: History,
    pub gui_time: History,
    pub total_cpu_time: History,
    pub per_game_system: Vec<(String, f32)>,
    pub simulation_workers: usize,
    pub kernel_stats: Arc<[(&'static str, KernelStats)]>,
}
