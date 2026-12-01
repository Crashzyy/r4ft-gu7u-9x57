use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use notify::event::{AccessKind, AccessMode};
use notify::{Config as NotifyConfig, Event, EventKind, RecommendedWatcher, RecursiveMode, Watcher};
use rtrb::Producer;
use sim_core::{
    AcousticSampleFrame, ControlCommand, EngineConfig, SimulationEngine, TelemetrySnapshot,
};
use triple_buffer::{Input, Output, TripleBuffer};

use crate::audio::AudioControlState;

const WORKER_TICK_TARGET: Duration = Duration::from_micros(2_000);
const MAX_WALL_DT_S: f64 = 0.10;
const MAX_SUBSTEPS_PER_TICK: usize = 16_384;
const WATCH_DEBOUNCE: Duration = Duration::from_millis(120);
const WORKER_STACK_SIZE_BYTES: usize = 8 * 1024 * 1024;

/// Control and live-config messages delivered to the background simulation thread.
#[derive(Debug)]
pub enum SimWorkerMessage {
    Command(ControlCommand),
    SetPaused(bool),
    StepSingleFrame(f64),
    LoadPreset {
        config: Box<EngineConfig>,
        watch_path: Option<PathBuf>,
    },
    ApplyLiveConfig(Box<EngineConfig>),
    SetWatchPath(Option<PathBuf>),
    Shutdown,
}

/// Shared configuration and hot-reload status snapshot synchronized on config changes only.
#[derive(Debug, Clone)]
pub struct SimSharedConfigSnapshot {
    pub config: EngineConfig,
    pub source_path: Option<PathBuf>,
    pub last_reload_error: Option<String>,
    pub generation: u64,
}

/// Non-blocking handle connecting the UI thread to the real-time physics & acoustic worker thread.
pub struct SimHandle {
    cmd_tx: mpsc::Sender<SimWorkerMessage>,
    telemetry_out: Output<TelemetrySnapshot>,
    shared_config: Arc<Mutex<SimSharedConfigSnapshot>>,
    audio_ctrl: Arc<AudioControlState>,
    paused: Arc<AtomicBool>,
    join_handle: Option<JoinHandle<()>>,
}

impl SimHandle {
    /// Spawns the dedicated simulation worker thread with lock-free triple-buffered telemetry,
    /// non-blocking `rtrb` audio feed, and debounced JSON hot-reloading.
    pub fn spawn(
        initial_cfg: EngineConfig,
        initial_path: Option<PathBuf>,
        audio_prod: Producer<AcousticSampleFrame>,
        audio_ctrl: Arc<AudioControlState>,
    ) -> Self {
        sync_audio_ctrl_from_config(&audio_ctrl, &initial_cfg);

        let (telemetry_in, telemetry_out) = TripleBuffer::<TelemetrySnapshot>::default().split();
        let (cmd_tx, cmd_rx) = mpsc::channel();
        let (ready_tx, ready_rx) = mpsc::sync_channel::<()>(1);

        let shared_config = Arc::new(Mutex::new(SimSharedConfigSnapshot {
            config: initial_cfg.clone(),
            source_path: initial_path.clone(),
            last_reload_error: None,
            generation: 1,
        }));
        let paused = Arc::new(AtomicBool::new(false));

        let worker_shared = Arc::clone(&shared_config);
        let worker_paused = Arc::clone(&paused);
        let worker_audio_ctrl = Arc::clone(&audio_ctrl);

        let join_handle = thread::Builder::new()
            .name("engine-sim-worker".to_owned())
            .stack_size(WORKER_STACK_SIZE_BYTES)
            .spawn(move || {
                // Build SimulationEngine on the 8 MiB worker stack so callers with smaller
                // stacks (e.g., 2 MiB test threads) never risk stack overflow.
                let engine = Box::new(SimulationEngine::new(initial_cfg));
                run_sim_worker(
                    engine,
                    initial_path,
                    cmd_rx,
                    telemetry_in,
                    audio_prod,
                    worker_audio_ctrl,
                    worker_shared,
                    worker_paused,
                    ready_tx,
                );
            })
            .expect("failed to spawn simulation worker thread");

        let _ = ready_rx.recv();

        Self {
            cmd_tx,
            telemetry_out,
            shared_config,
            audio_ctrl,
            paused,
            join_handle: Some(join_handle),
        }
    }

    pub fn send_command(&self, cmd: ControlCommand) {
        let _ = self.cmd_tx.send(SimWorkerMessage::Command(cmd));
    }

    pub fn set_paused(&self, paused: bool) {
        self.paused.store(paused, Ordering::Release);
        self.audio_ctrl.set_audio_paused(paused);
        let _ = self.cmd_tx.send(SimWorkerMessage::SetPaused(paused));
    }

    pub fn toggle_pause(&self) -> bool {
        let next = !self.paused.fetch_xor(true, Ordering::AcqRel);
        self.audio_ctrl.set_audio_paused(next);
        let _ = self.cmd_tx.send(SimWorkerMessage::SetPaused(next));
        next
    }

    #[inline]
    pub fn is_paused(&self) -> bool {
        self.paused.load(Ordering::Acquire)
    }

    pub fn step_single_frame(&self, frame_dt_s: f64) {
        let _ = self.cmd_tx.send(SimWorkerMessage::StepSingleFrame(frame_dt_s));
    }

    pub fn load_preset(&self, config: EngineConfig, path: Option<PathBuf>) {
        let _ = self.cmd_tx.send(SimWorkerMessage::LoadPreset {
            config: Box::new(config),
            watch_path: path,
        });
    }

    pub fn apply_live_config(&self, config: EngineConfig) {
        let _ = self
            .cmd_tx
            .send(SimWorkerMessage::ApplyLiveConfig(Box::new(config)));
    }

    pub fn set_watch_path(&self, path: Option<PathBuf>) {
        let _ = self.cmd_tx.send(SimWorkerMessage::SetWatchPath(path));
    }

    #[inline]
    pub fn read_snapshot(&mut self) -> &TelemetrySnapshot {
        self.telemetry_out.read()
    }

    pub fn current_config_snapshot(&self) -> SimSharedConfigSnapshot {
        self.shared_config
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone()
    }
}

impl Drop for SimHandle {
    fn drop(&mut self) {
        let _ = self.cmd_tx.send(SimWorkerMessage::Shutdown);
        if let Some(handle) = self.join_handle.take() {
            let _ = handle.join();
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_sim_worker(
    mut engine: Box<SimulationEngine>,
    initial_path: Option<PathBuf>,
    cmd_rx: mpsc::Receiver<SimWorkerMessage>,
    mut telemetry_in: Input<TelemetrySnapshot>,
    mut audio_prod: Producer<AcousticSampleFrame>,
    audio_ctrl: Arc<AudioControlState>,
    shared_config: Arc<Mutex<SimSharedConfigSnapshot>>,
    paused_flag: Arc<AtomicBool>,
    ready_tx: mpsc::SyncSender<()>,
) {
    prefill_audio_if_low(
        &mut audio_prod,
        engine.timestep.sim_freq_hz,
        engine.timestep.time_warp,
    );
    publish_snapshot(&engine, &mut telemetry_in, &audio_ctrl);
    let _ = ready_tx.send(());

    let mut watcher = FileWatchState::new(initial_path.as_deref());
    let mut is_paused = paused_flag.load(Ordering::Acquire);
    audio_ctrl.set_audio_paused(is_paused);
    let mut last_tick = Instant::now();
    let mut state_dirty = false;

    loop {
        let tick_start = Instant::now();
        let mut should_shutdown = false;

        while let Ok(msg) = cmd_rx.try_recv() {
            match msg {
                SimWorkerMessage::Command(cmd) => match cmd {
                    ControlCommand::HotReloadConfig(new_cfg) => {
                        if apply_hot_reload_config(
                            &mut engine,
                            *new_cfg,
                            None,
                            &audio_ctrl,
                            &shared_config,
                            &mut telemetry_in,
                        ) {
                            state_dirty = false;
                        }
                    }
                    other => {
                        engine.apply_command(other);
                        state_dirty = true;
                    }
                },
                SimWorkerMessage::SetPaused(p) => {
                    is_paused = p;
                    paused_flag.store(p, Ordering::Release);
                    audio_ctrl.set_audio_paused(p);
                    if !p {
                        last_tick = Instant::now();
                    }
                    state_dirty = true;
                }
                SimWorkerMessage::StepSingleFrame(dt_s) => {
                    if dt_s.is_finite() && dt_s > 0.0 {
                        let wall_dt_s = dt_s.clamp(0.0, MAX_WALL_DT_S);
                        engine.timestep.max_steps_per_tick = MAX_SUBSTEPS_PER_TICK;
                        let stepped = engine.step_frame(wall_dt_s, |frame, _dt| {
                            if !is_paused {
                                let _ = audio_prod.push(frame);
                            }
                        });
                        if stepped > 0 {
                            state_dirty = true;
                        }
                    }
                }
                SimWorkerMessage::LoadPreset { config, watch_path } => {
                    let cfg = *config;
                    if let Err(err) = cfg.validate() {
                        record_reload_error(&shared_config, err);
                    } else {
                        audio_ctrl.set_suppress_underrun(true);
                        *engine = SimulationEngine::new(cfg.clone());
                        sync_audio_ctrl_from_config(&audio_ctrl, &cfg);
                        prefill_audio_if_low(
                            &mut audio_prod,
                            engine.timestep.sim_freq_hz,
                            engine.timestep.time_warp,
                        );
                        audio_ctrl.trigger_crossfade();
                        watcher.set_watch_path(watch_path.clone());
                        publish_snapshot(&engine, &mut telemetry_in, &audio_ctrl);
                        update_shared_config(&shared_config, cfg, Some(watch_path), None);
                        audio_ctrl.set_suppress_underrun(false);
                        last_tick = Instant::now();
                        state_dirty = false;
                    }
                }
                SimWorkerMessage::ApplyLiveConfig(config) => {
                    if apply_hot_reload_config(
                        &mut engine,
                        *config,
                        None,
                        &audio_ctrl,
                        &shared_config,
                        &mut telemetry_in,
                    ) {
                        state_dirty = false;
                    }
                }
                SimWorkerMessage::SetWatchPath(path) => {
                    watcher.set_watch_path(path.clone());
                    let mut guard = shared_config
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    guard.source_path = path;
                }
                SimWorkerMessage::Shutdown => {
                    should_shutdown = true;
                    break;
                }
            }
        }

        if should_shutdown {
            break;
        }

        if let Some(reload_path) = watcher.poll_debounced_reload()
            && reload_config_from_disk(
                &mut engine,
                &reload_path,
                &audio_ctrl,
                &shared_config,
                &mut telemetry_in,
            )
        {
            state_dirty = false;
        }

        let now = Instant::now();
        let raw_wall_dt_s = now.duration_since(last_tick).as_secs_f64();
        last_tick = now;

        let substeps = if !is_paused {
            let wall_dt_s = raw_wall_dt_s.clamp(0.0, MAX_WALL_DT_S);
            engine.timestep.max_steps_per_tick = MAX_SUBSTEPS_PER_TICK;
            engine.step_frame(wall_dt_s, |frame, _dt| {
                // Drop excess frames gracefully if audio consumer is paused/full.
                let _ = audio_prod.push(frame);
            })
        } else {
            0
        };

        if substeps > 0 || state_dirty {
            publish_snapshot(&engine, &mut telemetry_in, &audio_ctrl);
            state_dirty = false;
        }

        let elapsed = tick_start.elapsed();
        if let Some(sleep_dur) = WORKER_TICK_TARGET.checked_sub(elapsed) {
            if !sleep_dur.is_zero() {
                thread::sleep(sleep_dur);
            }
        } else {
            thread::yield_now();
        }
    }
}

#[inline]
fn sync_audio_ctrl_from_config(audio_ctrl: &AudioControlState, cfg: &EngineConfig) {
    let freq = cfg.auto_physics().sim_freq_hz as f32;
    let freq_clean = if freq.is_finite() {
        freq.clamp(400.0, 400_000.0)
    } else {
        24_000.0
    };
    audio_ctrl.set_sim_freq_hz(freq_clean);
}

#[inline]
fn prefill_audio_if_low(
    audio_prod: &mut Producer<AcousticSampleFrame>,
    sim_freq_hz: f64,
    time_warp: f64,
) {
    let cap = audio_prod.buffer().capacity();
    if cap < 32 {
        return;
    }
    let queued = cap.saturating_sub(audio_prod.slots());
    let eff_rate = (sim_freq_hz * time_warp).clamp(400.0, 400_000.0);
    let target_prefill = ((eff_rate * 0.045).round() as usize)
        .clamp(512, 2048)
        .min(cap / 2);
    if queued < target_prefill {
        for _ in 0..(target_prefill - queued) {
            if audio_prod.push(AcousticSampleFrame::default()).is_err() {
                break;
            }
        }
    }
}

#[inline]
fn publish_snapshot(
    engine: &SimulationEngine,
    telemetry_in: &mut Input<TelemetrySnapshot>,
    audio_ctrl: &AudioControlState,
) {
    {
        let snap = telemetry_in.input_buffer_mut();
        engine.build_snapshot(snap);
        audio_ctrl.update_from_snapshot(snap, engine.drivetrain.transmission.gear_whine_level);
    }
    telemetry_in.publish();
}

fn reload_config_from_disk(
    engine: &mut SimulationEngine,
    path: &Path,
    audio_ctrl: &AudioControlState,
    shared_config: &Mutex<SimSharedConfigSnapshot>,
    telemetry_in: &mut Input<TelemetrySnapshot>,
) -> bool {
    match crate::assets::load_engine_config(path) {
        Ok(new_cfg) => apply_hot_reload_config(
            engine,
            new_cfg,
            Some(Some(path.to_path_buf())),
            audio_ctrl,
            shared_config,
            telemetry_in,
        ),
        Err(e) => {
            record_reload_error(shared_config, e);
            false
        }
    }
}

fn apply_hot_reload_config(
    engine: &mut SimulationEngine,
    new_cfg: EngineConfig,
    new_source_path: Option<Option<PathBuf>>,
    audio_ctrl: &AudioControlState,
    shared_config: &Mutex<SimSharedConfigSnapshot>,
    telemetry_in: &mut Input<TelemetrySnapshot>,
) -> bool {
    if let Err(err) = new_cfg.validate() {
        record_reload_error(shared_config, err);
        return false;
    }

    engine.reload_config(new_cfg.clone());
    sync_audio_ctrl_from_config(audio_ctrl, &new_cfg);
    audio_ctrl.trigger_crossfade();
    publish_snapshot(engine, telemetry_in, audio_ctrl);
    update_shared_config(shared_config, new_cfg, new_source_path, None);
    true
}

fn update_shared_config(
    shared_config: &Mutex<SimSharedConfigSnapshot>,
    config: EngineConfig,
    source_path: Option<Option<PathBuf>>,
    last_reload_error: Option<String>,
) {
    let mut guard = shared_config
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    guard.config = config;
    if let Some(path_opt) = source_path {
        guard.source_path = path_opt;
    }
    guard.last_reload_error = last_reload_error;
    guard.generation = guard.generation.saturating_add(1);
}

fn record_reload_error(shared_config: &Mutex<SimSharedConfigSnapshot>, err: String) {
    let mut guard = shared_config
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    guard.last_reload_error = Some(err);
}

struct WatchTarget {
    raw_path: PathBuf,
    canon_path: Option<PathBuf>,
    parent_dir: PathBuf,
    canon_parent: Option<PathBuf>,
    file_name: Option<OsString>,
    watched_dir: PathBuf,
    is_dir: bool,
}

impl WatchTarget {
    fn from_path(path: PathBuf) -> Option<Self> {
        let is_dir = fs::symlink_metadata(&path)
            .is_ok_and(|m| !m.file_type().is_symlink() && m.file_type().is_dir());
        let parent_dir = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
            .to_path_buf();
        let watched_dir = if is_dir {
            path.clone()
        } else if parent_dir.exists() {
            parent_dir.clone()
        } else if path.exists() {
            path.clone()
        } else {
            return None;
        };

        Some(Self {
            canon_path: fs::canonicalize(&path).ok(),
            canon_parent: fs::canonicalize(&parent_dir).ok(),
            file_name: path.file_name().map(ToOwned::to_owned),
            raw_path: path,
            parent_dir,
            watched_dir,
            is_dir,
        })
    }

    #[inline]
    fn recursive_mode(&self) -> RecursiveMode {
        if self.is_dir {
            RecursiveMode::Recursive
        } else {
            RecursiveMode::NonRecursive
        }
    }

    fn matches(&self, event_path: &Path) -> bool {
        if self.is_dir {
            if event_path == self.raw_path || event_path.starts_with(&self.raw_path) {
                return true;
            }
            if let Some(canon) = &self.canon_path {
                if event_path == canon || event_path.starts_with(canon) {
                    return true;
                }
                if fs::canonicalize(event_path)
                    .ok()
                    .is_some_and(|ep| ep == *canon || ep.starts_with(canon))
                {
                    return true;
                }
                if event_path
                    .parent()
                    .and_then(|p| fs::canonicalize(p).ok())
                    .is_some_and(|ep| ep == *canon || ep.starts_with(canon))
                {
                    return true;
                }
            }
            return false;
        }
        if event_path == self.raw_path {
            return true;
        }
        if let Some(canon) = &self.canon_path
            && (event_path == canon || fs::canonicalize(event_path).ok().as_ref() == Some(canon))
        {
            return true;
        }
        if let Some(target_name) = self.file_name.as_deref()
            && event_path.file_name() == Some(target_name)
        {
            if let (Some(target_parent), Some(ev_parent)) =
                (&self.canon_parent, event_path.parent())
                && fs::canonicalize(ev_parent).ok().as_ref() == Some(target_parent)
            {
                return true;
            }
            if event_path.parent() == Some(self.parent_dir.as_path()) {
                return true;
            }
        }
        false
    }
}

struct FileWatchState {
    watcher: Option<RecommendedWatcher>,
    fs_rx: Option<mpsc::Receiver<notify::Result<Event>>>,
    target: Option<WatchTarget>,
    pending_reload_deadline: Option<Instant>,
}

impl FileWatchState {
    fn new(initial_path: Option<&Path>) -> Self {
        let (fs_tx, fs_rx) = mpsc::channel();
        let watcher = RecommendedWatcher::new(fs_tx, NotifyConfig::default()).ok();
        let mut state = Self {
            watcher,
            fs_rx: Some(fs_rx),
            target: None,
            pending_reload_deadline: None,
        };
        if let Some(path) = initial_path {
            state.set_watch_path(Some(path.to_path_buf()));
        }
        state
    }

    fn set_watch_path(&mut self, path: Option<PathBuf>) {
        let prev_watch = self
            .target
            .as_ref()
            .map(|t| (t.watched_dir.clone(), t.recursive_mode()));
        let next_target = path.and_then(WatchTarget::from_path);
        let next_watch = next_target
            .as_ref()
            .map(|t| (t.watched_dir.clone(), t.recursive_mode()));

        if let Some(watcher) = self.watcher.as_mut()
            && prev_watch != next_watch
        {
            if let Some((old_dir, _)) = &prev_watch {
                let _ = watcher.unwatch(old_dir);
            }
            if let Some((new_dir, mode)) = &next_watch {
                let _ = watcher.watch(new_dir, *mode);
            }
        }

        if let Some(rx) = self.fs_rx.as_ref() {
            while rx.try_recv().is_ok() {}
        }

        self.target = next_target;
        self.pending_reload_deadline = None;
    }

    fn poll_debounced_reload(&mut self) -> Option<PathBuf> {
        let Some(target) = self.target.as_ref() else {
            self.pending_reload_deadline = None;
            return None;
        };

        if let Some(rx) = self.fs_rx.as_ref() {
            while let Ok(res) = rx.try_recv() {
                let Ok(event) = res else {
                    continue;
                };
                if !is_reload_trigger_kind(&event.kind) {
                    continue;
                }
                if event.paths.iter().any(|p| target.matches(p)) {
                    self.pending_reload_deadline = Some(Instant::now() + WATCH_DEBOUNCE);
                }
            }
        }

        if let Some(deadline) = self.pending_reload_deadline
            && Instant::now() >= deadline
        {
            self.pending_reload_deadline = None;
            return Some(target.raw_path.clone());
        }

        None
    }
}

#[inline]
fn is_reload_trigger_kind(kind: &EventKind) -> bool {
    !kind.is_access()
        || matches!(
            kind,
            EventKind::Access(AccessKind::Close(AccessMode::Write))
        )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assets::{load_engine_config, resolve_assets_dir, save_engine_config};
    use rtrb::RingBuffer;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn load_sample_config() -> EngineConfig {
        let assets = resolve_assets_dir();
        load_engine_config(&assets.join("engines").join("moto_155_sohc_vva.json"))
            .expect("moto_155_sohc_vva.json should load")
    }

    #[test]
    fn worker_runs_commands_pause_live_config_and_drops_cleanly() {
        let cfg = load_sample_config();
        let (prod, cons) = RingBuffer::<AcousticSampleFrame>::new(2048);
        let audio_ctrl = Arc::new(AudioControlState::new());

        let mut handle = SimHandle::spawn(cfg.clone(), None, prod, Arc::clone(&audio_ctrl));
        assert!(
            (audio_ctrl.sim_freq_hz() - cfg.auto_physics().sim_freq_hz as f32).abs() < 1.0,
            "SimHandle::spawn must immediately sync sim_freq_hz"
        );
        handle.send_command(ControlCommand::SetIgnition(true));
        handle.send_command(ControlCommand::SetStarter(true));
        handle.send_command(ControlCommand::SetThrottle(35.0));

        let mut started = false;
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(10));
            let snap = handle.read_snapshot();
            if snap.ignition_on && snap.rpm > 10.0 && cons.slots() > 0 {
                started = true;
                break;
            }
        }
        assert!(started, "expected worker to crank and push acoustic samples");

        let paused = handle.toggle_pause();
        assert!(paused);
        assert!(handle.is_paused());
        assert!(audio_ctrl.is_audio_paused());
        // Wait deterministically for any in-flight tick to finish before sampling paused state.
        let pause_deadline = Instant::now() + Duration::from_millis(500);
        let mut prev_angle = handle.read_snapshot().crank_angle_rad;
        let mut stable_reads = 0usize;
        while Instant::now() < pause_deadline {
            thread::sleep(Duration::from_millis(20));
            let next_angle = handle.read_snapshot().crank_angle_rad;
            if handle.is_paused() && (next_angle - prev_angle).abs() < 1e-9 {
                stable_reads += 1;
                if stable_reads >= 2 {
                    break;
                }
            } else {
                stable_reads = 0;
            }
            prev_angle = next_angle;
        }
        assert!(
            stable_reads >= 2,
            "expected paused crank angle to settle within 500ms"
        );

        let before_step = handle.read_snapshot().crank_angle_rad;
        handle.step_single_frame(1.0 / 60.0);
        let mut stepped = false;
        for _ in 0..30 {
            thread::sleep(Duration::from_millis(10));
            let after_step = handle.read_snapshot().crank_angle_rad;
            if (after_step - before_step).abs() > 1e-6 {
                stepped = true;
                break;
            }
        }
        assert!(stepped, "expected step_single_frame to advance paused simulation");
        assert!(handle.is_paused());

        let paused_unpaused = handle.toggle_pause();
        assert!(!paused_unpaused);
        assert!(!audio_ctrl.is_audio_paused());

        let mut edited = cfg;
        edited.redline_rpm = 11_200.0;
        let prev_xfade = audio_ctrl.crossfade_seq();
        handle.apply_live_config(edited);

        let mut live_applied = false;
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(10));
            let shared = handle.current_config_snapshot();
            if (shared.config.redline_rpm - 11_200.0).abs() < 1e-6 && shared.generation >= 2 {
                live_applied = true;
                break;
            }
        }
        assert!(live_applied, "expected live config edit to apply");
        assert!(audio_ctrl.crossfade_seq() > prev_xfade);
    }

    #[test]
    fn full_audio_ring_never_stalls_physics_and_load_preset_switches_cleanly() {
        let assets = resolve_assets_dir();
        let cfg_moto = load_sample_config();
        let v8_path = assets.join("engines").join("car_v8_xpipe.json");
        let cfg_v8 = load_engine_config(&v8_path).expect("car_v8_xpipe.json should load");

        // Tiny 16-slot ring buffer intentionally saturates quickly with no consumer popping.
        let (prod, _cons) = RingBuffer::<AcousticSampleFrame>::new(16);
        let audio_ctrl = Arc::new(AudioControlState::new());
        let mut handle = SimHandle::spawn(cfg_moto, None, prod, Arc::clone(&audio_ctrl));

        handle.send_command(ControlCommand::SetIgnition(true));
        handle.send_command(ControlCommand::SetStarter(true));
        let mut cranking = false;
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(10));
            if handle.read_snapshot().rpm > 10.0 {
                cranking = true;
                break;
            }
        }
        assert!(cranking, "physics must keep running even when ring is full");

        let prev_xfade = audio_ctrl.crossfade_seq();
        handle.load_preset(cfg_v8, Some(v8_path.clone()));

        let mut switched_v8 = false;
        for _ in 0..50 {
            thread::sleep(Duration::from_millis(10));
            let shared = handle.current_config_snapshot();
            if shared.source_path.as_ref() == Some(&v8_path) && shared.generation >= 2 {
                switched_v8 = true;
                break;
            }
        }
        assert!(switched_v8, "expected V8 preset to load");
        assert!(audio_ctrl.crossfade_seq() > prev_xfade);
        assert_eq!(handle.read_snapshot().cyl_count, 8);

        // Also verify 60-cylinder stress preset spawns & switches without stack overflow.
        let stress_path = assets.join("engines").join("car_60cyl_stress.json");
        let cfg_stress = load_engine_config(&stress_path).expect("car_60cyl_stress.json should load");
        handle.load_preset(cfg_stress, Some(stress_path));

        let mut switched_60 = false;
        for _ in 0..50 {
            thread::sleep(Duration::from_millis(10));
            if handle.read_snapshot().cyl_count == 60 {
                switched_60 = true;
                break;
            }
        }
        assert!(switched_60, "expected 60-cylinder stress preset to switch cleanly");
    }

    #[test]
    fn debounced_hot_reload_recovers_from_invalid_json_without_crashing() {
        let cfg = load_sample_config();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_dir = std::env::temp_dir().join(format!("engine_sim_watch_test_{nanos}"));
        let watch_file = temp_dir.join("hot_reload_test.json");
        save_engine_config(&watch_file, &cfg).expect("initial write");

        let (prod, _cons) = RingBuffer::<AcousticSampleFrame>::new(256);
        let audio_ctrl = Arc::new(AudioControlState::new());
        let mut handle = SimHandle::spawn(
            cfg.clone(),
            Some(watch_file.clone()),
            prod,
            Arc::clone(&audio_ctrl),
        );
        handle.send_command(ControlCommand::SetIgnition(true));
        handle.send_command(ControlCommand::SetStarter(true));
        thread::sleep(Duration::from_millis(50));

        // Write invalid JSON -> worker must record error and keep running without panic.
        fs::write(&watch_file, "{ invalid json").expect("write invalid json");
        let mut saw_error = false;
        for _ in 0..25 {
            thread::sleep(Duration::from_millis(30));
            if handle.current_config_snapshot().last_reload_error.is_some() {
                saw_error = true;
                break;
            }
        }
        assert!(saw_error, "expected hot-reload validation error to be recorded");

        // Write valid modified JSON -> worker must reload, bump generation, and clear error.
        let mut updated = cfg;
        updated.redline_rpm = 12_345.0;
        let prev_xfade = audio_ctrl.crossfade_seq();
        save_engine_config(&watch_file, &updated).expect("write valid json");

        let mut reloaded_ok = false;
        for _ in 0..30 {
            thread::sleep(Duration::from_millis(30));
            let snap_cfg = handle.current_config_snapshot();
            if snap_cfg.last_reload_error.is_none()
                && (snap_cfg.config.redline_rpm - 12_345.0).abs() < 1e-6
            {
                reloaded_ok = true;
                break;
            }
        }
        assert!(reloaded_ok, "expected valid JSON edit to hot-reload cleanly");
        assert!(audio_ctrl.crossfade_seq() > prev_xfade);
        assert!(handle.read_snapshot().redline_rpm > 12_000.0);

        drop(handle);
        let _ = fs::remove_dir_all(&temp_dir);
    }

    #[test]
    fn debounced_hot_reload_watches_bundle_parts_recursively() {
        let cfg = load_sample_config();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let temp_dir = std::env::temp_dir().join(format!(
            "engine_sim_bundle_watch_{}_{nanos}",
            std::process::id()
        ));
        let assets_dir = temp_dir.join("assets");
        fs::create_dir_all(assets_dir.join("engines")).expect("create temp engines");
        let bundle_dir = crate::assets::save_bundle_in_engines_dir(
            &assets_dir,
            "watched-moto",
            &cfg,
        )
        .expect("save initial bundle");

        let (prod, _cons) = RingBuffer::<AcousticSampleFrame>::new(256);
        let audio_ctrl = Arc::new(AudioControlState::new());
        let handle = SimHandle::spawn(
            cfg.clone(),
            Some(bundle_dir.clone()),
            prod,
            Arc::clone(&audio_ctrl),
        );
        thread::sleep(Duration::from_millis(60));

        // 1. Edit nested parts/exhaust.json directly -> recursive watcher must reload bundle.
        let exhaust_path = bundle_dir.join("parts").join("exhaust.json");
        let exhaust_raw = fs::read_to_string(&exhaust_path).expect("read parts/exhaust.json");
        let mut exhaust_val: serde_json::Value =
            serde_json::from_str(&exhaust_raw).expect("parse parts/exhaust.json");
        exhaust_val["topology"] = serde_json::json!("zoomies");
        let prev_xfade = audio_ctrl.crossfade_seq();
        fs::write(
            &exhaust_path,
            serde_json::to_string_pretty(&exhaust_val).expect("serialize parts/exhaust.json"),
        )
        .expect("write parts/exhaust.json");

        let mut parts_reloaded = false;
        for _ in 0..35 {
            thread::sleep(Duration::from_millis(30));
            let snap_cfg = handle.current_config_snapshot();
            if snap_cfg.last_reload_error.is_none()
                && snap_cfg.config.exhaust_topology == sim_core::ExhaustTopology::Zoomies
            {
                parts_reloaded = true;
                break;
            }
        }
        assert!(
            parts_reloaded,
            "expected nested parts/exhaust.json edit to hot-reload bundle"
        );
        assert!(audio_ctrl.crossfade_seq() > prev_xfade);

        // 2. Edit root ignition.json -> watcher must reload again cleanly.
        let ign_path = bundle_dir.join("ignition.json");
        let ign_raw = fs::read_to_string(&ign_path).expect("read ignition.json");
        let mut ign_val: serde_json::Value =
            serde_json::from_str(&ign_raw).expect("parse ignition.json");
        ign_val["redline_rpm"] = serde_json::json!(11_800.0);
        fs::write(
            &ign_path,
            serde_json::to_string_pretty(&ign_val).expect("serialize ignition.json"),
        )
        .expect("write ignition.json");

        let mut ign_reloaded = false;
        for _ in 0..35 {
            thread::sleep(Duration::from_millis(30));
            let snap_cfg = handle.current_config_snapshot();
            if snap_cfg.last_reload_error.is_none()
                && (snap_cfg.config.redline_rpm - 11_800.0).abs() < 1e-6
            {
                ign_reloaded = true;
                break;
            }
        }
        assert!(ign_reloaded, "expected root ignition.json edit to hot-reload bundle");

        drop(handle);
        let _ = fs::remove_dir_all(&temp_dir);
    }
}
