use common::logger::MyLog;
use networking::{Frame, Server, ServerConfiguration, ServerPollResult};
use simulation::world_command::{WorldCommand, WorldCommands};
use simulation::{SaveOutcome, Simulation};
use std::time::{Duration, Instant};
use structopt::StructOpt;

const VERSION: &str = include_str!("../../VERSION");

#[derive(StructOpt, Debug)]
#[structopt(name = "Egregoria headless", no_version, author = "by Uriopass")]
struct Opt {
    /// Optional server port
    #[structopt(long)]
    port: Option<u16>,

    /// Auto save frequency, in seconds
    #[structopt(long, default_value = "300")]
    autosave: u64,

    /// Always continue running even when everyone is disconnected
    #[structopt(long)]
    always_run: bool,

    /// Timestep in millisecond.
    /// i.e. 20ms = 50FPS
    #[structopt(long, default_value = "20")]
    timestep: u64,
}

fn main() {
    let opt: Opt = Opt::from_args();
    MyLog::init();
    simulation::init::init();

    log::info!("starting server with version: {}", VERSION);

    let mut w = match Simulation::load_or_new("world") {
        Ok((sim, message)) => {
            if let Some(message) = message {
                eprintln!("{message}");
            }
            sim
        }
        Err(error) => {
            log::error!("{error}");
            eprintln!("{error}");
            std::process::exit(1);
        }
    };

    // A legacy world can never overwrite itself, so migrate it once before
    // play starts: encode and verify the migrated working copy first, keep
    // the original by copying, and replace atomically. A failed migration
    // stops startup: the original world stays loadable and no play is
    // accepted on top of a broken save path.
    if let Err(error) = w.migrate_legacy_save("world") {
        log::error!("{error}");
        eprintln!("{error}");
        std::process::exit(1);
    }

    let mut sched = Simulation::schedule();

    let mut server: Server<Simulation, WorldCommands> = match Server::start(ServerConfiguration {
        start_frame: Frame(w.get_tick()),
        period: Duration::from_millis(opt.timestep),
        port: opt.port,
        virtual_client: None,
        version: VERSION.to_string(),
        always_run: opt.always_run,
    }) {
        Ok(x) => x,
        Err(e) => {
            log::error!("could not start server: {:?}", e);
            return;
        }
    };
    log::info!("server started!");

    let mut last_saved = Instant::now();

    loop {
        if let ServerPollResult::Input(inputs) = server.poll(&w, Frame(w.get_tick()), None) {
            for frame in inputs {
                assert_eq!(frame.frame.0, w.get_tick() + 1);
                let mut merged: WorldCommands = frame.inputs.into_iter().map(|x| x.inp).collect();
                // A peer cannot move this host's clock: calendar edits are
                // stripped from received frames before they are ticked.
                strip_peer_calendar_edits(&mut merged);
                w.tick(&mut sched, merged.as_ref());
            }
        }

        if last_saved.elapsed().as_secs() > opt.autosave {
            match w.save_snapshot_and_replay("world") {
                SaveOutcome::Saved => {}
                SaveOutcome::SavedDurabilityUncertain => {
                    log::error!(
                        "Autosave published but durability is uncertain after a directory sync failure; the new save is visible"
                    );
                    eprintln!("Autosave saved; durability uncertain");
                }
                SaveOutcome::PartiallySaved => {
                    log::error!(
                        "Autosave partially published: the replay sidecar was replaced but the snapshot was not"
                    );
                    eprintln!(
                        "Autosave partially saved; the replay sidecar changed without the snapshot"
                    );
                }
                SaveOutcome::Refused => {
                    log::error!("Autosave failed; the previous save is unchanged");
                    eprintln!("Autosave failed; the previous save is unchanged");
                }
            }
            last_saved = Instant::now();
        }

        std::thread::sleep(Duration::from_millis(1));
    }
}

/// Calendar edits are local-only: a peer-supplied `SetGameTime` must not
/// jump this host's clock, so received frames are stripped before ticking.
fn strip_peer_calendar_edits(commands: &mut WorldCommands) {
    commands.retain(|command| !matches!(command, WorldCommand::SetGameTime(_)));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two consecutive peer frames, applied exactly as the poll loop does:
    /// a calendar edit in the first frame must not jump the clock the
    /// second frame's index is checked against.
    #[test]
    fn peer_calendar_edits_do_not_jump_the_host_clock() {
        // Prototype loading resolves paths from the repository root, the
        // same contract every other crate's tests honour.
        std::env::set_current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/.."))
            .expect("could not set the working directory to the repository root");
        simulation::init::init();
        let mut world = Simulation::new_with_options(simulation::SimulationOptions {
            terrain_size: simulation::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: simulation::MapPreset::Flat,
            ..simulation::SimulationOptions::LEGACY
        });
        let mut schedule = Simulation::schedule();
        let start = world.get_tick();
        let jump =
            WorldCommand::SetGameTime(prototypes::GameTime::new(prototypes::Tick(start + 500)));
        let frames = vec![
            (Frame(start + 1), vec![WorldCommands::from(vec![jump])]),
            (Frame(start + 2), vec![WorldCommands::default()]),
        ];
        for (frame, commands) in frames {
            assert_eq!(frame.0, world.get_tick() + 1);
            let mut merged: WorldCommands = commands.into_iter().collect();
            strip_peer_calendar_edits(&mut merged);
            world.tick(&mut schedule, merged.as_ref());
        }
        assert_eq!(world.get_tick(), start + 2);
    }
}
