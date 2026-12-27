//! Host memory instrumentation for large scale benchmarks.
//!
//! The watchdog is armed only by the benchmark CLI. It checks both the process
//! RSS and host availability so an oversized fixture stops before it can exhaust
//! the shared machine. Pure checks are kept separate for small unit tests.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Once;
use std::time::Duration;

const GIB: f64 = (1u64 << 30) as f64;
/// Leave enough memory for other runs on a shared host.
pub const HOST_MIN_AVAILABLE_BYTES: u64 = 2 << 30;
const POLL_INTERVAL: Duration = Duration::from_millis(20);
/// Exit status used when the watchdog stops a run.
pub const GUARD_EXIT_CODE: i32 = 3;

static LIMIT_BYTES: AtomicU64 = AtomicU64::new(0);
static WATCHDOG: Once = Once::new();

fn status_kib(text: &str, key: &str) -> Option<u64> {
    let rest = text.lines().find_map(|line| line.strip_prefix(key))?;
    rest.strip_prefix(':')?
        .split_whitespace()
        .next()?
        .parse::<u64>()
        .ok()
        .map(|kib| kib << 10)
}

fn proc_status(key: &str) -> Option<u64> {
    status_kib(&std::fs::read_to_string("/proc/self/status").ok()?, key)
}

/// Current resident set size in bytes (Linux only).
pub fn rss_bytes() -> Option<u64> {
    proc_status("VmRSS")
}

/// High-water resident set size in bytes (Linux only).
pub fn rss_peak_bytes() -> Option<u64> {
    proc_status("VmHWM")
}

fn available_bytes() -> Option<u64> {
    status_kib(
        &std::fs::read_to_string("/proc/meminfo").ok()?,
        "MemAvailable",
    )
}

/// Memory limit of the surrounding container (cgroup v2). `/proc/meminfo`
/// shows the host and does not know about it.
fn container_limit_bytes() -> Option<u64> {
    std::fs::read_to_string("/sys/fs/cgroup/memory.max")
        .ok()?
        .trim()
        .parse()
        .ok()
}

/// A guard at or above the container limit would never trip: the kernel kills
/// the run first.
fn check_container_limit(limit: u64, container: Option<u64>) -> Result<(), String> {
    match container.filter(|&container| limit >= container) {
        Some(container) => Err(format!(
            "--rss-limit-gib {:.2} must be below the container's memory limit of {:.2} GiB",
            limit as f64 / GIB,
            container as f64 / GIB
        )),
        None => Ok(()),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Breach {
    Rss { rss: u64, limit: u64 },
    Host { available: u64, minimum: u64 },
}

impl std::fmt::Display for Breach {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::Rss { rss, limit } => write!(
                f,
                "RSS {:.2} GiB exceeds --rss-limit-gib {:.2}",
                rss as f64 / GIB,
                limit as f64 / GIB
            ),
            Self::Host { available, minimum } => write!(
                f,
                "host has {:.2} GiB available, below the {:.2} GiB floor",
                available as f64 / GIB,
                minimum as f64 / GIB
            ),
        }
    }
}

/// Decide whether a run must stop. Unknown readings never trip the guard.
pub fn breach(limit: u64, rss: Option<u64>, available: Option<u64>) -> Option<Breach> {
    if let Some(rss) = rss.filter(|&rss| rss > limit) {
        return Some(Breach::Rss { rss, limit });
    }
    available
        .filter(|&available| available < HOST_MIN_AVAILABLE_BYTES)
        .map(|available| Breach::Host {
            available,
            minimum: HOST_MIN_AVAILABLE_BYTES,
        })
}

/// Arm the process-wide watchdog. Call before creating a simulation.
pub fn arm_guard(limit_gib: f64) -> Result<(), String> {
    if !limit_gib.is_finite() || limit_gib <= 0.0 {
        return Err("--rss-limit-gib requires a positive number".into());
    }
    let bytes = (limit_gib * GIB) as u64;
    if bytes == 0 {
        return Err("--rss-limit-gib requires a positive number".into());
    }
    check_container_limit(bytes, container_limit_bytes())?;
    LIMIT_BYTES.store(bytes, Relaxed);
    WATCHDOG.call_once(|| {
        std::thread::Builder::new()
            .name("rss-guard".into())
            .spawn(|| loop {
                std::thread::sleep(POLL_INTERVAL);
                if let Some(breach) =
                    breach(LIMIT_BYTES.load(Relaxed), rss_bytes(), available_bytes())
                {
                    eprintln!("rss-guard: {breach}; stopping before the host runs out of memory");
                    std::process::exit(GUARD_EXIT_CODE);
                }
            })
            .expect("could not start the RSS guard");
    });
    Ok(())
}

pub fn guard_limit_gib() -> Option<f64> {
    match LIMIT_BYTES.load(Relaxed) {
        0 => None,
        bytes => Some(bytes as f64 / GIB),
    }
}

/// Check synchronously before a large allocation. The watchdog covers the
/// allocation itself; this check gives callers a useful error instead of an exit.
pub fn check_guard() -> Result<(), String> {
    let limit = LIMIT_BYTES.load(Relaxed);
    if limit == 0 {
        return Ok(());
    }
    match breach(limit, rss_bytes(), available_bytes()) {
        Some(breach) => Err(breach.to_string()),
        None => Ok(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scale_baseline_status_fields_are_bytes() {
        let status = "Name:\tscenarios\nVmHWM:\t  2048 kB\nVmRSS:\t  1024 kB\n";
        assert_eq!(status_kib(status, "VmRSS"), Some(1 << 20));
        assert_eq!(status_kib(status, "VmHWM"), Some(2 << 20));
        assert_eq!(status_kib(status, "VmSwap"), None);
        assert_eq!(status_kib("VmRSSAnon:\t5 kB\n", "VmRSS"), None);
    }

    #[test]
    fn scale_baseline_guard_checks_rss_and_host_floor() {
        let limit = 8 << 30;
        let plenty = Some(HOST_MIN_AVAILABLE_BYTES);
        assert_eq!(breach(limit, Some(limit), plenty), None);
        assert_eq!(
            breach(limit, Some(limit + 1), plenty),
            Some(Breach::Rss {
                rss: limit + 1,
                limit
            })
        );
        assert!(matches!(
            breach(limit, Some(1 << 30), Some(HOST_MIN_AVAILABLE_BYTES - 1)),
            Some(Breach::Host { .. })
        ));
        assert_eq!(breach(limit, None, None), None);
    }

    #[test]
    fn scale_baseline_guard_stays_below_the_container_limit() {
        let container = Some(16 << 30);
        assert!(check_container_limit(12 << 30, container).is_ok());
        assert!(check_container_limit(12 << 30, None).is_ok());
        for limit in [16 << 30, 100 << 30] {
            let error = check_container_limit(limit, container).unwrap_err();
            assert!(error.contains("16.00 GiB"), "{error}");
        }
    }

    #[test]
    fn scale_baseline_guard_rejects_unusable_limits() {
        for limit in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(arm_guard(limit).is_err(), "{limit}");
        }
    }
}
