//! A live simulated machine behind an opaque C handle.
//!
//! The struct is deliberately thin: construction policy (board lookup,
//! core selection, image load, reset) lives in
//! `vioarm_core::machine::Machine::for_name`, so the CLI and the
//! co-simulation path cannot diverge.

use std::collections::{HashMap, VecDeque};
use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::os::raw::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::time::{Duration, Instant};

use vioarm_core::board::BoardMemory;
use vioarm_core::machine::Machine;

use super::VioArmEventCallback;

/// How the last stepping call (`step_duration` / `run_quantum`) ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HaltOutcome {
    /// The full budget retired (or nothing was ever stepped).
    Completed,
    /// A host breakpoint fired before the step at `pc`.
    Breakpoint(u32),
    /// The core halted (fault, reset request, ... — detail in last error).
    Fault,
}

/// Optional env-var-driven timed & live interactive UART RX/TX console bridge
/// for SPICE co-simulation. Activated only when at least one of
/// `VIOARM_UART_RX_SCRIPT`, `VIOARM_UART_RX_FIFO`, `VIOARM_UART_RX_STDIN`,
/// `VIOARM_UART_TX_LOG`, or `VIOARM_UART_TX_ECHO` is set; zero overhead (`None`)
/// on all other runs.
pub struct UartConsoleBridge {
    channel: String,
    sim_time_s: f64,
    last_cycles: u64,
    byte_period_s: f64,
    next_rx_byte_s: f64,
    script: VecDeque<(f64, Vec<u8>)>,
    live_rx: Option<Receiver<u8>>,
    pending_rx: VecDeque<u8>,
    tx_log: Option<File>,
    tx_echo: bool,
    pace_ratio: Option<f64>,
    wall_start: Instant,
}

impl UartConsoleBridge {
    fn env_truthy(name: &str) -> bool {
        matches!(
            std::env::var(name).ok().as_deref(),
            Some("1" | "true" | "TRUE" | "yes" | "YES")
        )
    }

    /// Spawn a background daemon reader feeding bytes from a POSIX FIFO (opened
    /// `read+write` so writers can connect/disconnect repeatedly without EOF).
    fn spawn_fifo_reader(path: String) -> Option<Receiver<u8>> {
        let mut file = OpenOptions::new().read(true).write(true).open(&path).ok()?;
        let (tx, rx) = mpsc::channel();
        let _ = std::thread::Builder::new()
            .name("vioarm-uart-fifo".to_owned())
            .spawn(move || {
                let mut buf = [0u8; 64];
                loop {
                    match file.read(&mut buf) {
                        Ok(0) => std::thread::sleep(Duration::from_millis(5)),
                        Ok(n) => {
                            for &b in &buf[..n] {
                                if tx.send(b).is_err() {
                                    return;
                                }
                            }
                        }
                        Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
                        Err(_) => return,
                    }
                }
            });
        Some(rx)
    }

    /// Spawn a background daemon reader feeding bytes from process `stdin`.
    fn spawn_stdin_reader() -> Receiver<u8> {
        let (tx, rx) = mpsc::channel();
        let _ = std::thread::Builder::new()
            .name("vioarm-uart-stdin".to_owned())
            .spawn(move || {
                let mut stdin = std::io::stdin();
                let mut buf = [0u8; 64];
                loop {
                    match stdin.read(&mut buf) {
                        Ok(0) => return,
                        Ok(n) => {
                            for &b in &buf[..n] {
                                if tx.send(b).is_err() {
                                    return;
                                }
                            }
                        }
                        Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
                        Err(_) => return,
                    }
                }
            });
        rx
    }

    /// Construct from `VIOARM_UART_*` environment variables, or `None` if unset.
    #[must_use]
    pub fn from_env() -> Option<Self> {
        let rx_script = std::env::var("VIOARM_UART_RX_SCRIPT")
            .ok()
            .filter(|s| !s.is_empty());
        let rx_fifo = std::env::var("VIOARM_UART_RX_FIFO")
            .ok()
            .filter(|s| !s.is_empty());
        let rx_stdin = Self::env_truthy("VIOARM_UART_RX_STDIN");
        let tx_path = std::env::var("VIOARM_UART_TX_LOG")
            .ok()
            .filter(|s| !s.is_empty());
        let tx_echo = Self::env_truthy("VIOARM_UART_TX_ECHO");

        if rx_script.is_none() && rx_fifo.is_none() && !rx_stdin && tx_path.is_none() && !tx_echo {
            return None;
        }
        let channel = std::env::var("VIOARM_UART_CHANNEL")
            .ok()
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "usart1".to_owned());
        let byte_period_s = std::env::var("VIOARM_UART_BYTE_US")
            .ok()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v > 0.0)
            .map_or(100e-6, |us| us * 1e-6);
        let pace_ratio = std::env::var("VIOARM_UART_PACE_RATIO")
            .ok()
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v > 0.0);

        let entries = rx_script
            .and_then(|path| std::fs::read_to_string(&path).ok())
            .map_or_else(Vec::new, |text| Self::parse_script(&text));

        let live_rx = if let Some(fifo_path) = rx_fifo {
            Self::spawn_fifo_reader(fifo_path)
        } else if rx_stdin {
            Some(Self::spawn_stdin_reader())
        } else {
            None
        };

        let tx_log = tx_path.and_then(|path| {
            OpenOptions::new()
                .create(true)
                .write(true)
                .truncate(true)
                .open(path)
                .ok()
        });

        Some(Self {
            channel,
            sim_time_s: 0.0,
            last_cycles: 0,
            byte_period_s,
            next_rx_byte_s: 0.0,
            script: VecDeque::from(entries),
            live_rx,
            pending_rx: VecDeque::new(),
            tx_log,
            tx_echo,
            pace_ratio,
            wall_start: Instant::now(),
        })
    }

    /// Parse `<time_ms>: <command>` script lines (ignoring comments/blanks) sorted by time.
    #[must_use]
    pub fn parse_script(text: &str) -> Vec<(f64, Vec<u8>)> {
        let mut entries: Vec<(f64, Vec<u8>)> = Vec::new();
        for raw_line in text.lines() {
            let trimmed = raw_line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            if let Some((t_str, rest)) = raw_line.split_once(':') {
                if let Ok(t_ms) = t_str.trim().parse::<f64>() {
                    if t_ms.is_finite() && t_ms >= 0.0 {
                        let cmd = rest.strip_prefix(' ').unwrap_or(rest);
                        let mut bytes = cmd.as_bytes().to_vec();
                        bytes.push(b'\n');
                        entries.push((t_ms * 1e-3, bytes));
                    }
                }
            }
        }
        entries.sort_by(|a, b| a.0.total_cmp(&b.0));
        entries
    }

    /// Enqueue due script lines and any live bytes received from stdin/FIFO.
    fn enqueue_due(&mut self) {
        while let Some((t_s, _)) = self.script.front() {
            if self.sim_time_s >= *t_s {
                if let Some((_, bytes)) = self.script.pop_front() {
                    self.pending_rx.extend(bytes);
                }
            } else {
                break;
            }
        }
        if let Some(ref rx) = self.live_rx {
            while let Ok(b) = rx.try_recv() {
                self.pending_rx.push_back(b);
            }
        }
    }

    /// Whether there are queued RX bytes that need byte-paced sub-stepping.
    #[must_use]
    pub fn has_pending_rx(&mut self) -> bool {
        self.enqueue_due();
        !self.pending_rx.is_empty()
    }

    /// Cycles per UART byte at the current CPU clock.
    #[must_use]
    pub fn byte_period_cycles(&self, hz: u32) -> u64 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let c = (self.byte_period_s * f64::from(hz.max(1))) as u64;
        c.max(1)
    }

    /// Feed at most one due RX byte into the UART before a simulation step.
    pub fn pre_step(&mut self, machine: &mut Machine<BoardMemory>) {
        self.enqueue_due();
        if !self.pending_rx.is_empty() && self.sim_time_s >= self.next_rx_byte_s {
            if let Some(b) = self.pending_rx.pop_front() {
                let _ = machine.drive_device(&self.channel, &[b]);
                self.next_rx_byte_s = self.sim_time_s + self.byte_period_s;
            }
        }
    }

    /// Advance simulated time from actual retired MCU cycles, drain UART TX to
    /// log/stderr, and optionally pace simulation to wall-clock for interactive typing.
    pub fn post_step(&mut self, machine: &mut Machine<BoardMemory>, _dt_s: f64) {
        let now_cycles = machine.core.cyccnt;
        let hz = f64::from(machine.cpu_hz().max(1));
        if now_cycles >= self.last_cycles {
            self.sim_time_s += (now_cycles - self.last_cycles) as f64 / hz;
        }
        self.last_cycles = now_cycles;
        if self.tx_log.is_some() || self.tx_echo {
            let bytes = machine.drain_device(&self.channel);
            if !bytes.is_empty() {
                if let Some(ref mut file) = self.tx_log {
                    let _ = file.write_all(&bytes);
                    let _ = file.flush();
                }
                if self.tx_echo {
                    let mut err = std::io::stderr().lock();
                    let _ = err.write_all(&bytes);
                    let _ = err.flush();
                }
            }
        }
        if let Some(ratio) = self.pace_ratio {
            let target_s = self.sim_time_s * ratio;
            if target_s.is_finite() && target_s > 0.0 {
                let target = Duration::from_secs_f64(target_s);
                if let Some(ahead) = target.checked_sub(self.wall_start.elapsed()) {
                    if ahead >= Duration::from_millis(1) {
                        std::thread::sleep(ahead.min(Duration::from_millis(5)));
                    }
                }
            }
        }
    }
}

/// A live simulated machine behind an opaque C handle.
pub struct VioArmHandle {
    machine: Machine<BoardMemory>,
    /// Board short name (for `load`, which rebuilds on the same board).
    board: String,
    /// Last host-driven GPIO word per port (for `pin_set` read-modify-write:
    /// firmware cannot change host levels, only pin modes, so this cache is
    /// exact between steps).
    driven: [u32; 16],
    /// Host execution breakpoints (match `pc` before a step). Empty is the
    /// fast path: stepping calls run unmodified single-call quanta.
    breakpoints: Vec<u32>,
    /// Outcome of the last stepping call (for `halt_reason`).
    last_halt: HaltOutcome,
    /// Host event callback + context (E1.5; `None` disables).
    callback: (VioArmEventCallback, *mut c_void),
    /// Set while a host callback runs: reentrant entries fail closed.
    /// Atomic (not a plain `bool`): the flag is set before an opaque host
    /// call and read back through a fresh reference inside it, and a
    /// release build once deleted the plain store as dead and missed
    /// reentrant calls. Atomics are never reasoned away.
    in_callback: AtomicBool,
    /// Set while any entry runs on this handle: a second *concurrent*
    /// entry (a host race — sequential cross-thread handoffs, e.g. under
    /// an external mutex, never trip it) panics loudly instead of
    /// aliasing the machine. Always on: races are memory-unsafe, and one
    /// atomic swap per entry is unmeasurable next to a simulation step.
    busy: AtomicBool,
    /// Staged-but-undelivered channel bytes, by channel name: `drain`
    /// returns at most `cap` bytes per call (POSIX-read semantics) and
    /// parks the remainder here for the next drain, so a small buffer
    /// never loses stream data. Empty most of the time; hosts that
    /// drain till empty keep it empty.
    drain_stash: HashMap<String, Vec<u8>>,
    /// Optional env-var-driven UART console bridge for SPICE co-sim.
    uart_bridge: Option<UartConsoleBridge>,
}

impl VioArmHandle {
    /// Wrap a reset machine (see `Machine::for_name` for the policy).
    #[must_use]
    pub fn new(machine: Machine<BoardMemory>, board: String) -> Self {
        Self {
            machine,
            board,
            driven: [0; 16],
            breakpoints: Vec::new(),
            last_halt: HaltOutcome::Completed,
            callback: (None, std::ptr::null_mut()),
            in_callback: AtomicBool::new(false),
            busy: AtomicBool::new(false),
            drain_stash: HashMap::new(),
            uart_bridge: UartConsoleBridge::from_env(),
        }
    }

    /// The simulated machine (exclusive access — handles are single-threaded).
    pub fn machine_mut(&mut self) -> &mut Machine<BoardMemory> {
        &mut self.machine
    }

    /// The board short name (what `create` was given).
    #[must_use]
    pub fn board(&self) -> &str {
        &self.board
    }

    /// The cached host-driven word for `port`.
    #[must_use]
    pub fn driven(&self, port: usize) -> u32 {
        self.driven[port]
    }

    /// Store the host-driven word for `port` after driving it.
    pub fn set_driven(&mut self, port: usize, mask: u32) {
        self.driven[port] = mask;
    }

    /// Forget host-driven state (after `reset`/`load`: a fresh boot owns
    /// nothing until the host drives again).
    pub fn clear_driven(&mut self) {
        self.driven = [0; 16];
    }

    /// Breakpoint set (arbitrary length; scans are linear, so hosts should
    /// keep it short — a 256-entry cap keeps worst-case step cost bounded).
    pub fn breakpoints(&self) -> &[u32] {
        &self.breakpoints
    }

    /// Arm a breakpoint (`false` when already present or the cap is hit).
    pub fn break_add(&mut self, pc: u32) -> bool {
        if self.breakpoints.contains(&pc) || self.breakpoints.len() >= 256 {
            return false;
        }
        self.breakpoints.push(pc);
        true
    }

    /// Disarm a breakpoint (idempotent).
    pub fn break_remove(&mut self, pc: u32) {
        self.breakpoints.retain(|armed| *armed != pc);
    }

    /// Outcome of the last stepping call.
    #[must_use]
    pub fn last_halt(&self) -> HaltOutcome {
        self.last_halt
    }

    /// Record the outcome of a stepping call.
    pub fn set_last_halt(&mut self, outcome: HaltOutcome) {
        self.last_halt = outcome;
    }

    /// The host event callback + context.
    #[must_use]
    pub fn callback(&self) -> (VioArmEventCallback, *mut c_void) {
        self.callback
    }

    /// Install (`None` disables) the host event callback + context.
    pub fn set_callback(&mut self, callback: VioArmEventCallback, ctx: *mut c_void) {
        self.callback = (callback, ctx);
    }

    /// Whether a host callback is currently running (reentrancy guard).
    #[must_use]
    pub fn in_callback(&self) -> bool {
        self.in_callback.load(Ordering::SeqCst)
    }

    /// Take staged-but-undelivered channel bytes (see `drain_stash_back`).
    pub fn drain_take_stash(&mut self, channel: &str) -> Vec<u8> {
        self.drain_stash.remove(channel).unwrap_or_default()
    }

    /// Park undelivered channel bytes (served first by the next drain).
    pub fn drain_stash_back(&mut self, channel: String, bytes: Vec<u8>) {
        if !bytes.is_empty() {
            self.drain_stash.insert(channel, bytes);
        }
    }

    /// Clear stashed channel bytes and reset the UART console bridge on firmware reload.
    pub fn reset_io_state(&mut self) {
        self.drain_stash.clear();
        self.uart_bridge = UartConsoleBridge::from_env();
    }

    /// Mark callback entry/exit (always paired, never observed by hosts).
    pub fn set_in_callback(&self, active: bool) {
        self.in_callback.store(active, Ordering::SeqCst);
    }

    /// Try to claim the handle for one entry: `true` when free (now
    /// held until [`VioArmHandle::release_claim`]), `false` when another
    /// thread is already inside — the caller panics loudly instead of
    /// aliasing the machine. Interior mutability (`AtomicBool`) so the
    /// claim never borrows the handle it guards.
    pub fn try_claim(&self) -> bool {
        !self.busy.swap(true, std::sync::atomic::Ordering::SeqCst)
    }

    /// Release a [`VioArmHandle::try_claim`] (always paired, including on
    /// unwind — see `with_handle`, which releases before re-panicking).
    pub fn release_claim(&self) {
        self.busy.store(false, std::sync::atomic::Ordering::SeqCst);
    }

    /// Run pre-step timed UART RX injection if the console bridge is active.
    pub fn uart_bridge_pre_step(&mut self) {
        if let Some(mut bridge) = self.uart_bridge.take() {
            bridge.pre_step(&mut self.machine);
            self.uart_bridge = Some(bridge);
        }
    }

    /// Run post-step UART TX log drain if the console bridge is active.
    pub fn uart_bridge_post_step(&mut self, dt_s: f64) {
        if let Some(mut bridge) = self.uart_bridge.take() {
            bridge.post_step(&mut self.machine, dt_s);
            self.uart_bridge = Some(bridge);
        }
    }

    /// If the UART bridge has pending RX bytes, return the byte-pacing chunk size in cycles.
    pub fn uart_bridge_chunk_cycles(&mut self) -> Option<u64> {
        let hz = self.machine.cpu_hz();
        let bridge = self.uart_bridge.as_mut()?;
        if bridge.has_pending_rx() {
            Some(bridge.byte_period_cycles(hz))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod busy_tests {
    use super::VioArmHandle;
    use vioarm_core::board;
    use vioarm_core::machine::Machine;

    fn handle() -> VioArmHandle {
        let mem = board::virtual_board();
        VioArmHandle::new(Machine::new(mem), "virtual".to_owned())
    }

    #[test]
    fn claim_release_cycles_cleanly() {
        let harness = handle();
        assert!(harness.try_claim(), "free handle claims");
        assert!(!harness.try_claim(), "second claim refuses");
        harness.release_claim();
        assert!(harness.try_claim(), "release frees it again");
        harness.release_claim();
    }

    #[test]
    fn uart_bridge_script_parser_sorts_and_preserves_indent() {
        let script = "# comment\n\n20.5: sp = 1950.0\n5.0:     s = s + 1\n";
        let entries = super::UartConsoleBridge::parse_script(script);
        assert_eq!(entries.len(), 2);
        assert!((entries[0].0 - 0.005).abs() < 1e-9);
        assert_eq!(entries[0].1, b"    s = s + 1\n");
        assert!((entries[1].0 - 0.0205).abs() < 1e-9);
        assert_eq!(entries[1].1, b"sp = 1950.0\n");
    }
}
