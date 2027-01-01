// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//! Runs the child as if it were us: it gets our signals, and we end as it does.

use std::io;
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Child, Command, ExitStatus};

use rustix::process::{
    kill_process, prlimit, set_parent_process_death_signal, Pid, Resource, Rlimit, Signal,
};
use signal_hook::consts::SIGABRT;

pub struct Supervised {
    child: Child,
    stopping: bool,
}

#[derive(Debug, PartialEq, Eq)]
pub enum End {
    Exit(i32),
    Signal(i32),
    /// ekf_node aborts if stopped while it still waits for /clock (robot_localization startup
    /// race), so an abort during a requested stop is a clean exit.
    AbortedWhileStopping,
}

pub fn end(status: ExitStatus, stopping: bool) -> End {
    match (status.code(), status.signal()) {
        (_, Some(SIGABRT)) if stopping => End::AbortedWhileStopping,
        (_, Some(signal)) => End::Signal(signal),
        (code, None) => End::Exit(code.unwrap_or(1)),
    }
}

/// The child must not outlive a killed wrapper, nor inherit our descriptors.
fn prepare_child() -> io::Result<()> {
    set_parent_process_death_signal(Some(Signal::INT))?;
    mark_descriptors_close_on_exec()
}

fn mark_descriptors_close_on_exec() -> io::Result<()> {
    let flags = libc::CLOSE_RANGE_CLOEXEC as libc::c_int;
    // SAFETY: this closes nothing; it only sets a flag on whichever descriptors are open.
    match unsafe { libc::close_range(3, libc::c_uint::MAX, flags) } {
        0 => Ok(()),
        _ => Err(io::Error::last_os_error()),
    }
}

impl Supervised {
    pub fn spawn(executable: &str, arguments: &[String]) -> io::Result<Self> {
        let mut command = Command::new(executable);
        command.args(arguments);
        // SAFETY: prepare_child only makes system calls, as required between fork and exec.
        unsafe { command.pre_exec(prepare_child) };
        Ok(Self {
            child: command.spawn()?,
            stopping: false,
        })
    }

    pub fn is_stopping(&self) -> bool {
        self.stopping
    }

    /// None while it runs.
    pub fn status(&mut self) -> io::Result<Option<ExitStatus>> {
        self.child.try_wait()
    }

    pub fn forward(&mut self, signal: i32) {
        self.stopping = true;
        // A reaped child's pid may already belong to someone else.
        if !matches!(self.child.try_wait(), Ok(None)) {
            return;
        }
        let pid = i32::try_from(self.child.id()).ok().and_then(Pid::from_raw);
        let (Some(pid), Some(signal)) = (pid, Signal::from_named_raw(signal)) else {
            return;
        };
        let no_core = Rlimit {
            current: Some(0),
            maximum: Some(0),
        };
        if prlimit(Some(pid), Resource::Core, no_core).is_ok() {
            let _ = kill_process(pid, signal);
        }
    }
}

#[cfg(test)]
mod tests {
    use std::os::fd::AsRawFd;

    use super::*;
    use signal_hook::consts::SIGTERM;

    fn run(script: &str, stop: bool) -> End {
        let arguments = ["-c".into(), script.into()];
        let mut child = Supervised::spawn("/bin/sh", &arguments).unwrap();
        if stop {
            std::thread::sleep(std::time::Duration::from_millis(200));
            child.forward(SIGTERM);
        }
        let status = child.child.wait().unwrap();
        assert!(child.status().unwrap().is_some());
        end(status, child.is_stopping())
    }

    #[test]
    fn propagates_the_exit_and_absorbs_an_abort_on_stop() {
        assert_eq!(run("exit 0", false), End::Exit(0));
        assert_eq!(run("exit 9", false), End::Exit(9));
        assert_eq!(run("kill -TERM $$", false), End::Signal(SIGTERM));
        assert_eq!(run("kill -ABRT $$", false), End::Signal(SIGABRT));
        let wait = "while :; do sleep 0.01; done";
        assert_eq!(run(wait, true), End::Signal(SIGTERM));
        let abort = format!("trap 'kill -ABRT $$' TERM; {wait}");
        assert_eq!(run(&abort, true), End::AbortedWhileStopping);
        let graceful = format!("trap 'exit 3' TERM; {wait}");
        assert_eq!(run(&graceful, true), End::Exit(3));
    }

    #[test]
    fn a_stopped_child_cannot_dump_core_and_no_descriptor_leaks() {
        let script = "trap 'ulimit -c | grep -qx 0 && exit 5' TERM; while :; do sleep 0.01; done";
        assert_eq!(run(script, true), End::Exit(5));
        let file = std::fs::File::open("/dev/null").unwrap();
        rustix::io::fcntl_setfd(&file, rustix::io::FdFlags::empty()).unwrap();
        let script = format!("test ! -e /proc/$$/fd/{}", file.as_raw_fd());
        assert_eq!(run(&script, false), End::Exit(0));
    }
}
