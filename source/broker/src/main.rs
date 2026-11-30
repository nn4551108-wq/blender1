// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::env;
use std::io;
use std::os::unix::process::ExitStatusExt;
use std::path::PathBuf;
use std::process::{Command, ExitStatus};

#[expect(unsafe_code)]
mod signals {
    use std::ffi::c_int;
    use std::io;

    const SIGINT: c_int = 2;
    const SIG_ERR: usize = usize::MAX;

    unsafe extern "C" {
        fn signal(signum: c_int, handler: extern "C" fn(c_int)) -> usize;
    }

    extern "C" fn noop_signal_handler(_signum: c_int) {}

    pub fn ignore_sigint_in_broker_only() -> io::Result<()> {
        // SAFETY: Matches the glibc declaration and the handler does nothing, so it is
        // async-signal-safe.
        let previous_handler = unsafe { signal(SIGINT, noop_signal_handler) };
        if previous_handler == SIG_ERR {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }
}

fn blender_executable_path() -> io::Result<PathBuf> {
    let broker_path = env::current_exe()?;
    let Some(broker_dir) = broker_path.parent() else {
        return Err(io::Error::other(
            "broker executable has no parent directory",
        ));
    };
    Ok(broker_dir.join("blender"))
}

fn exit_code_from_status(status: ExitStatus) -> i32 {
    if let Some(code) = status.code() {
        return code;
    }
    if let Some(signal) = status.signal() {
        return signal.checked_add(128).unwrap_or(1);
    }
    1
}

fn main() {
    let blender_path = match blender_executable_path() {
        Ok(path) => path,
        Err(err) => {
            eprintln!("blender-broker: could not locate Blender executable: {err}");
            std::process::exit(1);
        }
    };

    // Ignore the signal so that Blender exits first. Once Blender exited, the broker will
    // exit automatically.
    if let Err(err) = signals::ignore_sigint_in_broker_only() {
        eprintln!("blender-broker: failed to install SIGINT handler: {err}");
        std::process::exit(1);
    }

    let status = match Command::new(&blender_path)
        .args(env::args_os().skip(1))
        .status()
    {
        Ok(status) => status,
        Err(err) => {
            eprintln!(
                "blender-broker: failed to start \"{}\": {err}",
                blender_path.display()
            );
            std::process::exit(1);
        }
    };

    std::process::exit(exit_code_from_status(status));
}
