// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::env;
use std::io;
use std::os::unix::process::ExitStatusExt;
use std::process::{Command, ExitStatus};
use std::sync::Arc;
use std::thread;

use rustix::net::{AddressFamily, SocketFlags, SocketType, socketpair};

#[expect(unsafe_code)]
mod child;
mod file_service;
mod http_service;
mod ipc;
mod landlock;
mod paths;
mod seccomp;

#[expect(unsafe_code)]
mod signals {
    use std::io;

    extern "C" fn noop_signal_handler(_signum: libc::c_int) {}

    #[expect(
        clippy::as_conversions,
        reason = "`sighandler_t` can only be created from a function pointer with `as`"
    )]
    pub fn ignore_sigint_in_broker_only() -> io::Result<()> {
        let handler: extern "C" fn(libc::c_int) = noop_signal_handler;
        // SAFETY: The handler does nothing, so it is async-signal-safe.
        let previous_handler = unsafe { libc::signal(libc::SIGINT, handler as libc::sighandler_t) };
        if previous_handler == libc::SIG_ERR {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }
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

fn context(message: &str) -> impl FnOnce(io::Error) -> io::Error {
    move |err| io::Error::new(err.kind(), format!("{message}: {err}"))
}

fn run() -> io::Result<ExitStatus> {
    let paths = paths::SandboxPaths::new().map_err(context("failed to prepare directories"))?;
    let blender_path = paths.install_dir.join("blender");

    // Ignore the signal so that Blender exits first. Once Blender exited, the broker will
    // exit automatically.
    signals::ignore_sigint_in_broker_only().map_err(context("failed to install SIGINT handler"))?;

    let services = Arc::new(ipc::Services {
        files: file_service::FilePolicy::new(&paths.home)
            .map_err(context("failed to create file policy"))?,
        http: http_service::HttpService::new(),
    });
    let ruleset = landlock::create_ruleset(&paths)
        .map_err(|err| io::Error::other(format!("failed to create Landlock ruleset: {err}")))?;
    let filters = seccomp::create_filters()
        .map_err(|err| io::Error::other(format!("failed to create seccomp filters: {err}")))?;
    let (broker_socket, blender_socket) = socketpair(
        AddressFamily::UNIX,
        SocketType::SEQPACKET,
        SocketFlags::CLOEXEC,
        None,
    )
    .map_err(|err| context("failed to create broker socket")(err.into()))?;

    let mut command = Command::new(&blender_path);
    command
        .args(env::args_os().skip(1))
        .env("TMPDIR", &paths.temp_dir);
    child::sandbox_command(&mut command, blender_socket, ruleset, filters);

    let mut blender = command.spawn().map_err(context(&format!(
        "failed to start \"{}\"",
        blender_path.display()
    )))?;
    // The command still owns Blender's end of the socket. Dropping it ensures the broker only holds
    // its own end. Threads must only be started after spawning, because the child setup between
    // fork and exec assumes a single-threaded parent.
    drop(command);

    thread::Builder::new()
        .name("broker".into())
        .spawn(move || ipc::serve(&broker_socket, &services))
        .map_err(context("failed to start broker thread"))?;

    blender.wait()
}

fn main() {
    match run() {
        Ok(status) => std::process::exit(exit_code_from_status(status)),
        Err(err) => {
            eprintln!("blender-broker: {err}");
            std::process::exit(1);
        }
    }
}
