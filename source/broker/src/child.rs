// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::io;
use std::os::fd::{AsRawFd, OwnedFd};
use std::os::unix::process::CommandExt;
use std::process::Command;

use ::landlock::RulesetCreated;
use seccompiler::BpfProgram;

use crate::landlock;

/// Environment variable that tells Blender which file descriptor is the broker socket.
pub const BROKER_FD_ENV: &str = "BLENDER_BROKER_FD";
const FIRST_NON_STDIO_FD: libc::c_uint = 3;

fn mark_close_on_exec(first: libc::c_uint, last: libc::c_uint) -> io::Result<()> {
    if first > last {
        return Ok(());
    }
    // SAFETY: Only marks file descriptors as close-on-exec, it does not close them.
    let result = unsafe {
        libc::syscall(
            libc::SYS_close_range,
            first,
            last,
            libc::CLOSE_RANGE_CLOEXEC,
        )
    };
    if result == -1 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Ensures Blender only inherits stdio and the broker socket. Other file descriptors of the broker
/// (e.g. the Landlock ruleset) are closed on exec. They are only marked here instead of closed
/// directly, because the Rust standard library still uses a pipe to report exec errors.
fn inherit_only_broker_socket(socket: &OwnedFd) -> io::Result<()> {
    let fd = libc::c_uint::try_from(socket.as_raw_fd())
        .map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    if let Some(before) = fd.checked_sub(1) {
        mark_close_on_exec(FIRST_NON_STDIO_FD, before)?;
    }
    if let Some(after) = fd.checked_add(1) {
        mark_close_on_exec(after, libc::c_uint::MAX)?;
    }
    // SAFETY: Only clears the flags of a file descriptor owned by this process.
    let result = unsafe { libc::fcntl(socket.as_raw_fd(), libc::F_SETFD, 0) };
    if result == -1 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

fn apply_seccomp_filters(filters: &[BpfProgram]) -> io::Result<()> {
    for filter in filters {
        seccompiler::apply_filter(filter)
            .map_err(|_| io::Error::from(io::ErrorKind::PermissionDenied))?;
    }
    Ok(())
}

/// Runs in the forked child between fork and exec, so it must only do syscalls without allocating.
/// Landlock is applied before seccomp, so that the seccomp filters can't interfere with the
/// Landlock syscalls. Both are inherited by Blender and all processes it starts.
fn setup_child(
    blender_socket: &OwnedFd,
    ruleset: &mut Option<RulesetCreated>,
    filters: &[BpfProgram],
) -> io::Result<()> {
    inherit_only_broker_socket(blender_socket)?;
    landlock::restrict_self(ruleset)?;
    apply_seccomp_filters(filters)
}

pub fn sandbox_command(
    command: &mut Command,
    blender_socket: OwnedFd,
    ruleset: RulesetCreated,
    filters: Vec<BpfProgram>,
) {
    command.env(BROKER_FD_ENV, blender_socket.as_raw_fd().to_string());
    let mut ruleset = Some(ruleset);
    // SAFETY: The broker is single-threaded when spawning Blender and `setup_child` only does
    // syscalls without allocating, so it is safe to run between fork and exec.
    unsafe {
        command.pre_exec(move || setup_child(&blender_socket, &mut ruleset, &filters));
    }
}
