// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::env;
use std::fs;
use std::io;
use std::path::PathBuf;

use landlock::{
    ABI, Access, AccessFs, AccessNet, BitFlags, CompatLevel, Compatible, RestrictSelfError,
    Ruleset, RulesetAttr, RulesetCreated, RulesetCreatedAttr, RulesetError, RulesetStatus, Scope,
    path_beneath_rules,
};

use crate::paths::SandboxPaths;

// Version 10 is the first one that can restrict UDP (version 4 only covers TCP) and connecting to
// UNIX sockets by path (version 9). Older kernels are rejected instead of running Blender with a
// weaker sandbox.
const ABI_VERSION: ABI = ABI::V10;

const SYSTEM_READ_PATHS: &[&str] = &[
    "/usr", "/lib", "/lib64", "/bin", "/sbin", "/etc", "/opt", "/proc", "/sys",
];

const DEVICE_PATHS: &[&str] = &[
    "/dev/null",
    "/dev/zero",
    "/dev/full",
    "/dev/random",
    "/dev/urandom",
    "/dev/dri",
];

const HOME_READ_PATHS: &[&str] = &[
    ".config/fontconfig",
    ".config/pulse/cookie",
    ".config/user-dirs.dirs",
    ".local/share/fonts",
    ".fonts",
    ".icons",
    ".local/share/icons",
    ".drirc",
];

const CACHE_WRITE_PATHS: &[&str] = &["mesa_shader_cache", "mesa_shader_cache_db", "fontconfig"];

fn existing(paths: impl IntoIterator<Item = PathBuf>) -> Vec<PathBuf> {
    paths.into_iter().filter(|path| path.exists()).collect()
}

fn nvidia_device_paths() -> Vec<PathBuf> {
    let Ok(entries) = fs::read_dir("/dev") else {
        return Vec::new();
    };
    entries
        .filter_map(Result::ok)
        .filter(|entry| entry.file_name().as_encoded_bytes().starts_with(b"nvidia"))
        .map(|entry| entry.path())
        .collect()
}

fn unix_socket_paths(paths: &SandboxPaths) -> Vec<PathBuf> {
    let mut sockets = vec![PathBuf::from("/tmp/.X11-unix")];
    if let Some(runtime_dir) = &paths.runtime_dir {
        let wayland_display = env::var_os("WAYLAND_DISPLAY").unwrap_or_else(|| "wayland-0".into());
        sockets.push(runtime_dir.join(wayland_display));
        sockets.push(runtime_dir.join("pipewire-0"));
        sockets.push(runtime_dir.join("pulse").join("native"));
    }
    existing(sockets)
}

fn runtime_read_paths(paths: &SandboxPaths) -> Vec<PathBuf> {
    let mut read_paths: Vec<PathBuf> = env::var_os("XAUTHORITY")
        .map(PathBuf::from)
        .into_iter()
        .collect();
    if let Some(runtime_dir) = &paths.runtime_dir {
        read_paths.push(runtime_dir.join("pulse"));
    }
    existing(read_paths)
}

pub fn create_ruleset(paths: &SandboxPaths) -> Result<RulesetCreated, RulesetError> {
    let read_access = AccessFs::from_read(ABI_VERSION);
    let write_access: BitFlags<AccessFs> = AccessFs::from_all(ABI_VERSION) & !AccessFs::ResolveUnix;

    let system_read = existing(SYSTEM_READ_PATHS.iter().map(PathBuf::from));
    let home_read = existing(HOME_READ_PATHS.iter().map(|path| paths.home.join(path)));
    let mut read_write = existing(DEVICE_PATHS.iter().map(PathBuf::from));
    read_write.extend(nvidia_device_paths());
    read_write.extend(existing(
        CACHE_WRITE_PATHS
            .iter()
            .map(|path| paths.cache_dir.join(path)),
    ));
    read_write.push(paths.config_dir.clone());
    read_write.push(paths.blender_cache_dir.clone());
    read_write.push(paths.temp_dir.clone());

    Ruleset::default()
        .set_compatibility(CompatLevel::HardRequirement)
        .handle_access(AccessFs::from_all(ABI_VERSION))?
        .handle_access(AccessNet::from_all(ABI_VERSION))?
        .scope(Scope::from_all(ABI_VERSION))?
        .create()?
        .add_rules(path_beneath_rules(system_read, read_access))?
        .add_rules(path_beneath_rules([&paths.install_dir], read_access))?
        .add_rules(path_beneath_rules(home_read, read_access))?
        .add_rules(path_beneath_rules(runtime_read_paths(paths), read_access))?
        .add_rules(path_beneath_rules(read_write, write_access))?
        .add_rules(path_beneath_rules(
            unix_socket_paths(paths),
            AccessFs::ResolveUnix,
        ))
}

/// Enforces the ruleset on the calling process. This is called in the forked child right before
/// Blender is executed, so it must not allocate.
pub fn restrict_self(ruleset: &mut Option<RulesetCreated>) -> io::Result<()> {
    let Some(ruleset) = ruleset.take() else {
        return Err(io::Error::from(io::ErrorKind::InvalidInput));
    };
    let status = match ruleset.restrict_self() {
        Ok(status) => status,
        Err(RulesetError::RestrictSelf(
            RestrictSelfError::SetNoNewPrivsCall { source, .. }
            | RestrictSelfError::RestrictSelfCall { source, .. },
        )) => return Err(source),
        Err(_) => return Err(io::Error::from(io::ErrorKind::Other)),
    };
    if status.ruleset != RulesetStatus::FullyEnforced || !status.no_new_privs {
        return Err(io::Error::from(io::ErrorKind::Unsupported));
    }
    Ok(())
}
