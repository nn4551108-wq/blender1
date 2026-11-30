// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::env;
use std::fs::DirBuilder;
use std::io;
use std::os::unix::fs::DirBuilderExt;
use std::path::PathBuf;

pub struct SandboxPaths {
    pub install_dir: PathBuf,
    pub home: PathBuf,
    pub config_dir: PathBuf,
    pub cache_dir: PathBuf,
    pub blender_cache_dir: PathBuf,
    pub temp_dir: PathBuf,
    pub runtime_dir: Option<PathBuf>,
}

fn absolute_env_path(name: &str) -> Option<PathBuf> {
    let path = PathBuf::from(env::var_os(name)?);
    path.is_absolute().then_some(path)
}

impl SandboxPaths {
    pub fn new() -> io::Result<Self> {
        let broker_path = env::current_exe()?;
        let Some(install_dir) = broker_path.parent() else {
            return Err(io::Error::other(
                "broker executable has no parent directory",
            ));
        };
        let Some(home) = absolute_env_path("HOME") else {
            return Err(io::Error::other("HOME is not set to an absolute path"));
        };
        let config_dir = absolute_env_path("XDG_CONFIG_HOME")
            .unwrap_or_else(|| home.join(".config"))
            .join("blender");
        let cache_dir = absolute_env_path("XDG_CACHE_HOME").unwrap_or_else(|| home.join(".cache"));
        let blender_cache_dir = cache_dir.join("blender");
        let temp_dir = cache_dir.join("blender-broker").join("tmp");

        for dir in [&config_dir, &blender_cache_dir, &temp_dir] {
            DirBuilder::new().recursive(true).mode(0o700).create(dir)?;
        }

        Ok(Self {
            install_dir: install_dir.to_path_buf(),
            home,
            config_dir,
            cache_dir,
            blender_cache_dir,
            temp_dir,
            runtime_dir: absolute_env_path("XDG_RUNTIME_DIR"),
        })
    }
}
