// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::ffi::OsStr;
use std::fs;
use std::io;
use std::os::fd::OwnedFd;
use std::path::{Component, Path, PathBuf};

use rustix::fs::{
    CWD, FileType, Mode, OFlags, RenameFlags, ResolveFlags, fcntl_getfl, fcntl_setfl, fstat,
    openat2, renameat_with,
};
use rustix::io::Errno;

pub mod open_flags {
    pub const READ: u32 = 1 << 0;
    pub const WRITE: u32 = 1 << 1;
    pub const CREATE: u32 = 1 << 2;
    pub const TRUNCATE: u32 = 1 << 3;
    pub const EXCLUSIVE: u32 = 1 << 4;
    pub const APPEND: u32 = 1 << 5;
    pub const DIRECTORY: u32 = 1 << 6;
    pub const ALL: u32 = READ | WRITE | CREATE | TRUNCATE | EXCLUSIVE | APPEND | DIRECTORY;
}

// Kernel interfaces, devices and runtime state (e.g. other processes' sockets). Anything Blender
// legitimately needs from these is granted directly by the Landlock ruleset.
const DENIED_ROOTS: &[&str] = &["/proc", "/sys", "/dev", "/run", "/boot", "/root"];

// Writing is limited to file types Blender produces. This prevents a compromised Blender from
// writing scripts, shell configuration, desktop entries etc. that would be executed outside of
// the sandbox later on. `blend@` is the temporary file used for atomic saving.
const WRITABLE_EXTENSIONS: &[&str] = &[
    "blend", "blend1", "blend2", "blend3", "blend@", "png", "jpg", "jpeg", "exr", "hdr", "tif",
    "tiff", "webp", "bmp", "tga", "mp4", "mkv", "mov", "avi", "webm", "wav", "flac", "mp3", "ogg",
    "obj", "mtl", "fbx", "glb", "gltf", "stl", "ply", "abc", "usd", "usda", "usdc", "usdz", "svg",
];

fn errno_from_io(err: &io::Error) -> Errno {
    Errno::from_io_error(err).unwrap_or(Errno::IO)
}

fn is_hidden(name: &OsStr) -> bool {
    name.as_encoded_bytes().starts_with(b".")
}

/// Returns the canonical path that the policy is checked against. Symbolic links are resolved
/// (also in the last component), so a link to a forbidden file is checked as that file. For paths
/// that don't exist yet, only the parent directory is resolved.
///
/// The resolved path is opened with `RESOLVE_NO_SYMLINKS` afterwards, so a symbolic link that is
/// swapped in after the check makes the open fail instead of escaping the policy.
fn resolve(path: &Path) -> Result<PathBuf, Errno> {
    match fs::canonicalize(path) {
        Ok(resolved) => Ok(resolved),
        Err(err) if err.kind() == io::ErrorKind::NotFound => resolve_parent(path),
        Err(err) => Err(errno_from_io(&err)),
    }
}

fn resolve_parent(path: &Path) -> Result<PathBuf, Errno> {
    let (Some(parent), Some(name)) = (path.parent(), path.file_name()) else {
        return Err(Errno::INVAL);
    };
    let parent = fs::canonicalize(parent).map_err(|err| errno_from_io(&err))?;
    Ok(parent.join(name))
}

pub struct FilePolicy {
    home: PathBuf,
}

impl FilePolicy {
    pub fn new(home: &Path) -> io::Result<Self> {
        Ok(Self {
            home: fs::canonicalize(home)?,
        })
    }

    fn is_readable(path: &Path) -> bool {
        path.is_absolute()
            && !DENIED_ROOTS.iter().any(|root| path.starts_with(root))
            && !path.components().any(|component| match component {
                Component::Normal(name) => is_hidden(name),
                Component::ParentDir => true,
                Component::RootDir | Component::CurDir | Component::Prefix(_) => false,
            })
    }

    fn is_writable(&self, path: &Path) -> bool {
        let has_writable_extension =
            path.extension()
                .and_then(OsStr::to_str)
                .is_some_and(|extension| {
                    WRITABLE_EXTENSIONS
                        .iter()
                        .any(|allowed| allowed.eq_ignore_ascii_case(extension))
                });
        Self::is_readable(path) && path.starts_with(&self.home) && has_writable_extension
    }

    pub fn open(&self, path: &Path, flags: u32) -> Result<OwnedFd, Errno> {
        if flags & !open_flags::ALL != 0 {
            return Err(Errno::INVAL);
        }
        let has = |flag: u32| flags & flag != 0;
        let is_directory = has(open_flags::DIRECTORY);
        let modifies = has(open_flags::WRITE)
            || has(open_flags::CREATE)
            || has(open_flags::TRUNCATE)
            || has(open_flags::APPEND);
        if is_directory && modifies {
            return Err(Errno::INVAL);
        }

        let mut oflags = match (has(open_flags::READ), has(open_flags::WRITE)) {
            (false, true) => OFlags::WRONLY,
            (true, true) => OFlags::RDWR,
            (true, false) => OFlags::RDONLY,
            (false, false) if is_directory => OFlags::RDONLY,
            (false, false) => return Err(Errno::INVAL),
        };
        oflags |= OFlags::CLOEXEC | OFlags::NOCTTY | OFlags::NONBLOCK;
        for (flag, oflag) in [
            (open_flags::CREATE, OFlags::CREATE),
            (open_flags::TRUNCATE, OFlags::TRUNC),
            (open_flags::EXCLUSIVE, OFlags::EXCL),
            (open_flags::APPEND, OFlags::APPEND),
            (open_flags::DIRECTORY, OFlags::DIRECTORY),
        ] {
            if has(flag) {
                oflags |= oflag;
            }
        }

        let resolved = resolve(path)?;
        let is_allowed = if modifies {
            self.is_writable(&resolved)
        } else {
            Self::is_readable(&resolved)
        };
        if !is_allowed {
            return Err(Errno::ACCESS);
        }

        let fd = openat2(
            CWD,
            &resolved,
            oflags,
            if has(open_flags::CREATE) {
                Mode::from_raw_mode(0o666)
            } else {
                Mode::empty()
            },
            ResolveFlags::NO_SYMLINKS | ResolveFlags::NO_MAGICLINKS,
        )?;
        let file_type = FileType::from_raw_mode(fstat(&fd)?.st_mode);
        let is_expected_type = if is_directory {
            file_type == FileType::Directory
        } else {
            file_type == FileType::RegularFile
        };
        if !is_expected_type {
            return Err(Errno::ACCESS);
        }
        fcntl_setfl(&fd, fcntl_getfl(&fd)?.difference(OFlags::NONBLOCK))?;
        Ok(fd)
    }

    /// Renames a file. Only the parent directories are resolved because rename operates on the
    /// directory entries themselves and never follows a symbolic link in the last component.
    pub fn rename(&self, from: &Path, to: &Path, overwrite: bool) -> Result<(), Errno> {
        let from = resolve_parent(from)?;
        let to = resolve_parent(to)?;
        if !self.is_writable(&from) || !self.is_writable(&to) {
            return Err(Errno::ACCESS);
        }
        let open_parent = |path: &Path| -> Result<(OwnedFd, PathBuf), Errno> {
            let (Some(parent), Some(name)) = (path.parent(), path.file_name()) else {
                return Err(Errno::INVAL);
            };
            let parent_fd = openat2(
                CWD,
                parent,
                OFlags::PATH | OFlags::DIRECTORY | OFlags::CLOEXEC,
                Mode::empty(),
                ResolveFlags::NO_SYMLINKS | ResolveFlags::NO_MAGICLINKS,
            )?;
            Ok((parent_fd, PathBuf::from(name)))
        };
        let (from_dir, from_name) = open_parent(&from)?;
        let (to_dir, to_name) = open_parent(&to)?;
        let flags = if overwrite {
            RenameFlags::empty()
        } else {
            RenameFlags::NOREPLACE
        };
        renameat_with(&from_dir, &from_name, &to_dir, &to_name, flags)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn policy() -> FilePolicy {
        FilePolicy {
            home: PathBuf::from("/home/user"),
        }
    }

    #[test]
    fn readable_paths() {
        assert!(FilePolicy::is_readable(Path::new(
            "/home/user/project/scene.blend"
        )));
        assert!(FilePolicy::is_readable(Path::new("/mnt/data/textures")));
        assert!(!FilePolicy::is_readable(Path::new(
            "/home/user/.ssh/id_ed25519"
        )));
        assert!(!FilePolicy::is_readable(Path::new(
            "/home/user/.config/autostart"
        )));
        assert!(!FilePolicy::is_readable(Path::new(
            "/home/user/project/.git/config"
        )));
        assert!(!FilePolicy::is_readable(Path::new("/proc/self/environ")));
        assert!(!FilePolicy::is_readable(Path::new(
            "/home/user/../other/file"
        )));
        assert!(!FilePolicy::is_readable(Path::new("relative/scene.blend")));
    }

    #[test]
    fn writable_paths() {
        let policy = policy();
        assert!(policy.is_writable(Path::new("/home/user/project/scene.blend")));
        assert!(policy.is_writable(Path::new("/home/user/project/scene.blend@")));
        assert!(policy.is_writable(Path::new("/home/user/render/frame.PNG")));
        assert!(!policy.is_writable(Path::new("/home/user/.bashrc")));
        assert!(!policy.is_writable(Path::new("/home/user/bin/script.sh")));
        assert!(!policy.is_writable(Path::new("/home/user/project/addon.py")));
        assert!(!policy.is_writable(Path::new("/home/user/.local/bin/scene.blend")));
        assert!(!policy.is_writable(Path::new("/mnt/data/scene.blend")));
    }

    #[test]
    fn invalid_open_flags() {
        let policy = policy();
        let path = Path::new("/home/user/scene.blend");
        assert_eq!(policy.open(path, 1 << 31).err(), Some(Errno::INVAL));
        assert_eq!(policy.open(path, 0).err(), Some(Errno::INVAL));
        assert_eq!(
            policy
                .open(path, open_flags::DIRECTORY | open_flags::WRITE)
                .err(),
            Some(Errno::INVAL)
        );
    }
}
