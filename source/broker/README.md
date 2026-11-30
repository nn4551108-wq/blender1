# Blender Broker

`blender-broker` starts Blender in a sandbox and acts as the security boundary between Blender
and the rest of the system. It is Linux-only and enabled with `WITH_BLENDER_BROKER`.

## Architecture

```
blender-broker (unrestricted)                Blender (sandboxed)
  ipc::serve  <── SOCK_SEQPACKET socket ───   BLI_broker.hh / blender_ext.py
   ├─ file_service: policy + openat2            asks the broker when an operation
   └─ http_service: allowlist + rustls          is denied by the sandbox
```

Blender is started with:

- **seccomp** (`seccomp.rs`): no sockets except `AF_UNIX`, so there is no network stack at all.
  Also denies namespaces, mounting, eBPF, io_uring, ptrace and other common kernel attack surface.
- **Landlock** (`landlock.rs`): read-only access to system directories and the Blender
  installation, read-write access to Blender's config, cache and a private temp directory.
  UNIX sockets are limited to display and audio servers. TCP/UDP are denied as a second layer.
- **One inherited socket** (`child.rs`): `BLENDER_BROKER_FD` names the only extra file descriptor.

Everything else goes through the broker:

- **Files** (`file_service.rs`): user files outside of hidden directories can be read. Writing is
  limited to the home directory and file types Blender produces. The broker opens the file and
  passes the file descriptor to Blender.
- **Network** (`http_service.rs`): HTTPS GET requests to `blender.org` and its subdomains. The
  broker does TLS itself and passes the response body as a `memfd`.

## Updating Call Sites in Blender

Try the regular operation first and fall back to the broker when it is denied:

```cc
DIR *dir = opendir(dirpath);
if (dir == nullptr && broker::is_access_denied(errno)) {
  dir = broker::opendir(dirpath);
}
```

Code that uses `BLI_open`, `BLI_fopen`, `BLI_rename*` or `BLI_filelist_dir_contents` already
does this. Libraries that open files by path need a file opened by Blender instead (see
`imb_oiio_write`). Python code needs to talk to the broker itself (see `blender_ext.py`).

## Dependencies

Cargo downloads dependencies on demand. `Cargo.lock` pins the exact version and checksum of every
crate, and the build runs Cargo with `--locked`, so it fails instead of silently updating them.
After changing `Cargo.toml`, run `cargo update` and commit the updated `Cargo.lock`.
