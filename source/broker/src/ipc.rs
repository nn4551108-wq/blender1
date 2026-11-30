// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::ffi::OsStr;
use std::io::{IoSlice, IoSliceMut};
use std::mem::MaybeUninit;
use std::os::fd::{AsFd, OwnedFd};
use std::os::unix::ffi::OsStrExt;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use rustix::io::Errno;
use rustix::net::{
    RecvAncillaryBuffer, RecvAncillaryMessage, RecvFlags, ReturnFlags, SendAncillaryBuffer,
    SendAncillaryMessage, SendFlags, recvmsg, sendmsg,
};

use crate::file_service::FilePolicy;
use crate::http_service::HttpService;

// Wire format, which has to match `blenlib/intern/broker.cc` and the Python client in
// `bl_pkg/cli/blender_ext.py`.
//
// Every request is a single `SOCK_SEQPACKET` message: an operation byte followed by its payload.
// The message carries exactly one file descriptor: a socket on which the reply is sent.
// - `OP_OPEN`: flags (u32, see `file_service::open_flags`) followed by the path.
// - `OP_RENAME`: overwrite (u8), length of the source path (u32), source path, destination path.
// - `OP_HTTP_GET`: UTF-8 text, the URL followed by `\n`-separated `Name: value` header lines.
//
// The reply is an error code (i32, an `errno` value or 0 on success) and a value (i32, the HTTP
// status for `OP_HTTP_GET`), optionally with a file descriptor (opened file or response body).
// All integers are little endian.
const OP_OPEN: u8 = 1;
const OP_RENAME: u8 = 2;
const OP_HTTP_GET: u8 = 3;

const MAX_REQUEST_SIZE: usize = 8192;
const MAX_CONCURRENT_REQUESTS: usize = 32;

pub struct Services {
    pub files: FilePolicy,
    pub http: HttpService,
}

struct Reply {
    error: i32,
    value: i32,
    fd: Option<OwnedFd>,
}

impl Reply {
    fn from_result(result: Result<(i32, Option<OwnedFd>), Errno>) -> Self {
        match result {
            Ok((value, fd)) => Self {
                error: 0,
                value,
                fd,
            },
            Err(error) => Self {
                error: error.raw_os_error(),
                value: 0,
                fd: None,
            },
        }
    }
}

fn split_u32(bytes: &[u8]) -> Option<(u32, &[u8])> {
    let (value, rest) = bytes.split_first_chunk::<4>()?;
    Some((u32::from_le_bytes(*value), rest))
}

fn path_from_bytes(bytes: &[u8]) -> Result<&Path, Errno> {
    if bytes.is_empty() || bytes.contains(&0) {
        return Err(Errno::INVAL);
    }
    let path = Path::new(OsStr::from_bytes(bytes));
    if !path.is_absolute() {
        return Err(Errno::INVAL);
    }
    Ok(path)
}

fn handle_open(services: &Services, payload: &[u8]) -> Result<(i32, Option<OwnedFd>), Errno> {
    let (flags, path) = split_u32(payload).ok_or(Errno::INVAL)?;
    let fd = services.files.open(path_from_bytes(path)?, flags)?;
    Ok((0, Some(fd)))
}

fn handle_rename(services: &Services, payload: &[u8]) -> Result<(i32, Option<OwnedFd>), Errno> {
    let (&overwrite, payload) = payload.split_first().ok_or(Errno::INVAL)?;
    let (from_len, payload) = split_u32(payload).ok_or(Errno::INVAL)?;
    let from_len = usize::try_from(from_len).map_err(|_| Errno::INVAL)?;
    let (from, to) = payload.split_at_checked(from_len).ok_or(Errno::INVAL)?;
    services
        .files
        .rename(path_from_bytes(from)?, path_from_bytes(to)?, overwrite != 0)?;
    Ok((0, None))
}

fn handle_http_get(services: &Services, payload: &[u8]) -> Result<(i32, Option<OwnedFd>), Errno> {
    let text = str::from_utf8(payload).map_err(|_| Errno::INVAL)?;
    let mut lines = text.split('\n');
    let url = lines.next().ok_or(Errno::INVAL)?;
    let headers = lines
        .map(|line| line.split_once(": ").ok_or(Errno::INVAL))
        .collect::<Result<Vec<_>, Errno>>()?;
    let (status, body) = services.http.get(url, &headers)?;
    Ok((i32::from(status), Some(body)))
}

fn handle_request(services: &Services, request: &[u8]) -> Reply {
    let Some((&op, payload)) = request.split_first() else {
        return Reply::from_result(Err(Errno::INVAL));
    };
    Reply::from_result(match op {
        OP_OPEN => handle_open(services, payload),
        OP_RENAME => handle_rename(services, payload),
        OP_HTTP_GET => handle_http_get(services, payload),
        _ => Err(Errno::NOSYS),
    })
}

fn send_reply(socket: &OwnedFd, reply: &Reply) {
    let [e0, e1, e2, e3] = reply.error.to_le_bytes();
    let [v0, v1, v2, v3] = reply.value.to_le_bytes();
    let bytes = [e0, e1, e2, e3, v0, v1, v2, v3];
    let fds = reply.fd.as_ref().map(|fd| [fd.as_fd()]);
    let mut space = [MaybeUninit::uninit(); rustix::cmsg_space!(ScmRights(1))];
    let mut control = SendAncillaryBuffer::new(&mut space);
    if let Some(fds) = &fds {
        control.push(SendAncillaryMessage::ScmRights(fds));
    }
    // Failing to reply only affects the Blender thread that sent the request; it will see its reply
    // socket closed. The file descriptor is closed when the reply is dropped.
    let _ = sendmsg(
        socket,
        &[IoSlice::new(&bytes)],
        &mut control,
        SendFlags::NOSIGNAL,
    );
}

/// Handles requests until Blender closes its end of the socket. Every request is handled on its own
/// thread and answered on the reply socket it came with, so slow requests (e.g. downloads) don't
/// block others. The number of concurrent requests is limited to avoid unbounded thread creation.
pub fn serve(socket: &OwnedFd, services: &Arc<Services>) {
    let active_requests = Arc::new(AtomicUsize::new(0));
    loop {
        let mut request = [0_u8; MAX_REQUEST_SIZE];
        let mut space = [MaybeUninit::uninit(); rustix::cmsg_space!(ScmRights(1))];
        let mut control = RecvAncillaryBuffer::new(&mut space);
        let message = match recvmsg(
            socket,
            &mut [IoSliceMut::new(&mut request)],
            &mut control,
            RecvFlags::CMSG_CLOEXEC,
        ) {
            Ok(message) => message,
            Err(Errno::INTR) => continue,
            Err(_) => return,
        };
        let mut fds: Vec<OwnedFd> = control
            .drain()
            .filter_map(|message| match message {
                RecvAncillaryMessage::ScmRights(fds) => Some(fds),
                _ => None,
            })
            .flatten()
            .collect();
        if message.bytes == 0 && fds.is_empty() {
            return;
        }
        let is_truncated = message
            .flags
            .intersects(ReturnFlags::TRUNC | ReturnFlags::CTRUNC);
        let (Some(reply_socket), true, false) = (fds.pop(), fds.is_empty(), is_truncated) else {
            continue;
        };
        let Some(request) = request.get(..message.bytes).map(<[u8]>::to_vec) else {
            continue;
        };

        if active_requests.fetch_add(1, Ordering::AcqRel) >= MAX_CONCURRENT_REQUESTS {
            active_requests.fetch_sub(1, Ordering::AcqRel);
            send_reply(&reply_socket, &Reply::from_result(Err(Errno::AGAIN)));
            continue;
        }
        let services = Arc::clone(services);
        let thread_active_requests = Arc::clone(&active_requests);
        let spawned = thread::Builder::new()
            .name("broker-request".into())
            .spawn(move || {
                send_reply(&reply_socket, &handle_request(&services, &request));
                thread_active_requests.fetch_sub(1, Ordering::AcqRel);
            });
        if spawned.is_err() {
            active_requests.fetch_sub(1, Ordering::AcqRel);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_u32() {
        assert_eq!(split_u32(&[1, 0, 0, 0, 9]), Some((1, &[9_u8][..])));
        assert_eq!(split_u32(&[1, 0, 0]), None);
    }

    #[test]
    fn parse_path() {
        assert!(path_from_bytes(b"/home/user/scene.blend").is_ok());
        assert_eq!(path_from_bytes(b"").err(), Some(Errno::INVAL));
        assert_eq!(path_from_bytes(b"relative").err(), Some(Errno::INVAL));
        assert_eq!(path_from_bytes(b"/home/\0user").err(), Some(Errno::INVAL));
    }
}
