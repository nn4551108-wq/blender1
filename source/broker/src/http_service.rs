// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::fs::File;
use std::io::{self, Seek, SeekFrom};
use std::os::fd::OwnedFd;
use std::time::Duration;

use rustix::fs::{MemfdFlags, memfd_create};
use rustix::io::Errno;
use ureq::Agent;
use ureq::http::Uri;
use ureq::http::uri::{Authority, Scheme};

// Blender may only access this domain and its subdomains, using HTTPS on the default port.
// Redirects are followed by the broker and every target is checked again.
const ALLOWED_DOMAIN: &str = "blender.org";
const ALLOWED_HEADERS: &[&str] = &["accept", "user-agent"];
const MAX_REDIRECTS: usize = 5;
const MAX_BODY_SIZE: u64 = 1 << 30;
const TIMEOUT: Duration = Duration::from_secs(300);

fn is_allowed_authority(authority: &Authority) -> bool {
    let host = authority.host().to_ascii_lowercase();
    let is_allowed_host = host == ALLOWED_DOMAIN
        || host
            .strip_suffix(ALLOWED_DOMAIN)
            .is_some_and(|subdomain| subdomain.ends_with('.'));
    let has_user_info = authority.as_str().contains('@');
    is_allowed_host && !has_user_info && authority.port_u16().is_none_or(|port| port == 443)
}

fn is_allowed_uri(uri: &Uri) -> bool {
    uri.scheme() == Some(&Scheme::HTTPS) && uri.authority().is_some_and(is_allowed_authority)
}

fn redirect_target(current: &Uri, location: &str) -> Result<Uri, Errno> {
    let location: Uri = location.parse().map_err(|_| Errno::INVAL)?;
    if location.scheme().is_some() {
        return Ok(location);
    }
    let path = location.path();
    if location.authority().is_some() || !path.starts_with('/') || path.starts_with("//") {
        return Err(Errno::INVAL);
    }
    let mut parts = current.clone().into_parts();
    parts.path_and_query = location.into_parts().path_and_query;
    Uri::from_parts(parts).map_err(|_| Errno::INVAL)
}

fn errno_from_io(err: &io::Error) -> Errno {
    Errno::from_io_error(err).unwrap_or(Errno::IO)
}

pub struct HttpService {
    agent: Agent,
}

impl HttpService {
    pub fn new() -> Self {
        let config = Agent::config_builder()
            .https_only(true)
            .http_status_as_error(false)
            .max_redirects(0)
            .max_redirects_will_error(false)
            .proxy(None)
            .timeout_global(Some(TIMEOUT))
            .build();
        Self {
            agent: Agent::new_with_config(config),
        }
    }

    pub fn get(&self, url: &str, headers: &[(&str, &str)]) -> Result<(u16, OwnedFd), Errno> {
        let is_allowed_header = |name: &str| {
            ALLOWED_HEADERS
                .iter()
                .any(|allowed| allowed.eq_ignore_ascii_case(name))
        };
        if !headers.iter().all(|(name, _)| is_allowed_header(name)) {
            return Err(Errno::ACCESS);
        }

        let mut uri: Uri = url.parse().map_err(|_| Errno::INVAL)?;
        for _ in 0..=MAX_REDIRECTS {
            if !is_allowed_uri(&uri) {
                return Err(Errno::ACCESS);
            }
            let mut request = self.agent.get(uri.clone());
            for (name, value) in headers {
                request = request.header(*name, *value);
            }
            let mut response = request.call().map_err(|_| Errno::NETUNREACH)?;
            let status = response.status();

            if status.is_redirection() {
                let location = response
                    .headers()
                    .get("location")
                    .and_then(|value| value.to_str().ok())
                    .ok_or(Errno::INVAL)?;
                uri = redirect_target(&uri, location)?;
                continue;
            }

            let mut body = File::from(memfd_create("blender-broker-http", MemfdFlags::CLOEXEC)?);
            let mut reader = response
                .body_mut()
                .with_config()
                .limit(MAX_BODY_SIZE)
                .reader();
            io::copy(&mut reader, &mut body).map_err(|err| errno_from_io(&err))?;
            body.seek(SeekFrom::Start(0))
                .map_err(|err| errno_from_io(&err))?;
            return Ok((status.as_u16(), OwnedFd::from(body)));
        }
        Err(Errno::LOOP)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_allowed(url: &str) -> bool {
        url.parse::<Uri>().is_ok_and(|uri| is_allowed_uri(&uri))
    }

    fn redirect(current: &str, location: &str) -> Option<String> {
        let current = current.parse::<Uri>().ok()?;
        redirect_target(&current, location)
            .ok()
            .map(|uri| uri.to_string())
    }

    #[test]
    fn allowed_urls() {
        assert!(is_allowed("https://blender.org/"));
        assert!(is_allowed("https://extensions.blender.org/api/v1/"));
        assert!(is_allowed("https://EXTENSIONS.Blender.org/"));
        assert!(is_allowed("https://extensions.blender.org:443/"));
    }

    #[test]
    fn denied_urls() {
        assert!(!is_allowed("http://blender.org/"));
        assert!(!is_allowed("https://evilblender.org/"));
        assert!(!is_allowed("https://blender.org.evil.com/"));
        assert!(!is_allowed("https://blender.org./"));
        assert!(!is_allowed("https://blender.org:8443/"));
        assert!(!is_allowed("https://user@blender.org/"));
        assert!(!is_allowed("https://evil.com@blender.org/"));
        assert!(!is_allowed("https://1.2.3.4/"));
        assert!(!is_allowed("/relative/path"));
    }

    #[test]
    fn redirects() {
        assert_eq!(
            redirect("https://blender.org/a", "/b?c=d").as_deref(),
            Some("https://blender.org/b?c=d")
        );
        assert_eq!(
            redirect("https://blender.org/a", "https://evil.com/").as_deref(),
            Some("https://evil.com/")
        );
        assert_eq!(redirect("https://blender.org/a", "b"), None);
        assert_eq!(redirect("https://blender.org/a", "//evil.com/"), None);
    }
}
