/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bli
 *
 * Client for `blender-broker` (see `source/broker`). When Blender is started by the broker, it
 * runs in a sandbox without network access and with limited file system access. Operations that
 * the sandbox denies can be requested from the broker, which decides based on its own policy and
 * returns e.g. an already opened file.
 *
 * Call sites first try the regular operation and only ask the broker when it was denied:
 *
 * \code{.cc}
 * int fd = open(filepath, oflag, pmode);
 * if (fd == -1 && broker::is_access_denied(errno)) {
 *   fd = broker::open(filepath, oflag, pmode);
 * }
 * \endcode
 *
 * Most code should use the `BLI_fileops.hh` functions which already do this. Only code that calls
 * the system functions directly (or passes paths to libraries that open files themselves) has to
 * be updated.
 */

#pragma once

#include <cstdio>

#ifndef _WIN32
#  include <dirent.h>
#endif

namespace blender::broker {

/** True if the error is a permission error and Blender runs under the broker. */
bool is_access_denied(int error);

/**
 * Like `open`. Only the access mode and `O_CREAT`, `O_TRUNC`, `O_EXCL`, `O_APPEND` and
 * `O_DIRECTORY` are passed to the broker. The returned file descriptor is always close-on-exec and
 * new files are created with the default permissions.
 */
int open(const char *filepath, int oflag, int pmode);

/** Like `fopen`, see #open. */
FILE *fopen(const char *filepath, const char *mode);

/** Like `rename`, but only replaces an existing destination if `overwrite` is true. */
int rename(const char *from, const char *to, bool overwrite);

#ifndef _WIN32
/** Like `opendir`, see #open. */
DIR *opendir(const char *dirpath);
#endif

}  // namespace blender::broker
