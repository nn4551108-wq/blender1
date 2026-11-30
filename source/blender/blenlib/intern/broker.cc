/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bli
 */

#include <cerrno>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>

#ifdef __linux__
#  include <sys/socket.h>
#  include <unistd.h>
#endif

#include "BLI_broker.hh"
#include "BLI_span.hh"
#include "BLI_string_ref.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

namespace blender::broker {

#ifdef __linux__

/* Wire format constants, must match `source/broker/src/ipc.rs` and `file_service.rs`. */
enum class Op : uint8_t {
  Open = 1,
  Rename = 2,
};

namespace open_flags {
constexpr uint32_t Read = 1 << 0;
constexpr uint32_t Write = 1 << 1;
constexpr uint32_t Create = 1 << 2;
constexpr uint32_t Truncate = 1 << 3;
constexpr uint32_t Exclusive = 1 << 4;
constexpr uint32_t Append = 1 << 5;
constexpr uint32_t Directory = 1 << 6;
}  // namespace open_flags

struct Reply {
  int error = 0;
  int value = 0;
  int fd = -1;
};

static int get_broker_fd()
{
  static const int broker_fd = []() {
    const char *value = getenv("BLENDER_BROKER_FD");
    if (value == nullptr) {
      return -1;
    }
    char *end;
    const long fd = strtol(value, &end, 10);
    if (end == value || *end != '\0' || fd < 0 || fd > INT_MAX) {
      return -1;
    }
    /* Child processes only get access to the broker when passed explicitly. */
    fcntl(int(fd), F_SETFD, FD_CLOEXEC);
    return int(fd);
  }();
  return broker_fd;
}

bool is_access_denied(const int error)
{
  return ELEM(error, EACCES, EPERM) && get_broker_fd() != -1;
}

static void append_u32(Vector<uint8_t> &buffer, const uint32_t value)
{
  for (const int i : IndexRange(4)) {
    buffer.append(uint8_t(value >> (i * 8)));
  }
}

static void append_string(Vector<uint8_t> &buffer, const StringRef str)
{
  buffer.extend(Span(reinterpret_cast<const uint8_t *>(str.data()), str.size()));
}

static int32_t read_i32(const uint8_t *data)
{
  uint32_t value = 0;
  for (const int i : IndexRange(4)) {
    value |= uint32_t(data[i]) << (i * 8);
  }
  return int32_t(value);
}

static bool send_request_message(const int broker_fd, const Span<uint8_t> request, const int fd)
{
  iovec iov = {const_cast<uint8_t *>(request.data()), size_t(request.size())};
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
  msghdr message = {};
  message.msg_iov = &iov;
  message.msg_iovlen = 1;
  message.msg_control = control;
  message.msg_controllen = sizeof(control);
  cmsghdr *cmsg = CMSG_FIRSTHDR(&message);
  cmsg->cmsg_level = SOL_SOCKET;
  cmsg->cmsg_type = SCM_RIGHTS;
  cmsg->cmsg_len = CMSG_LEN(sizeof(int));
  memcpy(CMSG_DATA(cmsg), &fd, sizeof(int));

  ssize_t sent;
  do {
    sent = sendmsg(broker_fd, &message, MSG_NOSIGNAL);
  } while (sent == -1 && errno == EINTR);
  return sent == request.size();
}

static bool receive_reply_message(const int reply_fd, Reply &r_reply)
{
  uint8_t data[8];
  iovec iov = {data, sizeof(data)};
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))] = {};
  msghdr message = {};
  message.msg_iov = &iov;
  message.msg_iovlen = 1;
  message.msg_control = control;
  message.msg_controllen = sizeof(control);

  ssize_t received;
  do {
    received = recvmsg(reply_fd, &message, MSG_CMSG_CLOEXEC);
  } while (received == -1 && errno == EINTR);

  for (cmsghdr *cmsg = CMSG_FIRSTHDR(&message); cmsg; cmsg = CMSG_NXTHDR(&message, cmsg)) {
    if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS &&
        cmsg->cmsg_len == CMSG_LEN(sizeof(int)))
    {
      memcpy(&r_reply.fd, CMSG_DATA(cmsg), sizeof(int));
    }
  }
  if (received != sizeof(data) || (message.msg_flags & (MSG_TRUNC | MSG_CTRUNC))) {
    if (r_reply.fd != -1) {
      close(r_reply.fd);
      r_reply.fd = -1;
    }
    return false;
  }
  r_reply.error = read_i32(data);
  r_reply.value = read_i32(data + 4);
  return true;
}

/**
 * Every request gets its own reply socket that is sent along with the request. This way multiple
 * threads can use the broker at the same time without having to match replies to requests.
 */
static bool send_request(const Span<uint8_t> request, Reply &r_reply)
{
  const int broker_fd = get_broker_fd();
  if (broker_fd == -1) {
    return false;
  }
  int sockets[2];
  if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets) != 0) {
    return false;
  }
  const bool sent = send_request_message(broker_fd, request, sockets[1]);
  close(sockets[1]);
  const bool received = sent && receive_reply_message(sockets[0], r_reply);
  close(sockets[0]);
  return received;
}

/** Returns -1 and sets `errno` when the request failed. */
static int reply_to_result(const Reply &reply)
{
  if (reply.error != 0) {
    if (reply.fd != -1) {
      close(reply.fd);
    }
    errno = reply.error;
    return -1;
  }
  return reply.fd == -1 ? 0 : reply.fd;
}

int open(const char *filepath, const int oflag, const int /*pmode*/)
{
  uint32_t flags = 0;
  switch (oflag & O_ACCMODE) {
    case O_RDONLY:
      flags |= open_flags::Read;
      break;
    case O_WRONLY:
      flags |= open_flags::Write;
      break;
    case O_RDWR:
      flags |= open_flags::Read | open_flags::Write;
      break;
  }
  const std::pair<int, uint32_t> flag_map[] = {
      {O_CREAT, open_flags::Create},
      {O_TRUNC, open_flags::Truncate},
      {O_EXCL, open_flags::Exclusive},
      {O_APPEND, open_flags::Append},
      {O_DIRECTORY, open_flags::Directory},
  };
  for (const auto &[oflag_bit, flag] : flag_map) {
    if (oflag & oflag_bit) {
      flags |= flag;
    }
  }

  Vector<uint8_t> request;
  request.append(uint8_t(Op::Open));
  append_u32(request, flags);
  append_string(request, filepath);

  Reply reply;
  if (!send_request(request, reply)) {
    errno = EIO;
    return -1;
  }
  if (reply.error == 0 && reply.fd == -1) {
    errno = EIO;
    return -1;
  }
  return reply_to_result(reply);
}

FILE *fopen(const char *filepath, const char *mode)
{
  const StringRef mode_ref = mode;
  const bool update = mode_ref.find('+') != StringRef::not_found;
  int oflag;
  switch (mode_ref.is_empty() ? '\0' : mode_ref[0]) {
    case 'r':
      oflag = update ? O_RDWR : O_RDONLY;
      break;
    case 'w':
      oflag = (update ? O_RDWR : O_WRONLY) | O_CREAT | O_TRUNC;
      break;
    case 'a':
      oflag = (update ? O_RDWR : O_WRONLY) | O_CREAT | O_APPEND;
      break;
    default:
      errno = EINVAL;
      return nullptr;
  }
  if (mode_ref.find('x') != StringRef::not_found) {
    oflag |= O_EXCL;
  }

  const int fd = broker::open(filepath, oflag, 0666);
  if (fd == -1) {
    return nullptr;
  }
  FILE *file = fdopen(fd, mode);
  if (file == nullptr) {
    close(fd);
  }
  return file;
}

int rename(const char *from, const char *to, const bool overwrite)
{
  const StringRef from_ref = from;
  Vector<uint8_t> request;
  request.append(uint8_t(Op::Rename));
  request.append(overwrite ? 1 : 0);
  append_u32(request, uint32_t(from_ref.size()));
  append_string(request, from_ref);
  append_string(request, to);

  Reply reply;
  if (!send_request(request, reply)) {
    errno = EIO;
    return -1;
  }
  return reply_to_result(reply);
}

DIR *opendir(const char *dirpath)
{
  const int fd = broker::open(dirpath, O_RDONLY | O_DIRECTORY, 0);
  if (fd == -1) {
    return nullptr;
  }
  DIR *dir = fdopendir(fd);
  if (dir == nullptr) {
    close(fd);
  }
  return dir;
}

#else

bool is_access_denied(const int /*error*/)
{
  return false;
}

int open(const char * /*filepath*/, const int /*oflag*/, const int /*pmode*/)
{
  errno = ENOSYS;
  return -1;
}

FILE *fopen(const char * /*filepath*/, const char * /*mode*/)
{
  errno = ENOSYS;
  return nullptr;
}

int rename(const char * /*from*/, const char * /*to*/, const bool /*overwrite*/)
{
  errno = ENOSYS;
  return -1;
}

#  ifndef _WIN32
DIR *opendir(const char * /*dirpath*/)
{
  errno = ENOSYS;
  return nullptr;
}
#  endif

#endif

}  // namespace blender::broker
