// SPDX-FileCopyrightText: 2026 Blender Authors
//
// SPDX-License-Identifier: GPL-2.0-or-later

use std::collections::BTreeMap;
use std::env;

use seccompiler::{
    BpfProgram, Error, SeccompAction, SeccompCmpArgLen, SeccompCmpOp, SeccompCondition,
    SeccompFilter, SeccompRule, TargetArch,
};

// Syscalls that Blender doesn't need but that are commonly used in kernel exploits or to escape a
// sandbox: creating namespaces, mounting, eBPF, io_uring, keyrings, debugging other processes and
// loading kernel modules. Blender is too large for an allowlist, so this is a denylist.
const DENIED_SYSCALLS: &[libc::c_long] = &[
    libc::SYS_unshare,
    libc::SYS_setns,
    libc::SYS_mount,
    libc::SYS_umount2,
    libc::SYS_pivot_root,
    libc::SYS_chroot,
    libc::SYS_move_mount,
    libc::SYS_open_tree,
    libc::SYS_fsopen,
    libc::SYS_fsconfig,
    libc::SYS_fsmount,
    libc::SYS_fspick,
    libc::SYS_mount_setattr,
    libc::SYS_bpf,
    libc::SYS_perf_event_open,
    libc::SYS_userfaultfd,
    libc::SYS_io_uring_setup,
    libc::SYS_io_uring_enter,
    libc::SYS_io_uring_register,
    libc::SYS_keyctl,
    libc::SYS_add_key,
    libc::SYS_request_key,
    libc::SYS_ptrace,
    libc::SYS_process_vm_readv,
    libc::SYS_process_vm_writev,
    libc::SYS_kexec_load,
    libc::SYS_kexec_file_load,
    libc::SYS_init_module,
    libc::SYS_finit_module,
    libc::SYS_delete_module,
    libc::SYS_open_by_handle_at,
    libc::SYS_acct,
    libc::SYS_swapon,
    libc::SYS_swapoff,
    libc::SYS_reboot,
    libc::SYS_quotactl,
];

const CLONE_NAMESPACE_FLAGS: &[libc::c_int] = &[
    libc::CLONE_NEWNS,
    libc::CLONE_NEWCGROUP,
    libc::CLONE_NEWUTS,
    libc::CLONE_NEWIPC,
    libc::CLONE_NEWUSER,
    libc::CLONE_NEWPID,
    libc::CLONE_NEWNET,
];

const DENIED_IOCTLS: &[libc::Ioctl] = &[libc::TIOCSTI, libc::TIOCLINUX];

fn errno_action(errno: libc::c_int) -> SeccompAction {
    SeccompAction::Errno(u32::try_from(errno).unwrap_or(0))
}

fn arg_condition(
    arg_index: u8,
    operator: SeccompCmpOp,
    value: u64,
) -> Result<SeccompCondition, Error> {
    Ok(SeccompCondition::new(
        arg_index,
        SeccompCmpArgLen::Qword,
        operator,
        value,
    )?)
}

fn unsigned_flag(flag: libc::c_int) -> u64 {
    u64::try_from(flag).unwrap_or(u64::MAX)
}

fn denied_syscalls_filter(arch: TargetArch) -> Result<BpfProgram, Error> {
    let mut rules: BTreeMap<i64, Vec<SeccompRule>> = DENIED_SYSCALLS
        .iter()
        .map(|&syscall| (syscall, Vec::new()))
        .collect();

    let not_unix_domain = || -> Result<Vec<SeccompRule>, Error> {
        Ok(vec![SeccompRule::new(vec![arg_condition(
            0,
            SeccompCmpOp::Ne,
            unsigned_flag(libc::AF_UNIX),
        )?])?])
    };
    rules.insert(libc::SYS_socket, not_unix_domain()?);
    rules.insert(libc::SYS_socketpair, not_unix_domain()?);

    let clone_rules = CLONE_NAMESPACE_FLAGS
        .iter()
        .map(|&flag| {
            let flag = unsigned_flag(flag);
            Ok(SeccompRule::new(vec![arg_condition(
                0,
                SeccompCmpOp::MaskedEq(flag),
                flag,
            )?])?)
        })
        .collect::<Result<Vec<_>, Error>>()?;
    rules.insert(libc::SYS_clone, clone_rules);

    let ioctl_rules = DENIED_IOCTLS
        .iter()
        .map(|&request| {
            Ok(SeccompRule::new(vec![SeccompCondition::new(
                1,
                SeccompCmpArgLen::Dword,
                SeccompCmpOp::Eq,
                request,
            )?])?)
        })
        .collect::<Result<Vec<_>, Error>>()?;
    rules.insert(libc::SYS_ioctl, ioctl_rules);

    SeccompFilter::new(rules, SeccompAction::Allow, errno_action(libc::EPERM), arch)?
        .try_into()
        .map_err(Error::Backend)
}

/// `clone3` passes its flags in a struct that seccomp can't inspect, so namespace creation couldn't
/// be filtered. Reporting it as unsupported makes libc fall back to `clone`, which is filtered.
fn clone3_filter(arch: TargetArch) -> Result<BpfProgram, Error> {
    SeccompFilter::new(
        BTreeMap::from([(libc::SYS_clone3, Vec::new())]),
        SeccompAction::Allow,
        errno_action(libc::ENOSYS),
        arch,
    )?
    .try_into()
    .map_err(Error::Backend)
}

/// On x86-64, the x32 ABI reaches the same syscalls with the `0x4000_0000` bit set, which would
/// bypass the number-based filters above on kernels that support x32. `seccompiler` doesn't handle
/// this, so all x32 syscalls are rejected with a small handwritten filter.
#[cfg(target_arch = "x86_64")]
fn x32_filter() -> BpfProgram {
    use seccompiler::sock_filter;

    const X32_SYSCALL_BIT: u32 = 0x4000_0000;
    let errno_enosys =
        libc::SECCOMP_RET_ERRNO | u32::try_from(libc::ENOSYS).unwrap_or(0) & libc::SECCOMP_RET_DATA;
    let code = |code: u32| u16::try_from(code).unwrap_or(0);
    vec![
        sock_filter {
            code: code(libc::BPF_LD | libc::BPF_W | libc::BPF_ABS),
            jt: 0,
            jf: 0,
            k: 0,
        },
        sock_filter {
            code: code(libc::BPF_JMP | libc::BPF_JGE | libc::BPF_K),
            jt: 0,
            jf: 1,
            k: X32_SYSCALL_BIT,
        },
        sock_filter {
            code: code(libc::BPF_RET | libc::BPF_K),
            jt: 0,
            jf: 0,
            k: errno_enosys,
        },
        sock_filter {
            code: code(libc::BPF_RET | libc::BPF_K),
            jt: 0,
            jf: 0,
            k: libc::SECCOMP_RET_ALLOW,
        },
    ]
}

pub fn create_filters() -> Result<Vec<BpfProgram>, Error> {
    let arch = TargetArch::try_from(env::consts::ARCH)?;
    let mut filters = vec![denied_syscalls_filter(arch)?, clone3_filter(arch)?];
    #[cfg(target_arch = "x86_64")]
    filters.push(x32_filter());
    Ok(filters)
}
