"""Locks this process in, then runs a worker inside it. Started by sandbox.py, not by hand.

Uses Landlock (which files can be opened) and seccomp (which system calls exist), both part of
the Linux kernel and usable by any program on itself. Neither can be undone from inside.
"""
import ctypes
import json
import os
import resource
import runpy
import struct
import sys

LIBC = ctypes.CDLL(None, use_errno=True)
READ_FILE, READ_DIR, WRITE_FILE = 1 << 2, 1 << 3, 1 << 1
PR_SET_PDEATHSIG, PR_SET_NO_NEW_PRIVS = 1, 38

# System calls that are refused (x86-64 numbers), with the reason.
REFUSED = dict(
    network=dict(socket=41, socketpair=53),
    start_programs=dict(execve=59, execveat=322),
    escape_being_stopped=dict(setpgid=109, setsid=112),
    touch_other_processes=dict(
        kill=62, tkill=200, tgkill=234, rt_sigqueueinfo=129, rt_tgsigqueueinfo=297, pidfd_open=434,
        pidfd_send_signal=424, pidfd_getfd=438, ptrace=101, process_vm_readv=310, process_vm_writev=311,
        kcmp=312, process_madvise=440, process_mrelease=448, setpriority=141, ioprio_set=251,
        sched_setparam=142, sched_setscheduler=144, sched_setattr=314, sched_setaffinity=203,
        migrate_pages=256, move_pages=279),
    shared_memory_and_queues=dict(
        shmget=29, shmat=30, shmctl=31, semget=64, semop=65, semctl=66, semtimedop=220, msgget=68, msgsnd=69,
        msgrcv=70, msgctl=71, mq_open=240, mq_unlink=241),
    change_files_landlock_does_not_cover=dict(
        truncate=76, chmod=90, fchmod=91, fchmodat=268, fchmodat2=452, chown=92, fchown=93, lchown=94,
        fchownat=260, utime=132, utimes=235, futimesat=261, utimensat=280, setxattr=188, lsetxattr=189,
        fsetxattr=190, removexattr=197, lremovexattr=198, fremovexattr=199, setxattrat=463, removexattrat=466,
        inotify_add_watch=254, fanotify_init=300),
    rarely_used_kernel_parts=dict(
        syslog=103, personality=135, pivot_root=155, chroot=161, acct=163, mount=165, umount2=166, swapon=167,
        swapoff=168, reboot=169, init_module=175, delete_module=176, quotactl=179, add_key=248,
        request_key=249, keyctl=250, unshare=272, vmsplice=278, perf_event_open=298, name_to_handle_at=303,
        open_by_handle_at=304, setns=308, finit_module=313, kexec_load=246, kexec_file_load=320, bpf=321,
        userfaultfd=323, io_uring_setup=425, io_uring_enter=426, io_uring_register=427, open_tree=428,
        move_mount=429, fsopen=430, fsconfig=431, fsmount=432, fspick=433, mount_setattr=442,
        quotactl_fd=443, statmount=457, listmount=458))
# Refused as well once a model worker is ready to read the model: everything that takes a file name.
FILE_NAMES = dict(
    open=2, creat=85, openat=257, openat2=437, stat=4, lstat=6, newfstatat=262, statx=332, access=21,
    faccessat=269, faccessat2=439, readlink=89, readlinkat=267, getdents=78, getdents64=217, chdir=80,
    fchdir=81, statfs=137, getxattr=191, lgetxattr=192, listxattr=194, llistxattr=195, rename=82,
    renameat=264, renameat2=316, mkdir=83, mkdirat=258, rmdir=84, link=86, linkat=265, unlink=87,
    unlinkat=263, symlink=88, symlinkat=266, mknod=133, mknodat=259)
CLONE, CLONE3, PRLIMIT = 56, 435, 302
NEW_NAMESPACES = 0x7E020000


def _call(number, *args):
    result = LIBC.syscall(number, *args)
    if result < 0:
        raise OSError(ctypes.get_errno(), f"system call {number} failed")
    return result


def refuse(calls):
    """Install a seccomp filter for all threads: these calls fail with 'not permitted'."""
    def op(code, k, yes=0, no=0):
        return struct.pack("<HBBI", code, yes, no, k)
    load, equal, at_least, any_bit, ret = 0x20, 0x15, 0x35, 0x45, 0x06
    allow, stop, no, unknown = 0x7FFF0000, 0x80000000, 0x00050000 | 1, 0x00050000 | 38
    program = [op(load, 4), op(equal, 0xC000003E, 1, 0), op(ret, stop),      # only 64-bit x86 calls
               op(load, 0), op(at_least, 0x40000000, 0, 1), op(ret, stop)]
    for number in sorted(calls):
        program += [op(equal, number, 0, 1), op(ret, no)]
    program += [op(equal, CLONE3, 0, 1), op(ret, unknown),       # the C library then uses clone
                op(equal, CLONE, 0, 4), op(load, 16), op(any_bit, NEW_NAMESPACES, 0, 1), op(ret, no), op(ret, allow),
                op(equal, PRLIMIT, 0, 4), op(load, 16), op(equal, 0, 1, 0), op(ret, no), op(ret, allow),
                op(ret, allow)]
    code = b"".join(program)
    keep = ctypes.create_string_buffer(code, len(code))
    header = struct.pack("<HxxxxxxQ", len(program), ctypes.addressof(keep))
    if _call(317, 1, 1, header):        # SECCOMP_SET_MODE_FILTER for every thread
        raise OSError("a thread could not be locked in")


def only_open(rules):
    """Landlock: from now on only these paths can be opened. rules: [(path, rights)]."""
    version = _call(444, None, 0, 1)
    files = (1 << (13 if version < 2 else 14 if version < 3 else 15 if version < 5 else 16)) - 1
    size = 8 if version < 4 else 16 if version < 6 else 24
    ruleset = _call(444, struct.pack("<QQQ", files, 3, 3)[:size], size, 0)
    for path, rights in rules:
        fd = os.open(path, os.O_PATH | os.O_CLOEXEC)
        _call(445, ruleset, 1, struct.pack("<Qi", rights, fd), 0)
        os.close(fd)
    _call(446, ruleset, 0)
    os.close(ruleset)


def close_files():
    """No file can be opened, listed or even looked up after this. For model workers."""
    refuse(FILE_NAMES.values())


def main(config):
    LIBC.prctl(PR_SET_PDEATHSIG, 9, 0, 0, 0)       # stop with the platform
    if LIBC.prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0):
        raise OSError("no_new_privs is not available")
    for limit, value in ((resource.RLIMIT_CORE, 0), (resource.RLIMIT_FSIZE, 0), (resource.RLIMIT_NOFILE, 128)):
        resource.setrlimit(limit, (value, value))
    only_open(config["rules"])
    refuse(n for group in REFUSED.values() for n in group.values())
    sys.modules["box"] = sys.modules["__main__"]
    sys.argv = [config["worker"], *config["arguments"]]
    runpy.run_path(config["worker"], run_name="__main__")


if __name__ == "__main__":
    main(json.loads(sys.argv[1]))
