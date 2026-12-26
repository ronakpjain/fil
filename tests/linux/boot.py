"""Boot a supplied arm64 Linux Image to a static PID 1, then power off via PSCI."""

import argparse
import os
import pathlib
import re
import struct
import subprocess
import tempfile


def executable(directory, source):
    # A self-contained ELF64 executable; no guest libc, cross-linker or rootfs.
    subprocess.run(["llvm-mc", "-triple=aarch64-linux-gnu", "-filetype=obj", "-o", "init.o"],
                   cwd=directory, input=source, text=True, check=True)
    subprocess.run(["llvm-objcopy", "-O", "binary", "-j", ".text", "init.o", "init.bin"],
                   cwd=directory, check=True)
    code = (directory / "init.bin").read_bytes()
    base = 0x400000
    length = 120 + len(code)
    header = struct.pack("<16sHHIQQQIHHHHHH", b"\x7fELF\x02\x01\x01", 2, 183, 1, base + 120,
                         64, 0, 0, 64, 56, 1, 0, 0, 0)
    segment = struct.pack("<IIQQQQQQ", 1, 5, 0, base, base, length, length, 65536)
    return header + segment + code


def init(directory, serial=False):
    receive = """
    sub sp, sp, #16
    mov x0, #0
    mov x1, sp
    mov x2, #2
    mov x8, #63
    svc #0
    cmp x0, #2
    b.ne failed
    ldrb w0, [sp]
    cmp w0, #75
    b.ne failed
    """ if serial else ""
    return executable(directory, receive + """
    mov x0, #1
    adr x1, message
    mov x2, #13
    mov x8, #64
    svc #0
    movz w0, #0xdead
    movk w0, #0xfee1, lsl #16
    movz w1, #0x1969
    movk w1, #0x2812, lsl #16
    movz w2, #0xfedc
    movk w2, #0x4321, lsl #16
    mov x3, #0
    mov x8, #142
    svc #0
    failed: b .
    message: .ascii "FIL PID 1 OK\\n"
    """)


def entry(ino, name, mode, data=b"", major=0, minor=0):
    fields = (ino, mode, 0, 0, 1, 0, len(data), 0, 0, major, minor, len(name) + 1, 0)
    header = b"070701" + b"".join(b"%08x" % field for field in fields) + name + b"\0"
    return header + bytes(-len(header) % 4) + data + bytes(-len(data) % 4)


def disk_bootstrap(directory, modules, program):
    """Load local kernel modules, mount /dev/vda read-only, then run its /init."""
    root = directory / "root"
    root.mkdir()
    (root / "init").write_bytes(program)
    (root / "init").chmod(0o755)
    env = os.environ.copy()
    env["PATH"] = "/opt/homebrew/opt/e2fsprogs/sbin:" + env["PATH"]
    subprocess.run(["mke2fs", "-q", "-F", "-t", "ext4", "-d", root,
                    directory / "root.img", "16M"], check=True, env=env)
    files = entry(4, b"root", 0o40755)
    load = ""
    names = ""
    drivers = ("crc16", "mbcache", "jbd2", "crc32c_generic", "ext4", "virtio_mmio", "virtio_blk")
    for index, name in enumerate(drivers):
        module = modules / (name + ".ko")
        if not module.exists():  # Driver can also be built into the kernel.
            continue
        files += entry(5 + index, module.name.encode(), 0o100644, module.read_bytes())
        names += f'mod{index}: .asciz "/{module.name}"\n'
        load += f"""
        mov x0, #-100
        adr x1, mod{index}
        mov x2, #0
        mov x8, #56 // openat
        svc #0
        tbnz x0, #63, failed
        adr x1, empty
        mov x2, #0
        mov x8, #273 // finit_module
        svc #0
        cbnz x0, failed
        """
    bootstrap = executable(directory, load + """
    adr x0, devfs
    adr x1, dev
    adr x2, devfs
    mov x3, #0
    mov x4, #0
    mov x8, #40 // mount devtmpfs
    svc #0
    cbnz x0, failed
    adr x0, disk
    adr x1, root
    adr x2, ext4
    mov x3, #1
    mov x4, #0
    mov x8, #40 // mount read-only
    svc #0
    cbnz x0, failed
    adr x0, root
    mov x8, #49 // chdir
    svc #0
    cbnz x0, failed
    adr x0, root
    mov x8, #51 // chroot
    svc #0
    cbnz x0, failed
    adr x0, program
    stp x0, xzr, [sp, #-16]!
    mov x1, sp
    mov x2, #0
    mov x8, #221 // execve
    svc #0
    failed:
    mov x8, #93 // exit: PID 1 failure triggers a kernel panic
    svc #0
    devfs: .asciz "devtmpfs"
    dev: .asciz "/dev"
    disk: .asciz "/dev/vda"
    root: .asciz "/root"
    ext4: .asciz "ext4"
    program: .asciz "/init"
    empty: .byte 0
    """ + names)
    return files + entry(3, b"init", 0o100755, bootstrap)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument("--fil", default="build/fil")
    parser.add_argument("--cpu", default="cortex-a53")
    parser.add_argument("--disk-modules", type=pathlib.Path, help="boot a temporary ext4 disk with matching .ko files")
    parser.add_argument("--serial", action="store_true", help="require PID 1 to receive a line on ttyAMA0")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--no-jit", action="store_true")
    modes.add_argument("--compare", action="store_true", help="compare native and interpreted boots")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        directory = pathlib.Path(tmp)
        archive = directory / "initramfs.cpio"
        command = [args.fil, "run", args.image, "--cpu", args.cpu, "--initrd", str(archive),
                   "--jit-stats", "--instruction-budget", "2000000000"]
        program = init(directory, args.serial)
        if args.disk_modules:
            payload = disk_bootstrap(directory, args.disk_modules, program)
            command += ["--disk", str(directory / "root.img")]
        else:
            payload = entry(3, b"init", 0o100755, program)
        archive.write_bytes(entry(1, b"dev", 0o40755) + entry(2, b"dev/console", 0o20600, b"", 5, 1)
                            + payload + entry(0, b"TRAILER!!!", 0))
        if args.serial:
            command += ["--serial-in", "-"]
        if args.no_jit:
            command.append("--no-jit")
        def boot(argv):
            result = subprocess.run(argv, input=b"K\n" if args.serial else None, capture_output=True, timeout=300)
            print(result.stderr.decode(errors="replace"), end="")
            if result.returncode or b"FIL PID 1 OK" not in result.stdout or b"Power down" not in result.stdout:
                print(result.stdout.decode(errors="replace"))
                raise SystemExit("Linux did not reach PID 1 and power down")
            stats = re.search(rb"instructions=(\d+) jit=(\d+) pc=(\S+) time_ns=(\d+)", result.stderr)
            if not stats or int(stats[1]) >= 2000000000:
                raise SystemExit("Missing execution summary or instruction budget exhausted")
            if args.compare and (int(stats[2]) > 0) != ("--no-jit" not in argv):
                raise SystemExit("Unexpected native instruction count")
            return result.stdout, stats[1], stats[3], stats[4]

        first = boot(command)
        print(first[0].decode(errors="replace"))
        if args.compare and first != boot(command + ["--no-jit"]):
            raise SystemExit("Serial output, instruction count, final PC or simulated time differed")


if __name__ == "__main__":
    main()
