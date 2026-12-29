# SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
"""Exercise USB reconnects on a bootdisk snapshot with PS/2 disabled."""
from pathlib import Path
import subprocess
import sys
import tempfile
import time

BUILD = Path(sys.argv[1] if len(sys.argv) > 1 else "cmake-build-debug").resolve()
EFS = BUILD / "legacy/efsctl"


def run(mode, work):
    hub = mode != "ehci"
    log = work / "serial.log"
    args = ["qemu-system-x86_64", "-machine", "pc,i8042=off", "-m", "512",
            "-display", "none", "-no-reboot", "-monitor", "stdio", "-serial", f"file:{log}",
            "-drive", f"file={BUILD}/efi64dos.img,if=ide,format=raw,snapshot=on"]
    if mode == "ohci":
        args += ["-device", "pci-ohci,id=h,num-ports=4"]
    elif mode == "ohci-companion":
        args += ["-device", "ich9-usb-ehci1,id=h",
                 "-device", "pci-ohci,masterbus=h.0,firstport=0,num-ports=6"]
    elif mode == "companion":
        args += ["-device", "ich9-usb-ehci1,id=h,addr=1d.7,multifunction=on"]
        for i in range(3):
            args += ["-device", f"ich9-usb-uhci{i+1},multifunction=on,addr=1d.{i},"
                                f"masterbus=h.0,firstport={i*2}"]
    else:
        controller = "usb-ehci" if mode == "ehci" else "qemu-xhci"
        args += ["-device", controller + ",id=h"]
    args += ["-device", "usb-kbd,id=boot,bus=h.0,port=4"]
    for n in range(2):
        disk = work / f"{n}.efs"
        subprocess.run([EFS, "mkfs", disk, "1024"], check=True)
        args += ["-drive", f"file={disk},if=none,id=d{n},format=raw"]
    guest = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, text=True)

    def send(cmd):
        print(cmd, file=guest.stdin, flush=True)

    def wait(message, count=1):
        deadline = time.monotonic() + 35
        while time.monotonic() < deadline and guest.poll() is None:
            if log.exists() and log.read_text(errors="replace").count(message) >= count:
                return
            time.sleep(.1)
        raise RuntimeError(f"{mode} waiting for {message} x{count}\n{log.read_text()}")

    def type_line(line):
        for char in line + "\n":
            key = {" ": "spc", ">": "shift-dot", "/": "slash", "\n": "ret"}.get(char, char)
            send(f"sendkey {key} 75")
            time.sleep(.19)

    try:
        time.sleep(3)
        send("sendkey ret")
        wait("Starting /bin/RUNIT")
        time.sleep(2)
        send("device_del boot")
        wait("disconnected address")
        if hub:
            send("device_add usb-hub,id=hub,bus=h.0,port=1,ports=4")
            wait("OHCI hub" if mode.startswith("ohci") else "4 ports")
        prefix = "1." if hub else ""
        for n in range(2):
            for i, (kind, opts) in enumerate([("kbd", ""), ("mouse", ""),
                                              ("storage", f",drive=d{n}")], 1):
                send(f"device_add usb-{kind},id=p{i},bus=h.0,port={prefix}{i}{opts}")
            wait("HID keyboard", n+2)
            wait("HID mouse", n+1)
            if mode.startswith("ohci"):
                wait("OHCI port 1 HID keyboard", n+1)
                wait("OHCI port 1 HID mouse", n+1)
                wait("OHCI port 1 mass storage", n+1)
            wait("EFS mount: E:", n+1)
            time.sleep(.6)
            type_line(f"echo disk{n} >/mnt/e/probe")
            time.sleep(3)
            for i in (3, 2, 1):
                send(f"device_del p{i}")
            wait("unmounted E:", n+1)
            wait("disconnected address", 1+3*(n+1))
        if hub:
            send("device_del hub")
            wait("disconnected address", 8)
    finally:
        if guest.poll() is None:
            send("quit")
            guest.wait(timeout=10)
    for n in range(2):
        data = subprocess.check_output([EFS, "cat", work / f"{n}.efs", "/probe"])
        if data.strip() != f"disk{n}".encode():
            raise RuntimeError(f"Unexpected data on disk {n}: {data!r}")
    print(f"{mode} passed", flush=True)


if __name__ == "__main__":
    for controller in sys.argv[2:] or ["xhci", "ehci", "companion", "ohci", "ohci-companion"]:
        with tempfile.TemporaryDirectory() as tmp:
            run(controller, Path(tmp))
