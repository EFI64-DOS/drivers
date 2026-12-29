# EFI64-DOS drivers

This repository contains the hardware drivers linked into `KERNEL.EXE`.
The directory layout follows FreeBSD's [sys/dev](https://github.com/freebsd/freebsd-src/tree/main/sys/dev)
and [sys/cam](https://github.com/freebsd/freebsd-src/tree/main/sys/cam) conventions.
The interfaces and build target are specific to EFI64-DOS.

| Directory | Responsibility |
| --- | --- |
| `sys/dev/ata` | Legacy IDE PIO disks and ATAPI packet transport |
| `sys/dev/ahci` | SATA disks and ATAPI over AHCI DMA |
| `sys/dev/firewire` | Experimental OHCI-1394 and SBP-2 storage initiator |
| `sys/dev/virtio/scsi` | VirtIO-SCSI PCI controller |
| `sys/cam/scsi` | SCSI discovery, command construction and transfers |
| `sys/dev/pci` | PCI class enumeration shared by storage and Ethernet |
| `sys/geom` | Disk numbering, storage discovery, dispatch and write-through cache |
| `sys/dev/usb/controller` | xHCI, EHCI, UHCI and OHCI host controllers |
| `sys/dev/usb/storage` | USB Mass Storage Bulk-Only Transport and SCSI binding |
| `sys/dev/atkbdc` | PS/2 keyboard, mouse and controller reset |
| `sys/dev/vt/hw/fb` | Framebuffer console, ANSI rendering and cursor |
| `sys/dev/uart` | COM1 serial console |
| `sys/x86/isa` | Port I/O, PIC routing, PIT interrupts and TSC calibration |
| `sys/dev/em`, `re`, `nfe` | Intel, Realtek and NVIDIA Ethernet |
| `sys/net` | Shared Ethernet adapter, packet and queue handling |
| `include` | Kernel interfaces and public SDK headers under `efi64dos/` |

## Build

Place this checkout beside `system`, `kernel`, `net` and the other EFI64-DOS
components. Run commands from the workspace root. For a driver-only build,
use the sibling toolchain and kernel headers. This compiles the driver
objects and can stage the public SDK headers without building applications
or linking a kernel.

```sh
cmake -S drivers -B build/drivers-only -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/system/x86_64-efi-toolchain.cmake" -DCMAKE_BUILD_TYPE=Debug
cmake --build build/drivers-only -j4
cmake --install build/drivers-only --component DriverHAL --prefix "$PWD/build/drivers-only/stage"
```

For a bootable image, use the combined build.

```sh
cmake -S system -B cmake-build-debug -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/system/x86_64-efi-toolchain.cmake" -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug --target efi64dos_drivers -j4
cmake --build cmake-build-debug --target KERNEL.EXE bootdisk -j4
```

The object library inherits `kernel_platform` from the kernel. Add a new
controller in its own `sys/dev` directory, register its source in
[CMakeLists.txt](CMakeLists.txt) and connect it to the appropriate probe.
Keep device registers and transport state private to the controller.
Filesystems and terminal policy live in the kernel. The raw Ethernet API
and shell diagnostics live in `net`, and IPv4 protocols live in `lwip`.

## Storage transports

[The SCSI layer](sys/cam/scsi/scsi.c) builds commands for discovery, capacity,
block transfers and cache flushes. A transport supplies a synchronous
`ScsiSubmit` callback and reports the actual number of bytes transferred.
IDE and AHCI ATAPI use this layer for 2048-byte optical reads. AHCI disks
and packet devices share command submission, the FIS and the DMA buffer.
ATA disks continue to use their own native opcodes.

[The VirtIO-SCSI driver](sys/dev/virtio/scsi/virtio_scsi.c) supports legacy PCI I/O and
modern PCI memory windows in the firmware identity map. It polls one split
request queue per controller and uses a private DMA buffer. Devices are
discovered at boot, with up to 24 registered SCSI units across all controllers.
Disk indices follow IDE and AHCI disks. Optical drives have their own index
space. The block cache and Setup use the existing disk API. Disks require
512-byte sectors and a capacity representable in 32 bits of sectors.
Hotplug, physical SAS adapters and VirtIO block devices are unsupported.

### PS/2 reconnection

The i8042 input worker enables scanning after an unsolicited keyboard
self-test byte (`AA`) and releases stale PS/2 keys. A held Left Shift or
an extended prefix takes precedence because Set 1 uses the same byte.
A mouse reporting `AA 00` gets reporting re-enabled after 20 ms without
a third packet byte. Devices that send no self-test cannot be detected
this way. USB input remains active during PS/2 recovery.

### USB mass storage

The [USB core](sys/dev/usb/usb.c) discovers PCI xHCI, EHCI, UHCI and
OHCI controllers at boot. The kernel I/O worker checks root and hub ports about every
250 ms. It powers hub ports, resets new devices and removes children
before their parent hub. xHCI uses route strings for downstream devices.
EHCI handles high-speed devices and split transfers through high-speed
hubs. EHCI hands full- and low-speed root devices to UHCI or
[OHCI](sys/dev/usb/controller/ohci.c) companions before the kernel scans
their ports. OHCI also operates independently, polling interrupt endpoints
for keyboards and mice and using bulk transfers for full-speed storage.
Firmware must support the boot device until the kernel takes ownership.

The [mass-storage driver](sys/dev/usb/storage/umass.c) selects a transparent
SCSI interface using Bulk-Only Transport (class 08, subclass 06, protocol
50 hex) in the first configuration, alternate setting zero. It probes
each reported LUN separately. The existing SCSI layer handles capacity,
serial numbers, reads, writes and flushes. Writable disks use 512-byte
logical sectors. Optical drives use read-only 2048-byte sectors.
USB units follow the other SCSI units in the disk list.

Each controller polls one transfer at a time using a 16 KiB DMA buffer.
A USB command failure triggers REQUEST SENSE. Transport errors use reset
recovery and clear both bulk endpoints without repeating a failed write.
Memory must be identity-mapped and DMA-coherent. For 32-bit controllers
with a high kernel heap, a bounded 128 KiB fallback pool is available
when the kernel image is below 4 GiB.

[Boot-protocol HID](sys/dev/usb/hid.c) feeds the normal keyboard and
relative pointer queues alongside PS/2. Removing a device releases its
held keys and buttons. UAS and arbitrary HID report layouts are unsupported.

The kernel scans newly attached disks for EFS and FAT partitions. Check
`ls /mnt` for the assigned letters. On removal, the kernel invalidates
the disk cache, queued writes and open file handles for that device.
Other disks retain their numbers. Close files and finish writes before
disconnecting media. Pulling a disk during writes can lose data. Keep
boot and active installation media attached.

The port tree supports up to five external hub tiers and 15 ports per
hub. Controller slots, DMA space and available drive letters can further
limit enumeration. Run `python3 drivers/tests/usb_hotplug.py cmake-build-debug`
from the workspace after building `bootdisk`. The test uses PS/2-disabled
QEMU snapshots and disposable EFS images. It checks keyboard input, mouse
enumeration, repeated disk removal and writes to replacement disks.
See the [QEMU instructions](https://github.com/EFI64-DOS/system#usb-mass-storage-in-qemu).

### Experimental FireWire storage

The [native driver](sys/dev/firewire) is available under
[`MIT OR GPL-2.0-only OR GPL-3.0-or-later`](LICENSE#native-firewire-driver).
It has its own register definitions, descriptor queues, IEEE 1212 ROM
parser and SBP-2 initiator. It has no FreeBSD source or header dependency.
See the [1394 Open HCI specification](https://ftpmirror.your.org/pub/misc/ftp.microsoft.com/bussys/1394/OHCI/Released_Specs/OHC1.0.pdf)
and the [FireWire standards index](https://ieee1394.docs.kernel.org/en/latest/specifications.html).

The driver polls asynchronous requests and responses. The target can
access the current command, its bounded data and the session's status
address. Physical request DMA remains disabled. The initiator discovers
logical units in the device ROM, logs in, then uses `ScsiProbe` and
`DiskRegisterScsi`. IDE, AHCI and VirtIO disks keep their indices.

From the workspace root, build a local hardware image with

```sh
cmake -S system -B build/fw-real -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/system/x86_64-efi-toolchain.cmake" \
  -DCMAKE_BUILD_TYPE=Debug -DEFI64DOS_FIREWIRE=ON -DEFI64DOS_FIREWIRE_TEST=OFF
cmake --build build/fw-real --target bootdisk -j4
```

Connect the drive before boot. This version targets one PCI OHCI link with
an identity-mapped 32-bit BAR, S100 traffic, up to 16 logical units and
8 KiB per command. The normal SCSI limits apply to 512-byte disks and
read-only 2048-byte optical media. A bus reset stops further transactions
until reboot. Hotplug, target mode, IP, audio and DV are outside the port.
Physical hardware remains unverified. Use disposable media for evaluation.

#### QEMU regression

The guest test replaces the physical link with a RAM-backed peer. Its
packets traverse the OHCI descriptor and packet code. It checks ROM CRC
rejection, login, a nonzero LUN, unit attention, stale status, transfer
bounds, multi-command writes, readback and flush. It cannot validate PCI
registers, actual DMA, PHY negotiation or real device compatibility.

```sh
cmake -S system -B build/fw-test -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE="$PWD/system/x86_64-efi-toolchain.cmake" \
  -DCMAKE_BUILD_TYPE=Debug -DEFI64DOS_FIREWIRE_TEST=ON
cmake --build build/fw-test --target bootdisk -j4
qemu-system-x86_64 -m 512 -serial stdio -monitor none \
  -drive file=build/fw-test/efi64dos.img,format=raw,if=ide,snapshot=on
```

Select the EFI64-DOS prompt. Check serial output for `SBP-2 test PASS`.
Hardware support defaults to on. Set `-DEFI64DOS_FIREWIRE=OFF` to omit it.
The test option defaults to off and replaces the hardware backend when enabled.
The guest regression uses the native packet codec, receive pages and
transmit descriptors. The test target uses fixed ROM checksum vectors.

## Shared driver HAL

Kernel drivers can include `<efi64dos/hal.h>` from the SDK. It provides
PCI configuration access, MMIO reads and writes, DMA buffers and barriers,
byte order conversions and delays. Include `<efi64dos/pci.h>` alone for
PCI configuration access. The inline helpers use the kernel allocator and
`usleep`. No Ethernet symbols are required. Hardware access is for kernel
drivers and does not add a userland syscall interface.

The default SDK install includes these headers. To update only the driver
headers and license from a configured workspace, run

```sh
cmake --build cmake-build-debug --target KERNEL.EXE -j4
sudo cmake --install cmake-build-debug --component DriverHAL --prefix /usr/local/efi64dos-sdk
```

## Ethernet limits

See the sibling `net/README.md` for the raw Ethernet API and QEMU hub example.
The HAL assumes x86-64, coherent identity-mapped DMA, no IOMMU translation,
and firmware-assigned MMIO below 4 GiB. The Realtek driver takes its address
from the station registers after reset. Cards requiring EEPROM provisioning
are unsupported. The PCI ID tables cover more hardware than the QEMU tests.

## NVIDIA nForce

The forcedeth driver matches the NVIDIA nForce and MCP PCI IDs listed in
[sys/dev/nfe/forcedeth.c](sys/dev/nfe/forcedeth.c). It uses 32-bit DMA, polled descriptor
rings and a Clause 22 PHY. See the [iPXE MII definitions](https://dox.ipxe.org/mii_8h_source.html).
Physical hardware validation is still needed. QEMU's e1000 and rtl8139 tests
exercise the common HAL only.

To run the software model from a configured workspace, build a separate EDOS
program and disposable disk. Choose the DOS prompt and run `nvtest`. Expect
`forcedeth model passed` after two open, transmit, receive and shutdown cycles.

```sh
d=cmake-build-debug
clang --target=x86_64-unknown-windows -ffreestanding -fno-stack-protector \
  -mno-stack-arg-probe -mno-red-zone -U_WIN32 -U_WIN64 -D__wchar_t=__newlib_wchar_t \
  -D_POSIX_TIMERS=200809L -D_POSIX_MONOTONIC_CLOCK=200809L -Inet/include -Idrivers/include -Idrivers/sys -Idrivers/sys/net -Idrivers/sys/dev/nfe \
  -I/usr/local/efi64dos-newlib/x86_64-elf/include -c drivers/tests/forcedeth_model.c -o "$d/nvtest.obj"
"$d/tinycc/edos-tcc" "$d/nvtest.obj" -o "$d/NVTEST.EXE"
python3 qemu/make_boot_disk.py "$d/legacy/fatboot.bin" "$d/BOOTX64.EFI" "$d/KERNEL.EXE" \
  boot/blcfg.plist "$d/nvtest.img" --efsctl "$d/legacy/efsctl" --app "$d/NVTEST.EXE"
qemu-system-x86_64 -m 512 -nic none -drive file="$d/nvtest.img",format=raw,if=ide,snapshot=on
```

## Source

The Intel, Realtek and NVIDIA forcedeth files in `sys/dev/` were adapted from
[iPXE](https://github.com/ipxe/ipxe/tree/master/src/drivers/net).
The supplied snapshot did not identify an upstream revision. Original
copyright notices are preserved. These drivers use GPL version 2 or later.
The public HAL and PCI headers use the [MIT License](LICENSE.MIT).
See [LICENSE](LICENSE).

## License

Original EFI64-DOS contributions use [GPL-2.0-only OR GPL-3.0-or-later](LICENSE), subject to the exceptions listed there.
