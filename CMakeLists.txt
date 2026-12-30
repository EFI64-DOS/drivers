cmake_minimum_required(VERSION 4.4)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(EFI64DOSDrivers LANGUAGES C)
    include(../system/cmake/Platform.cmake)
    add_subdirectory(../shared shared)
    include(../kernel/cmake/KernelPlatform.cmake)
endif()

# Built by the system superproject with the same ABI as the kernel.
add_library(efi64dos_drivers OBJECT
    sys/x86/isa/port_io.c
    sys/x86/isa/timer.c
    sys/geom/disk_controller.c
    sys/cam/scsi/scsi.c
    sys/dev/usb/usb.c
    sys/dev/usb/hid.c
    sys/dev/usb/storage/umass.c
    sys/dev/usb/controller/ohci.c
    sys/dev/usb/controller/uhci.c
    sys/dev/usb/controller/ehci.c
    sys/dev/usb/controller/xhci.c
    sys/dev/ata/ata.c
    sys/dev/ahci/ahci.c
    sys/dev/virtio/scsi/virtio_scsi.c
    sys/dev/virtio/virtio_rng.c
    sys/dev/atkbdc/keyboard.c
    sys/dev/uart/serial.c
    sys/dev/vt/hw/fb/basic_io.c
    sys/net/hal.c
    sys/dev/em/intel.c
    sys/dev/re/realtek.c
    sys/dev/nfe/forcedeth.c)
option(EFI64DOS_FIREWIRE "Native OHCI-1394 / SBP-2 storage" ON)
option(EFI64DOS_FIREWIRE_TEST "Run the SBP-2 RAM target regression at boot" OFF)
if(EFI64DOS_FIREWIRE OR EFI64DOS_FIREWIRE_TEST)
    target_sources(efi64dos_drivers PRIVATE
        sys/dev/firewire/dma.c
        sys/dev/firewire/link.c
        sys/dev/firewire/rom.c
        sys/dev/firewire/sbp2.c)
    target_compile_definitions(efi64dos_drivers PRIVATE EFI64DOS_FIREWIRE)
    if(EFI64DOS_FIREWIRE_TEST)
        target_sources(efi64dos_drivers PRIVATE tests/firewire_target.c)
    else()
        target_sources(efi64dos_drivers PRIVATE sys/dev/firewire/ohci.c)
    endif()
endif()
target_link_libraries(efi64dos_drivers PRIVATE kernel_platform)
target_include_directories(kernel_platform INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(efi64dos_drivers PRIVATE
    sys sys/cam/scsi sys/net ../net/include ../lwip/include)
set_source_files_properties(sys/dev/vt/hw/fb/basic_io.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(sys/dev/nfe/forcedeth.c PROPERTIES COMPILE_DEFINITIONS "${NEWLIB_CLOCK_FEATURES}")
if(TARGET KERNEL.EXE)
    target_link_libraries(KERNEL.EXE PRIVATE efi64dos_drivers)
endif()

install(FILES include/efi64dos/hal.h include/efi64dos/pci.h
        DESTINATION include/efi64dos COMPONENT DriverHAL)
install(FILES LICENSE.MIT DESTINATION share/doc/efi64dos/drivers RENAME LICENSE COMPONENT DriverHAL)
