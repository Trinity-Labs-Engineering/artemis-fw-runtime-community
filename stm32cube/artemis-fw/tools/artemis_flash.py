
#!/usr/bin/env python3
## @file artemis_flash.py
#  @brief Flash Artemis STM32F030CCT6 firmware through the STM32 ROM UART bootloader.
#  @details
#  This script talks directly to the factory STM32 boot ROM protocol over UART.
#  It is intended for Raspberry Pi-hosted flashing setups where GPIO lines can
#  also control BOOT0 and reset.

# Wiring expected, using Broadcom GPIO numbering:
#  Pi GPIO14 TXD -> STM32 PA10 USART RX
#  Pi GPIO15 RXD <- STM32 PA9 USART TX
#  Pi GPIO22     -> STM32 BOOT0
#  Pi GPIO23     -> STM32 NRST or reset transistor
#  GND           <-> GND

# Install:
#  python3 -m pip install pyserial pyelftools gpiod
#
# Usage examples:
#  Flash an ELF image:
#    python3 tools/artemis_flash.py build/artemis.elf
#
#  Dump the full 256 KiB STM32F030CCT6 flash into a raw binary file:
#    python3 tools/artemis_flash.py --dump current_flash.bin --dump-size 0x40000
#
#  Reset the chip so it boots user flash:
#    python3 tools/artemis_flash.py reset

#  High-level script flow:
#  1. Parse command-line options and decide whether to flash or dump.
#  2. For flashing, normalize the input into an Image object:
#     - .bin files are treated as raw bytes at the supplied base address.
#     - .elf files are unpacked by reading flash-bound PT_LOAD segments.
#  3. For dumping, use the supplied address and byte count.
#  4. Open the UART with the STM32 bootloader framing: 8 data bits, even parity,
#     and 1 stop bit. Busy/open failures are retried before GPIO state changes.
#  5. Optionally assert BOOT0 and pulse reset so the STM32 enters ROM bootloader
#     mode instead of running user flash.
#  6. Synchronize with the ROM using the 0x7F autobaud byte.
#  7. Query supported commands and chip ID for diagnostics.
#  8. Either:
#     - read flash bytes into a .bin dump file, or
#     - optionally mass erase and write the firmware image in chunks.
#  9. If flashing, either issue the bootloader GO command or reset with BOOT0 low
#     so user flash starts normally.
#
#  Important STM32 ROM bootloader protocol notes:
#  - Commands are sent as [command, command XOR 0xFF].
#  - Multi-byte addresses are sent big-endian, followed by an XOR checksum.
#  - Read Memory accepts 1..256 bytes per packet, requested as length_minus_one.
#  - Write Memory accepts 1..256 bytes per packet, encoded as length_minus_one.
#  - ACK is 0x79 and NACK is 0x1F.

from __future__ import annotations

import argparse
import pathlib
import struct
import sys
import time
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Callable

try:
    import serial
except ImportError:
    serial = None

try:
    import gpiod
except ImportError:
    gpiod = None

## @brief STM32 ROM bootloader positive acknowledgment byte.
ACK = 0x79

## @brief STM32 ROM bootloader negative acknowledgment byte.
NACK = 0x1F

## @brief Start address of STM32 internal flash memory for this target family.
FLASH_BASE = 0x08000000

## @brief Default Raspberry Pi primary UART device.
DEFAULT_PORT = "/dev/serial0"

## @brief Default number of attempts made when opening the UART.
DEFAULT_SERIAL_OPEN_ATTEMPTS = 5

## @brief Delay between retryable UART open attempts, in seconds.
DEFAULT_SERIAL_OPEN_DELAY_S = 0.5

## @brief Linux GPIO character-device chip used for Raspberry Pi GPIO lines.
DEFAULT_GPIOCHIP = "gpiochip0"

## @brief Raspberry Pi BCM GPIO connected to STM32 BOOT0.
BOOT0_GPIO = 22

## @brief Raspberry Pi BCM GPIO connected to STM32 NRST or the reset transistor.
NRST_GPIO = 23

## @brief Serial RX pin on the Raspberry Pi, connected to STM32 PA9 USART TX.
PI_UART_RX_GPIO = 15

## @brief Serial TX pin on the Raspberry Pi, connected to STM32 PA10 USART RX.
PI_UART_TX_GPIO = 14


## @brief Raised when firmware loading or STM32 bootloader protocol handling fails.
class BootloaderError(RuntimeError):
    pass


EXPECTED_ERRORS = (BootloaderError,) if serial is None else (BootloaderError, serial.SerialException)

_gpio_controller = None


## @brief Compute the STM32 ROM bootloader XOR checksum for a byte sequence.
#  @details
#  The ROM protocol uses an 8-bit XOR checksum for address packets, erase packets,
#  and write-memory data packets. The checksum is not a CRC; every transmitted
#  byte in the packet is XORed together and truncated to one byte.
#  @param data Bytes that will be protected by the checksum.
#  @return 8-bit XOR checksum.
def xor8(data: bytes) -> int:
    v = 0
    for b in data:
        v ^= b
    return v & 0xFF


## @brief Parse a command-line integer with Python base autodetection.
#  @details
#  Passing base 0 allows users to provide decimal values, hex values such as
#  0x08000000, or other Python-supported integer literal prefixes.
#  @param text Command-line value from argparse.
#  @return Parsed integer value.
def parse_u32(text: str) -> int:
    return int(text, 0)


## @brief Hold and drive the Raspberry Pi GPIO lines used for BOOT0 and reset.
#  @details
#  The STM32 samples BOOT0 when reset is released. For that reason, this class
#  requests BOOT0 and NRST once and keeps those line requests alive for the script
#  lifetime; releasing the line immediately after setting it could allow the pin
#  to float or return to input mode before reset is sampled.
#
#  The implementation supports both common Python libgpiod APIs:
#  - gpiod v2, using gpiod.request_lines().
#  - gpiod v1, using Chip.get_line() and line.request().
class RaspberryPiGpio:
    ## @brief Request BOOT0 and NRST as output GPIOs.
    #  @param chip_name Linux GPIO chip path/name, usually /dev/gpiochip0.
    #  @param boot0_gpio BCM GPIO connected to STM32 BOOT0.
    #  @param nrst_gpio BCM GPIO connected to STM32 NRST or reset transistor.
    def __init__(
        self,
        chip_name: str = DEFAULT_GPIOCHIP,
        boot0_gpio: int = BOOT0_GPIO,
        nrst_gpio: int = NRST_GPIO,
    ):
        if gpiod is None:
            raise BootloaderError("GPIO control requires: python3 -m pip install gpiod")

        self.chip_name = chip_name
        self.boot0_gpio = boot0_gpio
        self.nrst_gpio = nrst_gpio
        self._mode = ""
        self._request = None
        self._chip = None
        self._lines = {}
        self._active_value = None
        self._inactive_value = None

        if hasattr(gpiod, "request_lines"):
            self._init_gpiod_v2()
        else:
            self._init_gpiod_v1()

    ## @brief Return likely chip names accepted by different libgpiod versions.
    #  @details
    #  gpiod v2 examples commonly use /dev/gpiochip0, while older code often
    #  passes gpiochip0. Trying both keeps the script tolerant of either binding.
    #  @return Ordered list of candidate chip paths/names.
    def _chip_candidates(self) -> list[str]:
        candidates = [self.chip_name]
        if self.chip_name.startswith("/dev/"):
            candidates.append(pathlib.Path(self.chip_name).name)
        else:
            candidates.append(f"/dev/{self.chip_name}")
        return list(dict.fromkeys(candidates))

    ## @brief Initialize GPIO lines using the gpiod v2 request_lines API.
    #  @throws BootloaderError if the chip cannot be opened or lines requested.
    def _init_gpiod_v2(self) -> None:
        from gpiod.line import Direction, Value

        self._active_value = Value.ACTIVE
        self._inactive_value = Value.INACTIVE

        config = {
            self.boot0_gpio: gpiod.LineSettings(
                direction=Direction.OUTPUT,
                output_value=Value.INACTIVE,
            ),
            self.nrst_gpio: gpiod.LineSettings(
                direction=Direction.OUTPUT,
                output_value=Value.ACTIVE,
            ),
        }

        last_error = None
        for candidate in self._chip_candidates():
            try:
                self._request = gpiod.request_lines(
                    candidate,
                    consumer="artemis-flash",
                    config=config,
                )
                self._mode = "v2"
                return
            except OSError as exc:
                last_error = exc

        raise BootloaderError(f"Failed to request GPIO lines on {self.chip_name}: {last_error}")

    ## @brief Initialize GPIO lines using the gpiod v1 line-request API.
    #  @throws BootloaderError if the chip cannot be opened or lines requested.
    def _init_gpiod_v1(self) -> None:
        last_error = None
        for candidate in self._chip_candidates():
            try:
                self._chip = gpiod.Chip(candidate)
                boot0 = self._chip.get_line(self.boot0_gpio)
                nrst = self._chip.get_line(self.nrst_gpio)

                boot0.request(
                    consumer="artemis-flash",
                    type=gpiod.LINE_REQ_DIR_OUT,
                    default_vals=[0],
                )
                nrst.request(
                    consumer="artemis-flash",
                    type=gpiod.LINE_REQ_DIR_OUT,
                    default_vals=[1],
                )

                self._lines = {
                    self.boot0_gpio: boot0,
                    self.nrst_gpio: nrst,
                }
                self._mode = "v1"
                return
            except OSError as exc:
                last_error = exc

        raise BootloaderError(f"Failed to request GPIO lines on {self.chip_name}: {last_error}")

    ## @brief Set one already-requested GPIO line.
    #  @param gpio BCM GPIO line offset.
    #  @param level True drives high; False drives low.
    def _set_value(self, gpio: int, level: bool) -> None:
        if self._mode == "v2":
            value = self._active_value if level else self._inactive_value
            self._request.set_value(gpio, value)
            return

        self._lines[gpio].set_value(1 if level else 0)

    ## @brief Drive STM32 BOOT0 high or low.
    #  @param level True selects ROM bootloader on reset; False selects user flash.
    def set_boot0(self, level: bool) -> None:
        self._set_value(self.boot0_gpio, level)

    ## @brief Drive STM32 NRST high or low.
    #  @param level True releases reset; False asserts reset.
    def set_nrst(self, level: bool) -> None:
        self._set_value(self.nrst_gpio, level)


## @brief Get the process-wide GPIO controller, creating it on first use.
#  @return GPIO controller holding BOOT0 and NRST as outputs.
def get_gpio_controller() -> RaspberryPiGpio:
    global _gpio_controller

    if _gpio_controller is None:
        _gpio_controller = RaspberryPiGpio()

    return _gpio_controller


## @brief Drive the BOOT0 control line to select ROM bootloader or user flash.
#  @details
#  BOOT0 is connected to Raspberry Pi BCM GPIO22. BOOT0 must be high during reset
#  to enter the factory ROM bootloader and low during reset to boot the
#  programmed application from user flash.
#  @param level True drives BOOT0 high; False drives BOOT0 low.
def set_boot0(level: bool) -> None:
    get_gpio_controller().set_boot0(level)
    print(f"BOOT0 GPIO{BOOT0_GPIO} = {'HIGH' if level else 'LOW'}")


## @brief Pulse the STM32 reset line so BOOT0 is sampled and the chip restarts.
#  @details
#  NRST is connected to Raspberry Pi BCM GPIO23. The reset line is active low:
#  drive GPIO23 low to hold the STM32 in reset, then high to release it. The STM32
#  samples BOOT0 when reset is released.
def pulse_reset() -> None:
    gpio = get_gpio_controller()
    print(f"Pulsing NRST GPIO{NRST_GPIO} LOW->HIGH")
    gpio.set_nrst(False)
    time.sleep(0.05)
    gpio.set_nrst(True)
    time.sleep(0.2)


## @brief Put the target STM32 into its factory ROM UART bootloader.
#  @details
#  The sequence is deliberately split from serial synchronization: GPIO control
#  gets the chip into bootloader mode, and STM32UartBootloader.sync() performs the
#  UART-level 0x7F autobaud handshake after the port is opened.
def enter_bootloader() -> None:
    print("Entering STM32 ROM bootloader...")
    set_boot0(True)
    time.sleep(0.02)
    pulse_reset()
    time.sleep(0.2)


## @brief Leave bootloader mode and reset the STM32 so user flash runs normally.
#  @details
#  BOOT0 must be low before reset release. After reset, the STM32 fetches the
#  vector table from internal flash and starts the programmed application.
def exit_bootloader_and_run_app() -> None:
    print("Leaving bootloader and resetting into user flash...")
    set_boot0(False)
    time.sleep(0.02)
    pulse_reset()
    time.sleep(0.2)


## @brief Normalized firmware image ready to send to the STM32 bootloader.
#  @details
#  Both .bin and .elf inputs are converted into this flat representation so the
#  flashing loop can write bytes without caring where they came from.
@dataclass
class Image:
    ## @brief Absolute STM32 flash address corresponding to data[0].
    base_address: int

    ## @brief Contiguous firmware bytes to program.
    data: bytes

    ## @brief Human-readable source format label, currently "bin" or "elf".
    source: str


## @brief Load a raw binary firmware image.
#  @details
#  A .bin has no embedded address metadata, so the caller must provide the flash
#  base address where the first byte should be written.
#  @param path Path to the .bin file.
#  @param address Absolute STM32 flash address for the first byte.
#  @return Normalized Image object.
def load_bin(path: pathlib.Path, address: int) -> Image:
    data = path.read_bytes()
    return Image(base_address=address, data=data, source="bin")


## @brief Load an ELF firmware image by extracting flash-resident load segments.
#  @details
#  STM32 linker scripts normally place the physical load address in p_paddr.
#  The loader keeps only PT_LOAD segments whose load address falls within the
#  internal flash window, then merges them into one contiguous byte range. Gaps
#  between segments are filled with erased-flash bytes (0xFF), which avoids
#  accidentally programming zeros into alignment or section gaps.
#  @param path Path to the .elf file.
#  @return Normalized Image object with base address derived from ELF segments.
#  @throws SystemExit if pyelftools is not installed.
#  @throws BootloaderError if the ELF has no flash-loadable segments.
def load_elf(path: pathlib.Path) -> Image:
    try:
        from elftools.elf.elffile import ELFFile
        from elftools.elf.constants import P_FLAGS
    except ImportError as exc:
        raise SystemExit("ELF input requires: python3 -m pip install pyelftools") from exc

    segments: list[tuple[int, bytes]] = []

    with path.open("rb") as f:
        elf = ELFFile(f)

        # Walk the ELF program headers instead of sections. Program headers
        # describe what the loader/programmer should place in memory, while
        # sections are mostly a linker/debugging view and can include content
        # that should not be flashed.
        for seg in elf.iter_segments():
            if seg.header.p_type != "PT_LOAD":
                continue

            # For STM32 linker scripts, p_paddr is normally the flash load address.
            addr = int(seg.header.p_paddr or seg.header.p_vaddr)
            data = seg.data()

            # Only flash-loadable data should be sent to the ROM bootloader.
            # This keeps RAM-only sections out of the image.
            if FLASH_BASE <= addr < 0x09000000 and data:
                segments.append((addr, data))

    if not segments:
        raise BootloaderError("ELF contains no flash PT_LOAD segments")

    # Convert possibly separate flash LOAD segments into one contiguous image.
    # The STM32 ROM bootloader writes linear address ranges; filling gaps with
    # 0xFF preserves the erased-flash value for holes between ELF segments.
    base = min(addr for addr, _ in segments)
    end = max(addr + len(data) for addr, data in segments)

    image = bytearray([0xFF] * (end - base))
    for addr, data in segments:
        offset = addr - base
        image[offset : offset + len(data)] = data

    return Image(base_address=base, data=bytes(image), source="elf")


## @brief Load either supported firmware format and normalize it to Image.
#  @details
#  Dispatch is intentionally based on filename suffix so command-line behavior is
#  simple and predictable. The actual bootloader programming path only sees the
#  Image object returned by this function.
#  @param path Firmware path ending in .bin or .elf.
#  @param bin_address Base address to use only when loading raw .bin input.
#  @return Normalized firmware image.
#  @throws BootloaderError if the file extension is unsupported.
def load_image(path: pathlib.Path, bin_address: int) -> Image:
    suffix = path.suffix.lower()
    if suffix == ".bin":
        return load_bin(path, bin_address)
    if suffix == ".elf":
        return load_elf(path)
    raise BootloaderError("Input must be a .bin or .elf file")


## @brief Minimal STM32 UART ROM bootloader client.
#  @details
#  This class implements only the ROM commands needed for firmware programming:
#  synchronization, GET, GET ID, READ MEMORY, ERASE/EXTENDED ERASE, WRITE MEMORY,
#  and GO. It assumes the serial port has already been opened with STM32
#  bootloader framing: 8 data bits, even parity, 1 stop bit.
class STM32UartBootloader:
    ## @brief Store the open serial transport used for ROM bootloader packets.
    #  @param ser Open pyserial Serial object configured for the STM32 ROM UART.
    #  @param timeout_s Logical timeout value retained for diagnostics/future use.
    def __init__(self, ser: serial.Serial, timeout_s: float = 1.0):
        self.ser = ser
        self.timeout_s = timeout_s

    ## @brief Read exactly n bytes or convert a serial timeout into BootloaderError.
    #  @details
    #  STM32 ROM replies have fixed-size fields once a command phase is known.
    #  A short read means the target did not answer in time or the UART framing
    #  is wrong, so callers should stop the protocol sequence immediately.
    #  @param n Number of bytes expected.
    #  @param context Human-readable protocol phase for error reporting.
    #  @return Exactly n bytes from the serial port.
    #  @throws BootloaderError if fewer than n bytes are received.
    def _read_exact(self, n: int, context: str) -> bytes:
        data = self.ser.read(n)
        if len(data) != n:
            raise BootloaderError(f"Timeout while reading {context} ({len(data)}/{n} bytes)")
        return data

    ## @brief Require the next bootloader response byte to be ACK.
    #  @details
    #  Most STM32 ROM command phases end with either ACK or NACK. This helper
    #  centralizes response decoding so higher-level methods can describe the
    #  command flow without duplicating byte checks.
    #  @param context Human-readable protocol phase for error reporting.
    #  @throws BootloaderError on NACK, unexpected byte, or timeout.
    def _expect_ack(self, context: str) -> None:
        b = self._read_exact(1, context)[0]
        if b == ACK:
            return
        if b == NACK:
            raise BootloaderError(f"NACK received during {context}")
        raise BootloaderError(f"Unexpected byte 0x{b:02X} during {context}")

    ## @brief Send a ROM bootloader command byte and verify its first ACK.
    #  @details
    #  The STM32 ROM command framing sends the command followed by its bitwise
    #  complement. A valid bootloader ACK means the command is recognized and the
    #  command-specific payload phase may continue.
    #  @param cmd STM32 ROM command byte.
    #  @param name Command name used in error messages.
    #  @throws BootloaderError if the command is rejected or times out.
    def _command(self, cmd: int, name: str) -> None:
        self.ser.write(bytes([cmd, cmd ^ 0xFF]))
        self.ser.flush()
        self._expect_ack(name)

    ## @brief Synchronize with the ROM UART bootloader autobaud detector.
    #  @details
    #  The STM32 ROM waits for 0x7F after reset to measure the UART baud rate.
    #  This method clears stale bytes, sends the sync byte, and resets the
    #  target before retrying when a reset callback is supplied. This restarts
    #  the ROM's one-shot autobaud stage after a stale response or startup race.
    #  @param attempts Maximum sync attempts before giving up.
    #  @param reset_target Optional callback that puts the target back into ROM
    #  bootloader mode before a retry. A 0x7F byte only starts the STM32 ROM
    #  autobaud handshake once after reset, so this must reset the MCU rather
    #  than merely resending 0x7F.
    #  @param retry_delay_s Additional settling delay before each retry when no
    #  reset callback is available.
    #  @throws BootloaderError if all attempts fail.
    def sync(
        self,
        attempts: int = 5,
        *,
        reset_target: Callable[[], None] | None = None,
        retry_delay_s: float = 0.2,
    ) -> None:
        last_error: Exception | None = None
        for i in range(attempts):
            # A previous application session can finish writing after the UART
            # has been handed to the flasher. Flush immediately before every
            # autobaud byte, including retries after a target reset.
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            try:
                # 0x7F is the documented STM32 UART bootloader sync/autobaud byte.
                self.ser.write(b"\x7F")
                self.ser.flush()
                self._expect_ack("sync")
                return
            except Exception as exc:
                last_error = exc
                if i + 1 == attempts:
                    break

                # Once ROM receives 0x7F it has consumed its autobaud stage.
                # If the host reads a stale byte instead of that ACK, another
                # 0x7F alone cannot recover; restart the ROM bootloader before
                # trying again. This is especially important for consecutive
                # Launchpad flashes, where application UART traffic may have
                # arrived just before the handoff.
                print(
                    f"Bootloader sync attempt {i + 1}/{attempts} failed: {exc}. "
                    "Resetting target and retrying..."
                )
                if reset_target is not None:
                    reset_target()
                elif retry_delay_s > 0:
                    time.sleep(retry_delay_s)

        raise BootloaderError(f"Bootloader sync failed after {attempts} attempts: {last_error}")

    ## @brief Query bootloader protocol version and supported command bytes.
    #  @details
    #  GET returns a length byte, then a payload containing the bootloader version
    #  followed by command identifiers supported by this ROM revision.
    #  @return Tuple of (protocol_version, supported_command_list).
    #  @throws BootloaderError on protocol failure.
    def get(self) -> tuple[int, list[int]]:
        self._command(0x00, "GET")
        n = self._read_exact(1, "GET length")[0]
        payload = self._read_exact(n + 1, "GET payload")
        self._expect_ack("GET final ACK")
        version = payload[0]
        commands = list(payload[1:])
        return version, commands

    ## @brief Query the STM32 chip identifier through the ROM bootloader.
    #  @details
    #  GET ID is diagnostic in this script: it helps confirm which device replied,
    #  but a failure is allowed by main() because flashing can still be possible
    #  on targets where this command behaves differently.
    #  @return Numeric chip ID assembled from the big-endian response payload.
    #  @throws BootloaderError on protocol failure.
    def get_id(self) -> int:
        self._command(0x02, "GET ID")
        n = self._read_exact(1, "GET ID length")[0]
        payload = self._read_exact(n + 1, "GET ID payload")
        self._expect_ack("GET ID final ACK")

        chip_id = 0
        for b in payload:
            chip_id = (chip_id << 8) | b
        return chip_id

    ## @brief Send a 32-bit STM32 address and its ROM bootloader checksum.
    #  @details
    #  Address fields are transmitted most-significant byte first. The checksum
    #  covers only the 4 address bytes and is accepted with a following ACK.
    #  @param address Absolute STM32 memory address.
    #  @param context Human-readable protocol phase for error reporting.
    #  @throws BootloaderError if the bootloader rejects the address.
    def _send_address(self, address: int, context: str) -> None:
        addr = struct.pack(">I", address)
        self.ser.write(addr + bytes([xor8(addr)]))
        self.ser.flush()
        self._expect_ack(context)

    ## @brief Read one block of bytes from STM32 memory.
    #  @details
    #  The ROM Read Memory command can read flash, system memory, SRAM, or other
    #  readable address ranges exposed by the chip, but this script uses it for
    #  user-flash dumps. The target must advertise command 0x11 and readout
    #  protection must allow the requested range. The bootloader acknowledges the
    #  command, the address, and the length request before returning raw data.
    #  @param address Absolute source address for the first byte.
    #  @param length Number of bytes to read, from 1 to 256 inclusive.
    #  @return Bytes read from the target memory range.
    #  @throws ValueError if length is outside the ROM packet range.
    #  @throws BootloaderError if the ROM rejects the command, address, or length.
    def read_memory(self, address: int, length: int) -> bytes:
        if not (1 <= length <= 256):
            raise ValueError("Read block must be 1..256 bytes")

        self._command(0x11, "READ MEMORY")
        self._send_address(address, "READ MEMORY address")

        n = length - 1
        self.ser.write(bytes([n, n ^ 0xFF]))
        self.ser.flush()
        self._expect_ack(f"READ MEMORY length at 0x{address:08X}")
        return self._read_exact(length, f"READ MEMORY data at 0x{address:08X}")

    ## @brief Mass erase internal flash using the best erase command available.
    #  @details
    #  Newer bootloaders commonly advertise Extended Erase (0x44), which supports
    #  a 16-bit page count and the special 0xFFFF global erase code. Older ROMs
    #  may only support Erase (0x43), where 0xFF requests global erase. Extended
    #  Erase is preferred when present because it is the more capable protocol.
    #  @param commands Command list returned by get().
    #  @throws BootloaderError if neither erase command is supported or ACKed.
    def erase_mass(self, commands: list[int]) -> None:
        if 0x44 in commands:
            print("Mass erase using Extended Erase (0x44)...")
            self._command(0x44, "EXTENDED ERASE")
            # 0xFFFF = global mass erase, checksum = 0xFF ^ 0xFF = 0x00.
            self.ser.write(b"\xFF\xFF\x00")
            self.ser.flush()
            self._expect_ack("EXTENDED ERASE mass erase")
            return

        if 0x43 in commands:
            print("Mass erase using Erase (0x43)...")
            self._command(0x43, "ERASE")
            # 0xFF = global erase, checksum byte = 0x00.
            self.ser.write(b"\xFF\x00")
            self.ser.flush()
            self._expect_ack("ERASE mass erase")
            return

        raise BootloaderError("Bootloader reports neither Erase nor Extended Erase support")

    ## @brief Write one aligned block of bytes to STM32 memory.
    #  @details
    #  The ROM Write Memory command accepts at most 256 data bytes per packet.
    #  This target's flash programming path expects word-aligned data, so callers
    #  pad chunks to a 4-byte boundary before calling this method. Packet length
    #  is encoded as len(data) - 1, then the length byte and data bytes are XOR
    #  checksummed together.
    #  @param address Absolute destination address for the first byte.
    #  @param data 1..256 bytes, padded to a 4-byte multiple.
    #  @throws ValueError if the caller supplies a block the ROM should not write.
    #  @throws BootloaderError if the ROM rejects the command, address, or data.
    def write_memory(self, address: int, data: bytes) -> None:
        if not (1 <= len(data) <= 256):
            raise ValueError("Write block must be 1..256 bytes")
        if len(data) % 4 != 0:
            raise ValueError("Write block length must be a multiple of 4")

        self._command(0x31, "WRITE MEMORY")
        self._send_address(address, "WRITE MEMORY address")

        n = len(data) - 1
        packet = bytes([n]) + data
        self.ser.write(packet + bytes([xor8(packet)]))
        self.ser.flush()
        self._expect_ack(f"WRITE MEMORY data at 0x{address:08X}")

    ## @brief Ask the bootloader to jump to an application entry address.
    #  @details
    #  The GO command transfers execution without changing BOOT0. For typical STM32
    #  applications, the address should be the flash vector table base.
    #  @param address Absolute address passed to the ROM GO command.
    #  @throws BootloaderError if the command or address is rejected.
    def go(self, address: int) -> None:
        self._command(0x21, "GO")
        self._send_address(address, "GO address")


## @brief Split firmware bytes into ROM Write Memory packet-sized chunks.
#  @details
#  The STM32 ROM can accept up to 256 bytes in one Write Memory packet. The final
#  chunk may be shorter than that, so it is padded with 0xFF until its length is a
#  multiple of 4. Padding with 0xFF matches the erased flash state and keeps the
#  write aligned without introducing programmed zero bytes beyond the image tail.
#  @param data Complete firmware image bytes.
#  @param chunk_size Maximum chunk size; defaults to the ROM protocol maximum.
#  @return Iterator yielding (offset_from_image_base, padded_chunk_bytes).
def chunk_flash_data(data: bytes, chunk_size: int = 256):
    for offset in range(0, len(data), chunk_size):
        chunk = data[offset : offset + chunk_size]
        if len(chunk) % 4:
            chunk += b"\xFF" * (4 - (len(chunk) % 4))
        yield offset, chunk


## @brief Read a contiguous memory range through repeated ROM Read Memory packets.
#  @details
#  The ROM Read Memory command has the same 256-byte packet ceiling as Write
#  Memory. This helper hides that packet loop and yields chunks with offsets so
#  callers can stream a dump directly to disk while still reporting progress.
#  @param bl Synchronized STM32 ROM bootloader client.
#  @param address Absolute start address to read.
#  @param length Total byte count to retrieve.
#  @param chunk_size Maximum read packet size; defaults to the ROM protocol max.
#  @return Iterator yielding (offset_from_start_address, chunk_bytes).
def read_flash_data(bl: STM32UartBootloader, address: int, length: int, chunk_size: int = 256):
    remaining = length
    offset = 0

    while remaining:
        read_len = min(chunk_size, remaining)
        chunk = bl.read_memory(address + offset, read_len)
        yield offset, chunk
        offset += len(chunk)
        remaining -= len(chunk)


## @brief Decide whether a pyserial open failure may be temporary.
#  @details
#  A serial port that is already held by another process often reports EBUSY,
#  "resource busy", or a lock/exclusive-access failure. Those cases are worth
#  retrying briefly because the other process may be closing. Permission errors
#  and missing-device errors are not treated as retryable.
#  @param exc Exception raised while opening the serial port.
#  @return True when the error text looks like a transient busy/open conflict.
def is_retryable_serial_open_error(exc: Exception) -> bool:
    text = str(exc).lower()
    return any(
        marker in text
        for marker in (
            "busy",
            "resource temporarily unavailable",
            "temporarily unavailable",
            "could not exclusively lock",
            "exclusive access",
            "device or resource busy",
        )
    )


## @brief Open the UART with retries for transient busy-port failures.
#  @details
#  The serial port is opened before BOOT0/reset are changed so a busy port does
#  not leave the target sitting in bootloader mode. On POSIX pyserial versions
#  that support it, exclusive=True is requested to avoid sharing the UART with
#  another serial monitor or service.
#  @param port Serial device path such as /dev/serial0.
#  @param baud UART baud rate.
#  @param timeout_s Read/write timeout in seconds.
#  @param attempts Maximum open attempts before giving up.
#  @param retry_delay_s Delay between retryable open attempts.
#  @return Open pyserial Serial object.
#  @throws BootloaderError when the port cannot be opened.
def open_serial_port(
    port: str,
    baud: int,
    timeout_s: float,
    attempts: int = DEFAULT_SERIAL_OPEN_ATTEMPTS,
    retry_delay_s: float = DEFAULT_SERIAL_OPEN_DELAY_S,
):
    last_error = None

    for attempt in range(1, attempts + 1):
        try:
            try:
                return serial.Serial(
                    port,
                    baud,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_EVEN,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=timeout_s,
                    write_timeout=timeout_s,
                    exclusive=True,
                )
            except TypeError:
                # Older pyserial releases do not accept exclusive=. They still
                # work for flashing, but cannot request OS-level exclusive access.
                return serial.Serial(
                    port,
                    baud,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_EVEN,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=timeout_s,
                    write_timeout=timeout_s,
                )
        except serial.SerialException as exc:
            last_error = exc
            if attempt < attempts and is_retryable_serial_open_error(exc):
                print(
                    f"Serial port {port} is busy; retrying open "
                    f"{attempt}/{attempts} in {retry_delay_s:.1f}s..."
                )
                time.sleep(retry_delay_s)
                continue
            break

    if last_error is not None and is_retryable_serial_open_error(last_error):
        raise BootloaderError(
            f"Serial port {port} is still busy after {attempts} attempts. "
            "Close any serial monitor, REPL, getty/serial console, or previous "
            "flashing process using the UART, then retry."
        ) from last_error

    raise BootloaderError(f"Failed to open serial port {port}: {last_error}") from last_error


## @brief Command-line entry point for the Artemis flashing workflow.
#  @details
#  main() owns the user-visible flow: parse arguments, either load firmware or
#  configure a flash dump, optionally control GPIO boot mode, create the serial
#  connection, run the STM32 ROM bootloader protocol, and finally restart the
#  application. Protocol-specific byte operations stay inside STM32UartBootloader
#  so this function reads as the flashing/dumping sequence.
#  @param argv Optional argument list for tests or programmatic invocation. When
#  None, argparse reads sys.argv.
#  @return Process exit code: 0 on success.
#  @throws BootloaderError for validation or ROM protocol failures.
#  @throws serial.SerialException for serial-port open/read/write failures.
def main(argv: list[str] | None = None) -> int:
    raw_argv = list(sys.argv[1:] if argv is None else argv)

    # Lightweight reset command that only uses GPIO control and does not require
    # opening UART or providing a firmware image.
    if raw_argv and raw_argv[0] == "reset":
        reset_parser = argparse.ArgumentParser(
            prog="artemis_flash.py reset",
            description="Reset Artemis STM32F030CCT6 using Raspberry Pi GPIO BOOT0/NRST lines",
        )
        reset_parser.add_argument(
            "--bootloader",
            action="store_true",
            help="Reset with BOOT0 high so the chip enters the ROM bootloader",
        )
        reset_args = reset_parser.parse_args(raw_argv[1:])

        if reset_args.bootloader:
            enter_bootloader()
        else:
            exit_bootloader_and_run_app()

        print("Done.")
        return 0

    # Step 1: Collect all user choices before touching hardware. This keeps
    # argument errors cheap and avoids leaving the board in bootloader mode after
    # a simple CLI mistake.
    parser = argparse.ArgumentParser(
        description="Flash Artemis STM32F030CCT6 over UART bootloader",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "examples:\n"
            "  Flash an ELF image:\n"
            "    python3 tools/artemis_flash.py build/artemis.elf\n"
            "\n"
            "  Dump the full 256 KiB STM32F030CCT6 flash into a raw binary file:\n"
            "    python3 tools/artemis_flash.py --dump current_flash.bin --dump-size 0x40000\n"
            "\n"
            "  Reset the chip so it boots user flash:\n"
            "    python3 tools/artemis_flash.py reset"
        ),
    )
    parser.add_argument("firmware", nargs="?", type=pathlib.Path, help=".bin or .elf firmware image")
    parser.add_argument("--port", default=DEFAULT_PORT, help=f"UART device, default {DEFAULT_PORT}")
    parser.add_argument("--baud", type=int, default=460800, help="UART baud rate, default 460800")
    parser.add_argument("--retry-baud", type=int, help="Retry a failed managed flash once at this baud rate")
    parser.add_argument("--address", type=parse_u32, default=FLASH_BASE, help="Base address for .bin or dump, default 0x08000000")
    parser.add_argument("--timeout", type=float, default=1.0, help="Serial timeout in seconds")
    parser.add_argument("--serial-open-attempts", type=int, default=DEFAULT_SERIAL_OPEN_ATTEMPTS, help=f"UART open attempts, default {DEFAULT_SERIAL_OPEN_ATTEMPTS}")
    parser.add_argument("--serial-open-delay", type=float, default=DEFAULT_SERIAL_OPEN_DELAY_S, help=f"Delay between retryable UART open attempts, default {DEFAULT_SERIAL_OPEN_DELAY_S}s")
    parser.add_argument("--dump", type=pathlib.Path, help="Read target flash into this .bin file instead of flashing")
    parser.add_argument("--dump-size", type=parse_u32, help="Number of bytes to read when using --dump")
    parser.add_argument("--no-erase", action="store_true", help="Do not mass erase before flashing")
    parser.add_argument("--no-reset", action="store_true", help="Do not toggle BOOT0/reset before/after flashing")
    parser.add_argument("--go", action="store_true", help="Use bootloader GO command after flashing instead of reset-to-run")
    args = parser.parse_args(raw_argv)

    dumping = args.dump is not None

    if args.retry_baud is not None and (args.retry_baud <= 0 or dumping or args.no_reset or args.go):
        parser.error("--retry-baud requires a positive baud rate and a managed firmware flash")

    if args.serial_open_attempts <= 0:
        parser.error("--serial-open-attempts must be greater than zero")
    if args.serial_open_delay < 0:
        parser.error("--serial-open-delay must be zero or greater")

    if dumping:
        if args.firmware is not None:
            parser.error("firmware argument cannot be used with --dump")
        if args.dump_size is None:
            parser.error("--dump-size is required with --dump")
        if args.dump_size <= 0:
            parser.error("--dump-size must be greater than zero")
        if args.go:
            parser.error("--go cannot be used with --dump")
        if args.dump.is_dir():
            parser.error("--dump must name a file, not a directory")
        if not args.dump.parent.exists():
            parser.error(f"--dump parent directory does not exist: {args.dump.parent}")

        print(f"Dump:  {args.dump}")
        print(f"Base:  0x{args.address:08X}")
        print(f"Size:  {args.dump_size} bytes")
        image = None
    else:
        if args.firmware is None:
            parser.error("firmware is required unless --dump is used")

        # Step 2a: Normalize .bin/.elf input into a contiguous address+bytes
        # image so the flashing loop does not need format-specific branches.
        image = load_image(args.firmware, args.address)

        # STM32 flash writes are word-oriented on this target path. The chunks are
        # padded later, but the starting address itself must already be word aligned.
        if image.base_address % 4:
            raise BootloaderError(f"Base address must be 4-byte aligned, got 0x{image.base_address:08X}")

        print(f"Image: {args.firmware} ({image.source})")
        print(f"Base:  0x{image.base_address:08X}")
        print(f"Size:  {len(image.data)} bytes")

    if serial is None:
        raise BootloaderError("Serial support requires: python3 -m pip install pyserial")

    try:
        program_target(args, image, dumping)
    except EXPECTED_ERRORS as exc:
        if args.retry_baud is None or args.retry_baud == args.baud:
            raise
        print(f"ERROR: {exc}", file=sys.stderr)
        print(f"Retrying firmware flash at {args.retry_baud} baud...")
        args.baud = args.retry_baud
        program_target(args, image, dumping)

    print("Done.")
    return 0


@contextmanager
def bootloader_session(args: argparse.Namespace):
    entered_bootloader = False
    try:
        # Step 3: Open the serial port before touching BOOT0/reset. If the UART is
        # busy because a serial monitor, console, or previous process still owns it,
        # fail or retry here while the target is still in its current boot state.
        with open_serial_port(
            args.port,
            args.baud,
            args.timeout,
            attempts=args.serial_open_attempts,
            retry_delay_s=args.serial_open_delay,
        ) as ser:
            # Step 4: Unless the caller is manually controlling BOOT0/reset, force
            # the STM32 into system-memory boot mode after the UART is ready.
            if not args.no_reset:
                entered_bootloader = True
                enter_bootloader()

            yield ser
    except BaseException:
        if entered_bootloader:
            try:
                exit_bootloader_and_run_app()
            except Exception as exc:
                print(f"ERROR: Unable to reset STM32 after flash failure: {exc}", file=sys.stderr)
        raise

    if entered_bootloader and not args.go:
        exit_bootloader_and_run_app()


def program_target(args: argparse.Namespace, image: Image | None, dumping: bool) -> None:
    with bootloader_session(args) as ser:
        bl = STM32UartBootloader(ser, timeout_s=args.timeout)

        # Step 5: Send the bootloader autobaud sync byte and wait for ACK.
        print("Synchronising...")
        bl.sync(reset_target=enter_bootloader if not args.no_reset else None)

        # Step 6: Query diagnostics before modifying flash. The command list also
        # determines which erase command this ROM revision supports.
        version, commands = bl.get()
        print(f"Bootloader protocol version: 0x{version:02X}")
        print("Supported commands:", " ".join(f"0x{c:02X}" for c in commands))

        # GET ID is useful but not essential to the programming path, so warn and
        # continue if this target/connection refuses it.
        try:
            chip_id = bl.get_id()
            print(f"Chip ID: 0x{chip_id:04X}")
        except BootloaderError as exc:
            print(f"Warning: GET ID failed: {exc}")

        if dumping:
            if 0x11 not in commands:
                raise BootloaderError("Bootloader does not report Read Memory (0x11) support")

            # Step 7a: Stream the requested flash range to disk. The bootloader
            # can read bytes, but it cannot infer the application image length.
            total = args.dump_size
            read = 0
            with args.dump.open("wb") as out:
                for offset, chunk in read_flash_data(bl, args.address, total):
                    out.write(chunk)
                    read = min(offset + len(chunk), total)
                    pct = (read / total) * 100
                    print(f"\rReading: {read}/{total} bytes ({pct:5.1f}%)", end="", flush=True)

            print("\nDump complete.")
        else:
            assert image is not None

            # Step 7b: Start from a clean flash image unless the caller explicitly
            # wants to preserve existing contents outside overwritten addresses.
            if not args.no_erase:
                bl.erase_mass(commands)

            total = len(image.data)
            written = 0

            # Step 8: Program flash linearly. chunk_flash_data() yields offsets
            # from the image base, so the absolute STM32 write address is base + offset.
            for offset, chunk in chunk_flash_data(image.data):
                bl.write_memory(image.base_address + offset, chunk)
                written = min(offset + len(chunk), total)
                pct = (written / total) * 100 if total else 100.0
                print(f"\rWriting: {written}/{total} bytes ({pct:5.1f}%)", end="", flush=True)

            print("\nFlash complete.")

            # Step 9a: Optional software jump through the bootloader. This leaves
            # the physical BOOT0/reset lines untouched, which can be useful on
            # fixtures where reset control is not available or should not be toggled.
            if args.go:
                print(f"Jumping to application at vector table 0x{image.base_address:08X}...")
                bl.go(image.base_address)



## @brief Process entry point with user-friendly error reporting.
#  @details
#  BootloaderError and pyserial failures are expected operational errors, so they
#  are printed without a Python traceback. Unexpected exceptions still surface
#  normally for debugging.
if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except EXPECTED_ERRORS as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
