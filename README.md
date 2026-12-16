# Artemis firmware runtime (Rev-E)

[Contributing](CONTRIBUTING.md) · [Software licence and exceptions](COPYING/COMMUNITY.md)

The `main` branch ships the Rev-E firmware image and the runtime dependencies
used by Launchpad, Groovebox, and Houston at the existing `artemis-fw` path.
The runtime here includes host tools and a prebuilt STM32 image. See [the scope of the software licence](COPYING/COMMUNITY.md) and `manifest.json`. The source revision and build state of this image have not been established.

## Runtime contract

The complete application-facing contract is:

| Path | Consumer | Purpose |
| --- | --- | --- |
| `main.sh` | Launchpad/image helpers | Stable `init`, `flash`, `reset`, and `creset` dispatcher |
| `tools/flash.sh` | Launchpad/image helpers | Select and flash the shipped image |
| `tools/reset.sh` | Launchpad, Houston | Reset the STM32 into user firmware |
| `tools/creset.sh` | Artemis OS helper | Hard-reset the codec over I2C |
| `tools/init.sh` | Image initialization, Houston | Create the flashing-tool virtual environment |
| `requirements.txt` | `tools/init.sh` | Python packages needed for UART flashing and ELF loading |
| `stm32cube/artemis-fw/images/artemis-fw_1_0.bin` | Launchpad/image helpers | Release firmware image |
| `stm32cube/artemis-fw/tools/artemis_flash.py` | Flash/reset wrappers | STM32 ROM bootloader and GPIO implementation |
| `stm32cube/artemis-fw/tools/artemis_acp.py` | Launchpad, Groovebox, Houston | Shared ACP framing, serial client, events, routes, LEDs, mixer, control and MIDI bridge |
| `DOCS/state_codes/8bit_code_mapping.json` | Houston, ACP bridge | Route state-to-slot mapping |
| `DOCS/state_codes/iov_code_mapping.json` | Houston contract check | I/O route contract validation |

The Python applications dynamically import `artemis_acp.py` from its legacy
path, so the nested `stm32cube/artemis-fw` directories are intentional. Houston
also reads both JSON mappings directly. Launchpad's firmware updater requires
an executable root `main.sh` and discovers the image under the legacy `images`
path.

No named application imports `artemis_driver.py`, invokes `acpcli.sh`, reads the
protocol documentation or help text, executes the canned `.acp` scripts, or
uses the firmware source and test trees. Those files are therefore outside the
runtime boundary.

## Installation

Install the submodule directory at the path currently used for `artemis-fw`, or
point the applications at it with their existing environment variables:

```bash
export ARTEMIS_FW_ROOT=/path/to/artemis-fw
export HOUSTON_ARTEMIS_FW_ROOT=/path/to/artemis-fw
export LAUNCHPAD_ARTEMIS_FW_ROOT=/path/to/artemis-fw
export GROOVEBOX_ARTEMIS_FW_ROOT=/path/to/artemis-fw
```

On device images the intended arrangement remains:

```text
/home/artemis/artemis-fw -> <application root>/src/artemis-fw
```

Initialize the isolated flashing environment once:

```bash
./main.sh init
```

The host applications need `pyserial` in their own Python environment when
they import the ACP bridge directly. `./main.sh init` creates a separate local
environment with `pyserial`, `pyelftools`, and `gpiod` for flashing.

## Device operations

```bash
./main.sh flash
./main.sh reset
./main.sh creset
```

`flash` uses the shipped `artemis-fw_1_0.bin`. Set `ARTEMIS_FW_IMAGE` to override image
selection.

The artifact checksum is recorded in `manifest.json`. Its source revision remains unverified.
