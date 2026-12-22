# Cyclo containers

Use a clean checkout, Bash 4 or later and a local Docker Engine with
BuildKit and the Docker Compose plugin (`up --wait`). Run as a regular
user with access to the engine. No host Arm compiler, Node.js, Python,
USB device, Git submodule or pre-existing Docker volume is required.

## First run

From the repository root, with internet access for the initial build, run

```sh
./docker/container.sh build
./docker/container.sh start
./docker/container.sh doctor
./docker/container.sh enter -- make -j4 check
./docker/container.sh enter -- make -j4 transfer-test
./docker/container.sh stop
```

`check` runs the host tests and verifies five application and bootloader
pairs. `transfer-test` uses a simulated device. Both commands run offline.
To work interactively, run `./docker/container.sh enter`, then `exit`
when finished. The shell service stays up until `stop`.

To build a [candidate application ZIP](releases.md#prepare-a-candidate),
run `./docker/container.sh enter -- make package` in a regular Git clone.
This command exports committed HEAD and installs the SDK again in that
archive. The development image supplies the locked npm cache so the
second installation works offline. Commit changes to the SDK lockfile
and rerun setup before packaging. The archive must use the same lockfile
as the image.

| Command | Effect |
| --- | --- |
| `help` | Print the commands without contacting Docker. |
| `setup` | Build missing or stale images and check them in disposable offline containers. Repeat to check the same install. |
| `build` | Run Docker Compose builds explicitly, reusing cached layers. |
| `doctor` | Check the Compose configuration, output permissions, local image versions and installed tools. Never pull, build or open a board. |
| `start` | Start the development container for this directory. Build the image if missing or stale. |
| `enter [-- COMMAND]` | Start if needed and run Bash or a command in `/work`. |
| `stop` | Remove this directory's development container. Keep local images and host build outputs. |
| `device` | Run one disposable device container. The default command checks tools and packs. |

`build`, `setup` and `doctor` accept `--device` to include the device
image. Only `setup` and `build` prepare that image.

## Compose builds

The launcher uses [docker/docker-compose.yml](../docker/docker-compose.yml)
and [docker/Dockerfile](../docker/Dockerfile) with the repository root as
the build context. Both images are built locally.

| Compose service | Build target | Default local tag | Runtime |
| --- | --- | --- | --- |
| `cyclo_firmware` | `dev` | `robotis/cyclo-firmware:latest` | `cyclo_firmware_dev` |
| `cyclo_firmware_device` | `device` | `robotis/cyclo-firmware-device:latest` | Disposable, opt-in |

To build directly with Compose, choose the command for the images you
need. The first builds the development image. The second builds both.

```sh
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml --profile device build
```

Start the container with `./docker/container.sh start` after either build.
On a fresh clone, `docker compose up` can create the SDK mount points as
root. The launcher creates them as your user, passes your UID and GID to
Compose and checks which checkout owns the container. Run
`./docker/container.sh enter` to open the shell. After building both
images, run `./docker/container.sh doctor --device` to verify both offline.

For a second checkout, set a distinct `DOCKER_NAME_SUFFIX` in its shell
before building. The suffix applies to the project, container and both
image names. Keep it set through `stop`. Use lowercase letters, digits,
underscores or hyphens. Names starting with `-device` are reserved.

```sh
export DOCKER_NAME_SUFFIX=_second
./docker/container.sh start
./docker/container.sh enter -- make -j4 check
./docker/container.sh stop
unset DOCKER_NAME_SUFFIX
```

## Build without Compose

The [build image](../docker/Dockerfile) includes the host tools, Arm GNU
Toolchain 14.3.Rel1 and the SDK build tools. Build it once, then mount a
fresh checkout. The check runs offline and writes build files as your user.

```sh
docker build -t cyclo-firmware-build:local --target build -f docker/Dockerfile .
docker run --rm --user "$(id -u):$(id -g)" --network=none \
  --mount "type=bind,src=$PWD,dst=/work" \
  cyclo-firmware-build:local make -j8 check
```

Replace `check` with `BOARD=k1_hat_h5-rev07 app` to build one application.
Use a clean checkout when switching between Docker and native builds.
CMake caches absolute paths.

To test the updater in Docker, install the locked SDK dependencies once
with network access. The simulated transfers can then run offline.

```sh
docker run --rm --user "$(id -u):$(id -g)" \
  --mount "type=bind,src=$PWD,dst=/work" \
  cyclo-firmware-build:local npm --prefix tools/sdk ci --ignore-scripts
docker run --rm --user "$(id -u):$(id -g)" --network=none \
  --mount "type=bind,src=$PWD,dst=/work" \
  cyclo-firmware-build:local make -j8 transfer-test
```

## Optional device tools

```sh
./docker/container.sh setup --device
./docker/container.sh doctor --device
./docker/container.sh enter -- make BOARD=k1_hat_c5-rev07 app
./docker/container.sh device --files products/k1_hat_c5/app/build/rev07 \
  -- cyclo-firmware inspect /files/k1_hat_c5_rev07.bin
```

The device image contains the compiled SDK, `cyclo-firmware` CLI,
`verify-firmware` [manifest checker](../tools/verify_firmware.py), Arm
objcopy, libusb, pyserial and pyOCD. `doctor --device` checks both
archives and resolves `stm32c532cc` and `stm32h562agix` using
[local packs](https://pyocd.io/docs/target_support.html#manual-pack-usage).
The check loads the same flash algorithms used for provisioning with an
offline probe. Hardware, SWD and wiring require separate validation.

The runtime starts without a checkout, USB devices or network access.
`--files DIR` mounts one firmware directory read-only at `/files`.
Use a dedicated directory containing only the files the command needs.
The launcher rejects device nodes and Unix sockets in this directory.

Use the [flashing guide](flashing.md) for the six installed commands,
app transfers and ST-LINK operation. The optional `device --ethernet`
flag enables normal Docker bridge networking for that command. It permits
outbound traffic, so run on a dedicated network when connecting a HAT.
The development shell and doctor stay offline. A fixed device mapping
cannot follow a re-enumerating H5 control port.

### Select a USB endpoint on Linux

1. Match a serial adapter by its `/dev/serial/by-id/` link or identify
   a particular ST-LINK by its serial number and current bus/device path.
   Confirm that another application is not using the endpoint.
2. Run the host permission check below with your actual path. It resolves
   the link and checks access without opening or mapping the device.
3. If access is denied, check the device's group with `ls -l` on the
   resolved path. Ask the host administrator to grant the user access
   through the serial group or a device-specific udev rule. Start a new
   login session after a group change. Do not run the launcher with sudo.

```sh
port=/dev/ttyUSB0  # example only
./docker/container.sh doctor --device --usb "$port"
./docker/container.sh device --usb "$port" -- cyclo-firmware list-ports --json
```

`--usb` accepts a Linux `ttyUSB`, `ttyACM` or `/dev/bus/usb/BBB/DDD`
character device. Repeat the option for additional endpoints. The command
sees the resolved node path and its group. Check the identity again and
start a new command after reconnecting a device. USB bus numbers can
change. Granting a node allows the selected tool to communicate with it.

| Host | Firmware build and simulated transfer | Direct USB |
| --- | --- | --- |
| Linux amd64, local Docker Engine | Tested with non-root user and standard UID mapping | Permission and selection checks only. Hardware test pending. |
| Linux arm64 | Toolchain and wheel pins included. Execution pending. | Untested |
| Docker Desktop or remote daemon | Local bind mounts and UID mapping unverified | Unsupported by this launcher |

## What persists

The [Compose service](../docker/docker-compose.yml) binds the checkout at
`/work` under your UID and GID. It has no external network, added devices,
Docker socket or Linux capabilities. Only the checkout and temporary
filesystems are writable. The SDK's `dist` and `node_modules` directories
are covered by temporary mounts, populated from the image at startup.
Existing host contents stay intact. An empty mount point may remain on
the host after stopping. Use a separate clean checkout when switching
between native and Docker builds because CMake caches absolute paths.

The tags stay fixed across builds. Each image contains
`/opt/cyclo/image-key`, a [checksum](../docker/image-key.sh) of its
platform, stage, build files, SDK and other inputs. The launcher
compares this value to the checkout before use. After changing those
inputs, run `setup` with network access before going offline. Firmware
sources are read directly from the checkout.

Debian package versions can vary between builds. To distribute an image,
record its actual digest and review component licenses and notices.

## Maintenance and tests

- The [Dockerfile](../docker/Dockerfile) pins the Node base by digest
  and checks the Arm GNU 14.3.Rel1 archive for the selected architecture.
- Update [Python dependencies](../docker/requirements.txt) by downloading
  wheels with `python3 -m pip download --only-binary=:all: pyocd==VERSION pyserial==VERSION`
  under CPython 3.13 in clean Linux amd64 and arm64 environments. Review
  both dependency sets, pin every version and include the SHA-256 from
  `python3 -m pip hash` for each accepted wheel. The build checks hashes
  and runs `pip check`.
- Review vendor terms and checksums before changing
  [pack versions](../docker/packs.sha256). The build retrieves intact
  [ST C5 2.1.0](https://www.keil.arm.com/packs/stm32c5xx_dfp-stmicroelectronics/)
  and [Keil H5 2.3.1](https://www.keil.arm.com/packs/stm32h5xx_dfp-keil/)
  archives directly. Keep the C5 `LICENSE.md` and `LICENSE.html` and the
  H5 `LICENSE` with their contents. No archive is committed here.
- Stage your changes and run `./docker/test.sh` to test the Git index in a
  temporary checkout. It checks container setup, offline builds, simulated
  transfers and provisioning plans without accessing hardware.
