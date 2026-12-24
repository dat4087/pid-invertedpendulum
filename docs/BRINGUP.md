# BeagleBone Blue rotary pendulum bring-up

Status: planned procedure; it has not yet been executed on the physical
pendulum. This is the production bring-up path. Historical STM32 material is
preserved on the `original-STM32` branch.

The authoritative test ledger, required measurements, and result-recording
rules are in the [characterization plan](CHARACTERIZATION_PLAN.md).

Do not connect motor power until the unpowered sensor checks pass. Do not
attempt balance until the bounded native motor service, independent motor-power
cutoff, watchdog, logging, and fault tests have passed.

## Table of contents

- [1. Required hardware](#1-required-hardware)
- [2. Proposed I/O allocation](#2-proposed-io-allocation)
- [3. Inspect and record the board](#3-inspect-and-record-the-board)
- [4. Install and identify the software baseline](#4-install-and-identify-the-software-baseline)
  - [4.1 Reproduced board baseline](#41-reproduced-board-baseline)
  - [4.2 User, SSH, and time setup](#42-user-ssh-and-time-setup)
    - [4.2.1 Mac SSH alias and repository checkout](#421-mac-ssh-alias-and-repository-checkout)
  - [4.3 Retired Debian repository configuration](#43-retired-debian-repository-configuration)
  - [4.4 Native development and diagnostic packages](#44-native-development-and-diagnostic-packages)
  - [4.5 Robot Control Library verification](#45-robot-control-library-verification)
  - [4.6 VS Code Remote SSH compatibility](#46-vs-code-remote-ssh-compatibility)
  - [4.7 Final environment checks](#47-final-environment-checks)
- [5. Verify safe boot and shutdown](#5-verify-safe-boot-and-shutdown)
  - [5.1 Verify lease and watchdog layers](#51-verify-lease-and-watchdog-layers)
- [6. Pendulum ADC bring-up](#6-pendulum-adc-bring-up)
- [7. Encoder bring-up](#7-encoder-bring-up)
- [8. Implement the bounded native hardware service](#8-implement-the-bounded-native-hardware-service)
- [9. First powered motor test](#9-first-powered-motor-test)
- [10. Characterization and model update](#10-characterization-and-model-update)
- [11. Closed-loop bring-up gates](#11-closed-loop-bring-up-gates)

## 1. Required hardware

- BeagleBone Blue with a supported BeagleBoard Debian image;
- current-limited 2S-compatible supply or battery arrangement;
- fuse selected for the actual wiring and approximately 1 A Blue motor
  connector limit;
- accessible physical motor-power cutoff;
- independent watchdog-controlled motor-power disconnect for autonomous use;
- motor/encoder and potentiometer adapter harness described in the architecture
  document;
- external current measurement for characterization;
- USB or network access for development; and
- eye protection and a mechanically clear test area.

The onboard motor output is normally limited to the 2S battery rail,
approximately 6 to 8.4 V. The 9 to 18 V barrel input does not make the motor
output a 12 V interface.

## 2. Proposed I/O allocation

| Function | BeagleBone Blue resource | Connector signals |
| --- | --- | --- |
| Motor | `M1` | two-pin JST-ZH H-bridge output |
| Motor encoder | `E1` / eQEP0 | GND, 3.3 V, A, B |
| Pendulum potentiometer | `AIN0` | ADC GND, VDD_ADC 1.8 V, AIN0 |
| Supply monitoring | onboard battery ADC | `rc_adc_batt()` |

The original mechanism connector cavity order is not confirmed. Identify motor
leads by resistance and verify every encoder and potentiometer conductor before
building the adapter. BeagleBone inputs are not 5 V tolerant. Verify that the
motor encoder operates at 3.3 V or install a suitable buffer/level shifter.

## 3. Inspect and record the board

With all power disconnected:

1. Photograph the Blue, adapter, mechanism connectors, and every pin-1 view.
2. Record the Blue revision and visible board identifiers.
3. Inspect for damage, solder bridges, loose weights, slip-ring damage, and
   mechanical interference throughout multiple complete rotations.
4. Continuity-test all grounds and adapter connections.
5. Verify that motor leads are isolated from encoder and ADC conductors.
6. Record fuse, wire gauge, connector types, supply limit, and watchdog wiring.

## 4. Install and identify the software baseline

### 4.1 Reproduced board baseline

The development environment established on 2026-12-16 uses this baseline:

| Component | Installed value |
| --- | --- |
| Board image | BeagleBoard.org Debian Buster IoT Image 2023-07-01 |
| Distribution | Debian GNU/Linux 10 (buster) |
| Architecture | `armhf` / ARMv7l, 32-bit |
| Kernel | `4.19.94-ti-r74`, PREEMPT |
| glibc | 2.28 |
| libstdc++ ABI | through `GLIBCXX_3.4.25` |
| Binutils | 2.31.1 |
| Robot Control Library | 1.0.5 |
| Development swap | 1 GiB `/var/swapfile`, swappiness 10 |
| Host name | `beaglebone`, advertised as `beaglebone.local` by mDNS |
| Development user | A dedicated non-default account with `sudo`, `dialout`, `i2c`, and `gpio` groups |

This is a reproducible legacy baseline, not a recommendation to expose Debian
10 directly to the Internet. Buster is end-of-life and receives no normal
Debian security maintenance. Keep the Blue on a trusted development network,
record any package or kernel change, and evaluate a newer BeagleBoard image
before deployment outside that environment. Do not perform a general
`apt upgrade` during hardware characterization because a kernel, device-tree,
or Robot Control Library change can alter hardware behavior.

Before changing a newly imaged board, capture its baseline:

```sh
cat /etc/os-release
cat /etc/dogtag
uname -a
dpkg --print-architecture
rc_version
```

Also record the image download URL and checksum, boot medium, BeagleBone board
revision, Git commit, and any kernel or device-tree changes.

### 4.2 User, SSH, and time setup

The commands below assume the image's initial `debian` account and should be
run before disabling any default credentials:

```sh
DEVELOPMENT_USER=developer
sudo adduser "$DEVELOPMENT_USER"
sudo usermod -aG sudo,adm,dialout,systemd-journal,i2c,gpio "$DEVELOPMENT_USER"
sudo systemctl enable --now ssh
```

Configure an SSH key on the development Mac and verify noninteractive access:

```sh
ssh-keygen -t ed25519
DEVELOPMENT_USER=developer
ssh-copy-id "$DEVELOPMENT_USER@beaglebone.local"
ssh -o BatchMode=yes "$DEVELOPMENT_USER@beaglebone.local" 'hostname && id'
```

Only generate a new key if an appropriate key does not already exist. The
reproduced board permits passwordless `sudo` for this user; that is convenient
for an isolated bench system but is not required by the project and should be
reviewed against the deployment threat model. To reproduce it, run
`sudo visudo -f /etc/sudoers.d/<development-user>`, replace the placeholder in
the following line with the account name, and retain the file's `0440` mode:

```sudoers
<development-user> ALL=(ALL:ALL) NOPASSWD: ALL
```

Confirm network time before collecting logs:

```sh
timedatectl status
```

#### 4.2.1 Mac SSH alias and repository checkout

Repository automation does not store a board username, password, or key path.
It connects to the PII-free alias `beaglebone-blue`, which each developer
defines locally in `~/.ssh/config` on the Mac:

```sshconfig
Host beaglebone-blue
    HostName beaglebone.local
    User <development-user>
    IdentityFile <private-key-path>
    IdentitiesOnly yes
```

`User` selects the account on the Blue. `IdentityFile` identifies the private
key retained on the Mac; only its public key belongs in the selected account's
`~/.ssh/authorized_keys` on the Blue. Do not commit either the local SSH
configuration or any private key. Protect them with the normal local file
permissions:

```sh
chmod 700 ~/.ssh
chmod 600 ~/.ssh/config
chmod 600 ~/.ssh/id_ed25519  # Or the IdentityFile selected above.
```

Inspect the resolved non-secret connection settings and verify key-only access:

```sh
ssh -G beaglebone-blue | grep -E '^(hostname|user|identityfile) '
ssh -o BatchMode=yes beaglebone-blue 'printf "home=%s\n" "$HOME"; id'
```

The remote tasks require one checkout named `pid-invertedpendulum` directly
inside that selected account's home directory. Create it from the Blue or
through an SSH session:

```sh
ssh beaglebone-blue
cd "$HOME"
GITHUB_ACCOUNT=your-github-account
git clone "https://github.com/$GITHUB_ACCOUNT/pid-invertedpendulum.git" \
  pid-invertedpendulum
cd "$HOME/pid-invertedpendulum"
git switch main
git pull --ff-only
```

For a private repository, configure a read-capable GitHub deploy key or another
approved Git credential on the Blue; do not place a token in the clone URL or
repository files.

The required path is therefore `$HOME/pid-invertedpendulum`, which resolves
according to the account selected by the SSH alias. It is intentionally not a
Mac-style `Documents/GitHub` path. Verify the checkout and commit before using
automation:

```sh
ssh beaglebone-blue \
  'cd "$HOME/pid-invertedpendulum" && pwd && git status --short --branch && git rev-parse HEAD'
```

The tasks in `pixi.toml` express the same assumption as
`cd pid-invertedpendulum` after SSH login. `tools/remote_control_loop_demo.sh`
uses `$HOME/pid-invertedpendulum` explicitly. The Mac and Blue are separate
working copies synchronized through the Git remote; VS Code Remote SSH should
open the Blue copy at this path when editing or debugging on the board.

### 4.3 Retired Debian repository configuration

The image originally refers to Debian mirrors that no longer publish Buster,
causing `apt update` to return HTTP 404 errors. Preserve the original file and
redirect only the retired Debian entries to the archive. Leave the BeagleBoard
`repos.rcn-ee.com` entry unchanged:

```sh
sudo cp /etc/apt/sources.list /etc/apt/sources.list.pre-buster-archive
sudo sed -i \
  -e 's|http://deb.debian.org/debian|http://archive.debian.org/debian|g' \
  -e 's|http://security.debian.org/debian-security|http://archive.debian.org/debian-security|g' \
  /etc/apt/sources.list
sudo apt-get -o Acquire::Check-Valid-Until=false update
```

The resulting active entries for this reproduced environment are:

```text
deb http://archive.debian.org/debian buster main contrib non-free
deb http://archive.debian.org/debian-security buster/updates main contrib non-free
deb http://archive.debian.org/debian buster-updates main contrib non-free
deb [arch=armhf signed-by=/usr/share/keyrings/rcn-ee-archive-keyring.gpg] http://repos.rcn-ee.com/debian/ buster main
```

### 4.4 Native development and diagnostic packages

Install the packages used by this project without upgrading the complete OS:

```sh
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  build-essential cmake ninja-build pkg-config git gdb gdbserver \
  clang-format rsync curl tar ca-certificates \
  python3 python3-dev python3-venv python3-pip python3-setuptools \
  python3-wheel python3-pytest python3-yaml \
  ccache valgrind cppcheck lcov jq tree i2c-tools libcap2-bin
```

The versions installed from the Buster archive are intentionally old but form
a compatible baseline:

| Tool | Reproduced version |
| --- | --- |
| GCC/G++ | 8.3.0 |
| CMake | 3.13.4 |
| Ninja | 1.8.2 |
| Git | 2.20.1 |
| GDB/GDB Server | 8.2.1 |
| Clang Format | 7.0.1 |
| Python | 3.7.3 |
| pip | 18.1 |
| pytest | 3.10.1 |
| PyYAML | 3.13 |
| ccache | 3.6 |
| Valgrind | 3.14.0 |
| Cppcheck | 1.86 |
| LCOV | 1.13 |

On this Debian release the pytest executable is named `pytest-3`; the portable
invocation is `python3 -m pytest`. Use project virtual environments rather than
installing Python packages globally:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip --version
```

Keep NumPy, SciPy, `python-control`, and plotting dependencies on the Mac for
the initial simulator. Install them on the Blue only if a later hardware-side
tool has a demonstrated need.

#### Development swap and build-memory policy

The reproduced Blue has approximately 512 MiB RAM and no swap in its original
image. A clean parallel C++ build exhausted memory and made the board reboot.
Build serially even after adding swap:

```sh
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build
```

Configure a 1 GiB, low-swappiness development safety net as follows:

```sh
sudo cp /etc/fstab /etc/fstab.pre-development-swap
sudo fallocate -l 1G /var/swapfile
sudo chmod 600 /var/swapfile
sudo mkswap /var/swapfile
sudo swapon /var/swapfile
printf '%s\n' '/var/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
printf '%s\n' \
  '# Development OOM safety net; real-time control must not rely on swap.' \
  'vm.swappiness=10' | \
  sudo tee /etc/sysctl.d/90-pid-development-swap.conf
sudo sysctl --system
```

Verify the active and persistent configuration:

```sh
sudo swapon --show
free -h
/sbin/sysctl vm.swappiness
grep -F '/var/swapfile none swap sw 0 0' /etc/fstab
```

The swapfile reduces the chance that development builds or package operations
trigger the out-of-memory killer; it is not part of the real-time design.
`mlockall()` prevents the native controller's pages from being swapped, but
swap traffic from other processes can still introduce latency. Do not build or
perform package operations while controlling hardware, and reject timing data
from any run during which swap usage increased.

### 4.5 Robot Control Library verification

The BeagleBoard image supplies Robot Control Library 1.0.5, including
`/usr/include/robotcontrol.h`, headers under `/usr/include/rc/`, and
`/usr/lib/librobotcontrol.so.1.0.5`. Verify both the runtime and development
interface:

```sh
rc_version
test -f /usr/include/robotcontrol.h
test -e /usr/lib/librobotcontrol.so
printf '%s\n' '#include <robotcontrol.h>' 'int main(){return 0;}' | \
  g++ -std=c++17 -Wall -Wextra -x c++ - -lrobotcontrol -o /tmp/rc-link-test
/tmp/rc-link-test
rm /tmp/rc-link-test
```

The official Robot Control Library is the initial hardware API. Confirm that
the installed version provides ADC, motor, encoder, standby/brake/free-spin,
timing, and process-cleanup functions before relying on API names in the
architecture document.

### 4.6 VS Code Remote SSH compatibility

Development uses VS Code on the Mac with the Microsoft **Remote - SSH**
extension; VS Code installs and manages its server component on the Blue. Do
not install the desktop VS Code application on the board.

Current VS Code Remote Development documentation requires kernel 4.18 or
newer, glibc 2.28 or newer, `GLIBCXX_3.4.25` or newer, binutils 2.29 or newer,
`tar`, OpenSSH server, Bash, and either curl or wget. This board meets those
requirements exactly or above. ARMv7/AArch32 Remote SSH is supported with a
warning that individual extensions containing only x86 native binaries may not
work. See [Remote Development with Linux][vscode-linux].

VS Code 1.151.0 on macOS ARM64 is the recorded client version for this setup.
The board also contains a previously installed ARM VS Code Server 1.85.2 at
commit `8b3775030ed1a69b13e4f4c628c612102e30a681`; this is historical state, not
a version to install or pin manually. A new Remote SSH connection should manage
the server version appropriate to its client. VS Code 1.99 and newer use the
same glibc 2.28 minimum that this image satisfies. Record both sides when
reproducing or diagnosing the setup:

```sh
# On the Mac
code --version

# On the Blue, after the first Remote SSH connection
find ~/.vscode-server/bin -mindepth 1 -maxdepth 1 -type d -print
```

If a current client fails while installing or starting its ARM server, inspect
the Remote SSH output before downgrading. VS Code 1.85.2 is a known historical
fallback for this image, but using an older editor sacrifices security and
extension compatibility and should not be the default solution.

Recommended extensions are C/C++ and CMake Tools, installed on the remote host
when prompted. Verify each extension on ARMv7 rather than assuming that an
x86-only native helper is available.

[vscode-linux]: https://code.visualstudio.com/docs/remote/linux

### 4.7 Final environment checks

```sh
sudo dpkg --audit
systemctl is-enabled ssh
systemctl is-active ssh
gcc --version
cmake --version
ninja --version
python3 --version
python3 -m pytest --version
rc_version
```

All checks must complete without package-database errors. Confirm SSH and time
synchronization without connecting motor power.

## 5. Verify safe boot and shutdown

Keep M1 physically disconnected.

1. Power and reboot the Blue repeatedly.
2. Observe M1 with a meter or oscilloscope and record its boot/reset state.
3. Run the library's board/model and driver diagnostics.
4. Verify orderly shutdown and loss-of-power behavior.
5. Confirm that no startup service automatically enables motors.
6. Bench-test the external watchdog and power disconnect by withholding its
   heartbeat and killing its test process.

The safe state must be defined as a physical outcome, not only a software
command. A crashed process cannot issue STANDBY.

### 5.1 Verify lease and watchdog layers

Keep M1 physically disconnected. The four safety layers and their ownership are
defined in architecture section 10.5; do not treat them as interchangeable.

1. Confirm device identity without opening either watchdog:

   ```sh
   cat /sys/class/watchdog/watchdog0/identity
   cat /sys/class/watchdog/watchdog1/identity
   cat /sys/class/watchdog/watchdog0/state
   cat /sys/class/watchdog/watchdog0/timeout
   cat /sys/class/watchdog/watchdog0/nowayout
   ```

   The reproduced image reports `OMAP Watchdog` for `watchdog0` and
   `Software Watchdog` for `watchdog1`. Merely reading sysfs does not arm them.
   A read-only recheck on 2026-12-21 confirmed both devices remained inactive,
   both exposed a 60 s timeout, and both reported `nowayout=0` under systemd
   241. No active watchdog timeout override or installed pidpendulum unit was
   present. This is a safe baseline, not a completed starvation/reset test.
   A separate transient `Type=notify`, `WatchdogSec=1s` test ran the no-I/O
   daemon, observed READY and progress-coupled keepalives, then froze the entire
   process with SIGSTOP. systemd recorded `Result=watchdog`, killed the main
   process with `SIGABRT`, and did not restart it. Temporary socket/lock files
   left by the intentionally unclean termination were removed afterward. This
   validates the daemon-to-systemd service-watchdog path only; it neither opens
   watchdog0 nor proves independent motor-power removal.
2. Record the selected systemd hardware-watchdog timeout, daemon service-watchdog
   timeout, supervisor lease duration/renewal period, and external power-watchdog
   timeout. Each must name its owner and failure response.
3. With a dry-run backend, verify normal lease renewal, then withhold renewals.
   Confirm `supervisor_expired`, STANDBY within one 5 ms control period after
   expiry, and rejection of late or prior-generation renewals.
4. Verify SIGTERM performs orderly safe cleanup. Separately use SIGKILL and a
   deliberate daemon hang to prove the external watchdog removes its test load;
   software cleanup is impossible in those cases.
5. Configure systemd as the sole `/dev/watchdog0` owner and test OMAP watchdog
   starvation using the documented recovery setup. Do not test by opening the
   device ad hoc while systemd owns it.
6. Measure M1 during power-on, daemon absence, orderly shutdown, OMAP reset, and
   reboot. A processor reset is not accepted as proof of motor-power removal.
7. Verify every recovery returns DISARMED and requires explicit fault reset,
   a new lease generation, and a new arm command.
8. Record timestamps, measured response times, M1 voltage/current, motor-power
   disconnect state, reset cause, and pass/fail result for every case.

Do not enable `RuntimeWatchdogSec`, install a daemon systemd unit, or energize
the motor until the timeout values and recovery procedure have been reviewed.

The first connected waveform is versioned at
`config/motor_characterization/m1_first_connected_candidate.yaml`: 2% duty for
50 ms, 2% absolute duty, 4 duty/s slew, 1 rad/s arm-speed abort, STANDBY
termination, and 10 s cooldown. Preview it using:
Preview it without hardware authority using:

```sh
pixi run characterization-preview \
  --recipe config/motor_characterization/m1_first_connected_candidate.yaml \
  --output results/m1-first-connected-candidate-preview
```

The general native admission evaluator accepts this authority envelope only when all
physical-evidence fields are present: restrained mechanism, accessible E-stop,
fast fuse no greater than 1 A, installed current instrument with at least a 1 A
range, and a physically tested independent watchdog that removes motor power or
forces driver STBY within 250 ms.

An explicitly attended bring-up exception is implemented for exact, named
allowlisted recipes. It requires
`--i-confirm-attended-connected-test-without-independent-watchdog`; arbitrary
recipe values are rejected. The measured progression was 2% for 50 ms with no
perceptible response, 5% for 100 ms with no encoder response, and 15% for
250 ms with -35 counts (about -11.7 degrees) at about 7.75 V. Thus installed
M1 motor polarity is `s_m = -1` relative to the calibrated encoder sign. Each
run ended in STANDBY without a fault. These attended recipes do not constitute
general motor authorization or replace the normal admission evaluator.
After adding `motor_polarity: -1` to the runtime profile, a controller-facing
+15%/250 ms verification moved the encoder from -17 to +17 counts at an initial
8.25 V battery reading. Controller-positive duty therefore produces positive
calibrated arm motion at the Blue hardware boundary.
The subsequent one-shot response sweep adds matched +/-20% and +/-25% recipes,
each limited to 250 ms with a 5 rad/s abort threshold and 10 s cooldown. The
first sweep had the pendulum attached and therefore measures coupled mechanism
response, not isolated motor friction or inertia. Native logs can be reduced to a reviewable table with
`python -m pidpendulum.motor_characterization_report`; Blue does not measure
motor current, so the report deliberately leaves external current observations
separate.

The contiguous detached-arm runner requires Debian package `python3-yaml` in
addition to the documented native toolchain. Run it as root because it owns the
native motor process and its Unix socket. The v1 experiment waits 10 seconds
before its first daemon, executes 130 independently bounded pulses, records
every generated recipe/native log plus an atomic progress manifest, and stops
on the first fault, invalid sensor, voltage excursion, timeout, abort, or
unsettled arm. A typical Blue invocation from the repository root is:

```sh
sudo env PYTHONPATH="$PWD/python" python3 -m pidpendulum.motor_system_id \
  --experiment config/motor_system_id/detached_arm_system_id.yaml \
  --execute \
  --executable "$PWD/build/hardware/beaglebone_blue/runtime/pidpendulum_runtime_characterize" \
  --runtime-config "$PWD/config/runtime/blue_dry_run.yaml" \
  --output "$PWD/results/detached-arm-system-id-RUN_ID"
```

The operator must confirm that the pendulum is removed, the swept arm volume is
clear, and the cutoff is accessible before connecting the battery. The battery
remains connected for the contiguous run; native STANDBY and measured settling
separate pulses.

For focused breakaway characterization, use the same command with
`detached_arm_breakaway.yaml` and a distinct output directory:

```sh
sudo env PYTHONPATH="$PWD/python" python3 -m pidpendulum.motor_system_id \
  --experiment config/motor_system_id/detached_arm_breakaway.yaml \
  --execute \
  --executable "$PWD/build/hardware/beaglebone_blue/runtime/pidpendulum_runtime_characterize" \
  --runtime-config "$PWD/config/runtime/blue_dry_run.yaml" \
  --output "$PWD/results/detached-arm-breakaway-RUN_ID"
```

This approximately four-minute profile runs 42 pulses: 8--15% duty in both
directions, repeated in three deterministic randomized blocks. Pulse duration
is 400 ms through 11% and decreases to 150/125/100 ms at 12/13/15%. A 4 rad/s
abort rejects abnormal acceleration while allowing ordinary position-dependent
breakaway; the earlier broad sweep already exercised 5.773 rad/s. Do not use the
broad 130-pulse profile for this measurement; its condition spacing was meant
for global dynamic fitting rather than resolving intermittent breakaway.

For steady-speed and electrical-decay characterization, remove the pendulum and
use `detached_arm_steady_decay.yaml` with the same runner. The 72-run profile
holds each signed 15%, 20%, 30%, 40%, 50%, and 65% command for five seconds,
then holds COAST or BRAKE for a native-timed ten seconds. Three deterministic
randomized blocks provide repeatability. The 70 rad/s native trip is an abort
ceiling, not a target; it is above the motor's expected output speed so an
ordinary plateau can be measured without silently clipping the result. The
mechanism has unlimited arm rotation, but the pendulum must be detached and the
entire swept volume clear. A typical invocation is:

```sh
sudo env PYTHONPATH="$PWD/python" python3 -m pidpendulum.motor_system_id \
  --experiment config/motor_system_id/detached_arm_steady_decay.yaml \
  --execute \
  --executable "$PWD/build/hardware/beaglebone_blue/runtime/pidpendulum_runtime_characterize" \
  --runtime-config "$PWD/config/runtime/blue_dry_run.yaml" \
  --output "$PWD/results/detached-arm-steady-decay-RUN_ID"
```

The native controller retains COAST/BRAKE for the complete observation window.
This required a distinct two-phase controller: the older bounded-pulse path
issued its terminal mode for one control release and then disarmed to STANDBY,
which was adequate for pulse settling but could not measure brake-down.

Analyze the copied native logs on the Mac with `pixi run
steady-decay-analysis --native-logs PATH/native --output PATH/analysis`. The
tool requires all 72 logs, zero dropped records, exactly 1,000 DRIVE samples
and 2,000 terminal samples per trial, and successful native completion. It
derives velocity from timestamped encoder-count regression and deliberately
does not trust the runtime estimator's velocity as characterization evidence.
The output contains `analysis.json`, `trials.csv`, `report.md`, and two PNG
plots. The output directory must not already exist, preventing accidental
replacement of an earlier reduction.

Battery START admission remains a strict single in-range sample. During an
active/settling run, the backend tolerates one isolated out-of-range ADC sample
only after a known-good reading; a second consecutive violation latches a fault
and blocks DRIVE within 10 ms at 200 Hz. This filter was added after the first
contiguous attempt stopped safely on pulse 6 when one 8.773 V sample followed
8.00--8.09 V readings. The aborted run is retained as evidence and is not
merged into a later complete dataset.

The repository contains review-only deployment artifacts in `deploy/systemd/`
and a no-I/O profile in `config/runtime/blue_dry_run.yaml`. Before installation,
validate the unit on the Blue from the checkout:

```sh
systemd-analyze verify deploy/systemd/pidpendulum-runtime-dry-run.service
```

Warnings about the intentionally absent service account, installed binary, or
configuration are expected during this pre-installation check. Do not copy the
unit into `/etc`, run `systemctl enable`, or uncomment the hardware-watchdog
drop-in as part of dry-run validation. The service template passes
`--require-realtime`; startup must fail rather than silently run best-effort if
FIFO scheduling or requested memory locking is unavailable.

## 6. Pendulum ADC bring-up

Keep the motor disconnected. Verify the ADC harness before mating it to the
Blue:

1. Confirm ADC pin 1 is GND, pin 2 is VDD_ADC 1.8 V, and pin 3 is AIN0 against
   the actual board orientation.
2. Confirm the 5 kohm potentiometer load is acceptable for VDD_ADC; otherwise
   use the approved quiet 1.8 V buffer/reference.
3. Measure the wiper throughout several complete pendulum rotations and prove
   it never exceeds the ADC rails.
4. Connect the ADC harness and run `rc_test_adc` or the installed version's
   equivalent diagnostic.
5. Record raw counts at downward, upright, and throughout multiple forward and
   reverse rotations; determine direction, wrap discontinuity, usable
   electrical sectors, dead region, stationary noise, and repeatability.
6. Determine whether the proposed analog RC network is required from measured
   motor-off and later motor-on spectra; do not select its cutoff blindly.

Save the measurements as a versioned calibration profile rather than embedding
counts in controller source.

On the installed Buster image, the base device tree leaves the ADC disabled.
Enable the installed overlay in an unused `/boot/uEnv.txt` slot and reboot:

```text
uboot_overlay_addr4=/lib/firmware/BB-ADC-00A0.dtbo
```

Verify that `/sys/bus/iio/devices/iio:device0/in_voltage0_raw` exists before
calibration. For the installed sensor, mechanically index the gap using the
detailed procedure in `CHARACTERIZATION_PLAN.md`: target 3925--3975 counts at
downward, then require stable cardinal readings and a gap centered 15--25
degrees before downward. The accepted calibration measured 3933, 2855, 1806,
and 746 counts at down, 9 o'clock, upright, and 3 o'clock respectively.

## 7. Encoder bring-up

Keep the motor disconnected and rotate the arm by hand:

1. Verify encoder supply voltage and A/B logic levels before connecting E1.
2. Read E1 through its eQEP0 sysfs position node. On the installed Buster image,
   `rc_test_encoders` faults while initializing PRU-backed encoder support even
   though the eQEP counters operate correctly.
3. Establish positive direction using the architecture's right-hand-rule frame.
   Initial manual testing found increasing counts clockwise and decreasing
   counts counterclockwise using the operator's test viewpoint; record that
   physical viewpoint before converting the observation into a coordinate sign.
4. Use 1080 counts per complete arm revolution as the rounded working
   calibration. The accepted measurement was 10794 counts over 10 turns. A
   22677-count trial was excluded because its manual turn count was ambiguous;
   repeat under powered operation to bound scale uncertainty and missed counts.
5. Check count continuity, A/B phase, reset behavior, counter width, rollover,
   maximum manual rate, and behavior during cable movement.
6. Verify that disconnecting either encoder channel is detected by the planned
   safety logic or produces a bounded fault response.

## 8. Implement the bounded native hardware service

Before powered motor testing, implement the native C/C++ service described in
the architecture document. It must initially provide only:

- fixed-period acquisition and timestamps;
- ADC, encoder, and battery readings through `librobotcontrol`;
- a disabled-output default;
- bounded, time-limited characterization pulses;
- final duty and slew limiting;
- stale-sample, deadline, overspeed, encoder-rate, and voltage faults;
- signal/exception cleanup;
- watchdog heartbeat; and
- nonblocking telemetry to the canonical experiment log.

Python may configure and observe these tests, but it must not directly own the
motor output. Do not add balance or swing-up control at this stage.

## 9. First powered motor test

Only after Sections 1 through 8 pass:

Before connecting the motor, validate M1 into an open-circuit oscilloscope. The
dedicated `pidpendulum_motor_scope_test` requires an explicit motor-disconnected
assertion, waits two seconds in STANDBY, and emits one fixed 5%/100 ms pulse at
the library's 25 kHz default. It is intentionally not configurable beyond sign.
Use single-shot triggering and run positive and negative directions separately.
Require opposite differential polarity, no pulse longer than 100 ms, and return
to approximately zero differential voltage after the pulse, SIGINT, SIGTERM,
or any reported backend error. Because the Blue motor rail is battery-only, an
installed 2-cell source is required to observe H-bridge voltage.

This tool supplies synthetic zero arm speed and therefore must never be used
with a motor attached. A battery-powered isolated scope can connect across M1;
never connect an earth-referenced ground clip to either floating H-bridge output.

1. Remove or mechanically secure the pendulum and clear the arm's swept volume.
2. Connect the physical cutoff, watchdog disconnect, fuse, current-limited 2S
   source, and external current measurement.
3. Confirm zero motor voltage/current while the native service is disarmed.
4. Use the installed motor-test utility's help output only to verify channel and
   semantics; perform motion through the bounded native service.
5. Apply a very small, short M1 command in one direction and stop completely.
6. Verify motor direction, encoder direction, bus voltage, current, duty,
   command timeout, COAST/BRAKE behavior, and log timestamps.
7. Repeat in the opposite direction after inspecting the mechanism and driver
   temperature.
8. Trigger each fault deliberately and verify both software response and the
   independent watchdog disconnect.

Never perform a prolonged stall-current test. The motor's estimated stall
current remains above the Blue connector and continuous driver ratings.

## 10. Characterization and model update

Using conservative bounded tests, identify or bound:

- armature resistance, back-EMF/torque constant, and effective gear ratio;
- no-load speed versus bus voltage;
- driver voltage drop and supply resistance;
- effective arm inertia, viscous/Coulomb friction, and backlash;
- coast and brake response;
- pendulum damping and coupled response; and
- timing latency, jitter, and worst-case execution time under load.

Execute and record these measurements under the stable IDs in the
[characterization plan](CHARACTERIZATION_PLAN.md); do not treat this summary as
a substitute for that ledger.

Update the characterized plant profile and rerun all simulator regression,
disturbance, LQR, saturation, and uncertainty tests before closed-loop motion.

## 11. Closed-loop bring-up gates

The next stage may begin only when a versioned acceptance profile gives numeric
limits for speed, acceleration, current, temperature, ADC validity, encoder rate,
battery voltage, duty, pulse duration, loop jitter, missed deadlines, and fault
response time.

Proceed in this order:

1. Deploy the parity-tested native estimator and safety state machine with
   control output disabled.
2. Exercise replay and every fault path.
3. Test the LQR stabilizer from a manually supported near-upright position at
   reduced authority.
4. Compare every response with the corresponding simulation and update the
   model before increasing authority.
5. Test low-energy swing motion without capture.
6. Enable hysteretic capture only after its angle, rate, arm, current, and dwell
   conditions have been validated.
7. Introduce added weights one approved profile at a time, rerunning simulation
   and safety acceptance for each configuration.

Successful software execution or simulation is not evidence that the mechanism
is safe. Keep an operator at the physical cutoff during all initial motion.
