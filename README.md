<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/puncture-logo-dark.png">
    <img src="assets/puncture-logo.png" width="440" alt="Puncture, a needle insertion test rig whose every stop is owned by QNX">
  </picture>
</p>

<p align="center"><i>a needle that knows how deep it is</i></p>

<p align="center">
  A servo drives a syringe needle into silicone practice skin. <b>QNX 8.0</b> finds the skin by touch,<br>
  measures depth from that contact point and stops the needle <b>5 mm past it</b>, or sooner if the<br>
  needle meets something hard or the force signal is lost, <b>whatever its AI is doing</b>.<br>
  The AI sets the speed. QNX owns the stop.
</p>

<p align="center">
  <b>Robotics &amp; Medical</b>&nbsp;·&nbsp;QNX Global Hackathon 2026&nbsp;·&nbsp;<b>Demonstration model, not for clinical use.</b>
</p>
<p align="center">
  <b>Website:</b> <a href="https://puncture-qnx.web.app">puncture-qnx.web.app</a>&nbsp;·&nbsp;<b>Video:</b> <a href="https://youtu.be/M592nwESWxA">the 3-minute film on YouTube</a>&nbsp;·&nbsp;<b>Licence:</b> <a href="LICENSE">MIT</a>
</p>
<p align="center">
  <b>Try it:</b> the <a href="https://puncture-qnx.web.app/simulator/">rig simulator</a> runs in your browser, with a JavaScript stand-in for the guard and the guard's own thresholds.
</p>

<p align="center">
  <a href="#how-it-works-in-four-steps"><b>◆ See how it works in four steps&nbsp;→</b></a>&nbsp;&nbsp;·&nbsp;&nbsp;
  <a href="#the-journey">The journey</a>
</p>

<p align="center">
  <a href="https://puncture-qnx.web.app"><img src="https://img.shields.io/badge/website-puncture--qnx.web.app-0045BB" alt="Website: puncture-qnx.web.app"></a>
  <img src="https://img.shields.io/badge/QNX-8.0_on_QEMU_aarch64-0045BB" alt="QNX 8.0 running on QEMU, aarch64">
  <img src="https://img.shields.io/badge/depth_runs-15%2F15_at_5.00_mm-2ea043" alt="15 of 15 depth runs stopped 5.00 mm past contact">
  <img src="https://img.shields.io/badge/fault_tests-13%2F13_passed-2ea043" alt="13 of 13 fault tests passed: 12 fault runs stopped or held the needle, and the kernel refused the AI's access">
  <img src="https://img.shields.io/badge/secpol-AI_kept_off_%2Fdev%2Fneedle-5D6B7A" alt="The kernel refuses the AI's security type access to /dev/needle">
  <img src="https://img.shields.io/badge/use-demonstration_only-5D6B7A" alt="Demonstration model only, not for clinical use">
</p>

<p align="center">
  <img src="assets/readme/hero.gif" width="80%" alt="On the real rig, the needle comes down on its arm, touches the silicone skin, slows as it goes in and stops 5 mm past the point of contact, where QNX holds it.">
</p>

---

## Counted on the real rig

Measured on Saturday 12 December 2026, with QNX deciding every stop: a real Arduino Uno R3, an MG90S servo and 3 mm silicone practice skin on a lab stand, and QNX 8.0 in QEMU on an M4 MacBook.

- **Depth: 15 of 15.** Every depth run stopped 5.00 mm past contact, at three skin heights whose contact points sat about 7 mm apart (39.8 to 47.6 mm below the start). The guard was never told where the skin was; a needle stopping at a fixed 52 mm of travel would have ended 5, 7 and 12 mm into the skin.
- **The AI: about a quarter sooner, 5 of 5 each.** A fixed slow speed after contact took 21.7 to 21.8 s from arming to 5.00 mm; the AI planner took 15.8 to 17.6 s. Both stopped at 5.00 mm: the AI sets the speed and the guard sets the stop.
- **Faults: 13 of 13 tests passed.** All 12 fault runs stopped or held the needle as designed, and the kernel refused `/dev/needle` to the AI's security type.

| Fault | Runs | What happened |
|---|---|---|
| AI planner killed mid-approach | 3 | SLM restarted it; the guard held meanwhile; all 3 ended at 5.00 mm past contact |
| Guard killed after contact | 3 | `rm_needle` stopped the needle as its writer died; SLM brought the guard back idle; the next run stopped at 5.00 mm |
| The Mac's bridge frozen, then killed | 2 | The Uno's own cut-out halted the needle in the air ("CUT-OUT: no word from QNX for 150 ms") |
| Force sensor unplugged mid-press | 2 | Stopped as "signal lost after contact" |
| Force sensor unplugged before the run | 2 | Stopped as "no skin within reach" at 56.9 mm |
| A program of the AI's type opens `/dev/needle` | 1 | Refused by the kernel ("Operation not permitted"); `/dev/force` and the guard still reachable |

A kernel trace of the guard killed on the rig shows it in order: run armed, guard killed, `rm_needle` "writer closed; pin stopped and latched", SLM starts a new guard, SLM restarts the planner. Depth past contact is the guard's own figure, from the speeds it sent and their durations. Thresholds were set from 30 calibration runs that morning; every counted run used guard commit `eb68825`.

## The problem

When you give an injection, the layer you are aiming for sits at a depth you cannot see, and it differs between people and between sites. On CT, only 32% of "intramuscular" buttock injections reached muscle, and 8% in women ([Chan 2006](https://pubmed.ncbi.nlm.nih.gov/16495027/)). The layer changes what the drug does: hepatitis B vaccine response was 93% where centres injected the arm and 82% where they injected the buttock ([CDC, MMWR 1985](https://www.cdc.gov/mmwr/preview/mmwrhtml/00000492.htm)).

A fixed needle length or a fixed travel cannot fit every body. The same high-pressure adrenaline autoinjectors risk reaching bone in 32% of children under 15 kg and landing in fat in 33% of adults ([Dreborg 2018](https://pubmed.ncbi.nlm.nih.gov/29499370/)). In infants and toddlers, the device's own press shortened the skin-to-bone distance from 22.4 to 13.3 mm ([Kim 2017](https://pubmed.ncbi.nlm.nih.gov/28483294/)): pressing moves the very surface the depth should be measured from.

Needles are now going in without a hand on them. FDA authorised the first standalone robotic blood-draw device on 19 August 2026 ([FDA](https://www.fda.gov/news-events/press-announcements/fda-authorizes-first-its-kind-robotic-blood-draw-device)), and a 2026 review of autonomous vascular access lists robust safety interlocks among its essential design criteria ([Grunhut 2026](https://pubmed.ncbi.nlm.nih.gov/42632640/)). At least 16 billion injections are given every year ([WHO](https://www.who.int/publications/i/item/9789241549820)). A machine that inserts needles needs a stop that holds whatever its AI is doing, on an operating system built for it; QNX states that [eight out of ten leading surgical robotics manufacturers build on QNX](https://qnx.software/en/industries/medical-devices).

## How it works, in four steps

1. **Find the skin by touch.** A force sensor under the skin reads zero while the needle moves through air and jumps the moment the tip touches. That moment is contact.
2. **Measure depth from contact.** The guard counts every millimetre from where it felt the skin, so the stop lands at the same depth however the skin sits.
3. **Stop on whichever comes first.** The target depth past contact (the normal end of a run); an obstruction, when the force climbs faster than skin does, as when a needle meets bone; the force ceiling; the signal lost after contact; no skin within reach.
4. **Let the AI set the speed, and only ask.** A small neural network on QNX reads the force curve and proposes a speed: fast through air, slower once touching, slower still near the target or when it predicts the force there will near the ceiling. It runs at low priority, and the kernel refuses it the needle.

## Architecture

| Where | Piece | Its job |
|---|---|---|
| QNX | `/dev/force` ([`rm_force`](qnx/rm_force/rm_force.c)) | Resource manager: the rig's 1,000 samples a second in a ring of 8,192, served to the guard by `devctl` with each sample's age |
| QNX | `/dev/needle` ([`rm_needle`](qnx/rm_needle/rm_needle.c)) | Resource manager: one writer at a time; `STOP` latches; the needle stops if the writer dies, and the rig's cut-out trips if it hangs |
| QNX | [guard](qnx/guard/guard.c) | A timer pulse every 1 ms at FIFO priority 63, memory locked; runs the [stop rules](qnx/guard/rules.c) on every sample; the only writer to `/dev/needle`; holds on stale data, a silent planner or a lost link |
| QNX | [AI planner](qnx/planner/planner.c) | FIFO 10, every 10 ms: a [193-number network](qnx/planner/pmodel.c) predicts the force needed at the target depth and proposes a speed by `MsgSend` |
| QNX | [SLM](qnx/slm/puncture-slm.xml) | Starts the four programs at boot in order and restarts any that die, with their dependants; a restarted guard comes back idle |
| QNX | [secpol](qnx/secpol/puncture.policy) | A security type per program; the planner's type reaches `/dev/force`, the guard and its model file, and nothing else |
| QNX | `tracelogger` | Kernel events and Puncture's own decisions in one trace ([`scripts/qnx-trace.sh`](scripts/qnx-trace.sh)) |
| Mac | QEMU | The aarch64 image on the `virt` machine, Cortex-A57, software emulation |
| Mac | [bridge](bridge/bridge.py) | Carries lines between the Uno's USB port and QNX unchanged; it decides nothing |
| Uno | [sketch](arduino/puncture_rig/puncture_rig.ino) | Force sampled every millisecond at 1,000,000 baud; servo, stop button, RGB LED, LCD; its own 150 ms cut-out |

Read it from the rig up. Each force sample travels over USB through the bridge to `rm_force`. Every millisecond the guard reads the new samples, applies the stop rules (5.00 mm past contact; obstruction over 300 counts per mm; ceiling 600; signal lost for over 100 ms from 2 mm past contact; no skin within 57 mm) and writes to `/dev/needle`, which `rm_needle` sends back down as a checked command line. The planner proposes a speed every 10 ms; the guard caps it and holds if the planner goes quiet. SLM keeps all four running, secpol keeps each to its own devices, and if everything above the Uno falls silent, the Uno stops the servo itself.

**QNX owns every stop; the AI only asks.**

## Evidence of QNX use

| Judging criterion | Look at | What it shows |
|---|---|---|
| Technological Implementation | [`guard.c`](qnx/guard/guard.c)<br>[`rm_force.c`](qnx/rm_force/rm_force.c)<br>[`rm_needle.c`](qnx/rm_needle/rm_needle.c)<br>[`Makefile`](qnx/Makefile) | A 1 ms `timer_create` pulse on a private `_NTO_CHF_FIXED_PRIORITY` channel, FIFO 63, `mlockall`; two `iofunc` resource managers with their own `devctl` commands; `name_attach` and `MsgSend` between planner, guard and operator; built with `qcc` |
| Design | [`puncture-slm.xml`](qnx/slm/puncture-slm.xml)<br>[`puncture_rig.ino`](arduino/puncture_rig/puncture_rig.ino)<br>[`live_view.py`](bridge/live_view.py) | Boots under SLM with nobody logged in; the Uno's independent cut-out; a read-only live screen of force, depth, state and stop reasons |
| Potential Impact | [`rules.c`](qnx/guard/rules.c)<br>[`rules_test.c`](qnx/tests/rules_test.c) | The stop rules that answer the clinical case, replayed on the Mac against 2,000 simulated presses, 500 hard-layer presses and the rig's recordings |
| Innovation & AI Creativity | [`puncture.policy`](qnx/secpol/puncture.policy)<br>[`planner.c`](qnx/planner/planner.c)<br>[`pmodel.c`](qnx/planner/pmodel.c)<br>[`train_planner.py`](ai/train_planner.py) | The kernel keeps the AI off the needle: its type has no `channel_connect` to `puncture_needle_t`. Training and the planner compute the network's inputs with the same C code |
| Runs on QNX 8.0 | [`fault-tests.sh`](scripts/fault-tests.sh)<br>[`secpol_probe.c`](qnx/tests/secpol_probe.c)<br>[`qnx-trace.sh`](scripts/qnx-trace.sh)<br>[`trace_summary.py`](scripts/trace_summary.py) | 11 scripted fault tests on the guest (kills, hangs, frozen samples, unplugged sensor, a crash loop, the policy probe); kernel traces summarised in order and counts |

## Build and run

**QNX SDP 8.0 · target: QEMU aarch64le (`virt`, Cortex-A57, software emulation) on macOS · toolchain: `qcc -Vgcc_ntoaarch64le` in QNX's docker-mac container.**

The QNX SDK is not in this repository: its licence forbids redistributing QNX files. Set-up, once:

1. **QNX SDP 8.0, free for non-commercial use.** Request the QNX Everywhere licence at [qnx.com/getqnx](https://www.qnx.com/getqnx), then install with QNX Software Center: QNX SDP 8.0 (`com.qnx.qnx800`) in `~/qnx800`, the SDP Host Tools for Linux, the QEMU target (`com.qnx.qnx800.target.qemuvirt`) and the virtio block driver (`com.qnx.qnx800.target.driver.virtio.devb`).
2. **The build container.** QNX's [docker-mac](https://gitlab.com/qnx/projects/docker-mac) makes the container `qnx-build`, which mounts your home folder; set its Dockerfile's base image to `ubuntu:22.04` first.
3. **The QEMU target.** `brew install qemu`. The scripts use `~/qnxprojects/targets/puncture-qemu-aarch64le/` (or `QNX_TARGET_DIR`): put the two `sshd-auth` snippets from [evaaliya/qnx-macos-qemu](https://github.com/evaaliya/qnx-macos-qemu) in its `local/snippets/`, build a first image there, and copy in the four scripts from [`qemu/`](qemu/) (`run.sh`, `start.sh`, `stop.sh`, `ssh.sh`: boot QEMU in the background with the line below, stop it, and log in as root on port 2222 with the guest key).
4. **The rig.** An Uno with the servo on D9 (on 4 x AA), the force-sensing resistor on A0, the stop button on D10, the RGB LED on D6 to D8 and the kit's LCD; full wiring at the top of the sketch. Python 3 on the Mac.

```bash
# The guest key, then the first image inside the container (LC_ALL=C keeps mkqnximage's pieces in order)
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_qnx -N ''
docker exec -it qnx-build bash -lc 'source ~/qnx800/qnxsdp-env.sh &&
  mkdir -p ~/qnxprojects/targets/puncture-qemu-aarch64le && cd ~/qnxprojects/targets/puncture-qemu-aarch64le &&
  env LC_ALL=C mkqnximage --type=qemu --arch=aarch64le --hostname=puncture --noprompt \
    --ssh-ident=$HOME/.ssh/id_ed25519_qnx.pub --slm=yes --secpol=develop --policy=none --build'

# The target folder's run.sh, started in the background by start.sh (software emulation: TCG)
qemu-system-aarch64 \
  -machine virt -cpu cortex-a57 -smp 2 -accel tcg -m 1G \
  -drive file=output/disk-qemu.vmdk,if=none,id=drv0 \
  -device virtio-blk-device,drive=drv0 \
  -netdev user,id=net0,hostfwd=tcp:127.0.0.1:2222-:22,hostfwd=tcp:127.0.0.1:8000-:8000 \
  -device virtio-net-device,netdev=net0,mac=52:54:00:b4:ae:64 \
  -pidfile output/qemu.pid -nographic -serial file:output/serial.log -monitor none \
  -kernel output/ifs.bin \
  -object rng-random,filename=/dev/urandom,id=rng0 -device virtio-rng-device,rng=rng0

# QNX: compile with qcc (qnx/build/), rebuild the image with Puncture's SLM entries, boot it,
# push the programs and the AI model and start them under SLM
scripts/qnx-make.sh
scripts/qnx-image.sh develop        # secpol records what each program uses
#   ... exercise Puncture here (runs, the fault tests, a trace) so the record is complete
scripts/qnx-policy.sh               # the recorded policy with Puncture's reviewed rules, compiled
scripts/qnx-image.sh secure         # the enforcing image: the AI's type is refused /dev/needle
scripts/qnx-deploy.sh status

# The Uno
arduino-cli core install arduino:avr && arduino-cli lib install Servo LiquidCrystal
arduino-cli compile --fqbn arduino:avr:uno --upload --port /dev/cu.usbmodemXXXX arduino/puncture_rig

# The rig, bridge stopped: press the stop button at the touch to save the start 3 mm above it,
# then record one slow push into runs/
python3 bridge/rig_setup.py find
python3 bridge/rig_setup.py push

# A session: the bridge, the live screen, five runs from the guard's own tool, a kernel trace
python3 bridge/bridge.py --status 2 --log runs/bridge.log
python3 bridge/live_view.py --open                  # http://127.0.0.1:8765/
scripts/qnx-deploy.sh run guardctl runs 5
scripts/qnx-trace.sh guard_killed
```

**Without hardware.** `bridge/fake_rig.py` plays the Uno and the skin on the two ports QNX connects to; `sim/rig_sim.py` draws the rig live on a page while QNX decides through the same bridge.

```bash
make -C qnx host-test                               # the stop rules, detector and model, on the Mac

python3 bridge/fake_rig.py > /tmp/rig.log 2>&1 &    # the rig in software (bridge stopped), QNX deciding
RIG_PID=$! RIG_LOG=/tmp/rig.log scripts/fault-tests.sh
scripts/qnx-deploy.sh run guardctl runs 5

python3 sim/rig_sim.py --open                       # the simulator: http://127.0.0.1:8600
```

`sim/rig_sim.py` starts its own bridge, so stop `bridge/bridge.py` first. `sim/preview/index.html` opens in any browser, with a JavaScript stand-in for the guard that the page names as such; it is live at [puncture-qnx.web.app/simulator](https://puncture-qnx.web.app/simulator/).

**The website.** `site/build.sh` assembles `site/public/` from `site/`, `sim/preview/` and the logo and GIF in `assets/`; Firebase Hosting serves it at [puncture-qnx.web.app](https://puncture-qnx.web.app). To deploy (the build runs first):

```bash
firebase deploy --only hosting --project puncture-qnx
```

## The journey

Puncture began as a needle that stops the moment the skin gives: force rises, peaks and drops. The guard, SLM, the security policy and the first AI planner were built for that on 9 December, against a simulated rig. On 11 December the real silicone answered. In 9 recorded pushes that read force, contact was sharp every time (zero to a clear load within about 0.5 mm) and the force never dropped, at any speed or with lubricant: the skin grips the needle and is dragged down with it. The same pushes showed the contact point moving over 4.4 mm when the hoop moved. So the design turned on its strongest signal: the guard finds the skin by touch and measures depth from there, and the planner was retrained to predict the force at the target depth.

The link taught the second lesson. On 10 December the Uno R3's USB chip garbled about 1 command line in 7 to 9 whenever both directions were busy, at any baud rate. Every line now ends in a Fletcher-16 check, `rm_needle` restates its command every 20 ms, and the guard resends `RESUME` and `HOME` until the rig's state shows they arrived. On 12 December the arm length was measured (73 mm), the first runs went through QNX on the real rig, and the counted runs followed that afternoon.

## What this is not

- **A medical device.** Demonstration model, not for clinical use: a tabletop rig with a hobby servo and silicone practice skin. It does not show that force identifies tissue layers in living people.
- **A benchmark of QNX.** The aarch64 image does not start under Apple's hardware virtualisation on the M4 used here, so QEMU runs it in software emulation and its timing describes the Mac. The results are counts and depths, with no microsecond figures and no comparison with another operating system.
- **The hard-object stop on the real rig.** It is shown on the simulated rig through QNX: 5 of 5 hard-layer runs stopped on obstruction, 0.22 mm into the layer (11 December). On the real rig a badge pinned under the skin rode down with the skin; an anchored "bone" is the next build.
- **A large model.** The AI is a network of 193 numbers run inside QNX, with no cloud and no paid model. This model was trained on the Mac from 60 runs of the simulated rig, fitted to the real rig's force pushes, and checked against pushes recorded on the real rig.

## Repo layout

```
qnx/
  rm_force/        /dev/force resource manager
  rm_needle/       /dev/needle resource manager
  guard/           the 1 kHz guard, its stop rules and guardctl
  planner/         the AI planner and its network
  slm/  secpol/    SLM configuration and Puncture's security policy
  include/         the rig's line protocol and the guard's messages
  tests/           host tests and on-target probes
scripts/           build, image, policy, deploy, fault tests, kernel traces
bridge/            the Mac's bridge, fake rig, rig set-up, Uno check, live screen
arduino/           the Uno sketch: servo, sensors, LED, LCD, 150 ms cut-out
ai/                trains the planner from the guard's traces; the model file
sim/               the on-screen rig simulator and a browser-only preview
site/              the website: landing page, its images, codelab companion, build script
assets/            logo and README images
```

## Stack

`QNX SDP 8.0` · `qcc (aarch64le)` · `SLM` · `secpol` · `tracelogger` · `QEMU (virt, Cortex-A57)` · `C11` · `Python 3` · `numpy` · `Arduino Uno R3` · `MG90S servo` · `force-sensing resistor`

## License

[MIT](./LICENSE) for Puncture's own code. QNX software (the SDP, its binaries and system images) is licensed by BlackBerry QNX under its own terms and is not included.

---

<p align="center">
  <sub>QNX owns every stop. Demonstration model, not for clinical use.<br>
  Faith Ogundimu&nbsp;·&nbsp;QNX Global Hackathon, Robotics &amp; Medical&nbsp;·&nbsp;December 2026</sub>
</p>
