<!-- README open items (clear each line when done, delete the block when empty):
- Name: Puncture is a working title
- Licence: MIT or Apache-2.0 (Faith's choice), shown in the GitHub About box
- Video link: public on YouTube, under 3 minutes, by Mon 14 Dec 2026
- Hero GIF: the pin stopping on the live force trace; assets/readme/hero.gif
- Body: the problem, how it works, architecture, evidence of QNX use, build and run (SDP 8.0.x, QEMU aarch64 on macOS, Arduino Uno, qcc and the docker-mac container), what this is not
-->

<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/puncture-logo-dark.png">
    <img src="assets/puncture-logo.png" alt="Puncture" width="440">
  </picture>
</h1>

<p align="center"><em>a needle that knows when to stop</em></p>

A servo pushes a needle into a layered phantom. QNX 8.0 reads the force as it advances and stops the needle the moment the layer gives. A small AI sets the approach speed; QNX owns the stop, and the stop holds when the AI crashes.

**Robotics & Medical** · QNX Global Hackathon · in development, December 2026

> Demonstration model, not for clinical use.

## Run it without the rig

`sim/rig_sim.py` plays the Uno and the needle rig on screen, so Puncture runs with no hardware. It replaces only the rig: QNX still makes every decision, over the same bridge and the same line protocol. The page shows the needle going into the skin, the force curve with its peak and drop, the piezo's pop, the LED and the LCD, and why each run stopped. It has a stop button, three skins (practice, soft with no clear peak, tough that never gives) and the faults the real rig can have. Python 3 is all it needs.

**With QNX.** Stop `bridge/bridge.py` first if it is running, since the simulator starts its own on ports 5601 and 5602.

```sh
python3 sim/rig_sim.py --open           # the page is at http://127.0.0.1:8600
# boot QNX in QEMU, then:
scripts/qnx-deploy.sh start
scripts/qnx-deploy.sh run guardctl runs 5
```

**Without QNX**, to try the page: `sim/qnx_standin.py` is a test stand-in that sends the commands QNX would. It is not the guard.

```sh
python3 sim/rig_sim.py --tcp --open
python3 sim/qnx_standin.py --runs 0     # in a second terminal; Ctrl-C to stop
```

`--tcp` serves ports 5601 and 5602 directly, with no bridge. `--no-bridge` prints the pseudo-terminal's path so you can run `bridge/bridge.py --port PATH` yourself. `--skin soft` picks the first skin. The fault tests run against the simulator as they do against `bridge/fake_rig.py`:

```sh
python3 sim/rig_sim.py > /tmp/rig_sim.log 2>&1 &
RIG_PID=$! RIG_LOG=/tmp/rig_sim.log scripts/fault-tests.sh
```

The page reports counts (stops, gives, misses, faults), never timing. Demonstration model, not for clinical use.
