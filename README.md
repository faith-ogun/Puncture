<!-- README open items (clear each line when done, delete the block when empty):
- Name: Puncture is a working title
- Licence: MIT or Apache-2.0 (Faith's choice), shown in the GitHub About box
- Video link: public on YouTube, under 3 minutes, by Mon 14 Dec 2026
- Hero GIF: the pin stopping on the live force trace; assets/readme/hero.gif
- Body: the problem, how it works, architecture, evidence of QNX use, build and run (SDP 8.0.x, QEMU aarch64 on macOS, Arduino Uno, qcc and the docker-mac container), what this is not
-->

# Puncture

*a needle that knows when to stop*

A servo pushes a needle into a layered phantom. QNX 8.0 reads the force as it advances and stops the needle the moment the layer gives. A small AI sets the approach speed; QNX owns the stop, and the stop holds when the AI crashes.

**Robotics & Medical** · QNX Global Hackathon · in development, December 2026

> Demonstration model, not for clinical use.
