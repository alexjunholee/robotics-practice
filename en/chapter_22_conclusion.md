# Ch.22 — Closing: Where to Start?

The material spans sensors and coordinate frames, robot motion and control, spatial perception, deep learning methods, developer tooling, and further reading. Trying to work through all of it in order from start to finish invites burnout before you even begin. Pick the first chapter to open today based on your background and the project in front of you.

## 22.1 Starting Points by Profile

Where to begin depends on where you stand today. Pick the path closest to your current position and start there.

- **Third- or fourth-year undergraduates new to robotics**: Follow Ch.1 → Ch.3 → Ch.9 → Ch.14. Learn the big picture of Spatial AI and its mathematical language first, then trace how each piece fits together in image processing and SLAM. Setting up your workspace with Ch.16 alongside these chapters also lets you run the examples right away and build intuition.
- **Incoming master's students with a deep-learning background**: Start with Ch.2 → Ch.3 → Ch.10 → Ch.11. Fill in gaps in sensor characteristics, geometry, and coordinate transformations first, then check how familiar foundation models apply to robotics problems. Once those click, move on to Ch.13 and Ch.14 to broaden your view into 3D vision and SLAM.
- **Readers with a classical robotics background and little deep-learning experience**: Read Ch.8 → Ch.10 → Ch.11 → Ch.12 first. Dip back into Ch.4–7 only where needed, and focus on the recent progression in robot learning toward VFMs and VLAs.
- **Readers already starting a specific project**: Open Ch.17 on datasets and benchmarks first. Pick one or two papers closest to your task, then work backward through only the chapters you need to understand those papers and run their code.

Aside from those profiles, if you want a timeline-based study roadmap covering 1–3 months, 3–6 months, or 6+ months, see the recommended learning path in Section 20.7.

## 22.2 What Not to Do

Early-stage researchers often fall into similar traps: rushing to chase paper count, waiting for a perfect setup before starting research, or spending time rebuilding even publicly available algorithms from scratch. By contrast, trusting code and results from AI coding agents without verifying them is just as risky. [Research Notes Ch.6](../../research-notes/guide.html#chapter-6) examines quantity versus depth in reading papers. [Grad Notes Ch.11](../../grad-notes/guide.html#chapter-11) covers the traps around environment setup, the temptation to rebuild from scratch, and verifying AI output in detail *(Korean only)*.

SLAM and computer vision already have proven public implementations such as ORB-SLAM3, COLMAP, and Gaussian Splatting. Implement from scratch only when your goal is to master the underlying principles thoroughly or when you have a clear contribution to make to the existing architecture. Otherwise, run a public implementation first to observe its limits and bottlenecks directly. That gets you to a real research problem much faster.

## 22.3 Pacing Yourself for Long-Term Research

Once research starts to feel familiar, questions follow about how to spend the first year and first summer of a PhD and sustain a five-year pace. [Grad Notes Ch.7](../../grad-notes/guide.html#chapter-7) and [Grad Notes Ch.1](../../grad-notes/guide.html#chapter-1) explore that long-term time horizon in detail *(Korean only)*.

Robotics experiments in particular run on a different rhythm from pure software experiments. Because hardware checks, safety procedures, real-world data collection, and repeated physical trials all take hands-on work, running even a single experiment takes considerable time. Turnaround varies widely by equipment, environment, and lab conditions, so planning around complete experiment cycles rather than swinging with day-to-day progress helps you avoid burnout and last over the long haul.

## 22.4 Next Steps

Specific skills for reading, writing, and presenting papers continue in [Research Notes](../../research-notes/guide.html), while graduate-school decisions and long-term pacing are covered in [Grad Notes](../../grad-notes/guide.html) *(Korean only)*. For quick reference during your research, keep the Appendix in Ch.21 and the lab's core research directions in Ch.18 close at hand. The Ch.21 Appendix includes Glossary A, FAQ B, Troubleshooting Guide C, Pre-Research Checklist D, and First-Week Survival Guide E.
