# Ch.19 — Using AI Coding Agents

Robotics labs now routinely use AI coding agents such as Claude or Copilot to draft small ROS2 nodes and launch files, summarize long logs, or clean up experiment scripts. When physical hardware and real-time communication are involved, however, do not ask vaguely why something "does not work." Capture the robot's current state and hand it over first so the agent can do its job.

## 19.1 Agent Workflow on a Physical Robot

AI coding agents are good at code syntax and boilerplate, yet they cannot see which sensors are plugged into the robot in front of you or how its network is wired. Before asking an agent to fix a problem during an experiment, capture the current state from live command output. Start by checking whether the operating system detects the sensors and whether the required topics are actually being published. Next, verify that Quality of Service (QoS) settings match between publisher and subscriber, and that the device files are properly mapped into the container.

## 19.2 Runtime Signals to Capture First

Beyond the baseline checks in Section 19.1, a real robot system requires inspecting timing, bandwidth, and hardware differences. First check `/clock` synchronization, TF buffer status, and USB bus bandwidth. Also verify LiDAR IP connectivity, camera exposure, and target architecture differences on platforms such as Jetson.

When something breaks, collect ROS2 graph, kernel, and USB status signals with the commands below before changing code on a hunch:

```bash
ros2 topic list
ros2 topic info /camera/image_raw --verbose
ros2 node list
ros2 topic hz /cmd_vel
sudo dmesg | tail -30
lsusb -t
```

When an Ethernet sensor such as a LiDAR does not respond, check packet arrival before editing any code. That check narrows down whether the issue lies in the network or in the driver and ROS configuration:

```bash
ping 192.168.1.201
sudo tcpdump -i eth0 udp port 2368 -c 10
```

If a camera driver fails to produce an image, first check whether the device node is attached and what formats and resolutions it supports:

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
```

Wait until you have checked all of these outputs before diagnosing the cause. Even syntactically sound Python or C++ code fails when the runtime environment breaks down. That happens if a required device is not mounted in the container, if DDS QoS settings are incompatible, or if multiple sensors share a single USB controller and run short of bandwidth or power.

## 19.3 Information to Attach to a Question

When handing a robot runtime issue to an agent, fill in and attach at least the items below rather than writing a single-line symptom description. With that context, the agent avoids wrong assumptions and pinpoints a cause that fits your actual environment.

```text
OS / ROS version:
hardware platform:
sensor model:
full error message:
ros2 topic list:
ros2 topic info --verbose:
ros2 node list:
docker run command:
network / IP range:
dmesg or device log:
what changed since last working run:
```

Do not run an agent's answer on trust; verify it against the facts you gathered above. Before applying any command or code change, double-check package support, your active configuration files, device permissions, your evaluation metric conditions, and the target architecture, such as x86_64 or arm64.

For a detailed checklist on collaborating with AI agents in a robot runtime environment, see the companion guide: [`ai-research-practice` Ch.11 and Appendix F](../../ai-research-practice/guide.html#part-03-rules-11%EC%9E%A5-%EB%A1%9C%EB%B4%87-%EC%8B%A4%ED%97%98%EC%9D%98-%EC%A1%B0%EA%B1%B4%EC%9D%84-%EA%B8%B0%EB%A1%9D%ED%95%9C%EB%8B%A4) *(Korean only)*.
