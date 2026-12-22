---
layout: post
title: "Quick offline triage for ROS 2 bags before opening PlotJuggler"
date: 2026-12-22
tags: [ros2, robotics, mcap, debugging]
description: "A small offline CLI and read-only MCP server for scanning ROS 2 .mcap and .db3 timing issues without installing ROS."
image: /assets/images/pnc_diag_offline_triage.png
---

Every time a robot acts up during a test run, I end up copying a few gigabytes of `.mcap` or `.db3` files back to my laptop. Before I even open PlotJuggler, I usually waste ten minutes answering basic sanity checks: which topics actually recorded, whether `/tf` or `/imu/data` stalled for half a second, and whether any timestamps jumped backwards or came out as zero.

Doing that on a machine without the robot's exact ROS 2 distro or custom message packages is tedious, so I put together a small Apache-2.0 tool called [pnc-diag-mcp](https://github.com/VictorLiu0725/pnc-diag-mcp).

![pnc-diag-mcp offline pre-triage pipeline and CLI inspect output](/assets/images/pnc_diag_offline_triage.png)

The main trick for keeping `pnc-diag inspect` fast is avoiding full message deserialization during the timing pass. For `.mcap`, `.db3`/`.sqlite3`, and ROS 1 `.bag` files, the scanner reads record headers and timestamps directly in storage order to compute topic rates, P95 jitter, gaps, monotonic regressions, and zero timestamps. On a 60-second recording with 12,120 messages across 8 topics, that finishes in milliseconds.

One subtle trap I ran into early on was clock offset. Reading `header.stamp` on every message defeats the zero-deserialization scan, and assuming two topics share a synced clock leads to bogus diagnoses. In the open-source layer, I settled on sampling a small slice of early messages just to check for zero header stamps and report the raw `header.stamp - log_time` offset without making any sync claims.

Topic names also vary across stacks, so signal previewing (`pnc-diag preview`) uses YAML maps with bundled presets for Nav2 and Autoware Universe. It pulls fields like `pose.covariance[0]` into a small set of typed samples and handles `FLU`/`FRD` and `rad`/`deg` conversions. There is also a read-only stdio MCP server (`uvx pnc-diag-mcp`) with three bounded tools so terminal agents can pull a short slice of `/odom` or `/cmd_vel` without dumping a whole bag into context.

If you want to try it locally without a real bag, the package includes a small synthetic generator (`fault_sim_kit`) that writes 10 test `.mcap` recordings:

```bash
env -u PYTHONPATH pip install pnc-diag-mcp
env -u PYTHONPATH python -m fault_sim_kit.generator
env -u PYTHONPATH pnc-diag inspect data/golden/case_01_tf_jump
```

Quick heads-up: if your shell already sourced `/opt/ros/<distro>/setup.bash`, keep `env -u PYTHONPATH` in front so system ROS Python packages do not bleed into your virtualenv.

This is only meant for fast pre-triage. Once I know which topic stalled and which 5-second window broke, I still open PlotJuggler or Foxglove to look at the actual curves.

Repo: [github.com/VictorLiu0725/pnc-diag-mcp](https://github.com/VictorLiu0725/pnc-diag-mcp)
