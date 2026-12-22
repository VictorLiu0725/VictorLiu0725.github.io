---
layout: post
title: "Offline Pre-Triage for Multi-GB ROS 2 Bags Before Opening PlotJuggler"
date: 2026-12-22
tags: [ros2, robotics, mcap, debugging, mcp]
description: "Why I built a zero-ROS-dependency CLI and read-only MCP server to scan .mcap and .db3 timing anomalies without deserializing payloads."
---

When a field robot drops out of localization or starts oscillating during a campus run, it usually leaves behind a multi-gigabyte `.mcap` or `.db3` recording. Before you even know which 5-second window to zoom into inside PlotJuggler or Foxglove, the first ten minutes are almost always the same repetitive checks:

- Did `/scan`, `/imu/data`, or `/tf` stall or drop frames?
- Are message timestamps monotonic, zeroed out, or drifting relative to log time?
- Which topics actually exist in this recording, and what are their real rates and P95 jitter?

Doing that on a laptop that does not have the robot's exact ROS 2 distro or custom message packages installed gets annoying fast. So I built [pnc-diag-mcp](https://github.com/VictorLiu0725/pnc-diag-mcp) (Apache-2.0), a small offline inspector that works on `.mcap`, `.db3`/`.sqlite3`, and ROS 1 `.bag` files with zero ROS installation.

## Skip Payload Deserialization for Timing Audits

The biggest speedup comes from separating **timing/storage triage** from **signal inspection**.

For `pnc-diag inspect`, the scanner reads topic metadata and message timestamps directly from the bag index/records without deserializing full message payloads. On a 60-second recording with 12,120 messages across 8 topics, it computes per-topic count, mean rate, median and P95 period, P95 jitter, large gaps, monotonic timestamp regressions, and zero timestamps in milliseconds.

To check `header.stamp` versus bag log time without unpacking the entire recording, it samples a bounded set of early messages and reports `observed_header_minus_log_ms` neutrally, without assuming cross-topic clock synchronization.

## Declarative Topic Mapping Instead of Hardcoded Nav2 Names

Every robot team renames topics. Hardcoding `/amcl_pose` or `/odom` breaks as soon as someone switches from Nav2 to Autoware Universe or a custom stack.

`pnc-diag-mcp` uses declarative YAML maps (with bundled presets for Nav2 and Autoware, plus custom YAML overrides) to project dot paths and array entries such as `pose.covariance[0]` into standard signal models (`PoseSample`, `TwistSample`, `ImuSample`, `PathSample`, `ControlCmdSample`, `LaserScanSample`, and `DiagnosticEvent`), handling `FLU`/`FRD` frame and `rad`/`deg` unit conversions along the way.

## Read-Only CLI + Bounded Stdio MCP Server

Besides the CLI (`pnc-diag inspect` and `pnc-diag preview --json` for scripts and CI), it exposes a read-only stdio MCP server with three bounded tools: `ping`, `inspect_bag_summary`, and `sample_mapped_signals`. That lets a coding agent inspect a specific 3-second slice of `/odom` or `/cmd_vel` instead of flooding context with raw dumps.

You can try it locally in about 10 seconds with the bundled synthetic bag generator (`fault_sim_kit`, which generates 10 reproducible `.mcap` test recordings):

```bash
env -u PYTHONPATH pip install pnc-diag-mcp
env -u PYTHONPATH python -m fault_sim_kit.generator
env -u PYTHONPATH pnc-diag inspect data/golden/case_01_tf_jump
```

Or run the read-only MCP server directly via `uvx`:

```bash
env -u PYTHONPATH uvx pnc-diag-mcp
```

It is deliberately a thin pre-triage layer rather than a replacement for PlotJuggler or Foxglove: the goal is to spot the broken topic and exact timestamp window in a few seconds so you open your visual tools already knowing where to look.

Source code and synthetic test kit: [github.com/VictorLiu0725/pnc-diag-mcp](https://github.com/VictorLiu0725/pnc-diag-mcp)
