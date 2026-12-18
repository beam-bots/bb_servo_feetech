<!--
SPDX-FileCopyrightText: 2026 James Harton

SPDX-License-Identifier: Apache-2.0
-->

<img src="https://github.com/beam-bots/bb/blob/main/logos/beam_bots_logo.png?raw=true" alt="Beam Bots Logo" width="250" />

# Beam Bots Feetech/Waveshare servo control

[![CI](https://github.com/beam-bots/bb_servo_feetech/actions/workflows/ci.yml/badge.svg)](https://github.com/beam-bots/bb_servo_feetech/actions/workflows/ci.yml)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache--2.0-green.svg)](https://opensource.org/licenses/Apache-2.0)
[![Hex version badge](https://img.shields.io/hexpm/v/bb_servo_feetech.svg)](https://hex.pm/packages/bb_servo_feetech)
[![Hexdocs badge](https://img.shields.io/badge/docs-hexdocs-purple)](https://hexdocs.pm/bb_servo_feetech)
[![REUSE status](https://api.reuse.software/badge/github.com/beam-bots/bb_servo_feetech)](https://api.reuse.software/info/github.com/beam-bots/bb_servo_feetech)
[![Ask DeepWiki](https://deepwiki.com/badge.svg)](https://deepwiki.com/beam-bots/bb_servo_feetech)

# BB.Servo.Feetech

BB integration for driving Feetech/WaveShare STS/SCS series serial bus servos.

This library provides controller, actuator, and parameter bridge modules for
integrating Feetech servos with the Beam Bots robotics framework. Unlike
PWM servos, Feetech serial bus servos provide closed-loop position feedback.

## Features

- **Closed-loop position feedback** - Servos report their actual position
- **Multiple servos on one bus** - All servos share a single serial connection
- **Position and velocity modes** - Continuous rotation as well as positioning
- **Stop and hold** - Go passive on command, and come back under power without lunging
- **Safety integration** - Torque is automatically disabled when the robot is disarmed or crashes
- **Status monitoring** - Temperature, voltage, load, and hardware error reporting
- **Parameter access** - Read and write servo configuration via the BB parameter system

## Supported Servos

Currently supports the following servo families via USB-to-TTL adapters:

- STS3215
- STS3032
- SCS series (using appropriate control table)

## Installation

Install with [Igniter](https://hexdocs.pm/igniter):

```bash
mix igniter.install bb_servo_feetech
```

This adds the dependency and formatter configuration, and adds a `:feetech`
controller and a `:feetech_bridge` parameter bridge to your robot. The
controller takes its serial device and baud rate from a `[:config, :feetech]`
parameter group. The installer writes the device to `config/runtime.exs`, where
the `FEETECH_DEVICE` environment variable overrides it; pass `--device` if your
adapter isn't `/dev/ttyUSB0`. It also prints an example joint.

Or add `bb_servo_feetech` to your list of dependencies in `mix.exs` by hand:

```elixir
def deps do
  [
    {:bb_servo_feetech, "~> 0.8.0"}
  ]
end
```

## Requirements

- USB-to-TTL serial adapter compatible with Feetech servos
- Feetech STS/SCS series servos
- BB framework (`~> 0.39`)

## Usage

The installer adds the `controllers` and `parameters` sections. Add joints with
servo actuators to the topology:

```elixir
defmodule MyRobot.Robot do
  use BB

  topology do
    link :base_link do
      joint :shoulder do
        type :revolute

        limit lower: ~u(-90 degree), upper: ~u(90 degree),
              velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

        actuator :shoulder_servo, {BB.Servo.Feetech.Actuator,
          servo_id: 1,
          controller: :feetech
        }

        link :upper_arm do
          joint :elbow do
            type :revolute

            limit lower: ~u(-90 degree), upper: ~u(90 degree),
                  velocity: ~u(60 degree_per_second), effort: ~u(1 newton_meter)

            actuator :elbow_servo, {BB.Servo.Feetech.Actuator,
              servo_id: 2,
              controller: :feetech
            }

            link :forearm do
            end
          end
        end
      end
    end
  end

  controllers do
    controller :feetech,
               {BB.Servo.Feetech.Controller,
                port: param([:config, :feetech, :device]),
                baud_rate: param([:config, :feetech, :baud_rate]),
                control_table: Feetech.ControlTable.STS3215}
  end

  parameters do
    bridge :feetech_bridge, {BB.Servo.Feetech.Bridge, controller: :feetech}

    group :config do
      group :feetech do
        param :device, type: :string, doc: "Serial device connected to the Feetech servo bus"

        param :baud_rate,
          type: :integer,
          default: 1_000_000,
          doc: "Communications speed for the serial port"
      end
    end
  end
end
```

To use a different serial device, set `FEETECH_DEVICE` when you start the
application, or change the fallback in `config/runtime.exs`:

```elixir
config :my_robot, MyRobot.Robot,
  params: [config: [feetech: [device: System.get_env("FEETECH_DEVICE", "/dev/ttyACM0")]]]
```

The actuator automatically derives its configuration from the joint limits - no
need to specify servo rotation range or speed separately. Position feedback is
handled by the controller; no separate sensor is needed, and the actuator
declares as much through `c:BB.Actuator.capabilities/1` so BB doesn't warn that
the joint is unmeasured.

## Sending Commands

Use the `BB.Actuator` module to send commands to servos. Arm the robot first —
commands to a disarmed robot are refused before they reach the driver:

```elixir
{:ok, cmd} = MyRobot.Robot.arm()
{:ok, :armed, _} = BB.Command.await(cmd)
```

There are three ways to deliver a command. They differ in transport, not in
what the driver sees: all three arrive at the actuator's `handle_command/2`,
and none can skip the framework's arm check or its joint-to-motor transmission.

Every function takes either the actuator's unique name or its full path
through the topology.

### Pubsub Delivery (the default)

The command is published for orchestration, logging and replay, *and* delivered
to the actuator by a call, so the caller finds out whether the servo took it:

```elixir
# By name
:ok = BB.Actuator.set_position(MyRobot.Robot, :shoulder_servo, 0.5)

# Or by full path
:ok = BB.Actuator.set_position(MyRobot.Robot, [:base_link, :shoulder, :shoulder_servo], 0.5)

# With options
case BB.Actuator.set_position(MyRobot.Robot, :shoulder_servo, 0.5, timeout: 1000) do
  :ok -> :ok
  {:error, reason} -> handle_error(reason)
end
```

The framework's refusals are `BB.Error` structs — `BB.Error.State.NotArmed` for
a robot that isn't armed, `BB.Error.State.UnsupportedCommand` for a command this
actuator's `mode` doesn't admit. A command whose bus write fails is refused with
a `BB.Error.Hardware.BusError` (see [Failed Writes](#failed-writes)).

### Direct Delivery (for time-critical control)

The command is cast straight to the actuator, publishing nothing. Lower latency,
but it always returns `:ok`. A caller that wants to hear about a refusal passes
`reply_on_reject?: true`, and gets `{:bb, :command_rejected, actuator,
command_id, reason}` back:

```elixir
BB.Actuator.set_position(MyRobot.Robot, :shoulder_servo, 0.5, delivery: :direct)

# In a control loop that wants to know
BB.Actuator.set_position(MyRobot.Robot, :shoulder_servo, 0.5,
  delivery: :direct,
  command_id: make_ref(),
  reply_on_reject?: true
)

def handle_info({:bb, :command_rejected, :shoulder_servo, _command_id, reason}, state) do
  # ...
end
```

### Stopping, Holding, and Other Modes

What an actuator accepts depends on its `mode`. Anything outside that list is
refused with `BB.Error.State.UnsupportedCommand` before it reaches the driver.

| `mode` | commands |
|---|---|
| `:position` (default) | `Position`, `Trajectory`, `Effort`, `Hold`, `Stop` |
| `:velocity` | `Velocity`, `Effort`, `Hold`, `Stop` |

```elixir
# Go passive — the joint can be backdriven by hand, and will sag under load
BB.Actuator.stop(MyRobot.Robot, :shoulder_servo)

# Back under power, holding wherever it came to rest
BB.Actuator.hold(MyRobot.Robot, :shoulder_servo)

# Only in an actuator configured `mode: :velocity`
BB.Actuator.set_velocity(MyRobot.Robot, :wheel_servo, 2.0, duration: 500)
```

`stop/3` is not the safety path: it leaves the robot armed and commandable.
Making the hardware safe is `MyRobot.Robot.disarm()`, which is robot-wide.

A joint left passive by a `Stop` comes back under power on the next motion
command, at the position it came to rest rather than the goal it was chasing
when torque was cut — so callers don't have to pair `stop` with `hold`.

### Failed Writes

A command whose bus write fails while the actuator is handling it is refused
with a `BB.Error.Hardware.BusError`, and the actuator carries on to take the
next one. That is `Stop`'s torque write, and every command that brings a
passive joint back under power. A pubsub caller gets `{:error, reason}`, and a
direct caller that asked for `reply_on_reject?` gets the rejection message.
Either way the failure is logged.

The error names the servo as its `address` and what failed as its
`operation` — `{:write, :torque_enable}`, say, or `{:read, :present_position}`
when a `hold` couldn't find out where the joint had come to rest — with the
driver's own reason in `reason`:

```elixir
case BB.Actuator.stop(MyRobot.Robot, :shoulder_servo) do
  :ok -> :ok
  {:error, %BB.Error.Hardware.BusError{address: servo_id, reason: reason}} -> ...
end
```

A refused `stop` means the joint may still be under power. If it has to be
passive, disarm the robot.

A powered servo's goal is written by the controller on its next tick, after the
command has been accepted, so a failure there doesn't reach the caller.

### Effort is a Ceiling, Not a Goal

STS servos have no torque goal register. `Command.Effort` writes `torque_limit`,
which caps what a move may draw:

```elixir
# Cap the gripper at 0.4 Nm, then close it — it squeezes to the limit
BB.Actuator.set_effort(MyRobot.Robot, :gripper_servo, 0.4)
BB.Actuator.set_position(MyRobot.Robot, :gripper_servo, 0.0)
```

Setting an effort on its own moves nothing. The newton-metre figure is scaled
against the servo's rated stall torque, which no register reports — it comes
from `BB.Servo.Feetech.Model`, keyed on the model number the servo reports.

That number is a rough guide. Every STS3215 variant reports `777`, whether it is
the 7.4 V 1:345 (19.5 kgf·cm), the 7.4 V 1:191 (27.4 kgf·cm), or the 12 V 1:345
(30 kgf·cm). The table carries the first of those; set `stall_torque:` on the
actuator if you have one of the others. Stall torque also falls with supply
voltage, and the servo's own overload protection can wind the ceiling down under
sustained load.

## Components

### Controller

`BB.Servo.Feetech.Controller` manages the serial connection to the Feetech
bus. Define one controller per serial adapter. The controller handles:

- Serial communication with servos
- Position feedback polling for all registered servos
- Status monitoring (temperature, voltage, load, errors)
- Torque enable/disable on arm/disarm

**Options:**

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `port` | string | required | Serial port path (e.g., "/dev/ttyUSB0") |
| `baud_rate` | integer | 1000000 | Baud rate in bps |
| `control_table` | module | `Feetech.ControlTable.STS3215` | Servo control table |
| `loop_interval_ms` | integer | 10 | Control loop interval (100 Hz default) |
| `status_poll_interval_ms` | integer | 1000 | Status polling interval (0 to disable) |
| `disarm_action` | atom | `:disable_torque` | Action on disarm (`:disable_torque` or `:hold`) |

### Actuator

`BB.Servo.Feetech.Actuator` controls a single servo on the bus.

**Options:**

| Option | Type | Default | Description |
|--------|------|---------|-------------|
| `servo_id` | 1-253 | required | Feetech servo ID |
| `controller` | atom | required | Name of the controller in robot registry |
| `position_deadband` | integer | 2 | Minimum position change (raw units) to publish feedback |
| `mode` | `:position` \| `:velocity` | `:position` | Operating mode, fixed at startup |
| `stall_torque` | `~u()` torque \| nil | from the model | Rated stall torque, for scaling effort |
| `expiry_action` | `:stop` \| `:hold` | `:stop` | What to do when a command's `duration` runs out |

Configure direction reversal on the joint transmission, not as an actuator
option:

```elixir
actuator :servo, {BB.Servo.Feetech.Actuator, servo_id: 1, controller: :feetech} do
  transmission do
    reversed? true
  end
end
```

**Behaviour:**

- Maps joint position limits to servo position (0-4095 units for 360 degrees)
- Clamps commanded positions to joint limits
- Registers with controller for position feedback
- Publishes `BB.Message.Actuator.BeginMotion` after each command
- Torque management is delegated to the controller

### Position Feedback

Unlike PWM servos, Feetech servos report their actual position. The controller
polls all registered servos and publishes `BB.Message.Sensor.JointState` messages,
which is what writes each joint's configuration into `BB.Robot.State`. No
separate sensor is needed in the robot definition: the actuator declares
`:position_feedback` through `c:BB.Actuator.capabilities/1`, which is how BB
knows.

Subscribe to position updates:

```elixir
BB.subscribe(MyRobot.Robot, [:sensor, :feetech, :shoulder],
  message_types: [BB.Message.Sensor.JointState]
)
```

### Status Monitoring

The controller periodically reads status registers and publishes
a `BB.Servo.Feetech.Message.ServoStatus` message for each servo, at the same path
as its joint's `JointState`, containing:

- `temperature` - Internal temperature in kelvin
- `voltage` - Input voltage in Volts
- `load` - Load as a fraction of the servo's limit (-1.0 to 1.0)
- `hardware_error` - Hardware error flags, 0 when there are none (nil if the read failed)

`temperature`, `voltage` and `load` are `nil` when the read failed, rather
than a value that could pass for a real reading. A reading that fails or
recovers is published straight away.

Hardware errors are also reported to the safety system.

Subscribe to one servo's status, or to every servo on the bus with a subtree
subscription:

```elixir
alias BB.Servo.Feetech.Message.ServoStatus

BB.subscribe(MyRobot.Robot, [:sensor, :feetech, :shoulder], message_types: [ServoStatus])
BB.subscribe(MyRobot.Robot, [:sensor, :feetech], message_types: [ServoStatus])
```

### Parameter Bridge

`BB.Servo.Feetech.Bridge` exposes servo configuration through the BB parameter
system. Parameters are identified by strings in the format `"servo_id:param_name"`.
The installer adds one named `:feetech_bridge`:

```elixir
# Read parameter
{:ok, 50} = BB.Parameter.get_remote(MyRobot.Robot, :feetech_bridge, "1:position_p_gain")

# Write parameter (control params)
:ok = BB.Parameter.set_remote(MyRobot.Robot, :feetech_bridge, "1:position_p_gain", 100)

# List all parameters
{:ok, params} = BB.Parameter.list_remote(MyRobot.Robot, :feetech_bridge)
```

Parameter categories:

- **info** - Read-only identification (firmware_version, model_number)
- **config** - EEPROM settings, require torque off to write (limits, gains, mode)
- **control** - SRAM settings, writable at runtime (goal_position, torque_enable)

## How It Works

### Architecture

```
Controller (GenServer)
    |
    v wraps
Feetech (Serial communication)
    ^
    | used by
Actuator (GenServer) --publishes--> BeginMotion
    |
    v registers with
Controller --publishes--> JointState (position feedback)
          --publishes--> ServoStatus (status monitoring)
```

Multiple actuators share a single controller. Each actuator controls a servo
with a unique ID (1-253) on the bus.

### Position Mapping

The actuator maps the joint's position limits to the servo's position range
(4096 steps per revolution, centre at 2048):

```
Joint centre       ->  2048 (servo centre)
Joint lower limit  ->  2048 - (range/2) steps
Joint upper limit  ->  2048 + (range/2) steps
```

For a joint with limits `-90 degrees` to `+90 degrees`:
- `-90 degrees` maps to 1024 (90 degrees CCW from centre)
- `0 degrees` maps to 2048 (servo centre)
- `+90 degrees` maps to 3072 (90 degrees CW from centre)

### Safety

The controller implements `BB.Safety`:

- **On arm** - Torque is enabled on all registered servos
- **On disarm** - Torque is disabled (or held, if configured): a broadcast to the
  whole bus, then an acknowledged write to each registered servo. The robot is
  only reported disarmed once every registered servo has acknowledged.
- **On crash** - The same writes, without the controller process. If the
  controller's serial connection died with it, `disarm/1` reopens the port from
  the controller's `port`, `baud_rate` and `control_table` options.

A disarm that can't confirm every servo — one doesn't answer, the port won't
open, or the controller had no servos registered yet (for instance, just after it
restarted) — leaves the robot in `:error`. See "Safety" in
`BB.Servo.Feetech.Controller` for the details and limits.

Hardware errors detected during status polling are reported to the safety
system and may trigger disarm depending on your safety configuration.

### Motion Lifecycle

When a position command is processed:

1. Actuator clamps position to joint limits
2. Converts angle to servo position (0-4095 units)
3. Sends goal_position to controller
4. Controller writes to servo via Feetech library
5. Publishes `BB.Message.Actuator.BeginMotion` with:
   - `initial_position` - where the servo was
   - `target_position` - where it's going
   - `expected_arrival` - when it should arrive (based on velocity limit)
   - `command_id` - correlation ID (if provided)
   - `command_type` - `:position`

Position feedback is handled separately by the controller's polling loop.

## Differences from bb_servo_robotis

While this package follows the same architecture as `bb_servo_robotis`, there
are some differences in the underlying servo protocol:

| Feature | Feetech | Robotis |
|---------|---------|---------|
| Position resolution | 4096 steps | 4096 steps |
| Load reporting | `present_load` (percentage) | `present_current` (mA) |
| Status byte bit 4 | Torque enabled (not an error) | Hardware error |
| Sync read | Returns list of values | Callback-based |
| Operating modes | Position, velocity | Position, velocity, current, current-position |
| Effort | A ceiling on a move (`torque_limit`) | A torque goal (`goal_current`) |
| Mode switching | EEPROM write, finite budget | Resets PID gains and profile settings |
| Trajectories | Supported | Not implemented |

## Documentation

Full documentation is available at [HexDocs](https://hexdocs.pm/bb_servo_feetech).
