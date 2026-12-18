# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule SingleServoRobot do
  @moduledoc """
  One Feetech servo on one joint, for tests that need the real controller and
  actuator running under `BB.Actuator.Server`.

  Nothing here opens a port: the tests stub `Feetech` globally. The control
  loop is clocked slowly enough that it never ticks during a test, so the only
  bus traffic is what a test causes.
  """
  use BB

  commands do
    command :arm do
      handler(BB.Command.Arm)
      allowed_states([:disarmed])
    end

    command :disarm do
      handler(BB.Command.Disarm)
      allowed_states([:idle])
    end
  end

  controllers do
    controller(
      :feetech,
      {BB.Servo.Feetech.Controller,
       port: "/dev/null", loop_interval_ms: 3_600_000, status_poll_interval_ms: 0}
    )
  end

  topology do
    link :base do
      joint :shoulder do
        type(:revolute)

        limit(
          lower: ~u(-90 degree),
          upper: ~u(90 degree),
          effort: ~u(1 newton_meter),
          velocity: ~u(60 degree_per_second)
        )

        actuator(:servo, {BB.Servo.Feetech.Actuator, servo_id: 1, controller: :feetech})

        link(:upper_arm)
      end
    end
  end
end
