# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Feetech.Message.ServoStatus do
  @moduledoc """
  Status information for a Feetech servo.

  Published periodically by the controller when status polling is enabled, one
  message per servo at the same path as its joint's `JointState`:
  `[:sensor, controller_name, joint_name]`, with `frame_id` set to the joint
  name. Filter by `message_types` to tell the two apart, and subscribe to
  `[:sensor, controller_name]` to receive every servo on the bus:

      BB.subscribe(MyRobot, [:sensor, :feetech],
        message_types: [BB.Servo.Feetech.Message.ServoStatus]
      )

  ## Fields

  - `servo_id` - The servo ID (1-253)
  - `temperature` - Internal temperature in kelvin
  - `voltage` - Input voltage in Volts
  - `load` - Present load as a fraction of the servo's limit (-1.0 to 1.0)
  - `hardware_error` - Hardware error flags, 0 when there are none

  Every reading is nil when the read failed, so a failed read never looks like
  a real reading, or like a servo with no errors.

  ## Hardware Error Flags

  The `hardware_error` field contains bit flags indicating error conditions:

  - Bit 0: Voltage error
  - Bit 1: Sensor error (magnetic encoder)
  - Bit 2: Temperature error
  - Bit 3: Current error
  - Bit 5: Overload error

  Note: Bit 4 indicates torque state, not an error.

  ## Examples

      alias BB.Servo.Feetech.Message.ServoStatus

      {:ok, msg} = ServoStatus.new(:shoulder,
        servo_id: 1,
        temperature: 318.15,
        voltage: 7.2,
        load: 0.25,
        hardware_error: nil
      )
  """

  defstruct [
    :servo_id,
    :temperature,
    :voltage,
    :load,
    :hardware_error
  ]

  use BB.Message,
    schema: [
      servo_id: [type: :pos_integer, required: true, doc: "Servo ID (1-253)"],
      temperature: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Temperature in kelvin (nil when the read failed)"
      ],
      voltage: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Input voltage in Volts (nil when the read failed)"
      ],
      load: [
        type: {:or, [:number, {:literal, nil}]},
        required: true,
        doc: "Load as a fraction of the servo's limit (-1.0 to 1.0, nil when the read failed)"
      ],
      hardware_error: [
        type: {:or, [:non_neg_integer, {:literal, nil}]},
        default: nil,
        doc: "Hardware error flags, 0 when there are none (nil if the read failed)"
      ]
    ]

  @type t :: %__MODULE__{
          servo_id: pos_integer(),
          temperature: number() | nil,
          voltage: number() | nil,
          load: number() | nil,
          hardware_error: non_neg_integer() | nil
        }
end
