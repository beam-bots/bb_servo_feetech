# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Feetech.ActuatorRefusalTest do
  @moduledoc """
  A command whose bus write fails is refused to its caller, through
  `BB.Actuator.Server`, and the actuator keeps running.
  """
  use ExUnit.Case, async: false
  use Mimic

  alias BB.Error.Hardware.BusError

  @moduletag :capture_log

  setup :set_mimic_global
  setup :verify_on_exit!

  setup do
    bus = start_supervised!({Agent, fn -> nil end})

    Feetech
    |> stub(:start_link, fn _opts -> {:ok, bus} end)
    |> stub(:stop, fn _bus -> :ok end)
    |> stub(:read, fn
      _bus, 1, :model_number -> {:ok, 777}
      _bus, 1, :mode -> {:ok, :position}
      _bus, 1, :acceleration -> {:ok, 0}
    end)
    |> stub(:read_raw, fn _bus, 1, :present_position -> {:ok, 2048} end)
    |> stub(:write, fn _bus, _id, _param, _value, _opts -> :ok end)
    |> stub(:write_raw, fn _bus, _id, _param, _value, _opts -> :ok end)
    |> stub(:sync_read, fn _bus, [1], :present_position -> {:ok, [0.0]} end)
    |> stub(:sync_write_raw, fn _bus, _param, _values -> :ok end)
    |> stub(:reg_write, fn _bus, _id, _param, _value -> :ok end)
    |> stub(:action, fn _bus -> :ok end)

    start_supervised!(SingleServoRobot)

    {:ok, command} = SingleServoRobot.arm()
    {:ok, :armed, _} = BB.Command.await(command)

    actuator = BB.Process.whereis(SingleServoRobot, :servo)
    monitor = Process.monitor(actuator)

    %{actuator: actuator, monitor: monitor}
  end

  describe "a stop whose torque write fails" do
    setup do
      fail_write(:torque_enable, false)
    end

    test "is refused to a pubsub caller", context do
      assert {:error,
              %BusError{address: 1, operation: {:write, :torque_enable}, reason: :timeout}} =
               BB.Actuator.stop(SingleServoRobot, :servo, delivery: :pubsub)

      assert_still_running(context)
    end

    test "is refused to a direct caller that asked", context do
      ref = make_ref()

      :ok =
        BB.Actuator.stop(SingleServoRobot, :servo,
          delivery: :direct,
          command_id: ref,
          reply_on_reject?: true
        )

      assert_receive {:bb, :command_rejected, :servo, ^ref,
                      %BusError{operation: {:write, :torque_enable}, reason: :timeout}}

      assert_still_running(context)
    end
  end

  describe "a position that can't bring a passive joint back under power" do
    setup do
      :ok = BB.Actuator.stop(SingleServoRobot, :servo, delivery: :pubsub)
      fail_write(:torque_enable, true)
    end

    test "is refused to a pubsub caller", context do
      assert {:error,
              %BusError{address: 1, operation: {:write, :torque_enable}, reason: :timeout}} =
               BB.Actuator.set_position(SingleServoRobot, :servo, 0.5)

      assert_still_running(context)
    end

    test "is refused to a direct caller that asked", context do
      ref = make_ref()

      :ok =
        BB.Actuator.set_position(SingleServoRobot, :servo, 0.5,
          delivery: :direct,
          command_id: ref,
          reply_on_reject?: true
        )

      assert_receive {:bb, :command_rejected, :servo, ^ref,
                      %BusError{operation: {:write, :torque_enable}, reason: :timeout}}

      assert_still_running(context)
    end

    test "is taken once the bus recovers", context do
      assert {:error, _reason} = BB.Actuator.set_position(SingleServoRobot, :servo, 0.5)

      Feetech |> stub(:write, fn _bus, _id, _param, _value, _opts -> :ok end)

      assert :ok = BB.Actuator.set_position(SingleServoRobot, :servo, 0.5)
      assert_still_running(context)
    end
  end

  defp fail_write(failing_param, failing_value) do
    Feetech
    |> stub(:write, fn
      _bus, 1, ^failing_param, ^failing_value, _opts -> {:error, :timeout}
      _bus, _id, _param, _value, _opts -> :ok
    end)

    :ok
  end

  # The synchronous call can only be answered once the actuator has dealt with
  # everything ahead of it, so a crash caused by the refused command would
  # already have delivered its `:DOWN`.
  defp assert_still_running(%{actuator: actuator, monitor: monitor}) do
    :sys.get_state(actuator)
    refute_received {:DOWN, ^monitor, :process, ^actuator, _reason}
    assert BB.Process.whereis(SingleServoRobot, :servo) == actuator
  end
end
