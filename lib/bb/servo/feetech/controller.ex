# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

defmodule BB.Servo.Feetech.Controller do
  @moduledoc """
  A controller that manages a Feetech servo bus.

  This controller wraps the `Feetech` GenServer and provides a shared ETS table
  for actuators to write commands to. The controller runs a fixed-rate control
  loop that batches all pending commands into efficient bulk writes (`sync_write`)
  and reads positions via bulk reads (`sync_read`).

  On each loop tick, the controller:

  1. Reads all pending commands from the ETS table
  2. Batches them into `sync_write` operations for the serial bus
  3. Clears the command fields
  4. Reads all servo positions via `sync_read`
  5. Updates the ETS table with current positions
  6. Publishes `JointState` messages for positions that exceed deadband

  ## Configuration

  The controller is typically defined in the robot DSL:

      controllers do
        controller :feetech, {BB.Servo.Feetech.Controller,
          port: "/dev/ttyUSB0",
          baud_rate: 1_000_000,
          control_table: Feetech.ControlTable.STS3215,
          loop_interval_ms: 10
        }
      end

  ## Options

  - `:port` - (required) The serial port path, e.g., `"/dev/ttyUSB0"`
  - `:baud_rate` - Baud rate in bps (default: 1_000_000)
  - `:control_table` - The servo control table to use (default: `Feetech.ControlTable.STS3215`)
  - `:loop_interval_ms` - Control loop interval in ms (default: 10, i.e. 100Hz)
  - `:status_poll_interval_ms` - Status polling interval in ms (default: 1000, set to 0 to disable)
  - `:disarm_action` - Action to take when robot is disarmed (default: `:disable_torque`)
    - `:disable_torque` - Disable torque on all servos (safe default)
    - `:hold` - Keep torque enabled (servos hold position)

  ## ETS Table Structure

  Each registered servo has a row in the ETS table:

      {servo_id, actuator_path, position_deadband,
       last_position_raw, present_position, present_temperature,
       present_voltage, present_load, hardware_error,
       pending_writes, pending_limit, torque_enabled}

  Actuators write `pending_writes` — a list of `{param, value}` pairs naming
  whichever goal registers their operating mode acts on — via
  `:ets.update_element/3`. The controller groups them by param each tick so a
  position move's `goal_position` and `goal_speed` still leave as one
  `sync_write` each, then clears them. It uses `BB.Actuator.to_joint_space/3` to
  translate encoder readings to joint-space before publishing `JointState`.

  `pending_limit` is the torque ceiling, and has a slot of its own because it
  isn't a goal. A new motion command supersedes the last one, so `pending_writes`
  is replaced wholesale; a ceiling outlives the move it was set for, and would be
  lost if an `Effort` and a `Position` arriving in the same tick had to share a
  slot.

  ## Torque state

  `torque_enabled` caches what this controller last told each servo, so an
  actuator can tell whether its goal will actually be acted on without spending
  a bus round trip per command. Every write to `torque_enable` passes through
  this controller — the actuators, the parameter bridge and arming all go
  through `handle_call/3` or `enable_all_torque/1` — which is what makes the
  cache trustworthy.

  It is only meaningful while the robot is armed. Disarming turns torque off
  without updating the cache, because commands can't reach an actuator in that
  state anyway, and arming re-establishes it for every registered servo.

  ## Safety

  This controller is what makes the bus safe. The actuators register a
  `disarm/1` that does nothing, because `bb` won't arm a robot with an
  unregistered one. When the robot is disarmed,
  or after a crash or topology failure, `disarm/1` runs with the options this
  controller registered and none of its state, because this process may be gone.

  With the default `disarm_action: :disable_torque` it:

  1. Broadcasts torque-disable to every servo on the bus. Servos don't answer a
     broadcast, so this confirms nothing, but it reaches servos the controller
     can't name.
  2. Disables torque on each registered servo with an acknowledged write, then
     clears its `lock` register the same way.

  It reports `:ok` only once every registered servo has acknowledged. A servo
  that doesn't answer returns a `BB.Error.Hardware.BusError`, and a controller
  that hadn't registered any servos returns a `BB.Error.Safety.DisarmFailed` —
  "I don't know what I'm responsible for" — after the broadcast has gone out.
  Either sends the robot to `:error`.

  The writes go through this controller's `Feetech` driver while it is running,
  since it holds the serial port. If the driver has gone — this controller
  crashed, or was shut down by a failing topology — `disarm/1` opens the port
  itself from the registered `:port`, `:baud_rate` and `:control_table`, sends
  the same writes, and closes it again. The dead driver's lock on the port is
  released a moment after the process exits, so an open refused with `:eagain`
  is retried for up to half a second; any other failure to open is a
  `BB.Error.Hardware.BusError`.

  The registered servo list is kept current by registering again whenever an
  actuator registers with this controller, which replaces the previous
  registration under the same path.

  What it can't do:

  - **Confirm a servo it can't name.** After this controller restarts, its new
    registration starts with no servos until the actuators re-register, so a
    disarm in that window broadcasts and then reports an error.
  - **Get past a driver that is alive but stuck.** `Feetech` calls have no
    timeout of their own beyond `GenServer.call/2`'s five seconds, which is the
    safety controller's whole budget, and the stuck driver still holds the
    port. The callback is killed on timeout and the robot goes to `:error`.
  - **Recover a port that is gone.** An unplugged adapter or a powered-down bus
    fails to open, and the robot goes to `:error`.
  """
  use BB.Controller,
    options_schema: [
      port: [
        type: :string,
        doc: "The serial port path (e.g., \"/dev/ttyUSB0\")",
        required: true
      ],
      baud_rate: [
        type: :pos_integer,
        doc: "Baud rate in bps",
        default: 1_000_000
      ],
      control_table: [
        type: {:behaviour, Feetech.ControlTable},
        doc: "The servo control table to use",
        default: Feetech.ControlTable.STS3215
      ],
      loop_interval_ms: [
        type: :pos_integer,
        doc: "Control loop interval in milliseconds (default: 10, i.e. 100Hz)",
        default: 10
      ],
      status_poll_interval_ms: [
        type: :non_neg_integer,
        doc: "Status polling interval in milliseconds (0 to disable)",
        default: 1000
      ],
      disarm_action: [
        type: {:in, [:disable_torque, :hold]},
        doc: "Action to take when robot is disarmed",
        default: :disable_torque
      ]
    ]

  require Feetech.Instruction
  require Logger

  alias BB.Diagnostic
  alias BB.Error.Protocol.Feetech.HardwareAlert
  alias BB.Message
  alias BB.Message.Sensor.JointState
  alias BB.Servo.Feetech.Message.ServoStatus
  alias BB.StateMachine.Transition

  @position_resolution 4096

  # ETS tuple field indices (positions 2-3 are config, matched via pattern)
  @idx_last_position_raw 4
  @idx_present_position 5
  @idx_present_temperature 6
  @idx_present_voltage 7
  @idx_present_load 8
  @idx_hardware_error 9
  @idx_pending_writes 10
  @idx_pending_limit 11
  @idx_torque_enabled 12

  # Diagnostic thresholds (Feetech servos typically run on 6-7.4V)
  @temp_warning_threshold 55.0
  @temp_error_threshold 70.0
  @voltage_low_threshold 5.5
  @voltage_high_threshold 8.0

  @broadcast_id Feetech.Instruction.broadcast_id()

  # How long a reopen waits for the dead driver's port lock — see
  # `with_reopened_bus/2`. Well inside `BB.Safety`'s five-second budget, which
  # the writes that follow need too.
  @port_release_attempts 25
  @port_release_interval_ms 20

  @doc """
  Handle disarm based on the configured `disarm_action`.

  Called by `BB.Safety.Controller` when the robot is disarmed or crashes,
  without this process — which may be gone. By default, broadcasts
  torque-disable to the whole bus, then disables torque on each registered
  servo with an acknowledged write. It uses the controller's bus driver if that
  is still running, and otherwise opens the serial port itself from the
  registered options. See "Safety" in the module documentation.
  """
  @impl BB.Controller
  def disarm(opts) do
    disarm_action = Keyword.get(opts, :disarm_action, :disable_torque)
    do_disarm(disarm_action, opts)
  end

  defp do_disarm(:hold, _opts), do: :ok

  defp do_disarm(:disable_torque, opts) do
    disable_torque(Keyword.fetch!(opts, :feetech), opts)
  catch
    :exit, _driver_gone -> with_reopened_bus(opts, &disable_torque(&1, opts))
  end

  defp disable_torque(feetech, opts) do
    servo_ids = Keyword.fetch!(opts, :servo_ids)
    port = opts |> Keyword.fetch!(:bus) |> Keyword.fetch!(:port)

    with :ok <- broadcast_torque_off(feetech, port),
         :ok <- require_servos(servo_ids, opts),
         :ok <- write_all(feetech, port, servo_ids, :torque_enable, 0) do
      write_all(feetech, port, servo_ids, :lock, 0)
    end
  end

  # Servos never answer a broadcast, so this can't confirm anything. It is
  # here for the servos `servo_ids` can't name: one whose actuator hasn't
  # registered with a restarted controller yet, or one the parameter bridge
  # powered without an actuator at all.
  defp broadcast_torque_off(feetech, port) do
    case Feetech.write_raw(feetech, @broadcast_id, :torque_enable, 0, await_response: false) do
      :ok ->
        :ok

      {:error, reason} ->
        {:error, bus_error(port, @broadcast_id, {:write, :torque_enable}, reason)}
    end
  end

  defp require_servos([], opts) do
    {:error,
     %BB.Error.Safety.DisarmFailed{
       component_path: Keyword.fetch!(opts, :path),
       reason: :no_servos_registered
     }}
  end

  defp require_servos(_servo_ids, _opts), do: :ok

  defp write_all(feetech, port, servo_ids, register, value) do
    Enum.reduce_while(servo_ids, :ok, fn id, :ok ->
      case Feetech.write_raw(feetech, id, register, value, await_response: true) do
        {:ok, _status} -> {:cont, :ok}
        :ok -> {:cont, :ok}
        {:error, reason} -> {:halt, {:error, bus_error(port, id, {:write, register}, reason)}}
      end
    end)
  end

  # The controller's driver died with it, and its port lock goes when the
  # driver's port program exits — which can trail the process by a moment. A
  # held lock is the only failure worth waiting out.
  #
  # `Feetech.start_link/1` links, so a driver that can't open the port exits
  # this process as well as returning `{:error, reason}`. Trapping exits keeps
  # the error, and the link stays so the driver dies with this callback if the
  # safety controller kills it on timeout — leaving the port free for the
  # controller's replacement.
  defp with_reopened_bus(opts, disable_torque) do
    trap_exit = Process.flag(:trap_exit, true)
    bus = Keyword.fetch!(opts, :bus)

    try do
      with {:ok, feetech} <- open_bus(bus, @port_release_attempts) do
        try do
          disable_torque.(feetech)
        catch
          :exit, reason ->
            {:error, bus_error(bus[:port], nil, :write, {:exit, reason})}
        after
          close_bus(feetech)
        end
      end
    after
      Process.flag(:trap_exit, trap_exit)
    end
  end

  defp open_bus(bus, attempts_left) do
    case Feetech.start_link(bus) do
      {:ok, feetech} ->
        {:ok, feetech}

      {:error, :eagain} when attempts_left > 1 ->
        Process.sleep(@port_release_interval_ms)
        open_bus(bus, attempts_left - 1)

      {:error, reason} ->
        {:error, bus_error(bus[:port], nil, :open, reason)}
    end
  end

  defp close_bus(feetech) do
    Process.unlink(feetech)
    Feetech.stop(feetech)
  catch
    :exit, _already_gone -> :ok
  end

  defp bus_error(port, address, operation, reason) do
    %BB.Error.Hardware.BusError{bus: port, address: address, operation: operation, reason: reason}
  end

  @impl BB.Controller
  def init(opts) do
    bb = Keyword.fetch!(opts, :bb)
    control_table = Keyword.get(opts, :control_table, Feetech.ControlTable.STS3215)
    loop_interval_ms = Keyword.get(opts, :loop_interval_ms, 10)
    status_poll_interval_ms = Keyword.get(opts, :status_poll_interval_ms, 1000)
    disarm_action = Keyword.get(opts, :disarm_action, :disable_torque)

    status_every_n_ticks =
      if status_poll_interval_ms > 0 do
        max(1, div(status_poll_interval_ms, loop_interval_ms))
      else
        0
      end

    bus = bus_opts(opts)

    case Feetech.start_link(bus) do
      {:ok, feetech} ->
        servo_table = :ets.new(:servo_state, [:set, :public])

        state = %{
          bb: bb,
          bus: bus,
          feetech: feetech,
          control_table: control_table,
          name: List.last(bb.path),
          loop: BB.Loop.new(bb, clock: {:rate, 1000 / loop_interval_ms}),
          status_poll_interval_ms: status_poll_interval_ms,
          status_every_n_ticks: status_every_n_ticks,
          status_tick_counter: 0,
          disarm_action: disarm_action,
          servo_table: servo_table,
          servo_ids: [],
          last_status: %{}
        }

        register_safety(state)

        BB.subscribe(state.bb.robot, [:state_machine])

        Process.send_after(self(), :start_loop, 100)

        {:ok, state}

      {:error, reason} ->
        {:stop, reason}
    end
  end

  defp bus_opts(opts) do
    [
      port: Keyword.fetch!(opts, :port),
      baud_rate: Keyword.get(opts, :baud_rate, 1_000_000),
      control_table: Keyword.get(opts, :control_table, Feetech.ControlTable.STS3215)
    ]
  end

  # Everything `disarm/1` needs to make the bus safe once this process has gone:
  # how to reopen the port, and which servos to confirm. Registering again under
  # the same path replaces the last registration, so this runs whenever
  # `servo_ids` grows and a disarm never sees a list shorter than the one this
  # process holds.
  defp register_safety(state) do
    BB.Safety.register(__MODULE__,
      robot: state.bb.robot,
      path: state.bb.path,
      opts: [
        bus: state.bus,
        feetech: state.feetech,
        servo_ids: state.servo_ids,
        path: state.bb.path,
        disarm_action: state.disarm_action
      ]
    )
  end

  # --- Handle calls ---

  @impl BB.Controller
  def handle_call(
        {:register_servo, servo_id, actuator_path, position_deadband},
        _from,
        state
      ) do
    case registered_path(state, servo_id) do
      taken when taken not in [nil, actuator_path] ->
        {:reply, {:error, duplicate_servo_id(servo_id, actuator_path, taken)}, state}

      _free_or_ours ->
        insert_servo_row(state, servo_id, actuator_path, position_deadband)
        {:reply, {:ok, state.servo_table}, track_servo_id(state, servo_id)}
    end
  end

  def handle_call({:read, servo_id, param}, _from, state) do
    result = Feetech.read(state.feetech, servo_id, param)
    {:reply, result, state}
  end

  def handle_call({:read_raw, servo_id, param}, _from, state) do
    result = Feetech.read_raw(state.feetech, servo_id, param)
    {:reply, result, state}
  end

  def handle_call({:write, servo_id, :torque_enable, value}, _from, state) do
    result = Feetech.write(state.feetech, servo_id, :torque_enable, value, await_response: true)
    cache_torque_state(state, servo_id, value, result)
    {:reply, result, state}
  end

  def handle_call({:write, servo_id, param, value}, _from, state) do
    result = Feetech.write(state.feetech, servo_id, param, value, await_response: true)
    {:reply, result, state}
  end

  def handle_call({:write_raw, servo_id, :torque_enable, value}, _from, state) do
    result =
      Feetech.write_raw(state.feetech, servo_id, :torque_enable, value, await_response: true)

    cache_torque_state(state, servo_id, value != 0, result)
    {:reply, result, state}
  end

  def handle_call({:write_raw, servo_id, param, value}, _from, state) do
    result = Feetech.write_raw(state.feetech, servo_id, param, value, await_response: true)
    {:reply, result, state}
  end

  def handle_call({:ping, servo_id}, _from, state) do
    result = Feetech.ping(state.feetech, servo_id)
    {:reply, result, state}
  end

  def handle_call({:sync_read, servo_ids, param}, _from, state) do
    result = Feetech.sync_read(state.feetech, servo_ids, param)
    {:reply, result, state}
  end

  def handle_call(:list_servos, _from, state) do
    {:reply, {:ok, state.servo_ids}, state}
  end

  def handle_call(:get_control_table, _from, state) do
    {:reply, {:ok, state.control_table}, state}
  end

  # Bring a passive servo back under power without it snapping to the goal it
  # was chasing when torque was cut. The goal registers are SRAM and survive
  # torque being off, so the new goal has to land — acknowledged — before torque
  # comes back on; otherwise the servo lunges for a stale target from wherever
  # it has come to rest. `:present_position` means hold station at wherever
  # that is.
  def handle_call({:resume_servo, servo_id, pending_writes}, _from, state) do
    {:reply, resume_servo(state, servo_id, pending_writes), state}
  end

  # --- Servo registration ---

  # The table is keyed on the servo ID, so a second actuator claiming one would
  # take over the first's row: only the later joint would get position feedback,
  # and the two would overwrite each other's pending writes every tick. An
  # actuator that has restarted re-registers under its own path, and gets a
  # fresh row.
  #
  # Two *servos* sharing an ID is a different problem, and one the bus reports
  # for itself — they both answer the same read and the frames collide.
  defp registered_path(state, servo_id) do
    case :ets.lookup(state.servo_table, servo_id) do
      [{^servo_id, actuator_path, _, _, _, _, _, _, _, _, _, _}] -> actuator_path
      [] -> nil
    end
  end

  defp duplicate_servo_id(servo_id, actuator_path, registered_path) do
    %BB.Error.Invalid.Feetech.DuplicateServoId{
      servo_id: servo_id,
      actuator_path: actuator_path,
      registered_path: registered_path
    }
  end

  defp track_servo_id(state, servo_id) do
    servo_ids = [servo_id | state.servo_ids] |> Enum.sort() |> Enum.uniq()
    state = %{state | servo_ids: servo_ids}

    register_safety(state)
    state
  end

  defp insert_servo_row(state, servo_id, actuator_path, position_deadband) do
    :ets.insert(state.servo_table, {
      servo_id,
      actuator_path,
      position_deadband,
      _last_position_raw = nil,
      _present_position = nil,
      _present_temperature = nil,
      _present_voltage = nil,
      _present_load = nil,
      _hardware_error = nil,
      _pending_writes = nil,
      _pending_limit = nil,
      # The actuator disables torque before it registers.
      _torque_enabled = false
    })
  end

  # --- Handle info ---

  @impl BB.Controller
  def handle_info(:start_loop, state) do
    {:noreply, %{state | loop: BB.Loop.arm(state.loop)}}
  end

  def handle_info(:tick, state) do
    {_dt, _skipped, loop} = BB.Loop.tick(state.loop)

    state =
      %{state | loop: loop}
      |> process_commands()
      |> read_positions()
      |> maybe_poll_status()

    {:noreply, state}
  end

  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{to: :armed}}}, state) do
    enable_all_torque(state)
    {:noreply, state}
  end

  def handle_info({:bb, [:state_machine], %Message{payload: %Transition{}}}, state) do
    {:noreply, state}
  end

  # --- Control loop ---

  defp process_commands(%{servo_ids: []} = state), do: state

  defp process_commands(state) do
    entries = :ets.tab2list(state.servo_table)

    commands =
      for {id, _, _, _, _, _, _, _, _, pending_writes, pending_limit, _} <- entries,
          writes = pending_command(pending_writes, pending_limit),
          do: {id, writes}

    if commands != [] do
      write_by_param(state, commands)

      for {id, _} <- commands do
        :ets.update_element(
          state.servo_table,
          id,
          [{@idx_pending_writes, nil}, {@idx_pending_limit, nil}]
        )
      end
    end

    state
  end

  defp pending_command(nil, nil), do: nil
  defp pending_command(nil, limit), do: [{:torque_limit, limit}]
  defp pending_command(writes, nil), do: writes
  defp pending_command(writes, limit), do: [{:torque_limit, limit} | writes]

  # Batching is the whole point of this loop: whatever mix of goal registers the
  # actuators asked for, each one leaves as a single `sync_write` covering every
  # servo that wanted it. The ceiling goes on before the goal that might reach
  # it, and the speed before the position that travels at it.
  @param_write_order [:torque_limit, :goal_speed, :goal_position]

  # A servo begins moving the moment `goal_position` lands, so a speed sent in a
  # following packet can arrive after the move has started and be ignored for
  # it — intermittently, which is the worst way to be wrong. The three registers
  # are adjacent, so one `sync_write` carries them together and the servo can
  # never act on a stale speed. `goal_time` is inert on the firmware we have
  # measured; it is here because the span has to be contiguous.
  @position_span [:goal_position, :goal_time, :goal_speed]

  # Split by write rather than by command: a servo can have a torque ceiling and
  # a position move pending in the same tick, and the ceiling has to go out with
  # the others rather than being swallowed by the span.
  defp write_by_param(state, commands) do
    moves =
      for {id, writes} <- commands,
          {:position_move, {position, speed}} <- writes,
          do: {id, [position, 0, speed]}

    others =
      commands
      |> Enum.map(fn {id, writes} ->
        {id, Enum.reject(writes, &match?({:position_move, _}, &1))}
      end)
      |> Enum.reject(fn {_id, writes} -> writes == [] end)

    # the ceiling before the goal that might reach it
    write_single_params(state, others)
    write_position_moves(state, moves)
  end

  defp write_position_moves(_state, []), do: :ok

  defp write_position_moves(state, moves),
    do: Feetech.sync_write_raw(state.feetech, @position_span, moves)

  defp write_single_params(state, commands) do
    by_param =
      for {id, writes} <- commands,
          {param, value} <- writes,
          reduce: %{} do
        acc -> Map.update(acc, param, [{id, value}], &[{id, value} | &1])
      end

    ordered = @param_write_order ++ (Map.keys(by_param) -- @param_write_order)

    for param <- ordered, Map.has_key?(by_param, param) do
      sync_write_param(state, param, Map.fetch!(by_param, param))
    end
  end

  # Pending writes carry the units `Feetech.write/5` takes, so the control table
  # does the encoding — which is what gets a negative `goal_speed` onto the bus
  # as sign-magnitude rather than two's complement. `goal_position` is the
  # exception: the control table's conversion is signed about zero, while this
  # driver puts motor zero at the encoder midpoint, so the actuator has already
  # done that arithmetic and hands over raw encoder units.
  @raw_params [:goal_position]

  defp sync_write_param(state, param, values) when param in @raw_params,
    do: Feetech.sync_write_raw(state.feetech, param, values)

  defp sync_write_param(state, param, values),
    do: Feetech.sync_write(state.feetech, param, values)

  defp write_param(state, servo_id, param, value) when param in @raw_params,
    do: Feetech.write_raw(state.feetech, servo_id, param, value, await_response: true)

  defp write_param(state, servo_id, param, value),
    do: Feetech.write(state.feetech, servo_id, param, value, await_response: true)

  defp read_positions(%{servo_ids: []} = state), do: state

  defp read_positions(state) do
    {:ok, positions} = Feetech.sync_read(state.feetech, state.servo_ids, :present_position)
    update_present_positions(state, positions)
    publish_changed_positions(state.servo_ids, positions, state)
    state
  end

  defp maybe_poll_status(%{status_every_n_ticks: 0} = state), do: state

  defp maybe_poll_status(state) do
    counter = state.status_tick_counter + 1

    if counter >= state.status_every_n_ticks do
      poll_status(%{state | status_tick_counter: 0})
    else
      %{state | status_tick_counter: counter}
    end
  end

  defp update_present_positions(state, positions) do
    Enum.zip(state.servo_ids, positions)
    |> Enum.each(fn {servo_id, position_rad} ->
      :ets.update_element(state.servo_table, servo_id, [{@idx_present_position, position_rad}])
    end)
  end

  # --- Position publishing ---

  defp publish_changed_positions(servo_ids, positions, state) do
    Enum.zip(servo_ids, positions)
    |> Enum.each(fn {servo_id, position_rad} ->
      maybe_publish_position(state, servo_id, position_rad)
    end)
  end

  defp maybe_publish_position(state, servo_id, position_rad) do
    case :ets.lookup(state.servo_table, servo_id) do
      [
        {^servo_id, actuator_path, position_deadband, last_position_raw, _, _, _, _, _, _, _, _}
      ] ->
        if should_publish_position?(position_rad, last_position_raw, position_deadband) do
          # The Feetech servo reads back an absolute position in [0, 2π) radians,
          # with the hardware centre at π. Shift to motor-space radians (centred
          # at zero) and let the transmission do the rest.
          motor_rad = position_rad - :math.pi()
          publish_joint_state(state, actuator_path, motor_rad)

          :ets.update_element(state.servo_table, servo_id, [
            {@idx_last_position_raw, position_rad}
          ])
        end

      [] ->
        :ok
    end
  end

  defp should_publish_position?(_position_rad, nil, _deadband), do: true

  defp should_publish_position?(position_rad, last_rad, deadband) do
    position_exceeds_deadband?(position_rad, last_rad, deadband)
  end

  defp position_exceeds_deadband?(position_rad, last_rad, deadband) do
    deadband_rad = deadband * 2 * :math.pi() / @position_resolution
    abs(position_rad - last_rad) >= deadband_rad
  end

  defp publish_joint_state(state, actuator_path, motor_position) do
    joint_name = joint_name_from_path(actuator_path)

    {:ok, motor_msg} =
      Message.new(JointState, joint_name,
        names: [joint_name],
        positions: [motor_position]
      )

    joint_msg = BB.Actuator.to_joint_space(state.bb.robot, actuator_path, motor_msg)
    BB.publish(state.bb.robot, [:sensor, state.name, joint_name], joint_msg)
  end

  defp joint_name_from_path(actuator_path) do
    actuator_path |> Enum.reverse() |> Enum.at(1)
  end

  # --- Torque ---

  defp resume_servo(state, servo_id, pending_writes) do
    with {:ok, writes} <- resolve_present_position(state, servo_id, pending_writes),
         :ok <- write_each(state, servo_id, writes),
         :ok <- enable_torque(state, servo_id) do
      # The goals have been written directly, so anything the actuator left
      # pending for the next tick is already spent.
      :ets.update_element(state.servo_table, servo_id, [
        {@idx_pending_writes, nil},
        {@idx_torque_enabled, true}
      ])

      :ok
    end
  end

  # `:present_position` is the actuator asking to hold station wherever the joint
  # has come to rest, which only the bus can answer.
  defp resolve_present_position(state, servo_id, pending_writes) do
    if List.keymember?(pending_writes, :present_position, 0) do
      case Feetech.read_raw(state.feetech, servo_id, :present_position) do
        {:ok, position} ->
          {:ok,
           List.keyreplace(
             pending_writes,
             :present_position,
             0,
             {:goal_position, position}
           )}

        {:error, reason} ->
          {:error, {:servo, servo_id, :present_position, reason}}
      end
    else
      {:ok, pending_writes}
    end
  end

  defp write_each(state, servo_id, pending_writes) do
    Enum.reduce_while(pending_writes, :ok, fn write, :ok ->
      case write_pending(state, servo_id, write) do
        {:ok, _status} -> {:cont, :ok}
        :ok -> {:cont, :ok}
        {:error, reason} -> {:halt, {:error, {:servo, servo_id, elem(write, 0), reason}}}
      end
    end)
  end

  # Torque is off on the resume path, so the servo cannot start moving before
  # the speed lands and the two writes need not be atomic. They do need
  # acknowledging before torque comes back on, which a sync write cannot give.
  defp write_pending(state, servo_id, {:position_move, {position, speed}}) do
    with :ok <- acknowledged(state, servo_id, :goal_speed, speed) do
      acknowledged(state, servo_id, :goal_position, position)
    end
  end

  defp write_pending(state, servo_id, {param, value}),
    do: write_param(state, servo_id, param, value)

  defp acknowledged(state, servo_id, param, value) do
    case Feetech.write_raw(state.feetech, servo_id, param, value, await_response: true) do
      {:ok, _status} -> :ok
      :ok -> :ok
      {:error, _} = error -> error
    end
  end

  defp enable_torque(state, servo_id) do
    case Feetech.write(state.feetech, servo_id, :torque_enable, true, await_response: true) do
      {:ok, _status} -> :ok
      :ok -> :ok
      {:error, reason} -> {:error, {:servo, servo_id, :torque_enable, reason}}
    end
  end

  defp cache_torque_state(_state, _servo_id, _enabled?, {:error, _reason}), do: false

  # An actuator disables torque before it registers, so the row may not exist
  # yet — `update_element/3` reports that with `false` rather than raising.
  defp cache_torque_state(state, servo_id, enabled?, _result),
    do: :ets.update_element(state.servo_table, servo_id, [{@idx_torque_enabled, enabled?}])

  # --- Arming ---

  defp enable_all_torque(%{servo_ids: []}), do: :ok

  defp enable_all_torque(state) do
    servo_ids = state.servo_ids

    torque_off = Enum.map(servo_ids, fn id -> {id, 0} end)
    Feetech.sync_write_raw(state.feetech, :torque_enable, torque_off)

    {:ok, positions} = Feetech.sync_read(state.feetech, servo_ids, :present_position)
    buffer_goal_positions(state.feetech, servo_ids, positions)
    Feetech.action(state.feetech)

    torque_on = Enum.map(servo_ids, fn id -> {id, 1} end)
    Feetech.sync_write_raw(state.feetech, :torque_enable, torque_on)
    lock_values = Enum.map(servo_ids, fn id -> {id, 1} end)
    result = Feetech.sync_write_raw(state.feetech, :lock, lock_values)

    Enum.each(servo_ids, fn id ->
      :ets.update_element(state.servo_table, id, [{@idx_torque_enabled, true}])
    end)

    result
  end

  defp buffer_goal_positions(feetech, servo_ids, positions) do
    Enum.zip(servo_ids, positions)
    |> Enum.each(fn {id, position_rad} ->
      case Feetech.reg_write(feetech, id, :goal_position, position_rad) do
        :ok -> :ok
        {:ok, _} -> :ok
        error -> Logger.warning("Servo #{id} reg_write failed: #{inspect(error)}")
      end
    end)
  end

  # --- Status polling ---

  defp poll_status(%{servo_ids: []} = state), do: state

  defp poll_status(state) do
    servo_ids = state.servo_ids

    temp_results = read_status_param(state, servo_ids, :present_temperature)
    voltage_results = read_status_param(state, servo_ids, :present_voltage)
    load_results = read_status_param(state, servo_ids, :present_load)
    error_results = read_status_param(state, servo_ids, :hardware_error_status)

    new_last_status =
      servo_ids
      |> Enum.with_index()
      |> Enum.reduce(state.last_status, fn {servo_id, index}, acc ->
        status = build_status(index, temp_results, voltage_results, load_results, error_results)

        write_servo_status(state.servo_table, servo_id, status)

        last = Map.get(acc, servo_id)

        if status_changed?(status, last) do
          publish_servo_status(state, servo_id, status)
          maybe_report_hardware_error(state, servo_id, status, last)
          emit_status_diagnostics(state, servo_id, status, last)
          Map.put(acc, servo_id, status)
        else
          acc
        end
      end)

    %{state | last_status: new_last_status}
  end

  defp read_status_param(state, servo_ids, param) do
    case Feetech.sync_read(state.feetech, servo_ids, param) do
      {:ok, values} -> values
      {:error, _} -> List.duplicate(nil, length(servo_ids))
    end
  end

  defp write_servo_status(table, servo_id, status) do
    :ets.update_element(table, servo_id, [
      {@idx_present_temperature, status.temperature},
      {@idx_present_voltage, status.voltage},
      {@idx_present_load, status.load},
      {@idx_hardware_error, status.hardware_error}
    ])
  end

  defp build_status(index, temp_results, voltage_results, load_results, error_results) do
    %{
      temperature: Enum.at(temp_results, index),
      voltage: Enum.at(voltage_results, index),
      load: Enum.at(load_results, index),
      hardware_error: filter_hardware_error(Enum.at(error_results, index))
    }
  end

  defp filter_hardware_error(nil), do: nil

  defp filter_hardware_error(bits) when is_integer(bits),
    do: Bitwise.band(bits, Bitwise.bnot(0x10))

  @temp_deadband 1.0
  @voltage_deadband 0.1
  @load_deadband 5.0

  defp status_changed?(_status, nil), do: true

  defp status_changed?(status, last) do
    temp_changed?(status.temperature, last.temperature) or
      voltage_changed?(status.voltage, last.voltage) or
      load_changed?(status.load, last.load) or
      status.hardware_error != last.hardware_error
  end

  defp temp_changed?(nil, _), do: false
  defp temp_changed?(_, nil), do: true
  defp temp_changed?(new, old), do: abs(new - old) >= @temp_deadband

  defp voltage_changed?(nil, _), do: false
  defp voltage_changed?(_, nil), do: true
  defp voltage_changed?(new, old), do: abs(new - old) >= @voltage_deadband

  defp load_changed?(nil, _), do: false
  defp load_changed?(_, nil), do: true
  defp load_changed?(new, old), do: abs(new - old) >= @load_deadband

  defp publish_servo_status(state, servo_id, status) do
    case ServoStatus.new(state.name,
           servo_id: servo_id,
           temperature: status.temperature || 0.0,
           voltage: status.voltage || 0.0,
           load: status.load || 0.0,
           hardware_error: status.hardware_error
         ) do
      {:ok, msg} ->
        BB.publish(state.bb.robot, [:sensor, state.name, :servo_status], msg)

      {:error, reason} ->
        Logger.warning("Failed to create ServoStatus message: #{inspect(reason)}")
    end
  end

  # --- Diagnostics ---

  defp get_joint_name(state, servo_id) do
    case :ets.lookup(state.servo_table, servo_id) do
      [{^servo_id, actuator_path, _, _, _, _, _, _, _, _, _, _}] ->
        joint_name_from_path(actuator_path)

      [] ->
        String.to_atom("servo_#{servo_id}")
    end
  end

  defp emit_status_diagnostics(state, servo_id, status, last) do
    emit_temperature_diagnostic(state, servo_id, status.temperature, last)
    emit_voltage_diagnostic(state, servo_id, status.voltage, last)
  end

  defp emit_temperature_diagnostic(_state, _servo_id, nil, _last), do: :ok

  defp emit_temperature_diagnostic(state, servo_id, temp, last) do
    last_temp = if last, do: last.temperature, else: nil
    temp_level = temp_diagnostic_level(temp, last_temp)
    emit_temp_diagnostic_for_level(temp_level, state, servo_id, temp)
  end

  defp temp_diagnostic_level(temp, last_temp) do
    crossed_error? = crossed_threshold?(temp, last_temp, @temp_error_threshold, :up)
    crossed_warning? = crossed_threshold?(temp, last_temp, @temp_warning_threshold, :up)
    recovered? = crossed_threshold?(temp, last_temp, @temp_warning_threshold, :down)

    cond do
      crossed_error? -> :error
      crossed_warning? -> :warn
      recovered? -> :ok
      true -> nil
    end
  end

  defp emit_temp_diagnostic_for_level(nil, _state, _servo_id, _temp), do: :ok

  defp emit_temp_diagnostic_for_level(:error, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.error(component, "Temperature critical",
      values: %{temperature: temp, threshold: @temp_error_threshold, servo_id: servo_id}
    )
  end

  defp emit_temp_diagnostic_for_level(:warn, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Temperature elevated",
      values: %{temperature: temp, threshold: @temp_warning_threshold, servo_id: servo_id}
    )
  end

  defp emit_temp_diagnostic_for_level(:ok, state, servo_id, temp) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.ok(component, "Temperature normal",
      values: %{temperature: temp, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic(_state, _servo_id, nil, _last), do: :ok

  defp emit_voltage_diagnostic(state, servo_id, voltage, last) do
    last_voltage = if last, do: last.voltage, else: nil
    voltage_level = voltage_diagnostic_level(voltage, last_voltage)
    emit_voltage_diagnostic_for_level(voltage_level, state, servo_id, voltage)
  end

  defp voltage_diagnostic_level(voltage, last_voltage) do
    crossed_low? = crossed_threshold?(voltage, last_voltage, @voltage_low_threshold, :down)
    crossed_high? = crossed_threshold?(voltage, last_voltage, @voltage_high_threshold, :up)
    recovered? = voltage_recovered?(voltage, last_voltage)

    cond do
      crossed_low? -> :warn_low
      crossed_high? -> :warn_high
      recovered? -> :ok
      true -> nil
    end
  end

  defp voltage_recovered?(_voltage, nil), do: false

  defp voltage_recovered?(voltage, last_voltage) do
    voltage_ok? = voltage >= @voltage_low_threshold and voltage <= @voltage_high_threshold

    last_voltage_ok? =
      last_voltage >= @voltage_low_threshold and last_voltage <= @voltage_high_threshold

    voltage_ok? and not last_voltage_ok?
  end

  defp emit_voltage_diagnostic_for_level(nil, _state, _servo_id, _voltage), do: :ok

  defp emit_voltage_diagnostic_for_level(:warn_low, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Voltage low",
      values: %{voltage: voltage, threshold: @voltage_low_threshold, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic_for_level(:warn_high, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.warn(component, "Voltage high",
      values: %{voltage: voltage, threshold: @voltage_high_threshold, servo_id: servo_id}
    )
  end

  defp emit_voltage_diagnostic_for_level(:ok, state, servo_id, voltage) do
    joint_name = get_joint_name(state, servo_id)
    component = [state.bb.robot | state.bb.path] ++ [joint_name]

    Diagnostic.ok(component, "Voltage normal", values: %{voltage: voltage, servo_id: servo_id})
  end

  defp crossed_threshold?(value, nil, threshold, :up), do: value >= threshold
  defp crossed_threshold?(value, nil, threshold, :down), do: value < threshold

  defp crossed_threshold?(value, last, threshold, :up),
    do: value >= threshold and last < threshold

  defp crossed_threshold?(value, last, threshold, :down),
    do: value < threshold and last >= threshold

  defp maybe_report_hardware_error(_state, _servo_id, %{hardware_error: nil}, _last), do: :ok
  defp maybe_report_hardware_error(_state, _servo_id, %{hardware_error: 0}, _last), do: :ok

  defp maybe_report_hardware_error(state, servo_id, %{hardware_error: error}, nil) do
    report_hardware_error(state, servo_id, error)
  end

  defp maybe_report_hardware_error(state, servo_id, %{hardware_error: error}, %{
         hardware_error: last_error
       })
       when error != last_error do
    report_hardware_error(state, servo_id, error)
  end

  defp maybe_report_hardware_error(_state, _servo_id, _status, _last), do: :ok

  defp report_hardware_error(state, servo_id, error) do
    joint_name = get_joint_name(state, servo_id)
    path = state.bb.path ++ [joint_name]
    alert = HardwareAlert.from_bits(servo_id, error)

    BB.Safety.report_error(state.bb.robot, path, alert)

    component = [state.bb.robot | path]

    Diagnostic.error(component, "Hardware error detected",
      values: %{servo_id: servo_id, error_bits: error, alerts: alert.alerts}
    )
  end

  @impl BB.Controller
  def terminate(_reason, state) do
    BB.Loop.cancel(state.loop)

    if Process.alive?(state.feetech) do
      Feetech.stop(state.feetech)
    end

    :ok
  end
end
