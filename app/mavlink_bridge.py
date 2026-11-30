"""Translate MAVLink servo signals into shared motor control commands."""

import os
import time
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil
import config
import control
import depth_control
from ctd_command_ownership import ownership
from state import mission_monitor
from mission_audit import mission_audit
from ctd_observation import ctd_position_monitor
from ctd_gps_fix import ctd_gps_fix_monitor
from ctd_orchestrator import field_mission

# ============================================================
# MAVLINK HELPERS
# ============================================================

def reset_servo_signal(
    connection,
    target_system,
    target_component,
):
    """Reset SERVO10 to 1500 so the next D-pad press is detectable."""

    connection.mav.command_long_send(
        target_system,
        target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        config.SERVO_NUMBER,
        config.PWM_IDLE,
        0,
        0,
        0,
        0,
        0,
    )


# ============================================================
# MAVLINK LISTENER
# ============================================================

def mavlink_listener():
    """
    Xbox/QGroundControl command bridge via SERVO10 telemetry.

      1100 -> Retract / faster
      1300 -> Stop
      1500 -> Idle
      1900 -> Deploy / faster
    """

    print(
        f"MAVLink winch listener starting on UDP port {config.MAVLINK_PORT}",
        flush=True,
    )

    try:
        connection = mavutil.mavlink_connection(
            f"udpin:0.0.0.0:{config.MAVLINK_PORT}",
            source_system=config.MAVLINK_CLIENT_SYSTEM,
            source_component=config.MAVLINK_CLIENT_COMPONENT
        )
    except Exception as exc:
        print(
            f"Could not start MAVLink listener: {exc}",
            flush=True,
        )
        return

    command_ready = False
    last_advance = None

    while True:
        try:
            mission_audit.tick(connection)
            # Only the MAVLink listener thread may transmit mission commands.
            request=field_mission.snapshot().get('missionAdvancePending')
            if request is None:
                last_advance=None
            elif request != last_advance:
                with field_mission.lock:
                    mission = mission_monitor.snapshot()
                    if (config.FIELD_ENABLED and not field_mission.stop_event.is_set()
                        and field_mission.advance_request == request
                        and field_mission.phase == 'advancing'
                        and field_mission.armed and field_mission.mode == "AUTO"
                        and field_mission.mode_at is not None
                        and time.monotonic()-field_mission.mode_at <= 3
                        and mission_audit.snapshot()["missionValidated"]
                        and mission_audit.snapshot()["auditGeneration"] == field_mission.audit_generation
                        and field_mission.source == config.BOAT_SOURCE
                        and mission.get('telemetryFresh')
                        and mission.get('currentSequence') == field_mission.stations[field_mission.index]['loiterSequence']
                        and (mission.get('sourceSystem'), mission.get('sourceComponent')) == config.BOAT_SOURCE):
                        field_mission._evidence(field_mission.stations[field_mission.index])
                        from ctd_encoder_feedback import assess
                        from ctd_measured_velocity import read
                        if not assess(depth_control.get_status(read_position=True), sampled_at=time.monotonic()).get("encoderHomeCandidate") or not read().get("measuredStoppedCandidate"):
                            raise RuntimeError("HOME or stationary feedback lost at mission transmission")
                        connection.mav.mission_set_current_send(*config.BOAT_SOURCE, int(request))
                        field_mission.advance_sent_at = time.monotonic()
                        last_advance = request
            message = connection.recv_match(
                type=["SERVO_OUTPUT_RAW", "MISSION_CURRENT", "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM", "MISSION_ACK", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "HEARTBEAT"],
                blocking=True,
                timeout=1,
            )

            if message is None:
                continue

            if not config.accepts_autopilot(message.get_srcSystem(), message.get_srcComponent()):
                continue

            # Only joystick STOP is allowed with field execution enabled.
            if config.FIELD_ENABLED and message.get_type() == "SERVO_OUTPUT_RAW":
                if message.servo10_raw == config.PWM_STOP:
                    field_mission.stop()
                    control.execute_stop()
                    reset_servo_signal(connection, *config.BOAT_SOURCE)
                continue

            if message.get_type() == "HEARTBEAT":
                if message.get_srcComponent()==1 and message.get_type() == 'HEARTBEAT':
                    try:
                        mode=mavutil.mode_string_v10(message)
                        field_mission.update_mode(mode,(message.get_srcSystem(),message.get_srcComponent()), bool(message.base_mode & 128))
                    except Exception:
                        pass
                continue

            if message.get_type() == "GPS_RAW_INT":
                ctd_gps_fix_monitor.update(message)
                continue

            if message.get_type() == "GLOBAL_POSITION_INT":
                ctd_position_monitor.update_global_position(message)
                continue

            if message.get_type() == "MISSION_CURRENT":
                mission_monitor.update(
                    int(message.seq),
                    int(message.get_srcSystem()),
                    int(message.get_srcComponent()),
                )
                continue

            if message.get_type() != "SERVO_OUTPUT_RAW":
                mission_audit.receive(message)
                continue

            target_system = message.get_srcSystem()
            target_component = message.get_srcComponent()
            pwm = message.servo10_raw

            if not command_ready:
                if pwm == config.PWM_IDLE:
                    command_ready = True
                    print(
                        "MAVLink winch control ready",
                        flush=True,
                    )
                else:
                    reset_servo_signal(
                        connection,
                        target_system,
                        target_component,
                    )
                continue

            if pwm == config.PWM_IDLE:
                continue

            command_ready = False

            if pwm == config.PWM_RETRACT:
                print(
                    "Xbox command: RETRACT",
                    flush=True,
                )
                try:
                    if field_mission.snapshot()['phase'] in ('navigating','deploying','sampling','retracting','verifying_home','advancing'):
                        raise RuntimeError('Autonomous CTD session active')
                    if ownership.snapshot()['owner'] != 'manual':
                        raise RuntimeError('CTD cycle active; press STOP first')
                    depth_control.cancel(stop=False)
                    result = control.execute_retract()
                    print(
                        f"Winch state: {result['status']}, "
                        f"speed level {result['speed_level']}",
                        flush=True,
                    )
                except Exception as exc:
                    print(
                        f"Retract command rejected: {exc}",
                        flush=True,
                    )

            elif pwm == config.PWM_STOP:
                print(
                    "Xbox command: STOP",
                    flush=True,
                )
                try:
                    field_mission.stop()
                    control.execute_stop()
                    print(
                        "Winch stopped",
                        flush=True,
                    )
                except Exception as exc:
                    print(
                        f"Stop command failed: {exc}",
                        flush=True,
                    )

            elif pwm == config.PWM_DEPLOY:
                print(
                    "Xbox command: DEPLOY",
                    flush=True,
                )
                try:
                    if field_mission.snapshot()['phase'] in ('navigating','deploying','sampling','retracting','verifying_home','advancing'):
                        raise RuntimeError('Autonomous CTD session active')
                    if ownership.snapshot()['owner'] != 'manual':
                        raise RuntimeError('CTD cycle active; press STOP first')
                    depth_control.cancel(stop=False)
                    result = control.execute_deploy()
                    print(
                        f"Winch state: {result['status']}, "
                        f"speed level {result['speed_level']}",
                        flush=True,
                    )
                except Exception as exc:
                    print(
                        f"Deploy command rejected: {exc}",
                        flush=True,
                    )

            else:
                print(
                    f"SERVO10 value ignored: {pwm}",
                    flush=True,
                )

            reset_servo_signal(
                connection,
                target_system,
                target_component,
            )

        except Exception as exc:
            print(
                f"MAVLink listener error: {exc}",
                flush=True,
            )
