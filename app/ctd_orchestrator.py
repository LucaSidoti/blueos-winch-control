# Physical BlueBoat autonomous CTD; supervised commissioning.
# One explicitly started session; no persistent authorization token.
import os
import config
import time
from threading import Thread, Event, RLock
import depth_control
import control
from state import state, mission_monitor
from mission_audit import mission_audit
from ctd_observation import ctd_position_monitor
from ctd_gps_fix import ctd_gps_fix_monitor
from ctd_command_ownership import ownership, command_as
from ctd_encoder_feedback import assess as assess_home
from ctd_measured_velocity import read as measured_velocity
from ctd_motion_watchdog import ProgressWatchdog, MAX_RUN_S

class FieldMission:
    def __init__(self):
        self.lock=RLock()
        self.stop_lock=RLock()
        self.stop_event=Event()
        self.worker=None
        self.phase='idle'
        self.error=None
        self.completed=[]
        self.index=0
        self.stations=[]
        self.source=None
        self.audit_generation=None
        self.advance_request=None
        self.advance_sent_at=None
        self.mode=None
        self.mode_at=None
        self.armed=False
        self.last_run=None

    def update_mode(self, mode, source, armed=False):
        with self.lock:
            if config.accepts_autopilot(*source) and (self.source is None or tuple(source)==tuple(self.source)):
                self.mode=mode
                self.armed=bool(armed)
                self.mode_at=time.monotonic()

    def snapshot(self):
        with self.lock:
            return {'phase':self.phase,'error':self.error,'stationIndex':self.index,
                    'stationCount':len(self.stations),'completedStations':list(self.completed),
                    'missionAdvancePending':self.advance_request,
                    'mode':self.mode,'armed':self.armed,'tokenRequired':False,'maxDepthMeters':2.0,'maxStationsPerRun':None,
                    'encoderHomeIsPhysicalSwitch':False,
                    'lastRun':dict(self.last_run) if self.last_run else None}

    def start(self, stations, depth_limit=2.0, sample_limit_s=15):
        # Explicit opt-in prevents unintentional motor activation at service startup.
        if not config.FIELD_ENABLED:
            raise RuntimeError('Set CTD_FIELD_ENABLE=1 for supervised field commissioning')
        if type(depth_limit) not in (int,float) or not 0 < depth_limit <= 2.0:
            raise ValueError('Field depth ceiling must be <= 2 m')
        if type(sample_limit_s) is not int or not 1 <= sample_limit_s <= 60:
            raise ValueError('Sampling ceiling must be 1..60 seconds')
        with self.lock:
            if self.worker and self.worker.is_alive():
                raise RuntimeError('Autonomous session already running')
            if self.phase not in ('idle','finished','fault','stopped'):
                raise RuntimeError('Autonomous session not reset')
            if not stations:
                raise RuntimeError('No CTD stations configured')
            mission=mission_monitor.snapshot(); audit=mission_audit.snapshot()
            if (mission['sourceSystem'], mission['sourceComponent']) != config.BOAT_SOURCE or (audit['sourceSystem'], audit['sourceComponent']) != config.BOAT_SOURCE:
                raise RuntimeError('Physical BlueBoat source required')
            if not mission['telemetryFresh'] or not audit['missionValidated']:
                raise RuntimeError('Fresh mission readback and telemetry required')
            if audit.get('snapshotAgeSeconds') is None or audit['snapshotAgeSeconds']>30:
                raise RuntimeError('Mission readback too old')
            if not self.armed or self.mode!='AUTO' or self.mode_at is None or time.monotonic()-self.mode_at>3:
                raise RuntimeError('Fresh AUTO heartbeat required')
            if not state.initialized or not state.torque_enabled or state.lock_state!='unlocked' or state.retract_limit.fault:
                raise RuntimeError('Winch must be initialized, unlocked, torque enabled and fault-free')
            if state.depth.active or state.motion.velocity!=0 or state.home_adjust_mode or state.home_recovery_mode:
                raise RuntimeError('Winch busy')
            status=depth_control.get_status(read_position=True)
            if not assess_home(status,sampled_at=time.monotonic()).get('encoderHomeCandidate'):
                raise RuntimeError('Calibrated encoder HOME required before starting')
            if ownership.snapshot()['owner']!='manual':
                raise RuntimeError('Winch owned by another controller')
            if any(s['targetDepth'] > depth_limit or s['samplingDuration'] > sample_limit_s for s in stations):
                raise ValueError('Station exceeds approved depth or sampling ceiling; no silent truncation')
            self.last_run=None
            self.source=(mission['sourceSystem'],mission['sourceComponent'])
            self.audit_generation=audit['auditGeneration']
            self.stations=[dict(s) for s in stations]
            self.index=0;self.completed=[];self.error=None
            self.advance_request=None;self.advance_sent_at=None
            self.depth_limit=float(depth_limit);self.sample_limit=int(sample_limit_s)
            self.stop_event.clear();self.phase='navigating'
            self.worker=Thread(target=self._run,daemon=True,name='ctd-field-mission')
            self.worker.start()
            return self.snapshot()

    def stop(self):
        with self.stop_lock:
            return self._stop_locked()

    def _stop_locked(self):
        # Stop hardware first. Never discard the station snapshot while a worker
        # could still be using it for motion or mission advancement.
        with self.lock:
            self.stop_event.set()
            self.advance_request = None
            previous_phase = self.phase
            self.phase = 'stopping'
            worker = self.worker
        try:
            depth_control.cancel(stop=True)
            if state.initialized: control.execute_stop()
        except Exception as exc:
            with self.lock:
                self.phase = 'fault'
                self.error = 'STOP FAILED: ' + str(exc)
            raise
        if worker is not None and worker.is_alive():
            worker.join(timeout=5)
        with self.lock:
            if worker is not None and worker.is_alive():
                # Keep the old snapshot until the worker is demonstrably stopped.
                # Do not permit configuration replacement or a new run.
                self.phase = 'stopping'
                return self.snapshot()
            self.last_run = {
                'phase': previous_phase, 'error': self.error,
                'stationCount': len(self.stations),
                'completedStations': list(self.completed),
            }
            self.worker = None
            self.stations = []
            self.index = 0
            self.completed = []
            self.source = None
            self.audit_generation = None
            self.advance_request = None
            self.advance_sent_at = None
            self.error = None
            self.phase = 'stopped'
            return self.snapshot()

    def _evidence(self, station, require_loiter=True):
        mission=mission_monitor.snapshot();audit=mission_audit.snapshot()
        if self.source != config.BOAT_SOURCE or not mission['telemetryFresh'] or tuple((mission['sourceSystem'],mission['sourceComponent']))!=self.source:
            raise RuntimeError('MAVLink mission source lost or changed')
        if not audit['missionValidated'] or audit['auditGeneration']!=self.audit_generation:
            raise RuntimeError('Mission validation changed or expired')
        if not self.armed or self.mode!='AUTO' or self.mode_at is None or time.monotonic()-self.mode_at>3:
            raise RuntimeError('BlueBoat no longer reports fresh AUTO mode')
        if require_loiter and mission['currentSequence']!=station['loiterSequence']:
            raise RuntimeError('LOITER_UNLIM mission item changed')
        position=ctd_position_monitor.snapshot(station,expected_source=self.source)
        gps=ctd_gps_fix_monitor.snapshot(expected_source=self.source)
        if not position['positionFresh'] or not position['stableNow']:
            raise RuntimeError('Station GPS/speed stale or outside 3m/0.3m/s limits')
        if not gps.get('gpsFixValid'):
            raise RuntimeError('GPS fix invalid')
        if not state.initialized or not state.torque_enabled or state.lock_state != 'unlocked' or state.retract_limit.fault:
            raise RuntimeError('Winch readiness lost')
        if self.stop_event.is_set():
            raise RuntimeError('Autonomous session stopped')

    def _wait_motion(self, desired, direction, station):
        first=depth_control.get_status(read_position=True)
        if not first.get('success'):
            raise RuntimeError('Encoder unavailable at movement start')
        progress=ProgressWatchdog(direction,time.monotonic(),first.get('cable_payout_m'))
        end=time.monotonic()+MAX_RUN_S
        while time.monotonic()<end:
            self._evidence(station)
            status=depth_control.get_status(read_position=True)
            if not status.get('success') or status.get('safety_fault'):
                raise RuntimeError('Encoder or motor safety fault')
            if not status['active']:
                if status['phase']!=desired:
                    raise RuntimeError('Motion ended unexpectedly: '+str(status['phase']))
                return
            progress.update(time.monotonic(),status.get('cable_payout_m'))
            if self.stop_event.wait(.15):
                raise RuntimeError('Stopped')
        raise RuntimeError('Motor motion timeout')

    def _cycle(self, station):
        ownership.acquire_bench_cycle()
        try:
            with command_as('bench_cycle'):
                self._evidence(station)
                with self.lock:
                    self._evidence(station)
                    self.phase='deploying'
                    result = depth_control.set_target(station['targetDepth'])
                    if not result.get('success'): raise RuntimeError('Depth start failed')
                self._wait_motion('target_reached',1,station)
                with self.lock:self.phase='sampling'
                end=time.monotonic()+station['samplingDuration']
                while time.monotonic()<end:
                    self._evidence(station)
                    status = depth_control.get_status(read_position=True)
                    depth = status.get('depth_m')
                    if (not status.get('success') or status.get('safety_fault') or
                        not isinstance(depth, (int, float)) or
                        not abs(depth - station['targetDepth']) <= config.DEPTH_TOLERANCE_M):
                        raise RuntimeError('Sampling depth feedback outside tolerance')
                    if self.stop_event.wait(.1):raise RuntimeError('Stopped')
                with self.lock:
                    self._evidence(station)
                    self.phase='retracting'
                    result = depth_control.go_home()
                    if not result.get('success'): raise RuntimeError('HOME start failed')
                self._wait_motion('home_reached',-1,station)
                with self.lock:self.phase='verifying_home'
                stable=None;deadline=time.monotonic()+8
                while time.monotonic()<deadline:
                    self._evidence(station)
                    status=depth_control.get_status(read_position=True)
                    home=assess_home(status,sampled_at=time.monotonic())
                    velocity=measured_velocity()
                    good=home.get('encoderHomeCandidate') and velocity.get('measuredStoppedCandidate') and velocity.get('measuredVelocityFresh')
                    if not good:stable=None
                    elif stable is None:stable=time.monotonic()
                    elif time.monotonic()-stable>=3:break
                    if self.stop_event.wait(.2):raise RuntimeError('Stopped')
                else:raise RuntimeError('Sustained HOME/stop feedback failed')
        finally:
            try:depth_control.cancel(stop=True)
            finally:ownership.release_bench_cycle()

    def _run(self):
        try:
            for i,station in enumerate(self.stations):
                with self.lock:self.index=i;self.phase='navigating'
                stable=None;wait_deadline=time.monotonic()+900
                while time.monotonic()<wait_deadline:
                    if self.stop_event.is_set():raise RuntimeError('Stopped')
                    mission=mission_monitor.snapshot()
                    if not mission['telemetryFresh'] or not self.armed or self.mode != 'AUTO' or self.mode_at is None or time.monotonic()-self.mode_at>3:
                        raise RuntimeError('Navigation telemetry or armed AUTO lost')
                    if not mission_audit.snapshot()['missionValidated'] or mission_audit.snapshot()['auditGeneration'] != self.audit_generation:
                        raise RuntimeError('Mission validation expired')
                    if mission.get('currentSequence')==station['loiterSequence']:
                        try:self._evidence(station)
                        except RuntimeError:stable=None
                        else:
                            if stable is None:stable=time.monotonic()
                            if time.monotonic()-stable>=5:break
                    else:stable=None
                    if self.stop_event.wait(.2):raise RuntimeError('Stopped')
                else:raise RuntimeError('Station arrival timed out')
                self._cycle(station)
                # Check motor ownership and fresh HOME again before ANY mission advancement.
                if ownership.snapshot()['owner']!='manual':raise RuntimeError('Motor ownership not released')
                if not assess_home(depth_control.get_status(read_position=True),sampled_at=time.monotonic()).get('encoderHomeCandidate') or not measured_velocity().get('measuredStoppedCandidate'):
                    raise RuntimeError('HOME or stationary feedback lost before advancement')
                self._evidence(station)
                with self.lock:
                    self.completed.append(i)
                    if i==len(self.stations)-1:
                        self.phase='finished';return
                    next_seq=self.stations[i+1]['waypointSequence']
                    self.advance_request=next_seq
                    self.advance_sent_at=None
                    self.phase='advancing'
                deadline=time.monotonic()+12
                while time.monotonic()<deadline:
                    if self.stop_event.is_set():raise RuntimeError('Stopped')
                    mission=mission_monitor.snapshot()
                    if not mission['telemetryFresh'] or not self.armed or self.mode != 'AUTO' or self.mode_at is None or time.monotonic()-self.mode_at>3:
                        raise RuntimeError('Navigation telemetry or armed AUTO lost during advancement')
                    if mission['telemetryFresh'] and mission['currentSequence']==next_seq and self.advance_sent_at is not None:
                        with self.lock:self.advance_request=None
                        break
                    if self.stop_event.wait(.2):raise RuntimeError('Stopped')
                else:raise RuntimeError('BlueBoat mission advancement unconfirmed')
            with self.lock:self.phase='finished'
        except Exception as exc:
            with self.lock:
                if self.phase not in ('stopped','stopping'):self.error=str(exc)
                self.advance_request=None
            self.stop_event.set()
            try:
                depth_control.cancel(stop=True)
                if state.initialized: control.execute_stop()
            except Exception as stop_exc:
                with self.lock:self.error=str(self.error)+'; STOP FAILED: '+str(stop_exc)
            finally:
                with self.lock:
                    if self.phase not in ('stopped','stopping'): self.phase='fault'

field_mission=FieldMission()


