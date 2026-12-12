"""Deterministic arbitration: the original pad is always the motor owner."""
import math
import random
import time
import uuid
from collections import deque
from move_spec import movement_spec, TURN_SPEED, MAX_MOTION_SECONDS

HEAD_KEYS = ('neck_pitch', 'head_pitch', 'head_yaw', 'head_roll')
HEAD_GAIN = 5.20  # Twice v5, including speech expressions; native policy remains the actuator owner.
HEAD_LIMIT = 1.0  # Command units, below the original pad's 2.5 full scale.
SIT_BACKOFF_STEPS = 5  # Time estimate, not a footfall counter.
SIT_BACKOFF_SECONDS = .5 + .5*SIT_BACKOFF_STEPS
VOICE_MOVE_SPEED = .30  # Match the mobile fast profile / native full-stick input.
VOICE_FORWARD_SPEED = .195  # Standard 65% profile for voice forward commands.
BACKWARD_SPEED = VOICE_MOVE_SPEED
SIT_BACKOFF_SPEED = .28


def number(value, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('Expected a finite number')
    return max(low, min(high, float(value)))


class MotionCore:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.session = uuid.uuid4().hex
        self.manual_seq = 0
        self.pad = False
        self.pad_ready = False
        self.pad_at = -1e9
        self.axes, self.axis_info, self.buttons = {}, {}, set()
        self.last_frame = 0
        self.obstacle_chord_at=None
        self.obstacle_chord_ready=False
        self.obstacle_chord_deadline=0.
        self.obstacle_chord_notice=''
        self.robot, self.robot_at = {}, -1e9
        self.board_temp_c = None
        self.lease_at = -1e9
        self.events = deque(maxlen=64)
        self.event_id = 0
        self.plan = None
        self.envelopes = deque(maxlen=100)
        self.speech_context = None
        self.speech_id = None
        self.speech_start = 0
        self.phase = random.uniform(0, math.tau)
        self.speech_rates = (4.1, 1.8, 2.3)
        self.base_head = dict.fromkeys(HEAD_KEYS, 0.)
        self.last_pad_head = -1e9
        self.last_pad_pose = -1e9
        self.had_overlay = False
        self.skill_until = 0
        self.sit_sequence_id = None
        self.last_result = {}
        self.voice_ready=False
        self.voice_authorized=False
        self.voice_history=deque(maxlen=8)
        self.voice_preparing=False
        self.voice_epoch=0
        self.voice_context=None
        self.voice_preparation_id=None
        self.voice_result={'state':'inactive','message':'語音備用未啟用'}
        self.robot_seq=0
        self.audit = deque(maxlen=50)

    def cancel(self, reason='cancelled'):
        if self.sit_sequence_id and not self.plan:
            self.last_result = {'ok': False, 'state': 'cancelled', 'reason': reason,
                                'action_id': self.sit_sequence_id}
        self.sit_sequence_id = None
        if self.plan:
            self.last_result = {'ok': False, 'state': 'cancelled', 'reason': reason, 'action_id': self.plan['id']}
        self.plan = None
        self.envelopes.clear()
        self.speech_id = None

    def context(self):
        return {'session': self.session, 'manual_seq': self.manual_seq}

    def disarm_voice(self,reason):
        self.voice_authorized=False
        self.suspend_voice(reason)

    def suspend_voice(self,reason):
        """Stop this output session while retaining gamepadless voice eligibility."""
        self.voice_epoch+=1
        self.voice_ready=self.voice_preparing=False
        self.voice_history.append({'at':self.clock(),'reason':reason,'authorized':self.voice_authorized})
        self.voice_result={'ok':False,'state':'suspended' if self.voice_authorized else 'inactive',
                           'preparation_id':self.voice_preparation_id,'message':reason}

    def voice_prepare_error(self,context,*,recovery=False):
        if self.clock()-self.lease_at>.6:return 'PC 控制租約過期'
        if not self.context_valid(context):return '控制權已被手動操作更新'
        if self.pad and (not self.pad_ready or self.clock()-self.pad_at>.25 or not self.neutral()):return '手柄正在操作或狀態過期'
        if self.clock()-self.robot_at>.5:return '機器狀態過期'
        safety=self.robot.get('safety',{})
        # Explicit zero-speed preparation follows native Start even when down.
        # This exception never applies to action/locomotion gates.
        if recovery:return ''
        if safety.get('limp'):return '目前處於倒地卸力，請先扶正機身再喚醒'
        if safety.get('stand_recovery'):return '原控制器正在復位，請等待站穩後再喚醒'
        if safety.get('fallen'):return '目前倒地，請先扶正機身，再說 Hey Jarvis 準備站姿'
        return ''

    def context_valid(self, context):
        return isinstance(context, dict) and context == self.context()

    def neutral(self, allow_voice_key=False,ignore_buttons=(),stick_limit=.12):
        if self.buttons-set(ignore_buttons):
            return False
        for code, value in self.axes.items():
            info = self.axis_info.get(code, {})
            if code in (0, 1, 3, 4):
                mid = (info.get('min', -32768)+info.get('max', 32767))/2
                span = max(1, (info.get('max', 32767)-info.get('min', -32768))/2)
                if abs(value-mid)/span > stick_limit:
                    return False
            elif code in (2, 5):
                if value > info.get('min', 0)+.12*max(1, info.get('max', 1023)-info.get('min', 0)):
                    return False
            elif code in (16, 17) and value and not (allow_voice_key and code == 16):
                return False
        return True

    def pad_report(self, report):
        kind = report.get('report')
        if kind == 'attached':
            self.disarm_voice('手柄接管')
            self.obstacle_chord_at=None
            self.obstacle_chord_ready=False
            self.session = uuid.uuid4().hex
            self.manual_seq = 0
            self.pad = True
            self.last_frame = 0
            device = report['device']
            self.axis_info = {a['code']: a for a in device.get('axes', [])}
            self.axes = {a['code']: a.get('value', 0) for a in device.get('axes', [])}
            self.buttons = {b['code'] for b in device.get('buttons', []) if b.get('pressed')}
            self.pad_ready = self.neutral()
            self.cancel('pad attached')
            return
        if kind == 'detached':
            self.obstacle_chord_at=None
            self.obstacle_chord_ready=False
            if not self.pad:
                return
            self.disarm_voice('手柄斷線；需重新喚醒才能啟用備用控制')
            self.pad = self.pad_ready = False
            self.manual_seq += 1
            self.cancel('pad detached')
            return
        if kind != 'frame' or not self.pad:
            return
        seq = report.get('seq', 0)
        if type(seq) is not int or seq <= self.last_frame:
            return
        self.last_frame = seq
        dropped = report.get('after_drop') or report.get('socket_dropped')
        old_horizontal = self.axes.get(16, 0)
        old_neutral = self.neutral()
        for event in report.get('events', []):
            code, value = event.get('code'), event.get('value')
            if event.get('kind') == 3:
                self.axes[code] = value
            elif event.get('kind') == 1:
                if value:
                    self.buttons.add(code)
                else:
                    self.buttons.discard(code)
        is_neutral = self.neutral()
        # Ignore harmless sub-deadzone stick jitter; every real operator input
        # invalidates a voice request captured before that input.
        if dropped or not is_neutral or not old_neutral:
            if self.voice_ready or self.voice_preparing:self.disarm_voice('手動輸入優先')
            self.manual_seq += 1
            self.cancel('manual input')
        if dropped:
            self.obstacle_chord_at=None
            self.obstacle_chord_ready=False
            self.pad_ready = False
            return
        if not self.pad_ready:
            self.pad_ready = is_neutral
            return  # reconnect with a key held never triggers voice
        chord={317,318} # Xbox L3 + R3: native action buttons are left untouched.
        if not self.neutral(ignore_buttons=chord,stick_limit=.35):
            if self.obstacle_chord_at is not None or self.obstacle_chord_ready:
                self.obstacle_chord_notice='組合鍵取消：搖桿偏移過大或有其他按鍵'
            self.obstacle_chord_at=None;self.obstacle_chord_ready=False
        elif chord<=self.buttons and self.obstacle_chord_at is None and not self.obstacle_chord_ready:
            self.obstacle_chord_at=self.clock()
            self.obstacle_chord_notice='L3＋R3 計時中；放開後回中才切換'
        elif not chord<=self.buttons:
            if self.obstacle_chord_at is not None:
                self.obstacle_chord_ready=self.clock()-self.obstacle_chord_at>=1
                self.obstacle_chord_deadline=self.clock()+2
                self.obstacle_chord_at=None
                self.obstacle_chord_notice='等待兩鍵放開並回中' if self.obstacle_chord_ready else '按住不足 1 秒，未切換'
        if self.obstacle_chord_ready:
            if self.clock()>self.obstacle_chord_deadline:
                self.obstacle_chord_ready=False;self.obstacle_chord_notice='未在 2 秒內回中，未切換'
            elif not (self.buttons & chord) and self.neutral():
                self.obstacle_chord_ready=False
                self.event_id+=1
                self.events.append({'id':self.event_id,'kind':'obstacle_toggle'})
                self.obstacle_chord_notice='已收到模式切換要求'
        horizontal = self.axes.get(16, 0)
        if old_horizontal == 0 and horizontal in (-1, 1) and self.neutral(allow_voice_key=True):
            self.event_id += 1
            self.events.append({'id': self.event_id, 'kind': 'wake' if horizontal < 0 else 'disable'})

    def update_robot(self, state):
        self.robot_seq+=1
        self.robot, self.robot_at = state, self.clock()
        if self.plan and self.plan.get('camera_hold') and any(abs(v) > .03
                for key in ('requested', 'applied') for v in state.get('move', {}).get(key, [])):
            self.cancel('body moved during camera observation')
        if self.plan:
            p = self.plan
            joints = state.get('joints', [])
            if p.get('outputs', 0):
                if p['action'] == 'move':
                    move = state.get('move', {})
                    p['command_seen'] |= max((abs(v) for v in move.get('requested', [])), default=0) > .05
                    p['walking_seen'] |= (state.get('policy') == 'walk' and
                        max((abs(v) for v in move.get('applied', [])), default=0) > .05)
                    if p.get('sit_after'):
                        applied = move.get('applied', [])
                        p['backward_seen'] |= (state.get('policy') == 'walk' and len(applied) == 3 and applied[0] < -.05)
                    if p['direction'] in ('turn_left', 'turn_right'):
                        sign = 1 if p['direction'] == 'turn_left' else -1
                        applied = move.get('applied', [])
                        p['turn_applied'] |= len(applied) == 3 and sign*applied[2] > .05
                        yaw = state.get('odom', {}).get('yaw')
                        if type(yaw) in (int, float) and math.isfinite(yaw) and p['baseline_yaw'] is not None:
                            delta = math.atan2(math.sin(yaw-p['baseline_yaw']), math.cos(yaw-p['baseline_yaw']))
                            p['yaw_delta'] = max(p['yaw_delta'], sign*delta)
                            if p.get('target_radians') is not None:
                                # Accumulate signed increments across +/-pi, including multi-turn moves.
                                step = math.atan2(math.sin(yaw-p['last_yaw']), math.cos(yaw-p['last_yaw']))
                                dt = self.clock()-p['last_yaw_at']
                                if dt > .5 or abs(step) > 5*max(dt, .02)+.1:
                                    p['turn_feedback_error'] = True
                                else:
                                    p['yaw_accumulated'] += sign*step
                                p['last_yaw'], p['last_yaw_at'] = yaw, self.clock()
                        elif p.get('target_radians') is not None:
                            p['turn_feedback_error'] = True
                    indices = list(range(5))+list(range(10, 15))
                else:
                    p['command_seen'] |= max((abs(a-b) for a, b in zip(state.get('head', []), p['baseline_head'])), default=0) > .02
                    if p['action'] == 'mouth':
                        p['command_seen'] = True
                    axis = (2 if p['action'] == 'shake' or (p['action'] == 'look' and p['direction'] in ('left', 'right')) else
                            3 if p['action'] == 'tilt' else 1)
                    indices = [9] if p['action'] == 'mouth' else [5+axis]
                baseline = p['baseline_joints']
                if len(joints) == len(baseline) == 15:
                    p['joint_delta'] = max(p['joint_delta'], max(abs(joints[i]-baseline[i]) for i in indices))
        safety = state.get('safety', {})
        if safety.get('fallen') or safety.get('limp'):
            if self.voice_ready:self.suspend_voice('姿態安全暫停，語音資格保留；新指令需重新確認站姿')
            self.cancel('robot safety')

    def gate(self, context, *, moving=False, require_pad=False):
        now = self.clock()
        if now-self.lease_at > .6:
            return 'PC lease expired'
        if self.voice_preparing:
            return '原控制器正在零速復位，站穩後才能接受動作'
        # A known fresh physical fault explains the refusal even without a pad.
        # Missing-controller text must never hide a fall or native recovery.
        if now-self.robot_at <= .5:
            safety=self.robot.get('safety',{})
            if safety.get('limp'):return '目前倒地卸力；可說回復站姿，請勿下達行走指令'
            if safety.get('stand_recovery'):return '原控制器正在復位，暫不接受動作'
            if safety.get('fallen'):return '目前倒地；請說回復站姿，等待零速復位後再行走'
        fallback=self.voice_ready and self.voice_context is not None and self.context_valid(self.voice_context)
        if (moving or require_pad or self.pad) and not (fallback and not self.pad) and (not self.pad or not self.pad_ready or now-self.pad_at > .25):
            if not self.pad:return '語音站姿尚未就緒，請喚醒或說回復站姿；不需連接手柄'
            return '手柄未連線或控制串流過期'
        if self.pad and not self.neutral():
            return '手柄正在操作，手動優先'
        if not self.context_valid(context):
            return '手柄狀態已變更，請重新下令'
        if now-self.robot_at > .5:
            return '機器狀態過期'
        safety = self.robot.get('safety', {})
        if safety.get('fallen') or safety.get('limp') or safety.get('stand_recovery'):
            return '機器安全狀態不允許動作'
        allowed = ('walk', 'stand') if moving else ('walk', 'stand', 'sit')
        if self.robot.get('policy') not in allowed:
            return '原控制器尚未進入可動作狀態（policy='+str(self.robot.get('policy', 'unknown'))+'）；若已按 Start，請檢查原控制器狀態，勿反覆切換'
        if now < self.skill_until:
            return '原生動作尚在進行'
        if moving and (now-self.last_pad_head < .1 or now-self.last_pad_pose < .1):
            return '請先切回手柄行走模式'
        return ''

    def status(self, after_event=0):
        return {'context': self.context(), 'pad_connected': self.pad,
                'camera_pose': self.camera_pose_status(),
                'voice_backup':{**self.voice_result,'authorized':self.voice_authorized,
                                'ready':self.voice_ready,'preparing':self.voice_preparing,'history':list(self.voice_history)},
                'obstacle_chord_notice':self.obstacle_chord_notice,
                'pad_fresh': self.pad and self.clock()-self.pad_at <= .25,
                'pad_ready': self.pad_ready, 'neutral': self.neutral(),
                'policy': self.robot.get('policy', 'unknown'),
                'board_temp_c': self.board_temp_c,
                'gate': self.gate(self.context()), 'action': self.plan['action'] if self.plan else None,
                'head_ready': not bool(self.gate(self.context())),
                'movement_gate': self.gate(self.context(), require_pad=True),
                'speaking': bool(self.envelopes), 'last_result': self.last_result,
                'events': [event for event in self.events if event['id'] > after_event],
                'audit': list(self.audit)[-12:]}

    def camera_pose_status(self):
        p = self.plan
        if not p or not p.get('camera_hold'):
            return None
        head = self.robot.get('head', [])
        target = p['camera_target']
        aligned = (isinstance(head, (list, tuple)) and len(head) == 4 and all(type(v) in (int, float) and math.isfinite(v)
                   and abs(v-w) < .08 for v, w in zip(head, target)))
        observed = p['direction'] == 'center' or (p['command_seen'] and p['joint_delta'] >= .015)
        settled = (not self.gate(p['context']) and self.clock()-p['start'] >= .5
                   and self.clock()-p['start'] < p['duration'] and p['outputs'] > 0 and aligned and observed)
        return {'id': p['id'], 'direction': p['direction'], 'settled': bool(settled)}

    def camera_pose(self, direction, context, pose_id):
        if not isinstance(pose_id, str) or len(pose_id) != 32 or any(c not in '0123456789abcdef' for c in pose_id):
            raise ValueError('Invalid camera pose identifier')
        if direction not in ('center', 'left', 'right', 'up', 'down'):
            raise ValueError('Invalid camera direction')
        # Observation moves only the head, while the existing owner stays stationary.
        if any(abs(v) > .03 for key in ('requested', 'applied')
               for v in self.robot.get('move', {}).get(key, [])):
            return {'ok': False, 'error': '機身正在移動，暫不轉頭取像'}
        result = self.action({'action': 'look', 'direction': direction, 'amount': .6}, context)
        if result.get('state') == 'accepted':
            target = [0.] * 4
            if direction != 'center':
                axis = 2 if direction in ('left', 'right') else 1
                target[axis] = (-1 if direction in ('right', 'down') else 1)*HEAD_GAIN*.18*.6
            self.plan.update(id=pose_id, camera_hold=True, camera_target=target, duration=12.)
            self.envelopes.clear()
            result['action_id'] = pose_id
            result['duration_s'] = 12.
        return result

    def release_camera(self, pose_id):
        if self.plan and self.plan.get('camera_hold') and self.plan['id'] == pose_id:
            self.cancel('camera observation finished')
        return {'ok': True}

    def speech(self, packet):
        if self.sit_sequence_id:
            return {'ok': False, 'error': '坐下流程中暫停語音頭部表情'}
        context = packet.get('context')
        error = self.gate(context)
        if error:
            return {'ok': False, 'error': error}
        if packet.get('stop'):
            self.envelopes.clear()
            self.speech_id = None
            return {'ok': True}
        duration = number(packet.get('duration', 0), 0, .5)
        delay = number(packet.get('delay', 0), 0, .3)
        level = number(packet.get('level', 0), 0, 1)
        if duration <= 0:
            raise ValueError('Empty envelope')
        if packet.get('utterance') != self.speech_id:
            self.envelopes.clear()
            self.speech_id = packet.get('utterance')
            self.speech_start = self.clock()+delay
            self.phase = random.uniform(0, math.tau)
            self.speech_rates = (random.uniform(2.8, 4.4), random.uniform(1.2, 2.2), random.uniform(1.5, 2.7))
        self.speech_context = context
        self.envelopes.append((self.clock()+delay, self.clock()+delay+duration, level))
        return {'ok': True}

    def action(self, args, context):
        if not isinstance(args, dict):
            raise ValueError('Expected action object')
        action = args.get('action')
        if action == 'status':
            return {'ok': True, **self.status()}
        if action == 'stop':
            self.cancel('voice stop')
            return {'ok': True, 'state': 'stopped', 'message': '已停止語音動作，原手柄仍可操作。'}
        supported = {'look', 'nod', 'shake', 'tilt', 'mouth', 'move', 'sit', 'stand', 'pick', 'roulade'}
        if action not in supported:
            return {'ok': False, 'error': 'Radxa 尚不支援此動作；不會轉成其他動作。'}
        if action != 'move' and any(k in args for k in ('steps', 'degrees', 'turns')):
            raise ValueError('移動數量參數只適用 move')
        error = self.gate(context, moving=action in ('move', 'pick', 'roulade'),
                          require_pad=action in ('sit', 'stand'))
        if error:
            return {'ok': False, 'error': error}
        if self.plan or self.sit_sequence_id:
            return {'ok': False, 'error': '上一個語音動作仍在進行'}
        if action in ('pick', 'roulade'):
            self.skill_until = self.clock()+ (4.5 if action == 'pick' else 2.5)
            self.envelopes.clear()
            return {'ok': True, 'state': 'requested', 'native_skill': 'ground_pick' if action == 'pick' else 'roulade',
                    'message': '已送出原生動作要求。'}
        duration = number(args.get('duration_s', 1.2), .2, 2.)
        spec = None
        count = args.get('count', 1)
        if type(count) is not int or not 1 <= count <= 3:
            raise ValueError('Invalid count')
        amount = number(args.get('amount', .5 if action == 'move' else .6), 0, 1)
        direction = args.get('direction', 'center')
        if action == 'move':
            if direction not in ('forward', 'backward', 'left', 'right', 'turn_left', 'turn_right'):
                raise ValueError('Invalid movement direction')
            spec = movement_spec(args)
            duration = spec['duration']
            if spec['target_radians'] is not None:
                yaw = self.robot.get('odom', {}).get('yaw')
                if type(yaw) not in (int, float) or not math.isfinite(yaw):
                    return {'ok': False, 'error': '缺少有效機身角度回報，未執行轉角指令'}
        elif direction not in ('center', 'left', 'right', 'up', 'down', 'both'):
            raise ValueError('Invalid head direction')
        sit_after = action == 'sit'
        if action in ('sit', 'stand'):
            seated = self.robot.get('policy') == 'sit'
            if seated == (action == 'sit'):
                return {'ok': True, 'state': 'already', 'message': '目前已是要求的姿勢。'}
            self.envelopes.clear()
            if action == 'stand':
                self.skill_until = self.clock()+4.5
                return {'ok': True, 'state': 'accepted', 'native_skill': 'sit_toggle',
                        'message': '已請求原生站起動作；接受命令不代表姿勢已完成。'}
            error = self.gate(context, moving=True)
            if error:
                return {'ok': False, 'error': error}
            action, direction, amount, duration = 'move', 'backward', .5, SIT_BACKOFF_SECONDS
        token = uuid.uuid4().hex
        self.plan = dict(id=token, action=action, direction=direction, amount=amount,
                         count=count, duration=duration, start=self.clock(), context=context,
                         outputs=0, command_seen=False, walking_seen=False, joint_delta=0.,
                         turn_applied=False, yaw_delta=0., baseline_yaw=self.robot.get('odom', {}).get('yaw'),
                         linear_speed=VOICE_MOVE_SPEED if action == 'move' else None,
                         baseline_head=list(self.robot.get('head', [0.]*4)),
                         baseline_joints=list(self.robot.get('joints', [])))
        if action == 'move' and direction == 'backward':
            self.plan['linear_speed'] = BACKWARD_SPEED
        if action == 'move' and direction == 'forward':
            self.plan['linear_speed'] = VOICE_FORWARD_SPEED
        if sit_after:
            self.plan.update(sit_after=True, backward_seen=False, linear_speed=SIT_BACKOFF_SPEED)
            self.sit_sequence_id = token
        if spec:
            self.plan.update(spec, last_yaw=self.plan['baseline_yaw'], last_yaw_at=self.clock(),
                             yaw_accumulated=0., turn_feedback_error=False)
        self.audit.append({'action': action, 'duration_s': duration, 'id': token})
        self.last_result = {'ok': True, 'action_id': token, 'state': 'accepted', 'duration_s': duration}
        if spec:
            self.last_result.update(quantity_unit=spec['unit'], requested_quantity=spec['requested'])
        if sit_after:
            self.last_result.update(state='running', phase='backing', approximate_steps=SIT_BACKOFF_STEPS,
                                    message='先後退約五步，再請求坐下。')
            return {**self.last_result, 'sit_sequence': token}
        return self.last_result

    def overlay(self):
        now = self.clock()
        context = self.plan['context'] if self.plan else self.speech_context
        gate_reason = self.gate(context)
        if gate_reason:
            self.cancel(gate_reason)
            return None
        while self.envelopes and self.envelopes[0][1] < now:
            self.envelopes.popleft()
        head, mouth, twist = [0.]*4, 0., None
        active = [env for env in self.envelopes if env[0] <= now <= env[1]]
        if active:
            level = max(env[2] for env in active)
            mouth = min(.60, max(0, (level-.008)*4.2))
            t = now-self.speech_start
            pitch_rate, yaw_rate, roll_rate = self.speech_rates
            # Stronger vocal energy gives a larger expression, without moving the neck base.
            expression = max(.8, min(1.35, .7+3*level))
            head = [0., expression*HEAD_GAIN*.035*math.sin(t*pitch_rate+self.phase),
                    expression*HEAD_GAIN*.07*math.sin(t*yaw_rate+self.phase), expression*HEAD_GAIN*.025*math.sin(t*roll_rate-self.phase)]
            if getattr(self, 'suppress_speech_head', False) and self.pad:
                head = [0.]*4
        if self.plan:
            p = self.plan
            t = (now-p['start'])/p['duration']
            target = p.get('target_radians')
            angle_reached = target is not None and p['yaw_accumulated'] >= target-min(math.radians(5), target*.1)
            if target is not None and not angle_reached and not p['turn_feedback_error']:
                elapsed = now-p['start']
                progress = p['yaw_accumulated']
                if elapsed >= 1 and progress >= math.radians(3):
                    estimated = elapsed + (target-progress)/max(.05, progress/elapsed)*1.5 + 1
                    p['duration'] = min(MAX_MOTION_SECONDS, max(p['duration'], estimated))
                    t = elapsed/p['duration']
            if target is not None and now-p['last_yaw_at'] > .5:
                p['turn_feedback_error'] = True
            if t >= 1 or angle_reached or p.get('turn_feedback_error'):
                observed = (p['command_seen'] and p['joint_delta'] >= .015 and
                            (p['action'] != 'move' or p['walking_seen']))
                if p['action'] == 'move' and p['direction'] in ('turn_left', 'turn_right'):
                    observed = observed and p['turn_applied'] and p['yaw_delta'] >= .015
                if p.get('sit_after'):
                    observed = observed and p['backward_seen']
                if target is not None:
                    observed = observed and angle_reached and not p['turn_feedback_error']
                self.last_result = {'ok': observed, 'action_id': p['id'],
                    'state': 'motion_observed' if observed else 'not_observed',
                    'evidence': {**{k: p[k] for k in ('action', 'direction', 'outputs', 'command_seen', 'walking_seen', 'joint_delta', 'linear_speed', 'turn_applied', 'yaw_delta')},
                                 'duration_s': p['duration']},
                    'message': '已收到關節動作回報。' if observed else '未確認動作執行。'}
                if p.get('sit_after'):
                    self.last_result['evidence']['backward_seen'] = p['backward_seen']
                if p.get('unit'):
                    self.last_result['evidence'].update(quantity_unit=p['unit'], requested_quantity=p['requested'])
                if target is not None:
                    turned = (p['command_seen'] and p['walking_seen'] and p['joint_delta'] >= .015
                              and p['turn_applied'] and p['yaw_accumulated'] >= math.radians(3))
                    self.last_result['evidence'].update(target_degrees=math.degrees(target),
                        observed_degrees=math.degrees(p['yaw_accumulated']), feedback_error=p['turn_feedback_error'],
                        turn_speed_rad_s=TURN_SPEED)
                    self.last_result['completed'] = observed
                    if turned and not observed:
                        self.last_result['state'] = 'motion_partial'
                    side = '左' if p['direction'] == 'turn_left' else '右'
                    self.last_result['message'] = ('機身估測轉角已達目標。' if observed else
                        f'已{side}轉約{math.degrees(p["yaw_accumulated"]):.0f}°，未確認達到{math.degrees(target):.0f}°。'
                        if turned else '未確認轉動，已停止。')
                self.plan = None
            else:
                action, direction, amount = p['action'], p['direction'], p['amount']
                taper = math.sin(math.pi*t)
                amplitude = HEAD_GAIN*.18*amount
                if p.get('camera_hold'):
                    head = [v*min(1., (now-p['start'])/.25) for v in p['camera_target']]
                    mouth = 0.
                elif action == 'move':
                    if self.gate(p['context'], moving=True):
                        self.cancel('manual or posture change')
                        return None
                    # Voice movement uses the same fast input as the phone.
                    speed = p['linear_speed']
                    twist = {'vx': 0., 'vy': 0., 'vyaw': 0.}
                    axis, sign = {'forward': ('vx', 1), 'backward': ('vx', -1),
                                  'left': ('vy', 1), 'right': ('vy', -1),
                                  'turn_left': ('vyaw', 1), 'turn_right': ('vyaw', -1)}[direction]
                    twist[axis] = sign*(TURN_SPEED if axis == 'vyaw' else speed)
                elif action == 'mouth':
                    mouth = .6*amount*taper
                elif action in ('nod', 'shake') or (action == 'tilt' and direction == 'both'):
                    axis = {'nod': 1, 'shake': 2, 'tilt': 3}[action]
                    head[axis] += amplitude*math.sin(math.tau*p['count']*t)*taper
                else:
                    axis = 3 if action == 'tilt' else (2 if direction in ('left', 'right') else 1)
                    sign = -1 if direction in ('right', 'down') else 1
                    if direction != 'center':
                        head[axis] += sign*amplitude*taper
        if not active and self.plan is None:
            return None
        return {'head': {k: max(-HEAD_LIMIT, min(HEAD_LIMIT, v)) for k, v in zip(HEAD_KEYS, head)}, 'mouth': mouth, 'twist': twist}
