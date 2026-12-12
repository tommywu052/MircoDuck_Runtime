"""NOOA capability catalog derived from the existing Duck UI/voice contracts.

Registration is distinct from backend availability and physical validation.
There is deliberately no connection to a robot on import or catalog reads.
"""
import copy
import hashlib
from pathlib import Path


def catalog():
    from app import radxa_voice_schema
    tools, _ = radxa_voice_schema()
    action = next(t for t in tools if t['name'] == 'duck_action')
    result = {}
    for name in action['parameters']['properties']['action']['enum']:
        group = 'system' if name == 'status' else 'audio' if name in ('sound', 'sing') else 'motion'
        schema = copy.deepcopy(action['parameters'])
        schema['properties'].pop('action')
        schema['required'] = [k for k in schema.get('required', []) if k != 'action']
        result[group+'.'+name] = dict(name=group+'.'+name, parameters=schema,
            source='radxa_voice_schema → validate_radxa_action → RadxaRuntime.execute_action',
            binding=dict(kind='action', action=name),
            description=f'Existing Duck action={name}. '+(
                'Body turn: direction=turn_left/turn_right with degrees; never replace with a head look. '
                'steps/duration_s/degrees/turns are mutually exclusive; angle completion uses measured feedback.'
                if name == 'move' else 'Use the existing action semantics and report its actual receipt.'))
    aliases = {'duck_camera':'vision.observe', 'duck_obstacle':'obstacle.set_mode',
               'duck_autod':'navigation.cruise', 'duck_sleep':'voice.sleep'}
    for tool in tools:
        if tool['name'] in aliases:
            name = aliases[tool['name']]
            result[name] = dict(name=name, parameters=copy.deepcopy(tool['parameters']),
                description=tool['description'], source='radxa_voice_schema / '+tool['name'],
                binding=dict(kind='tool', tool=tool['name']))
    from mobile_remote import SKILLS
    def object_schema(properties):
        return dict(type='object',properties=properties,required=list(properties),additionalProperties=False)
    def bounded(lo,hi):return dict(type='number',minimum=lo,maximum=hi)
    native_schemas={
        'move':object_schema({k:bounded(-v,v) for k,v in [('vx',.3),('vy',.3),('vyaw',1.5)]}),
        'head':object_schema({k:bounded(-1,1) for k in ('neck_pitch','head_pitch','head_yaw','head_roll')}),
        'mouth':object_schema({'open':bounded(0,1)}),
        'sound':object_schema({'tag':dict(type='string',enum=['chirp'])}),
        'do':object_schema({'skill':dict(type='string',enum=sorted(SKILLS))}),
        'enable':object_schema({'on':dict(type='boolean'),'toggle':dict(const=False)})}
    for method in ('robot.enable','robot.init','robot.stop','robot.relax','robot.health',
                   'robot.move','robot.head','robot.mouth','robot.sound','robot.do'):
        name = 'native.'+method.removeprefix('robot.')
        result[name] = dict(name=name, parameters=native_schemas.get(method.removeprefix('robot.'),object_schema({})),
            description='Existing mobile/gamepad RPC; parameters validated by mobile_remote.validate. '+
                ('skill='+', '.join(sorted(SKILLS)) if method=='robot.do' else ''),
            source='mobile_remote.validate / original robotd RPC',
            binding=dict(kind='native', method=method))
    result['native.pose']=dict(name='native.pose',parameters=object_schema({
        'z':bounded(-.025,.010),'roll':bounded(-.26,.26),'pitch':bounded(-.26,.26),'active':dict(type='boolean')}),
        description='Existing gamepad standing body pose, bounded hold then neutral; z metres, roll/pitch radians. '
            'Uses the saved robotd trained ranges, never raw joint angles.',
        source='saved duck-ipc-proto::PoseParams / robotd apply_intent(robot.pose)',binding=dict(kind='native_pose',method='robot.pose'))
    result['depth.read'] = dict(name='depth.read', parameters={'type':'object','additionalProperties':False},
        description='Read the existing 8x8 ToF frame, validity and age. Generic obstacle range is not a chair range.',
        source='ToFView.status / frame', binding=dict(kind='depth'))
    result['motion.velocity_pulse']=dict(name='motion.velocity_pulse',
        parameters=object_schema({**native_schemas['move']['properties'],'duration_s':bounded(.1,1)}),
        description='Bounded pulse of the SAME existing joystick robot.move velocities, then robot.stop. '
            'Use a smaller vx near a target (walking policy requires speed >0.05 m/s). '
            'duration_s=0.1..1. Returns actual heading feedback; observe again after each pulse.',
        source='mobile_remote.validate(robot.move) + existing robot.stop / bounded lease',
        binding=dict(kind='velocity_pulse'))
    result['depth.target_range'] = dict(name='depth.target_range', parameters={
        'type':'object','properties':{'frame_id':{'type':'integer'},'box':{'type':'array',
        'items':{'type':'number','minimum':0,'maximum':1},'minItems':4,'maxItems':4}},
        'required':['frame_id','box'],'additionalProperties':False},
        description='Associate CURRENT image ROI with calibrated 8x8 ToF. Box the WHOLE visible target, not a single narrow chair leg. '
            'A box narrower than one ToF cell can have no samples. Insufficient ROI is a read failure: do not move; '
            're-observe or select a valid visible object ROI. Never infer metres from RGB.',
        source='composed RGB/ToF capability; backend calibration required', binding=dict(kind='target_range'))
    return result


def validate(name, arguments):
    if not isinstance(arguments, dict):
        raise ValueError('Capability arguments must be an object')
    entry = catalog().get(name)
    if entry is None:
        raise ValueError('Unregistered capability: '+str(name))
    import jsonschema
    try:jsonschema.validate(arguments, entry['parameters'])
    except jsonschema.ValidationError as error:
        raise ValueError('Capability arguments do not match the existing UI contract: '+error.message) from error
    binding = entry['binding']
    if binding['kind'] == 'action':
        if 'action' in arguments:
            raise ValueError('Action name is bound by the capability, not user arguments')
        from move_spec import validate_radxa_action
        return entry, validate_radxa_action({'action':binding['action'], **arguments})
    if binding['kind'] == 'native':
        from mobile_remote import validate as validate_native
        _, arguments = validate_native({'method':binding['method'], 'params':arguments})
    if binding['kind']=='velocity_pulse':
        from mobile_remote import validate as validate_native
        validate_native({'method':'robot.move','params':{k:arguments[k] for k in ('vx','vy','vyaw')}})
    if binding['kind'] == 'target_range':
        l,t,r,b = arguments['box']
        if l >= r or t >= b:
            raise ValueError('Invalid ROI')
    return entry, arguments


class MicroDuckCapabilities:
    """One dispatch boundary for Isaac and, after validation, real Duck adapters."""
    def __init__(self, backend):
        self._backend = backend
        self._catalog = catalog()

    def describe(self):
        return [{**{k:v for k,v in entry.items() if k != 'binding'},
                 'available': self._backend.supports(name),
                 **getattr(self._backend,'capability_status',lambda n:{})(name)} for name,entry in self._catalog.items()]

    async def call(self, name, arguments):
        entry, checked = validate(name, arguments)
        if not self._backend.supports(name):
            return {'ok':False,'state':'backend_unavailable',
                    'error':'此能力已註冊，但目前後端尚未提供或驗證；不能宣稱 MicroDuck 不支援。'}
        return await self._backend.execute(entry['binding'], checked)


def source_hashes():
    root = Path(__file__).resolve().parent
    return {name:hashlib.sha256((root/name).read_bytes()).hexdigest()
            for name in ('app.py','move_spec.py','motion_core.py','motion_client.py','mobile_remote.py')}
