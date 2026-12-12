"""File RPC to a separately launched Isaac process; contains no robot transport."""
import asyncio
import json
from pathlib import Path
import time
import uuid


class IsaacBridge:
    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.lock = asyncio.Lock()
        self.last_image = None
        self.last_third_image = None

    def status(self):
        path = self.directory/'bridge-status.json'
        result=json.loads(path.read_text(encoding='utf-8')) if path.exists() else {'ready':False}
        profile_path=self.directory/'robot-profile.json'
        if profile_path.exists():
            profile=json.loads(profile_path.read_text(encoding='utf-8'))
            result['robot_profile']={key:profile[key] for key in ('id','name','version','sha256')}
        contract_path=self.directory/'runtime-contract.json'
        if contract_path.exists():
            contract=json.loads(contract_path.read_text(encoding='utf-8'))
            result['runtime_config_sha256']=contract['config_sha256']
        return result

    def supports(self, name):
        return name in self.status().get('capabilities', [])

    async def prepare_scene(self, scene):
        if scene not in self.status().get('scenes',[]):
            raise ValueError('模擬後端尚未支援此場景切換，請更新模擬程式')
        return await self.request('configure_scene',scene=scene)

    def capability_status(self,name):
        path=self.directory/'skill-profiles.json'
        profiles=json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
        meta={'execution_profile':profiles[name]} if name in profiles else {}
        if name in ('motion.mouth','native.mouth'):
            meta.update(validation_scope='command_contract',limitation='No physical mouth joint; cannot claim mechanical mouth motion')
        if name in ('audio.sound','audio.sing','native.sound'):
            meta.update(validation_scope='offline_audio_asset',limitation='No speaker/acoustic output in Isaac')
        if name=='obstacle.set_mode':
            meta.update(validation_scope='control_path',limitation='Ideal simulated ToF only; hardware calibration remains unverified')
        if name=='native.do':meta['unavailable_arguments']={'skill':['kick_left','kick_right']}
        return meta

    async def execute(self, binding, arguments):
        if binding.get('kind')=='action' and arguments.get('action') in ('sound','sing'):
            from ooa_audio import render
            return await render(arguments,self.directory/'audio')
        if binding.get('kind')=='native' and binding.get('method')=='robot.sound':
            from ooa_audio import render
            return await render(dict(action='sound',sound=arguments['tag']),self.directory/'audio')
        return await self.request('execute', binding=binding, arguments=arguments)

    async def request(self, operation, **value):
        async with self.lock:
            request_id = uuid.uuid4().hex
            temporary = self.directory/'request.tmp'
            temporary.write_text(json.dumps({'id':request_id,'operation':operation,**value},allow_nan=False),encoding='utf-8')
            for attempt in range(100):
                try:temporary.replace(self.directory/'request.json');break
                except PermissionError:
                    if attempt==99:raise
                    await asyncio.sleep(.01)
            deadline = time.monotonic()+(300 if value.get('binding',{}).get('tool')=='duck_autod' else 100)
            while time.monotonic() < deadline:
                if not self.status().get('ready'):raise RuntimeError('Isaac stopped before confirming the request; never retry the action')
                path = self.directory/'response.json'
                if path.exists():
                    try:
                        result = json.loads(path.read_text(encoding='utf-8'))
                    except PermissionError:
                        # Windows can briefly lock a just-published receipt.
                        # Wait for that same response; never resend the action.
                        await asyncio.sleep(.01)
                        continue
                    if result.get('id') == request_id:
                        payload = result['result']
                        image_path = payload.pop('image_path', None)
                        third_path = payload.pop('third_image_path', None)
                        if third_path:
                            resolved=(self.directory/third_path).resolve()
                            if not resolved.is_relative_to(self.directory):raise RuntimeError('Invalid observer image path')
                            self.last_third_image=resolved
                        if image_path:
                            resolved = (self.directory/image_path).resolve()
                            if not resolved.is_relative_to(self.directory):
                                raise RuntimeError('Invalid simulator image path')
                            self.last_image = resolved
                        return payload
                await asyncio.sleep(.05)
            raise TimeoutError('Isaac capability result not received; never retry an unknown action')

    async def stop(self):
        # Out-of-band cancellation is observed even during a long physics action.
        (self.directory/'cancel').touch()
