"""Offline Azure config tests: preserve settings, never return credentials to browsers."""
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/duck_web_voice'))
import server


class VoiceConfigTests(unittest.IsolatedAsyncioTestCase):
    async def test_browser_configuration_excludes_key_and_endpoint(self):
        config = dict(AZURE_OPENAI_ENDPOINT='https://example.invalid',
                      AZURE_OPENAI_API_KEY='offline-sentinel-do-not-return',
                      AZURE_OPENAI_DEPLOYMENT_NAME='gpt-realtime')
        request = type('Request', (), {'app': {'config': config}})()
        response = await server.voice_config(request)
        self.assertEqual(json.loads(response.text), {'configured': True, 'model': 'gpt-realtime', 'demo': False})
        self.assertNotIn(config['AZURE_OPENAI_API_KEY'], response.text)
        self.assertNotIn(config['AZURE_OPENAI_ENDPOINT'], response.text)

    async def test_template_contains_only_empty_key_and_required_settings(self):
        example = json.loads((ROOT / 'config/voice.example.json').read_text(encoding='utf-8'))
        self.assertEqual(example['AZURE_OPENAI_API_KEY'], '')
        self.assertIn('YOUR-RESOURCE', example['AZURE_OPENAI_ENDPOINT'])
        self.assertIn('AZURE_OPENAI_DEPLOYMENT_NAME', example)
        with patch.dict(os.environ, example, clear=True):
            loaded = server.load_config()
        self.assertEqual(loaded['AZURE_OPENAI_API_KEY'], '')
        self.assertEqual(loaded['AZURE_OPENAI_DEPLOYMENT_NAME'], 'gpt-realtime')


if __name__ == '__main__':
    unittest.main()
