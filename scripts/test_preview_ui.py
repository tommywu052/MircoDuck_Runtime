import unittest
from aiohttp.test_utils import TestClient, TestServer
from preview_ui import create_app


class PreviewTests(unittest.IsolatedAsyncioTestCase):
    async def test_ui_contains_single_capture_button_and_no_removed_buttons(self):
        async with TestClient(TestServer(create_app())) as client:
            response = await client.get('/')
            html = await response.text()
            self.assertEqual(response.status, 200)
            self.assertEqual(html.count('data-skill="headstand_capture"'), 1)
            self.assertNotIn('data-skill="headstand_sustain"', html)
            self.assertNotIn('data-skill="headstand_crown"', html)
            self.assertEqual((await client.get('/assets/mobile.css')).status, 200)
            self.assertEqual((await client.get('/api/status')).status, 503)


if __name__ == '__main__':
    unittest.main()
