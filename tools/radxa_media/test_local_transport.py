"""Linux-only subprocess transport tests. No hardware, network, or motor access."""
import os
import shlex
import sys
import unittest
from unittest.mock import patch
from local_transport import LocalClient,LocalChannel


@unittest.skipUnless(os.name=='posix','Run subprocess pipe tests on Linux/WSL or Radxa')
class LocalTransportTests(unittest.TestCase):
    def channel(self,program):
        channel=LocalChannel()
        self.addCleanup(channel.close)
        channel.exec_command(shlex.join([sys.executable,'-u','-c',program]))
        return channel

    def test_bidirectional_pcm_is_unmodified(self):
        channel=self.channel('import sys; b=sys.stdin.buffer.read(6);sys.stdout.buffer.write(b);sys.stdout.buffer.flush()')
        channel.sendall(b'\x00\xff\x01\x80\x00\x01')
        self.assertEqual(channel.recv(6),b'\x00\xff\x01\x80\x00\x01')
        self.assertEqual(channel.recv_exit_status(),0)

    def test_eof_and_exit_status(self):
        channel=self.channel('import sys;sys.exit(7)')
        self.assertEqual(channel.recv_exit_status(),7)
        self.assertEqual(channel.recv(20),b'')
        self.assertTrue(channel.closed)
        self.assertFalse(channel.recv_ready())

    def test_shutdown_write_delivers_eof(self):
        channel=self.channel('import sys; b=sys.stdin.buffer.read();print(len(b),flush=True)')
        channel.sendall(b'abcd');channel.shutdown_write()
        self.assertEqual(channel.recv(30),b'4\n')

    def test_stderr_can_be_read_after_process_finishes(self):
        channel=self.channel('import sys;sys.stderr.write("underrun\\n")')
        self.assertEqual(channel.recv_exit_status(),0)
        self.assertEqual(channel.read_stderr(),b'underrun\n')
        self.assertEqual(channel.read_stderr(3),b'und')

    def test_close_terminates_owned_process(self):
        channel=self.channel('import time;time.sleep(60)')
        channel.close()
        self.assertIsNotNone(channel.process.poll())

    def test_read_deadline(self):
        channel=self.channel('import time;time.sleep(60)')
        channel.settimeout(.02)
        with self.assertRaises(TimeoutError):channel.recv(1)

    def test_local_connect_needs_no_password_or_paramiko(self):
        from remote import connect
        with patch.dict(os.environ,{'RADXA_LOCAL':'1'},clear=True):
            client=connect()
        self.assertIsInstance(client,LocalClient)
        self.assertTrue(client.is_active());client.close()

    def test_no_shell_expansion(self):
        marker='$(must-not-execute) ; literal'
        channel=LocalChannel();self.addCleanup(channel.close)
        channel.exec_command(shlex.join([sys.executable,'-c','import sys;print(sys.argv[1])',marker]))
        self.assertEqual(channel.recv(200).decode().strip(),marker)

    def test_no_sudo_password_channel(self):
        channel=LocalChannel()
        with self.assertRaises(ValueError):channel.exec_command('sudo -S python3 helper.py')


if __name__=='__main__':unittest.main()
