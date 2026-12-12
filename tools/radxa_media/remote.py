"""SSH diagnostic helper. Credentials are read from environment, never written."""
import argparse
import os
from pathlib import Path

DEFAULT_HOST = '192.0.2.10'


def connect():
    if os.environ.get('RADXA_LOCAL')=='1':
        from local_transport import LocalClient
        return LocalClient()
    import paramiko
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(os.environ.get('RADXA_HOST', DEFAULT_HOST),
                   username=os.environ.get('RADXA_USER', 'radxa'),
                   password=os.environ['RADXA_PASSWORD'], timeout=10,
                   allow_agent=False, look_for_keys=False)
    return client


def run(client, command, sudo=False, timeout=60):
    if sudo:
        import shlex
        command = 'sudo -S -p "" sh -c ' + shlex.quote(command)
    stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
    if sudo:
        stdin.write(os.environ['RADXA_PASSWORD'] + '\n')
        stdin.flush()
    stdin.channel.shutdown_write()
    out, err = stdout.read().decode(errors='replace'), stderr.read().decode(errors='replace')
    return stdout.channel.recv_exit_status(), out, err


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('command', nargs='?')
    parser.add_argument('--script', type=Path)
    parser.add_argument('--sudo', action='store_true')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    command = args.script.read_text(encoding='utf-8') if args.script else args.command
    client = connect()
    try:
        code, out, err = run(client, command, args.sudo)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(out + err, encoding='utf-8')
        print(out, end='')
        print(err, end='')
        raise SystemExit(code)
    finally:
        client.close()
