"""Deployment transport. Reads XGO_WIFI_PASSWORD; never stores/logs credentials."""
import argparse
import os
import shlex
import sys
import paramiko


def connect(host='192.168.31.200'):
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(host, username='arduino', password=os.environ['XGO_WIFI_PASSWORD'],
                   look_for_keys=False, allow_agent=False, timeout=10)
    client.get_transport().set_keepalive(15)
    return client


def run(client, command, root=False):
    if root:
        command = 'sudo -S -p "" sh -c '+shlex.quote(command)
    stdin, stdout, stderr = client.exec_command(command, timeout=1200)
    if root:
        stdin.write(os.environ['XGO_WIFI_PASSWORD']+'\n'); stdin.flush()
    stdin.channel.shutdown_write()
    stdout.channel.set_combine_stderr(True)
    for line in iter(stdout.readline, ''):
        print(line, end='', flush=True)
    code = stdout.channel.recv_exit_status()
    if code:
        raise RuntimeError(f'Remote command exited {code}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='192.168.31.200')
    parser.add_argument('--root', action='store_true')
    args = parser.parse_args()
    client = connect(args.host)
    try: run(client, sys.stdin.read(), root=args.root)
    finally: client.close()
