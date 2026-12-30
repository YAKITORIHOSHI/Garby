"""Start GARBY when the Pi boots, and let the phone shut down or reboot the Pi.

    sudo python3 RasPi/install_startup.py            install both, enable for the next boot
    sudo python3 RasPi/install_startup.py --remove   undo both
    python3 RasPi/install_startup.py --output FILE   write the service file for review only

The boot service runs ``run_headless.sh run`` from this checkout: GARBY headless, with its
daily log in ~/garby-logs, and the phone app as its monitor and controls. It never starts a
route: it comes up with every check on and waits for a deliberate start. It is enabled, not
started: nothing runs until the next boot or ``sudo systemctl start garby-bridge``.

The power permission (``garby-power.sudoers``, owner 2026-11-18) lets the robot account run
``sudo systemctl poweroff`` and ``sudo systemctl reboot`` without a password, which the phone's
power buttons and the coordinated restart use. ``--no-power`` leaves it out.

It also adds the robot account to the ``video`` group (2026-11-18), as the service already
has, so a monitor started by hand can read the Pi's throttling and input voltage
(``vcgencmd``) for its minute health line. ``--no-video`` leaves that out.

``/etc/default/garby-bridge`` (from ``garby-bridge.env.example``) is optional; without it
the defaults apply (ROS Jazzy or Humble found by ``run_bridge.sh``, the devices found by
their data).
"""
import argparse
import getpass
import os
from pathlib import Path
import pwd
import re
import subprocess
import tempfile

UNIT_PATH = Path('/etc/systemd/system/garby-bridge.service')
SUDOERS_PATH = Path('/etc/sudoers.d/garby-power')


def unit_quote(value):
    # systemd specifiers and ExecStart environment expansion are not shell quoting.
    if any(c in value for c in '\n\r\x00$'):
        raise ValueError('Paths/user must not contain newlines, NUL or dollar signs')
    return '"' + value.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%') + '"'


def build_unit(directory, user, environment):
    source = (directory / 'garby-bridge.service.example').read_text()
    source = source.replace('User=garby', 'User=' + user)
    source = source.replace('WorkingDirectory=/home/garby/GARBY/RasPi',
                            'WorkingDirectory=' + str(directory).replace('%', '%%'))
    source = source.replace('/home/garby/GARBY/RasPi/run_bridge.sh',
                            unit_quote(str(directory / 'run_bridge.sh')))
    source = source.replace('/home/garby/GARBY/RasPi/run_headless.sh',
                            unit_quote(str(directory / 'run_headless.sh')))
    # "-": a missing file is not an error, the defaults apply.
    source = source.replace('EnvironmentFile=-/etc/default/garby-bridge',
                            'EnvironmentFile=-' + str(environment).replace('%', '%%'))
    return source


def build_sudoers(directory, user):
    if not re.fullmatch(r'[a-z_][a-z0-9_-]{0,31}', user):
        raise ValueError('The robot account name must be a plain Linux user name')
    source = (directory / 'garby-power.sudoers').read_text()
    if source.count('\ngarby ALL=(root) NOPASSWD:') != 1:
        raise ValueError('garby-power.sudoers does not hold the expected single rule')
    return source.replace('\ngarby ALL=(root) NOPASSWD:', f'\n{user} ALL=(root) NOPASSWD:')


def install_file(content, target, mode, check):
    with tempfile.TemporaryDirectory(prefix='garby-install-') as temporary:
        candidate = Path(temporary) / target.name
        candidate.write_text(content)
        subprocess.run(check + [str(candidate)], check=True)
        subprocess.run(['install', '-m', mode, '-o', 'root', '-g', 'root', str(candidate),
                        str(target)], check=True)


def add_to_video_group(user):
    """True when the account was added now; False when it already belonged."""
    groups = subprocess.run(['id', '-nG', user], capture_output=True, text=True, check=True).stdout.split()
    if 'video' in groups:
        return False
    subprocess.run(['usermod', '-aG', 'video', user], check=True)
    return True


def remove():
    if UNIT_PATH.exists():
        subprocess.run(['systemctl', 'disable', UNIT_PATH.name], check=False)
        UNIT_PATH.unlink()
        subprocess.run(['systemctl', 'daemon-reload'], check=True)
        print(f'Removed {UNIT_PATH}. A running bridge keeps running until it is stopped '
              '(sudo systemctl stop garby-bridge) or the Pi restarts.')
    else:
        print('No boot service was installed.')
    if SUDOERS_PATH.exists():
        SUDOERS_PATH.unlink()
        print(f'Removed {SUDOERS_PATH}: the phone can no longer shut down or reboot the Pi.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0] if __doc__ else None)
    parser.add_argument('--user', default=os.environ.get('SUDO_USER') or getpass.getuser())
    parser.add_argument('--env-file', type=Path, default=Path('/etc/default/garby-bridge'))
    parser.add_argument('--output', type=Path, help='Write a reviewable unit only; no root required')
    parser.add_argument('--no-power', action='store_true',
                        help='Do not let the phone shut down or reboot the Pi')
    parser.add_argument('--no-video', action='store_true',
                        help='Do not add the robot account to the video group (throttling readout)')
    parser.add_argument('--remove', action='store_true', help='Remove the boot service and the power permission')
    args = parser.parse_args(argv)
    if args.remove:
        if os.geteuid() != 0:
            parser.error('Removal needs sudo')
        remove()
        return
    account = pwd.getpwnam(args.user)
    if account.pw_uid == 0:
        parser.error('Choose the ordinary robot account with --user; do not run the bridge as root')
    directory = Path(__file__).resolve().parent
    environment = args.env_file.resolve()
    unit = build_unit(directory, args.user, environment)
    if args.output:
        args.output.write_text(unit)
        print(f'Generated {args.output}; startup has not been enabled.')
        return
    if os.geteuid() != 0:
        parser.error('Installation needs sudo; use --output to generate without installing')
    install_file(unit, UNIT_PATH, '644', ['systemd-analyze', 'verify'])
    subprocess.run(['systemctl', 'daemon-reload'], check=True)
    subprocess.run(['systemctl', 'enable', UNIT_PATH.name], check=True)
    print(f'GARBY starts at every boot, headless, as {args.user}, from {directory}.')
    if not environment.is_file():
        print(f'  No {environment}: the defaults apply (see garby-bridge.env.example).')
    if not args.no_power:
        install_file(build_sudoers(directory, args.user), SUDOERS_PATH, '440', ['visudo', '-cf'])
        print(f'  {args.user} may now run sudo systemctl poweroff / reboot without a password '
              '(for the phone\'s power buttons).')
    if not args.no_video and add_to_video_group(args.user):
        print(f'  {args.user} joined the video group (from the next login): a monitor started by hand '
              'can read throttling and the input voltage too.')
    print('Start it now without a reboot: sudo systemctl start garby-bridge '
          '(stop a bridge running in a terminal first).')
    print('Log: ~/garby-logs/bridge.log    Status: bash RasPi/run_headless.sh status')
    print('Monitor window instead: sudo systemctl stop garby-bridge, then bash RasPi/run_bridge.sh')


if __name__ == '__main__':
    main()
