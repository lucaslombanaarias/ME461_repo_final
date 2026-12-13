"""Connect to the robot and open the GUI (Lab 6 Ex 6 steps, without PuTTY).

Telnets into NuttX on the ESP32, types tcpLVCOM, then opens minigolf_gui.py.
tcpLVCOM keeps running on the robot after you disconnect, so the next run prints
"bind failed: Error 98" and the GUI just uses the one already running.
Run:  python robot_connect.py [ROBOT_IP]     (start_robot.bat does this for you)
"""
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

HOST = sys.argv[1] if len(sys.argv) > 1 else '192.168.1.60'
TELNET_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 23
COMMAND = 'tcpLVCOM'  # the Lab 6 pdf says tcpPYCOM, but tcpLVCOM is the one that works
GUI = Path(__file__).with_name('minigolf_gui.py')

IAC, DONT, DO, WONT, WILL, SB, SE = 255, 254, 253, 252, 251, 250, 240


def clean(sock, data):
    """Answer telnet option requests with 'no' and return only the text."""
    text = bytearray()
    i = 0
    while i < len(data):
        b = data[i]
        if b == IAC and i + 1 < len(data):
            cmd = data[i + 1]
            if cmd in (DO, DONT, WILL, WONT) and i + 2 < len(data):
                opt = data[i + 2]
                if cmd == DO:
                    sock.sendall(bytes([IAC, WONT, opt]))
                elif cmd == WILL:
                    sock.sendall(bytes([IAC, DONT, opt]))
                i += 3
                continue
            if cmd == SB:  # skip a sub-negotiation up to IAC SE
                end = data.find(bytes([IAC, SE]), i)
                i = len(data) if end < 0 else end + 2
                continue
            i += 2
            continue
        text.append(b)
        i += 1
    return text.decode('ascii', errors='replace')


def wait_for(sock, prompt, timeout):
    """Read until prompt shows up. Returns everything read, or None on timeout."""
    seen = ''
    end = time.time() + timeout
    while time.time() < end:
        sock.settimeout(max(0.1, end - time.time()))
        try:
            data = sock.recv(1024)
        except socket.timeout:
            break
        if not data:
            break
        seen += clean(sock, data)
        if prompt in seen:
            return seen
    return None


def read_for(sock, seconds, stop):
    """Read for up to seconds (less if stop shows up) and return the text."""
    seen = ''
    end = time.time() + seconds
    while time.time() < end and stop not in seen:
        sock.settimeout(max(0.1, end - time.time()))
        try:
            data = sock.recv(1024)
        except socket.timeout:
            break
        if not data:
            break
        seen += clean(sock, data)
    sock.settimeout(None)
    return seen


def drain(sock):
    """Print anything NuttX says while the GUI runs, so its buffer never fills."""
    while True:
        try:
            data = sock.recv(1024)
        except OSError:
            return
        if not data:
            print('\n[telnet] robot closed the telnet connection')
            return
        print(clean(sock, data), end='', flush=True)


def main():
    print(f'Telnet to {HOST}:{TELNET_PORT} ...')
    try:
        sock = socket.create_connection((HOST, TELNET_PORT), timeout=5)
    except OSError as e:
        print(f'Could not telnet to {HOST}: {e}')
        print('Is the robot on and was the ping OK? Try the EN button on the ESP32, wait 15 s, run again.')
        return 1

    sock.sendall(b'\r\n')  # wake the shell so it prints a prompt
    if wait_for(sock, 'nsh>', 10) is None:
        print('No nsh> prompt after 10 s. Press EN on the ESP32, wait 15 s, run again.')
        sock.close()
        return 1
    print('Got nsh> prompt, starting', COMMAND)

    sock.sendall((COMMAND + '\r\n').encode())
    started = read_for(sock, 2.0, 'bind failed')  # give tcpLVCOM a moment to start listening
    print(started, end='')
    if 'bind failed' in started:
        # Error 98: port 10001 is taken by a tcpLVCOM from an earlier session, which keeps running
        print(f'\n{COMMAND} is already running on the robot from before, the GUI will use that one.')
        print('If the GUI says Connection Error: press EN on the ESP32, wait 15 s, run again.')
    threading.Thread(target=drain, args=(sock,), daemon=True).start()

    print('\nOpening the GUI. Close the GUI window to finish.')
    subprocess.run([sys.executable, str(GUI), HOST])

    sock.close()
    print('Done.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
