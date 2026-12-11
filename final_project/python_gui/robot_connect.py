"""Connect to the robot and open the GUI (Lab 6 Ex 6 steps, without PuTTY).

Telnets into NuttX on the ESP32, types tcpLVCOM, then opens minigolf_gui.py.
The telnet connection stays open while the GUI runs, because closing it stops tcpLVCOM.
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


def drain(sock):
    """Print anything NuttX says while the GUI runs, so its buffer never fills."""
    while True:
        try:
            data = sock.recv(1024)
        except OSError:
            return
        if not data:
            print('\n[telnet] robot closed the connection (tcpLVCOM stopped)')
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
    time.sleep(1.0)  # give tcpLVCOM a moment to start listening
    threading.Thread(target=drain, args=(sock,), daemon=True).start()

    print('Opening the GUI. Close the GUI window to finish (this also stops tcpLVCOM).')
    subprocess.run([sys.executable, str(GUI), HOST])

    sock.close()
    print('Done.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
