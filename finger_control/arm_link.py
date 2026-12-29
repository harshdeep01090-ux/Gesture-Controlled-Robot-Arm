"""Connection to gesture_bridge, the ROS 2 node that runs in Ubuntu."""
import socket
import threading
import time

ADDRESS = ('127.0.0.1', 47700)


class ArmLink:
    """Connects in the background and keeps trying, so the camera never waits for it."""

    def __init__(self, address=ADDRESS):
        self.address = address
        self.status = {}      # what the arm says: {'arm': 'at_a', 'gripper': 'open'}
        self.connected = False
        self.sock = None
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                with socket.create_connection(self.address, timeout=3) as sock:
                    # The bridge reports every second. Silence for 3 seconds means it is gone.
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.sock = sock
                    for line in sock.makefile(encoding='utf8'):
                        name, _, value = line.strip().partition(' ')
                        self.status[name] = value
                        self.connected = True
            except OSError:
                pass
            self.connected, self.sock, self.status = False, None, {}
            time.sleep(1)

    def send(self, command):
        """Sends one line. True if sent. Without a connection the command is dropped, so it cannot act later."""
        sock = self.sock
        if not (self.connected and sock):
            return False
        try:
            sock.sendall(f'{command}\n'.encode())
            return True
        except OSError:
            return False
