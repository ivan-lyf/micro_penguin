# SPDX-License-Identifier: MIT
"""The PC's end of the optional Wi-Fi link. Plain Python, nothing to install.

    python pc_link.py

On the head chip's USB console type:  pc <wifi name> <wifi password> <this PC's IP address>
Then type here:
    walk <m/s> <turn rad/s> <seconds>      stop      picture

Speech the penguin heard but did not understand is saved as a .wav file, and pictures
as .jpg, in the folder you started this from. Understanding free speech is not built
yet: this is where it would plug in, turning on_speech() into walk() calls.
"""
import argparse
import socket
import struct
import threading
import time
import wave

PORT = 5055
MAX = 4_000_000


class Penguin:
    def __init__(self, sock):
        self.sock = sock

    def _send(self, kind, data=b""):
        self.sock.sendall(kind + struct.pack("<I", len(data)) + data)

    def walk(self, forward, turn, seconds):
        self._send(b"M", struct.pack("<ffI", forward, turn, int(seconds * 1000)))

    def stop(self):
        self.walk(0, 0, 0)

    def picture(self):
        self._send(b"P")

    def _read(self, n):
        out = b""
        while len(out) < n:
            part = self.sock.recv(n - len(out))
            if not part:
                raise ConnectionError
            out += part
        return out

    def listen(self, handler):
        try:
            while True:
                kind, n = struct.unpack("<cI", self._read(5))
                if n > MAX:
                    raise ConnectionError
                handler(self, kind, self._read(n))
        except OSError:
            print("The penguin disconnected.")


def on_speech(penguin, sound):
    name = time.strftime("heard_%H%M%S.wav")
    with wave.open(name, "wb") as w:
        w.setparams((1, 2, 16000, 0, "NONE", ""))
        w.writeframes(sound)
    print("Saved", name)


def handle(penguin, kind, data):
    if kind == b"A":
        on_speech(penguin, data)
    elif kind == b"J":
        name = time.strftime("seen_%H%M%S.jpg")
        open(name, "wb").write(data)
        print("Saved", name)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0", help="address to listen on")
    server = socket.create_server((ap.parse_args().host, PORT))
    print("Waiting for the penguin on port", PORT)
    while True:
        sock, who = server.accept()
        print("Connected:", who[0])
        p = Penguin(sock)
        t = threading.Thread(target=p.listen, args=(handle,), daemon=True)
        t.start()
        while t.is_alive():
            words = input("> ").split()
            try:
                if words[:1] == ["walk"]:
                    p.walk(*map(float, words[1:4]))
                elif words == ["stop"]:
                    p.stop()
                elif words == ["picture"]:
                    p.picture()
                elif words:
                    print("walk <m/s> <turn> <seconds> | stop | picture")
            except (TypeError, ValueError):
                print("walk <m/s> <turn> <seconds>")
            except OSError:
                break
        sock.close()


if __name__ == "__main__":
    main()
