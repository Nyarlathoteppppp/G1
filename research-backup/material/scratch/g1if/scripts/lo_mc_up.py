"""inside a private netns only: bring lo up with the MULTICAST flag"""
import fcntl, socket, struct
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); n = b"lo"
fl = struct.unpack("16sH", fcntl.ioctl(s, 0x8913, struct.pack("16sH14x", n, 0))[:18])[1]
fcntl.ioctl(s, 0x8914, struct.pack("16sH14x", n, fl | 0x1 | 0x1000))
print("lo flags", hex(struct.unpack("16sH", fcntl.ioctl(s, 0x8913, struct.pack("16sH14x", n, 0))[:18])[1]))
